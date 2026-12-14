"""Fail-closed Safety Guard and continuous control-ownership authorization for SkySentinel M0.6.2.

Reuses M0.6.1-R2 `px4_preflight` and enforces:
- `enable_real_control: false` and `auto_write_px4_parameters: false` by default.
- Any null/unapproved safety parameter blocks real control.
- Continuous monitoring of control-source uniqueness (not a one-time startup check).
- Strict prohibition of feeding live Ground Truth into the control loop.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from .common import AdapterMode, PreflightVerdict
from .health_monitor import HealthSnapshot
from .trajectory_manager import TrajectoryBounds, TrajectoryValidationReport


@dataclass
class ControlOwnershipLease:
    """Explicit ownership lease representing exclusive control authority."""

    owner_node: str
    mode: AdapterMode
    active: bool = False
    revoked_reason: str = ''


@dataclass
class SafetyGuardVerdict:
    allow_control: bool
    blocking_reasons: list[str] = field(default_factory=list)
    ownership_active: bool = False


class SafetyGuard:
    """Central fail-closed gate for all control entry and runtime publications."""

    def __init__(
        self,
        *,
        owner_node: str = 'sky_sentinel_motion_test_node',
        mode: AdapterMode = AdapterMode.OBSERVE_ONLY,
        enable_real_control: bool = False,
        auto_write_px4_parameters: bool = False,
        unresolved_failsafe_blockers: Optional[list[str]] = None,
    ):
        self.owner_node = owner_node
        self.mode = mode
        self.enable_real_control = bool(enable_real_control)
        self.auto_write_px4_parameters = bool(auto_write_px4_parameters)
        self.unresolved_failsafe_blockers: list[str] = list(
            unresolved_failsafe_blockers
            if unresolved_failsafe_blockers is not None
            else ['M0.6.3 SITL failsafe fault-injection tests not yet executed']
        )
        self.lease = ControlOwnershipLease(owner_node=owner_node, mode=mode, active=False)
        self._last_verdict = SafetyGuardVerdict(
            allow_control=False,
            blocking_reasons=['safety guard not yet evaluated'],
            ownership_active=False,
        )

    @property
    def last_verdict(self) -> SafetyGuardVerdict:
        return self._last_verdict

    @staticmethod
    def assert_no_ground_truth_in_control_input(source_name: str) -> None:
        """Guard that rejects any attempt to route live Ground Truth into control decisions."""
        lowered = source_name.lower()
        forbidden_tokens = ('ground_truth', '/gt/', 'gt_pose', 'gt_imu', 'gt_model', 'gt_lidar')
        if any(tok in lowered for tok in forbidden_tokens):
            raise ValueError(
                f'prohibited control input {source_name!r}: live Ground Truth must never enter control decisions'
            )

    def evaluate(
        self,
        *,
        preflight: Optional[PreflightVerdict],
        health: Optional[HealthSnapshot],
        trajectory_report: Optional[TrajectoryValidationReport],
        operator_authorized: bool,
        coordinate_origin_calibrated: bool,
        current_pos_world_enu: Optional[tuple[float, float, float]] = None,
        bounds: Optional[TrajectoryBounds] = None,
        allow_offline_mock: bool = False,
        sitl_instance=None,
    ) -> SafetyGuardVerdict:
        """Evaluate all 10 control admission conditions fail-closed."""
        reasons: list[str] = []

        if self.auto_write_px4_parameters:
            reasons.append('auto_write_px4_parameters must remain false')

        if self.mode == AdapterMode.OBSERVE_ONLY:
            reasons.append('mode is OBSERVE_ONLY; real control is disabled')

        if self.mode == AdapterMode.SITL_CONTROL and sitl_instance is not None:
            from m063_instance import Instance
            if self.enable_real_control or not isinstance(sitl_instance, Instance):
                reasons.append('invalid SITL isolation')
            else:
                sitl_instance.check()
            if current_pos_world_enu is None or bounds is None or not trajectory_report or not trajectory_report.geometry_audit:
                reasons.append('missing SITL geometry or position')
        elif not (allow_offline_mock and self.mode == AdapterMode.MOCK):
            if not self.enable_real_control:
                reasons.append('enable_real_control is false')

            if preflight is None:
                reasons.append('PX4 preflight verdict missing')
            else:
                if not preflight.binary_verified:
                    reasons.append('PX4 binary version not verified')
                if not preflight.runtime_version_verified:
                    reasons.append('PX4 runtime version not verified')
                if not preflight.parameters_verified:
                    reasons.append('PX4 required safety parameters unapproved or unverified')
                if not preflight.allow_real_control:
                    for br in preflight.blocking_reasons:
                        if br not in reasons:
                            reasons.append(br)

            for blocker in self.unresolved_failsafe_blockers:
                reasons.append(f'unresolved_failsafe_blocker:{blocker}')

        if not operator_authorized:
            reasons.append('operator authorization not granted')

        if not coordinate_origin_calibrated:
            reasons.append('world_enu -> px4_local_enu coordinate origin not calibrated')

        if trajectory_report is None or not trajectory_report.valid:
            reasons.append('trajectory validation failed or missing')
            if trajectory_report is not None:
                reasons.extend(trajectory_report.errors)

        if health is None:
            reasons.append('runtime health snapshot missing')
        else:
            if not health.overall_healthy:
                for f in health.active_failures:
                    reasons.append(f'health_unhealthy:{f}')

        if current_pos_world_enu is not None and bounds is not None:
            if not bounds.contains(current_pos_world_enu):
                reasons.append(f'current position {current_pos_world_enu} outside allowed Zone-A bounds')

        allowed = len(reasons) == 0
        if allowed:
            self.lease.active = True
            self.lease.revoked_reason = ''
        else:
            self.lease.active = False
            self.lease.revoked_reason = '; '.join(reasons[:3])

        self._last_verdict = SafetyGuardVerdict(
            allow_control=allowed,
            blocking_reasons=reasons,
            ownership_active=self.lease.active,
        )
        return self._last_verdict

    def authorize_action(self, action: str) -> tuple[bool, str]:
        """Callback wired directly into PX4ControlAdapter."""
        if self.mode == AdapterMode.OBSERVE_ONLY:
            return False, f'OBSERVE_ONLY forbids {action}'
        if not self._last_verdict.allow_control or not self.lease.active:
            detail = '; '.join(self._last_verdict.blocking_reasons) or 'not authorized'
            return False, detail
        return True, 'authorized'
