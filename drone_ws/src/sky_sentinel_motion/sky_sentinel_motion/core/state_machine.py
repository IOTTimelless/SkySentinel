"""Feedback-driven, non-blocking formal motion state machine for SkySentinel M0.6.2.

Extends the M0.6.1-R1 DryRun model into a production-ready state machine driven by
actual vehicle feedback (PX4 VehicleStatus, VehicleLocalPosition, VehicleLandDetected,
VehicleCommandAck) and runtime HealthMonitor/SafetyGuard verdicts.

Key properties:
- 13 explicit states: IDLE, PRECHECK, WAIT_AUTHORIZATION, OFFBOARD_PRESTREAM, ARM,
  TAKEOFF, HOVER, TRANSLATE, RETURN, LAND, DISARM, COMPLETE, ABORT.
- Zero blocking sleeps: advances strictly via periodic tick(sim_time_s, wall_time_s).
- Explicit abort lifecycle (AbortPhase): distinguishes mission abort, PX4 handover
  request, awaiting PX4 confirmation, and safe exit completion.
- Terminal states (COMPLETE, ABORT) never resume normal motion.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import TYPE_CHECKING, Optional

import numpy as np

from .models import CommandLifecycleState, ControlAuthorizationError, PX4Constants, VehicleStateSnapshot
from .trajectory_manager import TrajectoryManager

if TYPE_CHECKING:
    from ..backends.px4_sitl.px4_adapter import PX4ControlAdapter


class MotionState(str, Enum):
    IDLE = 'IDLE'
    PRECHECK = 'PRECHECK'
    WAIT_AUTHORIZATION = 'WAIT_AUTHORIZATION'
    OFFBOARD_PRESTREAM = 'OFFBOARD_PRESTREAM'
    ARM = 'ARM'
    TAKEOFF = 'TAKEOFF'
    HOVER = 'HOVER'
    TRANSLATE = 'TRANSLATE'
    RETURN = 'RETURN'
    LAND = 'LAND'
    DISARM = 'DISARM'
    COMPLETE = 'COMPLETE'
    ABORT = 'ABORT'


class AbortPhase(str, Enum):
    """Explicit post-abort handover lifecycle (ABORT != safely landed)."""

    NONE = 'NONE'
    MISSION_ABORTED = 'MISSION_ABORTED'
    HANDOVER_REQUESTED = 'HANDOVER_REQUESTED'
    AWAITING_PX4_CONFIRMATION = 'AWAITING_PX4_CONFIRMATION'
    SAFE_EXIT_COMPLETE = 'SAFE_EXIT_COMPLETE'


@dataclass
class StateTransitionRecord:
    sim_time_s: float
    wall_time_s: float
    from_state: str
    to_state: str
    reason: str
    abort_phase: str = AbortPhase.NONE.value


@dataclass
class MotionFSMConfig:
    """Timing and arrival criteria (offline defaults unless formally approved)."""

    prestream_duration_s: float = 1.5
    hover_duration_s: float = 10.0
    position_tolerance_m: float = 0.10
    altitude_tolerance_m: float = 0.08
    settle_speed_mps: float = 0.05
    settle_duration_s: float = 1.0
    sitl_land_handover_z: Optional[float] = None
    task_timeout_s: float = 120.0
    state_timeouts_s: dict[str, float] = field(
        default_factory=lambda: {
            MotionState.PRECHECK.value: 10.0,
            MotionState.WAIT_AUTHORIZATION.value: 30.0,
            MotionState.OFFBOARD_PRESTREAM.value: 10.0,
            MotionState.ARM.value: 8.0,
            MotionState.TAKEOFF.value: 20.0,
            MotionState.HOVER.value: 20.0,
            MotionState.TRANSLATE.value: 20.0,
            MotionState.RETURN.value: 20.0,
            MotionState.LAND.value: 25.0,
            MotionState.DISARM.value: 10.0,
        }
    )


class MotionStateMachine:
    """Non-blocking, feedback-driven motion test state machine."""

    ACTIVE_CONTROL_STATES = frozenset({
        MotionState.OFFBOARD_PRESTREAM,
        MotionState.ARM,
        MotionState.TAKEOFF,
        MotionState.HOVER,
        MotionState.TRANSLATE,
        MotionState.RETURN,
        MotionState.LAND,
        MotionState.DISARM,
    })

    def __init__(
        self,
        adapter: PX4ControlAdapter,
        trajectory: TrajectoryManager,
        config: Optional[MotionFSMConfig] = None,
    ):
        self.adapter = adapter
        self.trajectory = trajectory
        self.config = config or MotionFSMConfig()

        self.state: MotionState = MotionState.IDLE
        self.abort_phase: AbortPhase = AbortPhase.NONE
        self.abort_reason: str = ''
        self.history: list[StateTransitionRecord] = []

        self._state_entered_sim_s: float = 0.0
        self._mission_started_sim_s: Optional[float] = None
        self._last_sim_s: Optional[float] = None
        self._stable_since_sim_s: Optional[float] = None
        self._hover_started_sim_s: Optional[float] = None
        self._current_target_world_enu: Optional[tuple[float, float, float]] = None

        self._prestream_count: int = 0
        self._offboard_cmd_sent: bool = False
        self._arm_cmd_sent: bool = False
        self._land_cmd_sent: bool = False
        self._disarm_cmd_sent: bool = False
        self._handover_cmd_sent: bool = False
        self._operator_authorized: bool = False
        self._manual_abort_requested: bool = False

    @property
    def current_target_world_enu(self) -> Optional[tuple[float, float, float]]:
        return self._current_target_world_enu

    def start_mission(self, sim_time_s: float, wall_time_s: float) -> bool:
        """Transition IDLE -> PRECHECK. Refuses if already active or in ABORT."""
        if self.state != MotionState.IDLE:
            return False
        self._mission_started_sim_s = float(sim_time_s)
        self._transition(MotionState.PRECHECK, sim_time_s, wall_time_s, 'mission start requested')
        return True

    def grant_operator_authorization(self) -> None:
        """Explicit operator authorization input (still gated by SafetyGuard)."""
        self._operator_authorized = True

    def request_manual_abort(self, sim_time_s: float, wall_time_s: float, reason: str = 'manual_abort') -> None:
        """Immediately halt normal mission progression and enter explicit ABORT handover."""
        self._manual_abort_requested = True
        self._enter_abort(sim_time_s, wall_time_s, reason)

    def _transition(self, new_state: MotionState, sim_time_s: float, wall_time_s: float, reason: str) -> None:
        if self.state == new_state:
            return
        old = self.state
        self.state = new_state
        self._state_entered_sim_s = float(sim_time_s)
        self._stable_since_sim_s = None
        if new_state == MotionState.HOVER:
            self._hover_started_sim_s = float(sim_time_s)
        self.history.append(
            StateTransitionRecord(
                sim_time_s=float(sim_time_s),
                wall_time_s=float(wall_time_s),
                from_state=old.value,
                to_state=new_state.value,
                reason=reason,
                abort_phase=self.abort_phase.value,
            )
        )

    def _enter_abort(self, sim_time_s: float, wall_time_s: float, reason: str) -> None:
        if self.state == MotionState.ABORT:
            return
        self.abort_reason = reason
        self.abort_phase = AbortPhase.MISSION_ABORTED
        self._handover_cmd_sent = False
        self._transition(MotionState.ABORT, sim_time_s, wall_time_s, reason)

    def _position_world_from_px4(self, vs: VehicleStateSnapshot) -> Optional[tuple[float, float, float]]:
        if not (vs.xy_valid and vs.z_valid):
            return None
        if not self.trajectory.has_validated_origin:
            return None
        return self.trajectory.px4_local_enu_to_world_enu(vs.position_enu_local)

    def _is_within_target_and_settled(
        self,
        vs: VehicleStateSnapshot,
        target_world_enu: tuple[float, float, float],
        sim_time_s: float,
    ) -> bool:
        pos_w = self._position_world_from_px4(vs)
        if pos_w is None:
            self._stable_since_sim_s = None
            return False
        dx = pos_w[0] - target_world_enu[0]
        dy = pos_w[1] - target_world_enu[1]
        dz = pos_w[2] - target_world_enu[2]
        xy_err = math.hypot(dx, dy)
        z_err = abs(dz)
        vel = vs.velocity_enu_local
        speed = math.sqrt(vel[0] ** 2 + vel[1] ** 2 + vel[2] ** 2)

        in_band = (
            xy_err <= self.config.position_tolerance_m
            and z_err <= self.config.altitude_tolerance_m
            and speed <= self.config.settle_speed_mps
        )
        if in_band:
            if self._stable_since_sim_s is None:
                self._stable_since_sim_s = float(sim_time_s)
            return (float(sim_time_s) - self._stable_since_sim_s) >= self.config.settle_duration_s
        self._stable_since_sim_s = None
        return False

    def _publish_world_target(
        self,
        target_world_enu: tuple[float, float, float],
        sim_time_s: float,
        velocity_world_enu: Optional[tuple[float, float, float]] = None,
    ) -> None:
        self._current_target_world_enu = target_world_enu
        sp_enu = self.trajectory.build_px4_setpoint(
            target_world_enu=target_world_enu,
            velocity_world_enu=velocity_world_enu,
        )
        self.adapter.publish_setpoint(sp_enu, sim_time_s)

    def _handle_abort_lifecycle(self, vs: VehicleStateSnapshot, sim_time_s: float, wall_time_s: float) -> MotionState:
        """Advance explicit post-abort PX4 handover tracking without resuming mission."""
        if self.abort_phase == AbortPhase.SAFE_EXIT_COMPLETE:
            return self.state

        # If vehicle is already disarmed and landed, safe exit is complete immediately.
        if not vs.is_armed and vs.landed:
            self.abort_phase = AbortPhase.SAFE_EXIT_COMPLETE
            self.history.append(
                StateTransitionRecord(
                    sim_time_s=float(sim_time_s),
                    wall_time_s=float(wall_time_s),
                    from_state=MotionState.ABORT.value,
                    to_state=MotionState.ABORT.value,
                    reason='vehicle already disarmed and landed; safe exit complete',
                    abort_phase=self.abort_phase.value,
                )
            )
            return self.state

        # Otherwise, attempt PX4 autonomous land handover if permitted by SafetyGuard.
        if self.abort_phase == AbortPhase.MISSION_ABORTED and not self._handover_cmd_sent:
            self._handover_cmd_sent = True
            try:
                self.adapter.request_land(sim_time_s)
                self.abort_phase = AbortPhase.HANDOVER_REQUESTED
            except ControlAuthorizationError:
                # In OBSERVE_ONLY or blocked control mode, handover cannot be transmitted;
                # remain explicitly in MISSION_ABORTED rather than pretending safe landing occurred.
                self.abort_phase = AbortPhase.MISSION_ABORTED
            return self.state

        if self.abort_phase == AbortPhase.HANDOVER_REQUESTED:
            cmd = self.adapter.poll_command_lifecycle(sim_time_s)
            if vs.nav_state == PX4Constants.NAVIGATION_STATE_AUTO_LAND:
                self.abort_phase = AbortPhase.AWAITING_PX4_CONFIRMATION
            elif cmd is not None and cmd.lifecycle in (
                CommandLifecycleState.ACCEPTED,
                CommandLifecycleState.EFFECTIVE,
            ):
                self.abort_phase = AbortPhase.AWAITING_PX4_CONFIRMATION
            return self.state

        if self.abort_phase == AbortPhase.AWAITING_PX4_CONFIRMATION:
            if vs.landed and not vs.is_armed:
                self.abort_phase = AbortPhase.SAFE_EXIT_COMPLETE
            return self.state

        return self.state

    def tick(
        self,
        sim_time_s: float,
        wall_time_s: float,
        *,
        precheck_ok: bool = False,
        guard_allowed: bool = False,
        guard_reasons: tuple[str, ...] = (),
        health_failures: tuple[str, ...] = (),
    ) -> MotionState:
        """Advance the state machine by one non-blocking control step."""
        sim_t = float(sim_time_s)
        wall_t = float(wall_time_s)

        if self._last_sim_s is not None and sim_t < self._last_sim_s - 1e-9:
            self._enter_abort(sim_t, wall_t, 'sim_time_reversed')
            return self.state
        self._last_sim_s = sim_t

        vs = self.adapter.get_vehicle_state()

        if self.state == MotionState.COMPLETE:
            return self.state
        if self.state == MotionState.ABORT:
            return self._handle_abort_lifecycle(vs, sim_t, wall_t)
        if self.state == MotionState.IDLE:
            return self.state

        # Global safety & health checks during active mission states
        if health_failures:
            self._enter_abort(sim_t, wall_t, 'health_failure:' + ','.join(sorted(health_failures)))
            return self.state

        if vs.failsafe and self.state in self.ACTIVE_CONTROL_STATES:
            self._enter_abort(sim_t, wall_t, 'px4_failsafe_active')
            return self.state

        # Task-level timeout
        if (
            self._mission_started_sim_s is not None
            and (sim_t - self._mission_started_sim_s) > self.config.task_timeout_s
        ):
            self._enter_abort(sim_t, wall_t, f'task_timeout_exceeded:{self.config.task_timeout_s:.1f}s')
            return self.state

        # Per-state timeout
        state_timeout = self.config.state_timeouts_s.get(self.state.value)
        if state_timeout is not None and (sim_t - self._state_entered_sim_s) > state_timeout:
            self._enter_abort(sim_t, wall_t, f'state_timeout:{self.state.value}:{state_timeout:.1f}s')
            return self.state

        # Poll pending PX4 command lifecycle
        pending = self.adapter.poll_command_lifecycle(sim_t)
        if pending is not None and pending.lifecycle in (
            CommandLifecycleState.REJECTED,
            CommandLifecycleState.TIMED_OUT,
            CommandLifecycleState.STATE_MISMATCH,
        ):
            self._enter_abort(sim_t, wall_t, f'command_failed:{pending.name}:{pending.lifecycle.value}:{pending.detail}')
            return self.state

        try:
            return self._step_state(sim_t, wall_t, vs, precheck_ok, guard_allowed, guard_reasons)
        except ControlAuthorizationError as exc:
            self._enter_abort(sim_t, wall_t, f'control_denied:{exc}')
            return self.state
        except Exception as exc:
            self._enter_abort(sim_t, wall_t, f'runtime_exception:{exc}')
            return self.state

    def _step_state(
        self,
        sim_t: float,
        wall_t: float,
        vs: VehicleStateSnapshot,
        precheck_ok: bool,
        guard_allowed: bool,
        guard_reasons: tuple[str, ...],
    ) -> MotionState:
        if self.state == MotionState.PRECHECK:
            if precheck_ok and self.trajectory.has_validated_origin:
                self._transition(MotionState.WAIT_AUTHORIZATION, sim_t, wall_t, 'precheck passed')
            return self.state

        if self.state == MotionState.WAIT_AUTHORIZATION:
            if self._operator_authorized and guard_allowed:
                self._prestream_count = 0
                self._offboard_cmd_sent = False
                self._transition(MotionState.OFFBOARD_PRESTREAM, sim_t, wall_t, 'authorized by operator and SafetyGuard')
            return self.state

        if not guard_allowed:
            reason = '; '.join(guard_reasons) if guard_reasons else 'safety_guard_revoked'
            self._enter_abort(sim_t, wall_t, f'guard_revoked:{reason}')
            return self.state

        if self.state == MotionState.OFFBOARD_PRESTREAM:
            start_pt = self.trajectory.get_phase_target_world_enu('START')
            self._publish_world_target(start_pt, sim_t)
            self._prestream_count += 1
            elapsed = sim_t - self._state_entered_sim_s
            if elapsed >= self.config.prestream_duration_s and not self._offboard_cmd_sent:
                self._offboard_cmd_sent = True
                self.adapter.request_offboard_mode(sim_t)
            if self._offboard_cmd_sent and vs.is_offboard and self.adapter.get_pending_command() is None:
                self._arm_cmd_sent = False
                self._transition(MotionState.ARM, sim_t, wall_t, 'PX4 confirmed OFFBOARD mode')
            return self.state

        if self.state == MotionState.ARM:
            if not vs.is_offboard:
                self._enter_abort(sim_t, wall_t, 'offboard_lost_during_arm')
                return self.state
            start_pt = self.trajectory.get_phase_target_world_enu('START')
            self._publish_world_target(start_pt, sim_t)
            if not self._arm_cmd_sent:
                self._arm_cmd_sent = True
                self.adapter.request_arm(sim_t)
            if vs.is_armed and self.adapter.get_pending_command() is None:
                self._transition(MotionState.TAKEOFF, sim_t, wall_t, 'PX4 confirmed ARMED')
            return self.state

        if self.state == MotionState.TAKEOFF:
            if not vs.is_offboard or not vs.is_armed:
                self._enter_abort(sim_t, wall_t, 'lost_offboard_or_armed_during_takeoff')
                return self.state
            elapsed = sim_t - self._state_entered_sim_s
            # Bound the reference lead during PX4 spool-up and thrust ramp.
            if self.adapter.mode.value == 'SITL_CONTROL':
                start_z = self.trajectory.get_phase_target_world_enu('START')[2]
                measured_z = self._position_world_from_px4(vs)[2]
                limit = max(0., measured_z - start_z + .12) / self.trajectory.max_speed_mps
                elapsed = min(elapsed, limit)
            pos_w, vel_w = self.trajectory.sample_segment_world_enu('TAKEOFF', elapsed)
            self._publish_world_target(pos_w, sim_t, velocity_world_enu=vel_w)
            target_w = self.trajectory.get_phase_target_world_enu('TAKEOFF')
            if (self.adapter.mode.value != "SITL_CONTROL" or not vs.landed) and self._is_within_target_and_settled(vs, target_w, sim_t):
                self._transition(MotionState.HOVER, sim_t, wall_t, 'takeoff altitude reached and settled')
            return self.state

        if self.state == MotionState.HOVER:
            if not vs.is_offboard or not vs.is_armed:
                self._enter_abort(sim_t, wall_t, 'lost_offboard_or_armed_during_hover')
                return self.state
            hover_pt = self.trajectory.get_phase_target_world_enu('HOVER')
            self._publish_world_target(hover_pt, sim_t, velocity_world_enu=(0.0, 0.0, 0.0))
            if self._hover_started_sim_s is not None and (sim_t - self._hover_started_sim_s) >= self.config.hover_duration_s:
                self._transition(MotionState.TRANSLATE, sim_t, wall_t, 'hover duration elapsed')
            return self.state

        if self.state == MotionState.TRANSLATE:
            if not vs.is_offboard or not vs.is_armed:
                self._enter_abort(sim_t, wall_t, 'lost_offboard_or_armed_during_translate')
                return self.state
            elapsed = sim_t - self._state_entered_sim_s
            pos_w, vel_w = self.trajectory.sample_segment_world_enu('TRANSLATE', elapsed)
            self._publish_world_target(pos_w, sim_t, velocity_world_enu=vel_w)
            target_w = self.trajectory.get_phase_target_world_enu('TRANSLATE')
            if self._is_within_target_and_settled(vs, target_w, sim_t):
                self._transition(MotionState.RETURN, sim_t, wall_t, 'translate target reached and settled')
            return self.state

        if self.state == MotionState.RETURN:
            if not vs.is_offboard or not vs.is_armed:
                self._enter_abort(sim_t, wall_t, 'lost_offboard_or_armed_during_return')
                return self.state
            elapsed = sim_t - self._state_entered_sim_s
            pos_w, vel_w = self.trajectory.sample_segment_world_enu('RETURN', elapsed)
            self._publish_world_target(pos_w, sim_t, velocity_world_enu=vel_w)
            target_w = self.trajectory.get_phase_target_world_enu('RETURN')
            if self._is_within_target_and_settled(vs, target_w, sim_t):
                self._land_cmd_sent = False
                self._transition(MotionState.LAND, sim_t, wall_t, 'return home target reached and settled')
            return self.state

        if self.state == MotionState.LAND:
            if not self._land_cmd_sent:
                handover = self.config.sitl_land_handover_z
                if self.adapter.mode.value == 'SITL_CONTROL' and handover is not None:
                    if not (vs.is_offboard and vs.is_armed and vs.xy_valid and vs.z_valid):
                        self._enter_abort(sim_t, wall_t, 'invalid_approach_feedback')
                        return self.state
                    x, y, z = self.trajectory.get_phase_target_world_enu('RETURN')
                    elapsed = sim_t - self._state_entered_sim_s
                    approach_z = max(handover, z - self.trajectory.max_speed_mps * elapsed)
                    self._publish_world_target((x, y, approach_z), sim_t)
                    if approach_z > handover or not self._is_within_target_and_settled(vs, (x, y, handover), sim_t):
                        return self.state
                self._land_cmd_sent = True
                self.adapter.request_land(sim_t)
            if vs.landed and (vs.ground_contact or vs.at_rest) and self.adapter.get_pending_command() is None:
                self._disarm_cmd_sent = False
                self._transition(MotionState.DISARM, sim_t, wall_t, 'PX4 confirmed landed on pad')
            return self.state

        if self.state == MotionState.DISARM:
            if not vs.is_armed and self.adapter.get_pending_command() is None:
                self._transition(MotionState.COMPLETE, sim_t, wall_t, 'vehicle confirmed disarmed; mission complete')
                return self.state
            if self.adapter.mode.value == "SITL_CONTROL":
                return self.state  # observe PX4 automatic disarm after confirmed touchdown
            if not self._disarm_cmd_sent:
                self._disarm_cmd_sent = True
                self.adapter.request_disarm(sim_t)
            return self.state

        return self.state
