"""Unified versioned path tracker shared by KINEMATIC and PX4 SITL motion backends.

Provides:
- Monotonic path_revision arbitration (rejects stale/reordered routes).
- Safe tunnel workspace envelope clamping/validation.
- Smooth velocity- and yaw-rate-limited interpolation without setpoint jumps.
- Immediate safe cancellation / path revocation holding current pose.
- Feedback-driven arrival convergence (position + yaw + speed + settle duration).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class TunnelEnvelope:
    """Conservative 3D workspace envelope for SkySentinel utility tunnel (world ENU, m)."""

    min_x: float = 0.6
    max_x: float = 39.4
    min_y: float = 1.5
    max_y: float = 26.5
    min_z: float = 0.20
    max_z: float = 3.40

    def contains(self, x: float, y: float, z: float) -> bool:
        return (
            self.min_x <= x <= self.max_x
            and self.min_y <= y <= self.max_y
            and self.min_z <= z <= self.max_z
        )

    def clamp(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        return (
            max(self.min_x, min(self.max_x, float(x))),
            max(self.min_y, min(self.max_y, float(y))),
            max(self.min_z, min(self.max_z, float(z))),
        )


@dataclass
class PathRequest:
    """Validated world-ENU path execution request."""

    goal_id: str
    path_revision: int
    waypoints: List[Tuple[float, float, float, float]]  # (x, y, z, yaw_rad) in world ENU
    max_speed_mps: float = 0.6
    max_vz_mps: float = 0.35
    yaw_rate_radps: float = 0.8
    position_tolerance_m: float = 0.18
    yaw_tolerance_rad: float = 0.10
    settle_speed_mps: float = 0.12
    settle_time_s: float = 0.8
    timeout_s: float = 60.0


GOAL_STATUS_SUCCEEDED = 'SUCCEEDED'


@dataclass
class TrackerTickResult:
    """Single control-step output from UnifiedPathTracker."""

    setpoint_world: Tuple[float, float, float, float]
    goal_status: str  # IDLE | ACTIVE | SUCCEEDED | CANCELLED | ABORTED | REJECTED
    active_waypoint_index: int
    total_waypoints: int
    distance_to_goal_m: float
    yaw_error_rad: float
    detail: str = ''


class UnifiedPathTracker:
    """Stateful, feedback-driven path tracker shared across KINEMATIC and SITL backends."""

    def __init__(
        self,
        envelope: Optional[TunnelEnvelope] = None,
        default_max_speed_mps: float = 0.6,
        default_max_vz_mps: float = 0.35,
        default_yaw_rate_radps: float = 0.8,
        max_lead_distance_m: float = 0.45,
    ):
        self.envelope = envelope or TunnelEnvelope()
        self.default_max_speed_mps = float(default_max_speed_mps)
        self.default_max_vz_mps = float(default_max_vz_mps)
        self.default_yaw_rate_radps = float(default_yaw_rate_radps)
        self.max_lead_distance_m = float(max_lead_distance_m)

        self.last_accepted_revision: int = 0
        self.active_request: Optional[PathRequest] = None
        self.waypoint_index: int = 0
        self.goal_status: str = 'IDLE'
        self.detail: str = 'idle'
        self.paused: bool = False

        self._cmd_pose: Optional[Tuple[float, float, float, float]] = None
        self._start_sim_s: float = 0.0
        self._settle_since_sim_s: Optional[float] = None
        self._last_sim_s: Optional[float] = None

    @property
    def active_goal_id(self) -> str:
        return self.active_request.goal_id if self.active_request is not None else ''

    @property
    def active_revision(self) -> int:
        return self.active_request.path_revision if self.active_request is not None else self.last_accepted_revision

    @property
    def total_waypoints(self) -> int:
        return len(self.active_request.waypoints) if self.active_request is not None else 0

    def hold_pose(self, pose_world: Tuple[float, float, float, float]) -> None:
        self._cmd_pose = (
            float(pose_world[0]),
            float(pose_world[1]),
            float(pose_world[2]),
            wrap_angle(pose_world[3]),
        )

    def submit_path(
        self,
        req: PathRequest,
        current_pose_world: Tuple[float, float, float, float],
        sim_time_s: float,
    ) -> Tuple[bool, str]:
        """Validate revision & workspace bounds; atomically revoke any older route."""
        if req.path_revision <= self.last_accepted_revision:
            return (
                False,
                f'stale_path_revision: got {req.path_revision} <= active {self.last_accepted_revision}',
            )
        if not req.waypoints:
            return False, 'empty_waypoints'
        for idx, (wx, wy, wz, wyaw) in enumerate(req.waypoints):
            if not all(math.isfinite(float(v)) for v in (wx, wy, wz, wyaw)):
                return False, f'non_finite_waypoint:{idx}'
            if not self.envelope.contains(wx, wy, wz):
                return False, f'waypoint_out_of_envelope:{idx}:({wx:.2f},{wy:.2f},{wz:.2f})'

        # Revoke previous route cleanly from current measured pose (no setpoint jump).
        self.last_accepted_revision = int(req.path_revision)
        self.active_request = PathRequest(
            goal_id=str(req.goal_id),
            path_revision=int(req.path_revision),
            waypoints=[(float(x), float(y), float(z), wrap_angle(yaw)) for x, y, z, yaw in req.waypoints],
            max_speed_mps=max(0.08, float(req.max_speed_mps or self.default_max_speed_mps)),
            max_vz_mps=max(0.08, float(req.max_vz_mps or self.default_max_vz_mps)),
            yaw_rate_radps=max(0.15, float(req.yaw_rate_radps or self.default_yaw_rate_radps)),
            position_tolerance_m=max(0.05, float(req.position_tolerance_m)),
            yaw_tolerance_rad=max(0.03, float(req.yaw_tolerance_rad)),
            settle_speed_mps=max(0.03, float(req.settle_speed_mps)),
            settle_time_s=max(0.1, float(req.settle_time_s)),
            timeout_s=max(2.0, float(req.timeout_s)),
        )
        self.waypoint_index = 0
        self.goal_status = 'ACTIVE'
        self.detail = f'executing revision={req.path_revision} waypoints={len(req.waypoints)}'
        self.paused = False
        self._cmd_pose = (
            float(current_pose_world[0]),
            float(current_pose_world[1]),
            float(current_pose_world[2]),
            wrap_angle(current_pose_world[3]),
        )
        self._start_sim_s = float(sim_time_s)
        self._settle_since_sim_s = None
        self._last_sim_s = float(sim_time_s)
        return True, 'accepted'

    def cancel(self, current_pose_world: Tuple[float, float, float, float], reason: str = 'cancelled') -> None:
        self.active_request = None
        self.waypoint_index = 0
        self.paused = False
        self.goal_status = 'CANCELLED'
        self.detail = reason
        self._settle_since_sim_s = None
        self.hold_pose(current_pose_world)

    def abort(self, current_pose_world: Tuple[float, float, float, float], reason: str = 'aborted') -> None:
        self.active_request = None
        self.waypoint_index = 0
        self.paused = False
        self.goal_status = 'ABORTED'
        self.detail = reason
        self._settle_since_sim_s = None
        self.hold_pose(current_pose_world)

    def pause(self, current_pose_world: Tuple[float, float, float, float]) -> None:
        self.paused = True
        self._settle_since_sim_s = None
        self.hold_pose(current_pose_world)
        self.detail = 'paused'

    def resume(self, sim_time_s: float) -> None:
        self.paused = False
        self._last_sim_s = float(sim_time_s)
        if self.active_request is not None:
            self.detail = f'resumed revision={self.active_request.path_revision}'

    def step(
        self,
        current_pose_world: Tuple[float, float, float, float],
        current_speed_mps: float,
        sim_time_s: float,
    ) -> TrackerTickResult:
        """Advance smooth reference setpoint and evaluate feedback-driven arrival."""
        if self._cmd_pose is None:
            self.hold_pose(current_pose_world)

        if self._last_sim_s is None:
            dt = 0.05
        else:
            dt = max(0.0, min(0.20, float(sim_time_s) - self._last_sim_s))
        self._last_sim_s = float(sim_time_s)

        req = self.active_request
        if req is None:
            return TrackerTickResult(
                setpoint_world=self._cmd_pose,
                goal_status=self.goal_status,
                active_waypoint_index=0,
                total_waypoints=0,
                distance_to_goal_m=0.0,
                yaw_error_rad=0.0,
                detail=self.detail,
            )

        final_wp = req.waypoints[-1]
        dist_final = math.sqrt(
            (current_pose_world[0] - final_wp[0]) ** 2
            + (current_pose_world[1] - final_wp[1]) ** 2
            + (current_pose_world[2] - final_wp[2]) ** 2
        )
        yaw_err_final = abs(wrap_angle(final_wp[3] - current_pose_world[3]))

        if self.paused:
            return TrackerTickResult(
                setpoint_world=self._cmd_pose,
                goal_status='ACTIVE',
                active_waypoint_index=self.waypoint_index,
                total_waypoints=len(req.waypoints),
                distance_to_goal_m=dist_final,
                yaw_error_rad=yaw_err_final,
                detail='paused',
            )

        if float(sim_time_s) - self._start_sim_s > req.timeout_s:
            self.abort(current_pose_world, reason=f'path_timeout:{req.timeout_s:.1f}s')
            return TrackerTickResult(
                setpoint_world=self._cmd_pose,
                goal_status='ABORTED',
                active_waypoint_index=self.waypoint_index,
                total_waypoints=len(req.waypoints),
                distance_to_goal_m=dist_final,
                yaw_error_rad=yaw_err_final,
                detail=self.detail,
            )

        target_wp = req.waypoints[self.waypoint_index]
        is_last = self.waypoint_index >= len(req.waypoints) - 1

        # Limit setpoint lead ahead of measured position so PX4 never sees huge step errors,
        # while scaling with requested cruise speed so higher-speed exploration paths are not throttled.
        effective_lead = max(self.max_lead_distance_m, min(1.25, req.max_speed_mps * 0.85))
        lead_dist = math.sqrt(
            (self._cmd_pose[0] - current_pose_world[0]) ** 2
            + (self._cmd_pose[1] - current_pose_world[1]) ** 2
            + (self._cmd_pose[2] - current_pose_world[2]) ** 2
        )
        cx, cy, cz, cyaw = self._cmd_pose
        if lead_dist <= effective_lead and dt > 0.0:
            dx = target_wp[0] - cx
            dy = target_wp[1] - cy
            dz = target_wp[2] - cz
            d_xy = math.hypot(dx, dy)
            max_xy = req.max_speed_mps * dt
            if d_xy > max_xy and d_xy > 1e-6:
                scale = max_xy / d_xy
                cx += dx * scale
                cy += dy * scale
            else:
                cx = target_wp[0]
                cy = target_wp[1]

            max_z = req.max_vz_mps * dt
            if abs(dz) > max_z:
                cz += math.copysign(max_z, dz)
            else:
                cz = target_wp[2]

            dyaw = wrap_angle(target_wp[3] - cyaw)
            max_dyaw = req.yaw_rate_radps * dt
            if abs(dyaw) > max_dyaw:
                cyaw = wrap_angle(cyaw + math.copysign(max_dyaw, dyaw))
            else:
                cyaw = target_wp[3]
            self._cmd_pose = (cx, cy, cz, cyaw)

        dist_wp = math.sqrt(
            (current_pose_world[0] - target_wp[0]) ** 2
            + (current_pose_world[1] - target_wp[1]) ** 2
            + (current_pose_world[2] - target_wp[2]) ** 2
        )
        cmd_to_wp = math.sqrt(
            (self._cmd_pose[0] - target_wp[0]) ** 2
            + (self._cmd_pose[1] - target_wp[1]) ** 2
            + (self._cmd_pose[2] - target_wp[2]) ** 2
        )
        if not is_last:
            # Advance intermediate waypoint smoothly without braking when within pass-through radius.
            pass_tol = max(0.35, req.position_tolerance_m * 1.8)
            if (cmd_to_wp <= 0.15 and dist_wp <= pass_tol) or dist_wp <= max(0.30, req.position_tolerance_m):
                self.waypoint_index += 1
            return TrackerTickResult(
                setpoint_world=self._cmd_pose,
                goal_status='ACTIVE',
                active_waypoint_index=self.waypoint_index,
                total_waypoints=len(req.waypoints),
                distance_to_goal_m=dist_final,
                yaw_error_rad=yaw_err_final,
                detail=f'waypoint {self.waypoint_index}/{len(req.waypoints)}',
            )

        # Final waypoint: require position + yaw + speed convergence held for settle_time_s.
        converged = (
            dist_final <= req.position_tolerance_m
            and yaw_err_final <= req.yaw_tolerance_rad
            and float(current_speed_mps) <= req.settle_speed_mps
        )
        if converged:
            if self._settle_since_sim_s is None:
                self._settle_since_sim_s = float(sim_time_s)
            elif float(sim_time_s) - self._settle_since_sim_s >= req.settle_time_s:
                self.active_request = None
                self.goal_status = 'SUCCEEDED'
                self.detail = f'arrived_verified dist={dist_final:.3f}m yaw_err={yaw_err_final:.3f}rad'
                self._cmd_pose = final_wp
                return TrackerTickResult(
                    setpoint_world=self._cmd_pose,
                    goal_status='SUCCEEDED',
                    active_waypoint_index=len(req.waypoints) - 1,
                    total_waypoints=len(req.waypoints),
                    distance_to_goal_m=dist_final,
                    yaw_error_rad=yaw_err_final,
                    detail=self.detail,
                )
        else:
            self._settle_since_sim_s = None

        return TrackerTickResult(
            setpoint_world=self._cmd_pose,
            goal_status='ACTIVE',
            active_waypoint_index=self.waypoint_index,
            total_waypoints=len(req.waypoints),
            distance_to_goal_m=dist_final,
            yaw_error_rad=yaw_err_final,
            detail=f'converging dist={dist_final:.3f}m yaw={yaw_err_final:.3f}rad v={current_speed_mps:.2f}',
        )
