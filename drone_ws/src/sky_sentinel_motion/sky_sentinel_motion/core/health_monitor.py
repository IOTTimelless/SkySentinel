"""Runtime data health monitoring for SkySentinel M0.6.2.

Monitors LiDAR, IMU, FAST-LIO, PX4, /clock, TF, and control-source uniqueness using
BOTH simulation time (for localization/alignment) and monotonic wall-clock time (so
a paused Gazebo /clock never disables timeout detection).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Optional


class HealthLevel(str, Enum):
    OK = 'OK'
    DEGRADED = 'DEGRADED'
    FAULT = 'FAULT'
    UNINITIALIZED = 'UNINITIALIZED'


@dataclass
class SourceHealth:
    source: str
    status: HealthLevel
    last_sim_time_s: Optional[float]
    last_wall_time_s: Optional[float]
    age_wall_s: Optional[float]
    rate_hz: Optional[float]
    reasons: list[str] = field(default_factory=list)


@dataclass
class HealthSnapshot:
    sim_time_s: Optional[float]
    wall_time_s: float
    overall_healthy: bool
    sources: dict[str, SourceHealth] = field(default_factory=dict)
    active_failures: list[str] = field(default_factory=list)


@dataclass
class HealthMonitorConfig:
    """Offline/observe-only runtime health thresholds."""

    lidar_timeout_wall_s: float = 2.0
    imu_timeout_wall_s: float = 1.0
    lio_timeout_wall_s: float = 1.5
    px4_status_timeout_wall_s: float = 2.0
    px4_local_pos_timeout_wall_s: float = 1.5
    clock_pause_wall_s: float = 2.0
    lio_max_jump_m: float = 0.5
    lio_min_rate_hz: float = 2.0
    lidar_min_rate_hz: float = 2.0
    rate_window_size: int = 20


class HealthMonitor:
    """Tracks real ROS 2 sensor, estimator, PX4, clock, TF, and topic-graph health."""

    def __init__(self, config: Optional[HealthMonitorConfig] = None):
        self.config = config or HealthMonitorConfig()

        # Clock state
        self._clock_last_sim_s: Optional[float] = None
        self._clock_last_wall_s: Optional[float] = None
        self._clock_last_advance_wall_s: Optional[float] = None
        self._clock_reversed: bool = False
        self._clock_reset_detected: bool = False
        self._clock_stamps: deque[float] = deque(maxlen=self.config.rate_window_size)

        # LiDAR state
        self._lidar_last_sim_s: Optional[float] = None
        self._lidar_last_wall_s: Optional[float] = None
        self._lidar_valid: bool = False
        self._lidar_reason: str = ''
        self._lidar_stamps: deque[float] = deque(maxlen=self.config.rate_window_size)
        self._lidar_wall_rx: deque[float] = deque(maxlen=self.config.rate_window_size)

        # IMU state
        self._imu_last_sim_s: Optional[float] = None
        self._imu_last_wall_s: Optional[float] = None
        self._imu_valid: bool = False
        self._imu_reason: str = ''
        self._imu_wall_rx: deque[float] = deque(maxlen=self.config.rate_window_size)

        # FAST-LIO state
        self._lio_last_sim_s: Optional[float] = None
        self._lio_last_wall_s: Optional[float] = None
        self._lio_last_pos: Optional[tuple[float, float, float]] = None
        self._lio_valid: bool = False
        self._lio_reasons: list[str] = []
        self._lio_wall_rx: deque[float] = deque(maxlen=self.config.rate_window_size)
        self._tf_available: bool = False
        self._tf_last_wall_s: Optional[float] = None

        # PX4 state
        self._px4_status_last_wall_s: Optional[float] = None
        self._px4_status_last_sim_s: Optional[float] = None
        self._px4_local_last_wall_s: Optional[float] = None
        self._px4_local_last_sim_s: Optional[float] = None
        self._px4_failsafe: bool = False
        self._px4_gcs_lost: bool = False
        self._px4_nav_state: Optional[int] = None
        self._px4_xy_valid: bool = False
        self._px4_z_valid: bool = False
        self._px4_dead_reckoning: bool = False
        self._px4_ev_fused: bool = False
        self._px4_ev_ever_fused: bool = False
        self._px4_ev_lost_since_wall_s: Optional[float] = None
        self._px4_pos_finite: bool = False
        self._px4_prev_resets: Optional[tuple[int, int, int]] = None
        self._px4_reset_detected: bool = False
        self._px4_ground_phase_over: bool = False
        self._px4_local_wall_rx: deque[float] = deque(maxlen=self.config.rate_window_size)

        # Control source uniqueness monitoring
        self._external_control_publishers: dict[str, list[str]] = {}
        self._control_graph_checked_wall_s: Optional[float] = None

    @staticmethod
    def _estimate_rate_hz(wall_times: deque[float]) -> Optional[float]:
        if len(wall_times) < 2:
            return None
        span = wall_times[-1] - wall_times[0]
        if span <= 1e-6:
            return None
        return (len(wall_times) - 1) / span

    def update_clock(self, sim_time_s: float, wall_time_s: float) -> None:
        sim_t = float(sim_time_s)
        wall_t = float(wall_time_s)
        if not math.isfinite(sim_t) or sim_t < 0.0:
            self._clock_reversed = True
            return
        if self._clock_last_sim_s is not None:
            if sim_t < self._clock_last_sim_s - 1e-6:
                self._clock_reversed = True
                if self._clock_last_sim_s > 2.0 and sim_t < 1.0:
                    self._clock_reset_detected = True
            elif sim_t > self._clock_last_sim_s + 1e-9:
                self._clock_last_advance_wall_s = wall_t
        else:
            self._clock_last_advance_wall_s = wall_t

        self._clock_last_sim_s = sim_t
        self._clock_last_wall_s = wall_t
        self._clock_stamps.append(wall_t)

    def update_lidar(self, msg_stamp_s: float, wall_time_s: float, point_count: int) -> None:
        stamp = float(msg_stamp_s)
        wall_t = float(wall_time_s)
        self._lidar_reason = ''
        if not math.isfinite(stamp) or stamp <= 0.0:
            self._lidar_valid = False
            self._lidar_reason = 'invalid_lidar_timestamp'
        elif self._lidar_last_sim_s is not None and stamp < self._lidar_last_sim_s - 1e-6:
            self._lidar_valid = False
            self._lidar_reason = 'lidar_timestamp_reversed'
        elif int(point_count) <= 0:
            self._lidar_valid = False
            self._lidar_reason = 'lidar_empty_cloud'
        else:
            self._lidar_valid = True
        self._lidar_last_sim_s = stamp
        self._lidar_last_wall_s = wall_t
        self._lidar_stamps.append(stamp)
        self._lidar_wall_rx.append(wall_t)

    def update_imu(
        self,
        msg_stamp_s: float,
        wall_time_s: float,
        angular_vel: tuple[float, float, float],
        linear_acc: tuple[float, float, float],
    ) -> None:
        stamp = float(msg_stamp_s)
        wall_t = float(wall_time_s)
        vals = (*angular_vel, *linear_acc)
        self._imu_reason = ''
        if not math.isfinite(stamp) or stamp <= 0.0:
            self._imu_valid = False
            self._imu_reason = 'invalid_imu_timestamp'
        elif self._imu_last_sim_s is not None and stamp < self._imu_last_sim_s - 1e-6:
            self._imu_valid = False
            self._imu_reason = 'imu_timestamp_reversed'
        elif not all(math.isfinite(float(v)) for v in vals):
            self._imu_valid = False
            self._imu_reason = 'imu_non_finite_values'
        else:
            self._imu_valid = True
        self._imu_last_sim_s = stamp
        self._imu_last_wall_s = wall_t
        self._imu_wall_rx.append(wall_t)

    def update_lio(
        self,
        msg_stamp_s: float,
        wall_time_s: float,
        position: tuple[float, float, float],
        orientation_xyzw: tuple[float, float, float, float],
    ) -> None:
        stamp = float(msg_stamp_s)
        wall_t = float(wall_time_s)
        reasons: list[str] = []

        if not math.isfinite(stamp) or stamp <= 0.0:
            reasons.append('lio_invalid_timestamp')
        elif self._lio_last_sim_s is not None and stamp < self._lio_last_sim_s - 1e-6:
            reasons.append('lio_timestamp_reversed')

        pos_ok = all(math.isfinite(float(v)) for v in position)
        quat_ok = all(math.isfinite(float(v)) for v in orientation_xyzw)
        q_norm = math.sqrt(sum(float(v) ** 2 for v in orientation_xyzw)) if quat_ok else 0.0
        if not pos_ok or not quat_ok or q_norm < 1e-6:
            reasons.append('lio_invalid_pose_values')
        elif self._lio_last_pos is not None:
            jump = math.sqrt(sum((float(a) - float(b)) ** 2 for a, b in zip(position, self._lio_last_pos)))
            if jump > self.config.lio_max_jump_m:
                reasons.append(f'lio_position_jump:{jump:.3f}m')

        if pos_ok:
            self._lio_last_pos = (float(position[0]), float(position[1]), float(position[2]))
        self._lio_reasons = reasons
        self._lio_valid = len(reasons) == 0
        self._lio_last_sim_s = stamp
        self._lio_last_wall_s = wall_t
        self._lio_wall_rx.append(wall_t)

    def update_tf_status(self, available: bool, wall_time_s: float) -> None:
        self._tf_available = bool(available)
        self._tf_last_wall_s = float(wall_time_s)

    def update_px4_status(
        self,
        sim_time_s: float,
        wall_time_s: float,
        *,
        nav_state: int,
        failsafe: bool,
        gcs_connection_lost: bool,
    ) -> None:
        self._px4_status_last_sim_s = float(sim_time_s)
        self._px4_status_last_wall_s = float(wall_time_s)
        self._px4_nav_state = int(nav_state)
        self._px4_failsafe = bool(failsafe)
        self._px4_gcs_lost = bool(gcs_connection_lost)

    def update_px4_local_position(
        self,
        sim_time_s: float,
        wall_time_s: float,
        *,
        xy_valid: bool,
        z_valid: bool,
        position_ned: tuple[float, float, float],
        dead_reckoning: bool,
        xy_reset_counter: int,
        z_reset_counter: int,
        heading_reset_counter: int,
        ev_fused: Optional[bool] = None,
        on_ground_disarmed: bool = False,
    ) -> None:
        self._px4_local_last_sim_s = float(sim_time_s)
        self._px4_local_last_wall_s = float(wall_time_s)
        self._px4_xy_valid = bool(xy_valid)
        self._px4_z_valid = bool(z_valid)
        self._px4_dead_reckoning = bool(dead_reckoning)
        self._px4_pos_finite = all(math.isfinite(float(v)) for v in position_ned)
        self._px4_ev_fused = bool(ev_fused) if ev_fused is not None else (self._px4_xy_valid and not self._px4_dead_reckoning)
        if (not self._px4_dead_reckoning) and self._px4_ev_fused:
            self._px4_ev_ever_fused = True
            self._px4_ev_lost_since_wall_s = None
        elif self._px4_ev_ever_fused and self._px4_ev_lost_since_wall_s is None:
            self._px4_ev_lost_since_wall_s = float(wall_time_s)

        resets = (int(xy_reset_counter), int(z_reset_counter), int(heading_reset_counter))
        if self._px4_prev_resets is not None and resets != self._px4_prev_resets:
            # EKF2 legitimately realigns heading/EV on the ground before the first
            # arm. Resets seen while disarmed+landed in that initial phase only
            # re-seed the baseline; any reset once armed/airborne (or after the
            # ground phase has ended) still latches and fails closed.
            if not (on_ground_disarmed and not self._px4_ground_phase_over):
                self._px4_reset_detected = True
        if not on_ground_disarmed:
            self._px4_ground_phase_over = True
        self._px4_prev_resets = resets
        self._px4_local_wall_rx.append(float(wall_time_s))

    def update_control_publishers(self, external_publishers_by_topic: dict[str, list[str]], wall_time_s: float) -> None:
        """Record any control topic publishers other than this node."""
        self._external_control_publishers = {
            topic: list(nodes) for topic, nodes in external_publishers_by_topic.items() if nodes
        }
        self._control_graph_checked_wall_s = float(wall_time_s)

    def evaluate(self, wall_time_s: float) -> HealthSnapshot:
        """Evaluate unified health across all monitored sources using monotonic wall time."""
        now_w = float(wall_time_s)
        sources: dict[str, SourceHealth] = {}
        failures: list[str] = []

        # 1. Simulation /clock
        clk_reasons: list[str] = []
        if self._clock_last_wall_s is None:
            clk_status = HealthLevel.UNINITIALIZED
            clk_reasons.append('clock_not_received')
            failures.append('clock_uninitialized')
            clk_age = None
        else:
            clk_age = now_w - self._clock_last_wall_s
            advance_age = now_w - (self._clock_last_advance_wall_s or self._clock_last_wall_s)
            if self._clock_reversed:
                clk_reasons.append('clock_reversed')
                failures.append('clock_reversed')
            if self._clock_reset_detected:
                clk_reasons.append('sim_reset_detected')
                failures.append('sim_reset_detected')
            if advance_age > self.config.clock_pause_wall_s:
                clk_reasons.append(f'clock_paused:{advance_age:.2f}s')
                failures.append('clock_paused')
            clk_status = HealthLevel.FAULT if clk_reasons else HealthLevel.OK
        sources['clock'] = SourceHealth(
            source='clock',
            status=clk_status,
            last_sim_time_s=self._clock_last_sim_s,
            last_wall_time_s=self._clock_last_wall_s,
            age_wall_s=clk_age,
            rate_hz=self._estimate_rate_hz(self._clock_stamps),
            reasons=clk_reasons,
        )

        # 2. LiDAR
        lidar_reasons: list[str] = []
        if self._lidar_last_wall_s is None:
            lidar_status = HealthLevel.UNINITIALIZED
            lidar_reasons.append('lidar_not_received')
            failures.append('lidar_timeout')
            lidar_age = None
        else:
            lidar_age = now_w - self._lidar_last_wall_s
            if lidar_age > self.config.lidar_timeout_wall_s:
                lidar_reasons.append(f'lidar_timeout:{lidar_age:.2f}s')
                failures.append('lidar_timeout')
            if not self._lidar_valid:
                lidar_reasons.append(self._lidar_reason or 'lidar_invalid')
                failures.append(self._lidar_reason or 'lidar_invalid')
            lidar_status = HealthLevel.FAULT if lidar_reasons else HealthLevel.OK
        sources['lidar'] = SourceHealth(
            source='lidar',
            status=lidar_status,
            last_sim_time_s=self._lidar_last_sim_s,
            last_wall_time_s=self._lidar_last_wall_s,
            age_wall_s=lidar_age,
            rate_hz=self._estimate_rate_hz(self._lidar_wall_rx),
            reasons=lidar_reasons,
        )

        # 3. IMU
        imu_reasons: list[str] = []
        if self._imu_last_wall_s is None:
            imu_status = HealthLevel.UNINITIALIZED
            imu_reasons.append('imu_not_received')
            failures.append('imu_timeout')
            imu_age = None
        else:
            imu_age = now_w - self._imu_last_wall_s
            if imu_age > self.config.imu_timeout_wall_s:
                imu_reasons.append(f'imu_timeout:{imu_age:.2f}s')
                failures.append('imu_timeout')
            if not self._imu_valid:
                imu_reasons.append(self._imu_reason or 'imu_invalid')
                failures.append(self._imu_reason or 'imu_invalid')
            imu_status = HealthLevel.FAULT if imu_reasons else HealthLevel.OK
        sources['imu'] = SourceHealth(
            source='imu',
            status=imu_status,
            last_sim_time_s=self._imu_last_sim_s,
            last_wall_time_s=self._imu_last_wall_s,
            age_wall_s=imu_age,
            rate_hz=self._estimate_rate_hz(self._imu_wall_rx),
            reasons=imu_reasons,
        )

        # 4. FAST-LIO + TF
        lio_reasons: list[str] = []
        if self._lio_last_wall_s is None:
            lio_status = HealthLevel.UNINITIALIZED
            lio_reasons.append('lio_not_received')
            failures.append('lio_timeout')
            lio_age = None
        else:
            lio_age = now_w - self._lio_last_wall_s
            if lio_age > self.config.lio_timeout_wall_s:
                lio_reasons.append(f'lio_timeout:{lio_age:.2f}s')
                failures.append('lio_timeout')
            if not self._lio_valid:
                lio_reasons.extend(self._lio_reasons)
                failures.extend(self._lio_reasons)
            if not self._tf_available:
                lio_reasons.append('tf_unavailable')
                failures.append('tf_unavailable')
            lio_status = HealthLevel.FAULT if lio_reasons else HealthLevel.OK
        sources['fast_lio'] = SourceHealth(
            source='fast_lio',
            status=lio_status,
            last_sim_time_s=self._lio_last_sim_s,
            last_wall_time_s=self._lio_last_wall_s,
            age_wall_s=lio_age,
            rate_hz=self._estimate_rate_hz(self._lio_wall_rx),
            reasons=lio_reasons,
        )

        # 5. PX4
        px4_reasons: list[str] = []
        if self._px4_status_last_wall_s is None or self._px4_local_last_wall_s is None:
            px4_status = HealthLevel.UNINITIALIZED
            if self._px4_status_last_wall_s is None:
                px4_reasons.append('px4_status_not_received')
            if self._px4_local_last_wall_s is None:
                px4_reasons.append('px4_local_pos_not_received')
            failures.append('px4_timeout')
            px4_age = None
        else:
            st_age = now_w - self._px4_status_last_wall_s
            lp_age = now_w - self._px4_local_last_wall_s
            px4_age = max(st_age, lp_age)
            if st_age > self.config.px4_status_timeout_wall_s or lp_age > self.config.px4_local_pos_timeout_wall_s:
                px4_reasons.append(f'px4_timeout:status={st_age:.2f}s,local={lp_age:.2f}s')
                failures.append('px4_timeout')
            if not (self._px4_xy_valid and self._px4_z_valid and self._px4_pos_finite):
                px4_reasons.append('px4_invalid_local_position')
                failures.append('px4_invalid_local_position')
            if self._px4_dead_reckoning or not self._px4_ev_fused:
                valid_pose = self._px4_xy_valid and self._px4_z_valid and self._px4_pos_finite
                if (not valid_pose) or (not self._px4_ev_ever_fused) or (
                    self._px4_ev_lost_since_wall_s is not None
                    and (now_w - self._px4_ev_lost_since_wall_s) >= 1.5
                ):
                    px4_reasons.append('px4_ev_fusion_inactive')
                    failures.append('px4_ev_fusion_inactive')
            if self._px4_failsafe:
                px4_reasons.append('px4_failsafe')
                failures.append('px4_failsafe')
            if self._px4_gcs_lost:
                px4_reasons.append('px4_gcs_connection_lost')
            if self._px4_reset_detected:
                px4_reasons.append('px4_local_position_reset')
                failures.append('px4_local_position_reset')
            px4_status = HealthLevel.FAULT if any(r != 'px4_gcs_connection_lost' for r in px4_reasons) else (
                HealthLevel.DEGRADED if px4_reasons else HealthLevel.OK
            )
        sources['px4'] = SourceHealth(
            source='px4',
            status=px4_status,
            last_sim_time_s=self._px4_local_last_sim_s or self._px4_status_last_sim_s,
            last_wall_time_s=self._px4_local_last_wall_s or self._px4_status_last_wall_s,
            age_wall_s=px4_age,
            rate_hz=self._estimate_rate_hz(self._px4_local_wall_rx),
            reasons=px4_reasons,
        )

        # 6. Control-source uniqueness
        ctrl_reasons: list[str] = []
        if self._external_control_publishers:
            for topic, nodes in sorted(self._external_control_publishers.items()):
                ctrl_reasons.append(f'duplicate_control_source:{topic}:{",".join(nodes)}')
            failures.append('control_source_conflict')
            ctrl_status = HealthLevel.FAULT
        else:
            ctrl_status = HealthLevel.OK
        sources['control_ownership'] = SourceHealth(
            source='control_ownership',
            status=ctrl_status,
            last_sim_time_s=self._clock_last_sim_s,
            last_wall_time_s=self._control_graph_checked_wall_s,
            age_wall_s=(now_w - self._control_graph_checked_wall_s) if self._control_graph_checked_wall_s else None,
            rate_hz=None,
            reasons=ctrl_reasons,
        )

        # Deduplicate failures while preserving order
        dedup_failures = list(dict.fromkeys(failures))
        return HealthSnapshot(
            sim_time_s=self._clock_last_sim_s,
            wall_time_s=now_w,
            overall_healthy=len(dedup_failures) == 0,
            sources=sources,
            active_failures=dedup_failures,
        )
