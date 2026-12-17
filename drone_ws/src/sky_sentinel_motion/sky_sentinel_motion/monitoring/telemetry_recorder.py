"""Real-time telemetry recording and offline-reproducible trajectory evaluation for M0.6.2.

Reuses M0.6.1-R2 `align_by_sim_timestamp` and `assert_same_reference_point`.
Explicitly separates four metrics:
1. FAST-LIO vs Ground Truth localization error
2. PX4 vs Ground Truth estimation error
3. Actual trajectory vs Target trajectory tracking error
4. FAST-LIO vs PX4 consistency (noting PX4 fuses FAST-LIO EV, so they are NOT independent)

Ground Truth is strictly used for evaluation and one-time initial anchoring; it is NEVER
routed into control decisions.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
import platform
import subprocess
import time
from typing import Any, Optional

import numpy as np

from ..core.models import REPO_ROOT, align_by_sim_timestamp, assert_same_reference_point, audit_timestamps


@dataclass
class RunMetadata:
    test_id: str
    mode: str
    git_commit: str
    config_version: str
    px4_binary_sha256: Optional[str]
    px4_git_commit: Optional[str]
    environment: dict[str, Any] = field(default_factory=dict)
    created_wall_utc: float = field(default_factory=time.time)
    note: str = 'PX4 fuses FAST-LIO external vision; FAST-LIO and PX4 are NOT independent localization systems.'


@dataclass
class ErrorMetrics:
    label: str
    matched_count: int
    mean_xyz_m: list[float]
    std_xyz_m: list[float]
    rmse_xyz_m: list[float]
    max_abs_xyz_m: list[float]
    rmse_3d_m: float
    max_3d_m: float
    max_align_dt_ms: float
    dropped: dict[str, int] = field(default_factory=dict)
    note: str = ''


def detect_git_commit(repo_root: Path = REPO_ROOT) -> str:
    try:
        res = subprocess.run(
            ['git', 'rev-parse', 'HEAD'],
            cwd=str(repo_root),
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=3.0,
            check=True,
        )
        return res.stdout.strip()
    except Exception:
        return 'unknown'


def _compute_error_metrics(
    label: str,
    a_times_ns: np.ndarray,
    a_xyz: np.ndarray,
    b_times_ns: np.ndarray,
    b_xyz: np.ndarray,
    *,
    max_gap_s: Optional[float] = None,
    note: str = '',
) -> ErrorMetrics:
    if len(a_times_ns) == 0 or len(b_times_ns) < 2:
        return ErrorMetrics(
            label=label,
            matched_count=0,
            mean_xyz_m=[0.0, 0.0, 0.0],
            std_xyz_m=[0.0, 0.0, 0.0],
            rmse_xyz_m=[0.0, 0.0, 0.0],
            max_abs_xyz_m=[0.0, 0.0, 0.0],
            rmse_3d_m=0.0,
            max_3d_m=0.0,
            max_align_dt_ms=0.0,
            dropped={'insufficient_samples': len(a_times_ns)},
            note=note or 'insufficient samples for evaluation',
        )
    # Audit reference timestamps before alignment: deduplicate exact duplicate stamps while reporting them.
    ref_audit = audit_timestamps(b_times_ns)
    if ref_audit.non_monotonic_count > 0:
        raise ValueError(f'{label}: reference timestamps contain backward jump ({ref_audit.non_monotonic_count})')
    keep_mask = np.ones(len(b_times_ns), dtype=bool)
    if len(b_times_ns) >= 2:
        keep_mask[1:] = np.diff(b_times_ns) > 0
    dup_ref_count = int(len(b_times_ns) - int(np.sum(keep_mask)))
    b_t_clean = b_times_ns[keep_mask]
    b_xyz_clean = b_xyz[keep_mask]
    if len(b_t_clean) < 2:
        return ErrorMetrics(
            label=label,
            matched_count=0,
            mean_xyz_m=[0.0, 0.0, 0.0],
            std_xyz_m=[0.0, 0.0, 0.0],
            rmse_xyz_m=[0.0, 0.0, 0.0],
            max_abs_xyz_m=[0.0, 0.0, 0.0],
            rmse_3d_m=0.0,
            max_3d_m=0.0,
            max_align_dt_ms=0.0,
            dropped={'duplicate_ref_stamp': dup_ref_count, 'insufficient_unique_ref': len(b_t_clean)},
            note=note or 'insufficient unique reference timestamps',
        )

    res = align_by_sim_timestamp(
        est_times_ns=a_times_ns,
        est_values=a_xyz,
        gt_times_ns=b_t_clean,
        gt_values=b_xyz_clean,
        max_gap_s=max_gap_s,
    )
    dropped_all = dict(res.dropped)
    if dup_ref_count > 0:
        dropped_all['duplicate_ref_stamp'] = dup_ref_count
    if len(res.matched_times_ns) == 0:
        return ErrorMetrics(
            label=label,
            matched_count=0,
            mean_xyz_m=[0.0, 0.0, 0.0],
            std_xyz_m=[0.0, 0.0, 0.0],
            rmse_xyz_m=[0.0, 0.0, 0.0],
            max_abs_xyz_m=[0.0, 0.0, 0.0],
            rmse_3d_m=0.0,
            max_3d_m=0.0,
            max_align_dt_ms=0.0,
            dropped=res.dropped,
            note=note or 'no overlapping timestamps within allowed gap',
        )
    err = res.matched_est - res.matched_gt
    norm_3d = np.linalg.norm(err, axis=1)
    return ErrorMetrics(
        label=label,
        matched_count=int(len(res.matched_times_ns)),
        mean_xyz_m=[float(v) for v in np.mean(err, axis=0)],
        std_xyz_m=[float(v) for v in np.std(err, axis=0)],
        rmse_xyz_m=[float(v) for v in np.sqrt(np.mean(err ** 2, axis=0))],
        max_abs_xyz_m=[float(v) for v in np.max(np.abs(err), axis=0)],
        rmse_3d_m=float(np.sqrt(np.mean(norm_3d ** 2))),
        max_3d_m=float(np.max(norm_3d)),
        max_align_dt_ms=float(np.max(res.alignment_dt_ns)) / 1e6,
        dropped=dropped_all,
        note=note,
    )


class TelemetryRecorder:
    """Records all M0.6.2 runtime streams to JSONL + in-memory buffers for offline evaluation."""

    def __init__(
        self,
        *,
        test_id: str,
        mode: str,
        config_version: str,
        output_dir: Optional[Path] = None,
        px4_binary_sha256: Optional[str] = None,
        px4_git_commit: Optional[str] = None,
    ):
        self.metadata = RunMetadata(
            test_id=test_id,
            mode=mode,
            git_commit=detect_git_commit(),
            config_version=config_version,
            px4_binary_sha256=px4_binary_sha256,
            px4_git_commit=px4_git_commit,
            environment={
                'python': platform.python_version(),
                'platform': platform.platform(),
                'hostname': platform.node(),
            },
        )
        self.output_dir = Path(output_dir) if output_dir is not None else None
        self._fp = None
        if self.output_dir is not None:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            self.records_path = self.output_dir / f'{test_id}_telemetry.jsonl'
            self.metadata_path = self.output_dir / f'{test_id}_metadata.json'
            self.metadata_path.write_text(json.dumps(asdict(self.metadata), indent=2), encoding='utf-8')
            self._fp = self.records_path.open('w', encoding='utf-8')
        else:
            self.records_path = None
            self.metadata_path = None

        self.gt_imu: list[tuple[int, tuple[float, float, float]]] = []
        self.lio_world: list[tuple[int, tuple[float, float, float]]] = []
        self.px4_world: list[tuple[int, tuple[float, float, float]]] = []
        self.target_world: list[tuple[int, tuple[float, float, float]]] = []
        self.events: list[dict[str, Any]] = []
        self.record_counts: dict[str, int] = {}

    def close(self) -> None:
        if self._fp is not None:
            self._fp.flush()
            self._fp.close()
            self._fp = None

    def _emit(self, stream: str, sim_stamp_ns: int, wall_time_s: float, frame_id: str, payload: dict[str, Any]) -> None:
        self.record_counts[stream] = self.record_counts.get(stream, 0) + 1
        rec = {
            'stream': stream,
            'sim_stamp_ns': int(sim_stamp_ns),
            'wall_time_s': float(wall_time_s),
            'frame_id': frame_id,
            'payload': payload,
        }
        if self._fp is not None:
            self._fp.write(json.dumps(rec) + '\n')

    def record_gt_pose(
        self,
        sim_stamp_ns: int,
        wall_time_s: float,
        pos_world_enu: tuple[float, float, float],
        *,
        ref_point: str = 'ros_imu_link',
    ) -> None:
        p = (float(pos_world_enu[0]), float(pos_world_enu[1]), float(pos_world_enu[2]))
        if ref_point in ('ros_imu_link', 'imu_link', 'body'):
            self.gt_imu.append((int(sim_stamp_ns), p))
        self._emit('gt_pose', sim_stamp_ns, wall_time_s, 'world_enu', {'ref_point': ref_point, 'xyz': list(p)})

    def record_lio_world(
        self,
        sim_stamp_ns: int,
        wall_time_s: float,
        pos_world_enu: tuple[float, float, float],
        *,
        ref_point: str = 'body',
    ) -> None:
        p = (float(pos_world_enu[0]), float(pos_world_enu[1]), float(pos_world_enu[2]))
        self.lio_world.append((int(sim_stamp_ns), p))
        self._emit('lio_world', sim_stamp_ns, wall_time_s, 'world_enu', {'ref_point': ref_point, 'xyz': list(p)})

    def record_px4_local(
        self,
        sim_stamp_ns: int,
        wall_time_s: float,
        pos_ned: tuple[float, float, float],
        pos_world_enu: Optional[tuple[float, float, float]] = None,
        *,
        xy_valid: bool = True,
        z_valid: bool = True,
    ) -> None:
        if pos_world_enu is not None:
            p_w = (float(pos_world_enu[0]), float(pos_world_enu[1]), float(pos_world_enu[2]))
            self.px4_world.append((int(sim_stamp_ns), p_w))
        else:
            p_w = None
        self._emit(
            'px4_local_position',
            sim_stamp_ns,
            wall_time_s,
            'px4_local_ned',
            {
                'xyz_ned': [float(v) for v in pos_ned],
                'xyz_world_enu': list(p_w) if p_w is not None else None,
                'xy_valid': bool(xy_valid),
                'z_valid': bool(z_valid),
            },
        )

    def record_px4_status(self, sim_stamp_ns: int, wall_time_s: float, nav_state: int, arming_state: int, failsafe: bool) -> None:
        self._emit(
            'px4_status',
            sim_stamp_ns,
            wall_time_s,
            'px4',
            {'nav_state': int(nav_state), 'arming_state': int(arming_state), 'failsafe': bool(failsafe)},
        )

    def record_target_and_setpoint(
        self,
        sim_stamp_ns: int,
        wall_time_s: float,
        target_world_enu: tuple[float, float, float],
        setpoint_ned: Optional[tuple[float, float, float]] = None,
    ) -> None:
        p = (float(target_world_enu[0]), float(target_world_enu[1]), float(target_world_enu[2]))
        self.target_world.append((int(sim_stamp_ns), p))
        self._emit(
            'target_setpoint',
            sim_stamp_ns,
            wall_time_s,
            'world_enu',
            {
                'target_world_enu': list(p),
                'setpoint_ned': [float(v) for v in setpoint_ned] if setpoint_ned is not None else None,
            },
        )

    def record_fsm_state(self, sim_stamp_ns: int, wall_time_s: float, state: str, abort_phase: str, reason: str = '') -> None:
        self._emit(
            'fsm_state',
            sim_stamp_ns,
            wall_time_s,
            'fsm',
            {'state': state, 'abort_phase': abort_phase, 'reason': reason},
        )

    def record_health(self, sim_stamp_ns: int, wall_time_s: float, overall_healthy: bool, active_failures: list[str]) -> None:
        self._emit(
            'health',
            sim_stamp_ns,
            wall_time_s,
            'health',
            {'overall_healthy': bool(overall_healthy), 'active_failures': list(active_failures)},
        )

    def record_event(self, sim_stamp_ns: int, wall_time_s: float, category: str, detail: str) -> None:
        ev = {'sim_stamp_ns': int(sim_stamp_ns), 'wall_time_s': float(wall_time_s), 'category': category, 'detail': detail}
        self.events.append(ev)
        self._emit('event', sim_stamp_ns, wall_time_s, 'event', {'category': category, 'detail': detail})

    @staticmethod
    def _to_arrays(series: list[tuple[int, tuple[float, float, float]]]) -> tuple[np.ndarray, np.ndarray]:
        if not series:
            return np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=float)
        t = np.array([row[0] for row in series], dtype=np.int64)
        v = np.array([row[1] for row in series], dtype=float)
        return t, v

    def evaluate(
        self,
        *,
        gt_ref: str = 'ros_imu_link',
        lio_ref: str = 'body',
        max_gap_s: Optional[float] = None,
    ) -> dict[str, Any]:
        """Compute all 4 separated localization, estimation, tracking, and consistency metrics."""
        assert_same_reference_point(gt_ref, lio_ref)

        gt_t, gt_v = self._to_arrays(self.gt_imu)
        lio_t, lio_v = self._to_arrays(self.lio_world)
        px4_t, px4_v = self._to_arrays(self.px4_world)
        tgt_t, tgt_v = self._to_arrays(self.target_world)

        lio_vs_gt = _compute_error_metrics(
            'lio_vs_gt', lio_t, lio_v, gt_t, gt_v, max_gap_s=max_gap_s,
            note=f'FAST-LIO ({lio_ref}) vs Gazebo GT ({gt_ref}) in world_enu',
        )
        px4_vs_gt = _compute_error_metrics(
            'px4_vs_gt', px4_t, px4_v, gt_t, gt_v, max_gap_s=max_gap_s,
            note='PX4 local position (mapped to world_enu via calibrated origin) vs Gazebo GT',
        )
        actual_vs_target = _compute_error_metrics(
            'actual_vs_target', tgt_t, tgt_v, gt_t, gt_v, max_gap_s=max_gap_s,
            note='Target trajectory vs actual Ground Truth position in world_enu',
        )
        lio_vs_px4 = _compute_error_metrics(
            'lio_vs_px4', lio_t, lio_v, px4_t, px4_v, max_gap_s=max_gap_s,
            note='Consistency only: PX4 fuses FAST-LIO external vision (NOT independent systems)',
        )

        return {
            'metadata': asdict(self.metadata),
            'record_counts': dict(self.record_counts),
            'metrics': {
                'lio_vs_gt': asdict(lio_vs_gt),
                'px4_vs_gt': asdict(px4_vs_gt),
                'actual_vs_target': asdict(actual_vs_target),
                'lio_vs_px4_consistency': asdict(lio_vs_px4),
            },
        }
