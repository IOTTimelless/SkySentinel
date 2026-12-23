"""Exploration history recorder and deterministic termination policy for Mode A."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Dict, List, Optional, Tuple


class TerminationReason(str, Enum):
    NONE = "NONE"
    NO_FRONTIER_IDLE = "NO_FRONTIER_IDLE"
    COVERAGE_TARGET_REACHED = "COVERAGE_TARGET_REACHED"
    MAX_DURATION_REACHED = "MAX_DURATION_REACHED"
    PLANNING_STALL = "PLANNING_STALL"
    SAFETY_VIOLATION = "SAFETY_VIOLATION"
    MANUAL_ABORT = "MANUAL_ABORT"


@dataclass(frozen=True)
class TerminationConfig:
    """Configurable exploration termination thresholds."""

    max_duration_s: float = 180.0
    no_frontier_idle_s: float = 18.0
    planning_stall_s: float = 30.0
    coverage_target_ratio: float = 0.85
    min_exploration_s_before_idle_stop: float = 10.0
    idle_speed_threshold_mps: float = 0.08
    min_trajectory_displacement_m: float = 0.05


@dataclass
class TrajectoryRecord:
    """Summary of one FUEL B-spline trajectory generated during Mode A."""

    traj_id: int
    timestamp_s: float
    start_cam: Tuple[float, float, float]
    end_cam: Tuple[float, float, float]
    start_world: Tuple[float, float, float]
    end_world: Tuple[float, float, float]
    start_zone: str
    end_zone: str
    num_ctrl_pts: int
    displacement_m: float


@dataclass
class ExplorationHistory:
    """Structured exploration session history."""

    trajectories: List[TrajectoryRecord] = field(default_factory=list)
    zone_transitions: List[Dict[str, object]] = field(default_factory=list)
    frontier_snapshots: List[Dict[str, object]] = field(default_factory=list)
    events: List[Dict[str, object]] = field(default_factory=list)
    _last_zone: Optional[str] = None

    def record_zone(self, timestamp_s: float, zone: str, world_pose: Tuple[float, float, float]) -> None:
        if zone != self._last_zone:
            self.zone_transitions.append(
                {
                    "timestamp_s": round(timestamp_s, 3),
                    "from_zone": self._last_zone or "INIT",
                    "to_zone": zone,
                    "world_xyz": [round(v, 3) for v in world_pose],
                }
            )
            self._last_zone = zone

    def record_trajectory(self, rec: TrajectoryRecord) -> None:
        self.trajectories.append(rec)

    def record_frontier_count(self, timestamp_s: float, active_clusters: int, total_cells: int) -> None:
        self.frontier_snapshots.append(
            {
                "timestamp_s": round(timestamp_s, 3),
                "active_clusters": int(active_clusters),
                "total_cells": int(total_cells),
            }
        )

    def record_event(self, timestamp_s: float, kind: str, detail: str) -> None:
        self.events.append(
            {
                "timestamp_s": round(timestamp_s, 3),
                "kind": kind,
                "detail": detail,
            }
        )

    @property
    def unique_target_zones(self) -> List[str]:
        return sorted({t.end_zone for t in self.trajectories if t.end_zone != "OUTSIDE"})

    def to_dict(self) -> Dict[str, object]:
        return {
            "trajectory_count": len(self.trajectories),
            "unique_traj_ids": sorted({t.traj_id for t in self.trajectories}),
            "unique_target_zones": self.unique_target_zones,
            "zone_transitions": self.zone_transitions,
            "frontier_snapshot_count": len(self.frontier_snapshots),
            "max_active_frontier_clusters": max(
                (s["active_clusters"] for s in self.frontier_snapshots), default=0
            ),
            "trajectories": [
                {
                    "traj_id": t.traj_id,
                    "timestamp_s": round(t.timestamp_s, 3),
                    "start_world": [round(v, 3) for v in t.start_world],
                    "end_world": [round(v, 3) for v in t.end_world],
                    "start_zone": t.start_zone,
                    "end_zone": t.end_zone,
                    "num_ctrl_pts": t.num_ctrl_pts,
                    "displacement_m": round(t.displacement_m, 3),
                }
                for t in self.trajectories
            ],
            "events": self.events,
        }


class TerminationEvaluator:
    """Deterministic Mode A termination evaluator."""

    def __init__(self, config: Optional[TerminationConfig] = None) -> None:
        self.config = config or TerminationConfig()
        self.started_at_s: Optional[float] = None
        self.last_traj_at_s: Optional[float] = None
        self.last_motion_at_s: Optional[float] = None
        self.active_frontier_clusters: int = 0
        self.has_received_frontier: bool = False
        self.reason: TerminationReason = TerminationReason.NONE
        self.detail: str = ""

    def start(self, now_s: float) -> None:
        self.started_at_s = float(now_s)
        self.last_traj_at_s = float(now_s)
        self.last_motion_at_s = float(now_s)

    def notify_trajectory(self, now_s: float, displacement_m: Optional[float] = None) -> None:
        # Ignore zero- or micro-displacement trajectories so planner livelocks still trigger PLANNING_STALL.
        if displacement_m is not None:
            if not math.isfinite(displacement_m) or displacement_m < self.config.min_trajectory_displacement_m:
                return
        self.last_traj_at_s = float(now_s)
        self.last_motion_at_s = float(now_s)

    def notify_frontiers(self, active_clusters: int) -> None:
        self.active_frontier_clusters = max(0, int(active_clusters))
        self.has_received_frontier = True

    def notify_command_speed(self, now_s: float, speed_mps: float) -> None:
        if math.isfinite(speed_mps) and speed_mps >= self.config.idle_speed_threshold_mps:
            self.last_motion_at_s = float(now_s)

    def trigger_abort(self, reason: TerminationReason, detail: str) -> TerminationReason:
        if self.reason == TerminationReason.NONE:
            self.reason = reason
            self.detail = detail
        return self.reason

    def evaluate(
        self,
        now_s: float,
        coverage_ratio: float,
        safety_ok: bool = True,
        safety_detail: str = "",
    ) -> Tuple[bool, TerminationReason, str]:
        if self.reason != TerminationReason.NONE:
            return (True, self.reason, self.detail)

        if not safety_ok:
            self.reason = TerminationReason.SAFETY_VIOLATION
            self.detail = safety_detail or "safety isolation check failed"
            return (True, self.reason, self.detail)

        if self.started_at_s is None:
            return (False, TerminationReason.NONE, "")

        elapsed = max(0.0, float(now_s) - self.started_at_s)

        if coverage_ratio >= self.config.coverage_target_ratio:
            self.reason = TerminationReason.COVERAGE_TARGET_REACHED
            self.detail = (
                f"coverage_ratio={coverage_ratio:.3f} >= target={self.config.coverage_target_ratio:.3f}"
            )
            return (True, self.reason, self.detail)

        if self.config.max_duration_s > 0 and elapsed >= self.config.max_duration_s:
            self.reason = TerminationReason.MAX_DURATION_REACHED
            self.detail = f"elapsed={elapsed:.1f}s >= max_duration={self.config.max_duration_s:.1f}s"
            return (True, self.reason, self.detail)

        if elapsed >= self.config.min_exploration_s_before_idle_stop:
            idle_s = float(now_s) - (self.last_motion_at_s or self.started_at_s)
            since_traj_s = float(now_s) - (self.last_traj_at_s or self.started_at_s)

            if (
                self.has_received_frontier
                and self.active_frontier_clusters == 0
                and idle_s >= self.config.no_frontier_idle_s
            ):
                self.reason = TerminationReason.NO_FRONTIER_IDLE
                self.detail = (
                    f"active_frontiers=0 and idle={idle_s:.1f}s >= {self.config.no_frontier_idle_s:.1f}s"
                )
                return (True, self.reason, self.detail)

            if since_traj_s >= self.config.planning_stall_s and idle_s >= self.config.no_frontier_idle_s:
                self.reason = TerminationReason.PLANNING_STALL
                self.detail = (
                    f"no new trajectory for {since_traj_s:.1f}s and idle={idle_s:.1f}s"
                )
                return (True, self.reason, self.detail)

        return (False, TerminationReason.NONE, "")
