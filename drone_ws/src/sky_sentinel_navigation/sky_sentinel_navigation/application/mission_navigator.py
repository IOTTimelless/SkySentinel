"""Unified 3D navigation planner & dynamic-obstacle replanner bridging Mode B to Motion.

Reuses Underlay LayeredGlobalPlanner (via LayeredPlannerAdapter), sky_sentinel_mapping.Volume
swept-sphere clearance certification, and RouteArbitrator monotonic revision management.
NEVER publishes to /fmu/in/*; emits world-ENU routes for /sky_sentinel/motion/execute_path.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from sky_sentinel_mapping.core.volume import Volume
from sky_sentinel_navigation.adapters.global_planner import LayeredPlannerAdapter
from sky_sentinel_navigation.core.route_arbitrator import RouteArbitrator


@dataclass
class PlannedMissionRoute:
    """Certified 3D world-ENU route ready for /sky_sentinel/motion/execute_path."""

    feasible: bool
    path_revision: int
    waypoints_world: List[Tuple[float, float, float, float]] = field(default_factory=list)
    min_clearance_m: float = 0.0
    length_m: float = 0.0
    elapsed_s: float = 0.0
    map_version: str = ''
    reason: str = ''


class MissionNavigator:
    """Bridges Mode B 3D layered planning + dynamic obstacle revocation to unified Motion."""

    def __init__(
        self,
        map_bt_path: Path,
        *,
        origin_world: Tuple[float, float, float] = (4.0, 14.0, 0.055),
        invalidate_occluded_columns: bool = True,
        clearance_retry_steps: int = 6,
    ):
        self.origin = tuple(float(v) for v in origin_world)
        self.shadow = bool(invalidate_occluded_columns)
        self.retry_steps = int(clearance_retry_steps)
        self.volume = Volume(Path(map_bt_path))
        self.planner = LayeredPlannerAdapter(self.volume)
        self.arbitrator = RouteArbitrator(self.volume)
        self._revision: int = 0
        self._occupied_keys: list[tuple[int, int, int]] = []

    @property
    def revision(self) -> int:
        return self._revision

    def world_to_cam(self, pt: Sequence[float]) -> List[float]:
        return [
            float(pt[0]) - self.origin[0],
            float(pt[1]) - self.origin[1],
            float(pt[2]) - self.origin[2],
        ]

    def cam_to_world(self, pt: Sequence[float]) -> Tuple[float, float, float]:
        return (
            float(pt[0]) + self.origin[0],
            float(pt[1]) + self.origin[1],
            float(pt[2]) + self.origin[2],
        )

    def apply_dynamic_obstacles(self, keys: Iterable[Sequence[int]]) -> None:
        """Overlay newly observed occupied voxel keys onto base OctoMap."""
        self._occupied_keys = [tuple(int(c) for c in k) for k in keys]
        self.volume.reset_to_base()
        if self._occupied_keys:
            self.volume.apply_occupied_keys(self._occupied_keys, invalidate_column_free=self.shadow)

    def active_route_clear(self) -> bool:
        """Check whether the currently active route still satisfies swept-sphere clearance."""
        if not self.arbitrator.active_route:
            return True
        return self.arbitrator.check_active_clearance() > 0.0

    def revoke_active_route(self) -> bool:
        return self.arbitrator.revoke()

    def plan_world_route(
        self,
        goal_id: str,
        start_world: Sequence[float],
        goal_world: Sequence[float],
        goal_yaw_rad: float,
        *,
        simplify_min_dist_m: float = 0.45,
    ) -> PlannedMissionRoute:
        """Plan a swept-sphere-certified 3D route in camera_init and return world-ENU poses."""
        start_cam = self.world_to_cam(start_world)
        goal_cam = self.world_to_cam(goal_world)

        self.arbitrator.set_goal(goal_id)
        rev = self.arbitrator.bump_revision()

        route = self.planner.plan(start_cam, goal_cam, float(goal_yaw_rad))
        if route.get('reason') == 'swept sphere intersects blocked volume':
            max_margin = math.hypot(self.volume.res * math.sqrt(2.0), 0.25) / 2.0
            for margin in np.linspace(0.03, max_margin, self.retry_steps):
                route = self.planner.plan(start_cam, goal_cam, float(goal_yaw_rad), edge_margin=float(margin))
                if route['feasible'] or route.get('reason') == 'no layered route':
                    break

        if not route.get('feasible'):
            reason = str(route.get('reason', 'planning_failed'))
            detail = str(route.get('detail', '')).strip()
            return PlannedMissionRoute(
                feasible=False,
                path_revision=self._revision,
                map_version=self.volume.version_id,
                elapsed_s=float(route.get('elapsed_s', 0.0)),
                reason=f"{reason} [{detail}]" if detail else reason,
            )

        decision = self.arbitrator.validate_candidate(
            goal_id=goal_id,
            revision=rev,
            map_version=self.volume.version_id,
            route=route['path'],
            current_pos=start_cam,
            goal_pos=goal_cam,
            endpoint_tol_m=0.08,
        )
        if not decision.accepted:
            return PlannedMissionRoute(
                feasible=False,
                path_revision=self._revision,
                map_version=self.volume.version_id,
                elapsed_s=float(route.get('elapsed_s', 0.0)),
                reason=f'arbitrator_rejected:{decision.reason}',
            )

        # Convert camera_init waypoints -> world ENU with heading along segment, final pose at goal_yaw_rad
        raw_world = [self.cam_to_world(p) for p in route['path']]
        filtered: list[Tuple[float, float, float]] = [raw_world[0]]
        for pt in raw_world[1:-1]:
            if math.dist(pt, filtered[-1]) >= simplify_min_dist_m:
                filtered.append(pt)
        if len(raw_world) > 1:
            filtered.append(raw_world[-1])

        wps: list[Tuple[float, float, float, float]] = []
        for idx in range(1, len(filtered)):
            prev_pt = filtered[idx - 1]
            cur_pt = filtered[idx]
            if idx == len(filtered) - 1:
                yaw = float(goal_yaw_rad)
            else:
                dx, dy = cur_pt[0] - prev_pt[0], cur_pt[1] - prev_pt[1]
                yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.05 else float(goal_yaw_rad)
            wps.append((cur_pt[0], cur_pt[1], cur_pt[2], yaw))

        self._revision += 1
        return PlannedMissionRoute(
            feasible=True,
            path_revision=self._revision,
            waypoints_world=wps,
            min_clearance_m=float(decision.min_clearance_m),
            length_m=float(route.get('length_m', 0.0)),
            elapsed_s=float(route.get('elapsed_s', 0.0)),
            map_version=self.volume.version_id,
            reason='ok',
        )
