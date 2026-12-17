"""Versioned route arbitration: staleness rejection, clearance recertification, and revocation."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

from sky_sentinel_mapping.core.volume import Volume


@dataclass
class RouteDecision:
    accepted: bool
    reason: str
    route_version: int = 0
    min_clearance_m: float = 0.0


class RouteArbitrator:
    """Manages active route ownership, revision matching, swept-sphere certification, and revocation."""

    def __init__(self, volume: Volume):
        self.volume = volume
        self.goal_id: str = ""
        self.map_revision: int = 0
        self.route_version: int = 0
        self.active_route: Optional[list[list[float]]] = None
        self.active_map_version: str = ""
        self.rejected_stale_count: int = 0
        self.revocation_count: int = 0

    def set_goal(self, goal_id: str) -> None:
        self.goal_id = str(goal_id)
        self.active_route = None

    def bump_revision(self) -> int:
        self.map_revision += 1
        return self.map_revision

    def validate_candidate(
        self,
        *,
        goal_id: str,
        revision: int,
        map_version: str,
        route: list[list[float]],
        current_pos,
        goal_pos,
        endpoint_tol_m: float = 0.05,
    ) -> RouteDecision:
        if goal_id != self.goal_id or revision != self.map_revision:
            self.rejected_stale_count += 1
            return RouteDecision(False, "stale_goal_or_revision", self.route_version)
        if map_version != self.volume.version_id:
            self.rejected_stale_count += 1
            return RouteDecision(False, "map_version_mismatch", self.route_version)
        if len(route) < 2:
            return RouteDecision(False, "empty_route", self.route_version)
        if (
            math.dist(route[0], current_pos) > endpoint_tol_m
            or math.dist(route[-1], goal_pos) > endpoint_tol_m
        ):
            return RouteDecision(False, "endpoint_mismatch", self.route_version)
        gaps = [self.volume.segment(a, b) for a, b in zip(route, route[1:])]
        min_gap = min(gaps)
        if min_gap <= 0:
            return RouteDecision(False, "clearance_violation", self.route_version, min_gap)

        self.route_version += 1
        self.active_route = [list(map(float, pt)) for pt in route]
        self.active_map_version = map_version
        return RouteDecision(True, "accepted", self.route_version, min_gap)

    def check_active_clearance(self) -> float:
        if not self.active_route or len(self.active_route) < 2:
            return 0.0
        return min(
            self.volume.segment(a, b)
            for a, b in zip(self.active_route, self.active_route[1:])
        )

    def revoke(self) -> bool:
        if self.active_route is None:
            return False
        self.active_route = None
        self.revocation_count += 1
        return True
