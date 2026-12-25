"""Unit tests for the SkySentinel Native Frontier Autonomous Explorer."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
PKG_SRC = ROOT / "drone_ws" / "src" / "sky_sentinel_exploration"
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from sky_sentinel_exploration.core.frontier_explorer import (
    ExplorerConfig,
    FREE,
    NativeFrontierExplorer,
    OCCUPIED,
    UNKNOWN,
)


def _simulate_room_scan(
    robot_xy: tuple[float, float],
    x_bounds: tuple[float, float],
    y_bounds: tuple[float, float],
    pillar: tuple[float, float, float] | None = None,
    max_range: float = 5.5,
) -> list[tuple[float, float, float]]:
    """Generate synthetic 360-deg LiDAR points inside a rectangular room with an optional pillar."""
    rx, ry = robot_xy
    pts = []
    for deg in range(0, 360, 2):
        rad = math.radians(deg)
        ca, sa = math.cos(rad), math.sin(rad)
        best_d = max_range
        for step in range(4, int(max_range * 10) + 1):
            d = step * 0.1
            wx, wy = rx + ca * d, ry + sa * d
            hit = (
                wx <= x_bounds[0]
                or wx >= x_bounds[1]
                or wy <= y_bounds[0]
                or wy >= y_bounds[1]
            )
            if not hit and pillar is not None:
                px, py, pr = pillar
                if math.hypot(wx - px, wy - py) <= pr:
                    hit = True
            if hit:
                best_d = d
                break
        if hit:
            # Add two hits so occ_hits >= 2 confirms wall
            pts.append((rx + ca * best_d, ry + sa * best_d, 1.5))
            pts.append((rx + ca * best_d, ry + sa * best_d, 1.5))
        else:
            # Open space: ground return at z=0.0 clears rays without creating a false wall
            pts.append((rx + ca * best_d, ry + sa * best_d, 0.0))
    return pts


class NativeFrontierExplorerTests(unittest.TestCase):
    def test_scan_clears_free_and_marks_obstacles(self) -> None:
        cfg = ExplorerConfig(box_min_world=(0.0, 0.0, 0.2), box_max_world=(12.0, 8.0, 3.5), resolution_m=0.25)
        exp = NativeFrontierExplorer(cfg)
        pts = _simulate_room_scan((3.0, 4.0), (0.5, 11.5), (0.5, 7.5))
        exp.update_scan((3.0, 4.0, 1.5), pts)
        stats = exp.coverage_stats()
        self.assertGreater(stats["free_cells"], 50)
        self.assertGreater(stats["occupied_cells"], 10)
        self.assertGreater(stats["unknown_cells"], 10)
        frontiers = exp.find_frontiers()
        self.assertGreater(len(frontiers), 0)

    def test_blacklist_prevents_ghost_frontier_loop(self) -> None:
        cfg = ExplorerConfig(box_min_world=(0.0, 0.0, 0.2), box_max_world=(16.0, 8.0, 3.5), resolution_m=0.25)
        exp = NativeFrontierExplorer(cfg)
        # Scan left end of corridor so frontiers exist to the right
        pts = _simulate_room_scan((3.0, 4.0), (0.5, 15.5), (1.0, 7.0))
        exp.update_scan((3.0, 4.0, 1.5), pts)

        plan1 = exp.select_next_goal((3.0, 4.0, 1.5), now_s=1.0)
        self.assertIsNotNone(plan1)
        assert plan1 is not None

        # Simulate ghost frontier: robot reaches target, frontier does NOT disappear, we blacklist it
        exp.add_blacklist(plan1.target_world[0], plan1.target_world[1], timestamp_s=5.0, reason="visited")

        # Next plan must NOT pick the same blacklisted viewpoint
        plan2 = exp.select_next_goal((3.0, 4.0, 1.5), now_s=6.0)
        if plan2 is not None:
            dist = math.hypot(
                plan2.target_world[0] - plan1.target_world[0],
                plan2.target_world[1] - plan1.target_world[1],
            )
            self.assertGreater(dist, cfg.blacklist_radius_m * 0.9)

    def test_anti_loop_watchdog_triggers_on_circling(self) -> None:
        cfg = ExplorerConfig(
            box_min_world=(0.0, 0.0, 0.2),
            box_max_world=(12.0, 8.0, 3.5),
            stall_window_s=10.0,
            stall_radius_m=1.5,
        )
        exp = NativeFrontierExplorer(cfg)
        triggered = False
        for i in range(25):
            t = float(i) * 0.6
            ang = i * 0.5
            if exp.record_progress(t, (5.0 + 0.4 * math.cos(ang), 4.0 + 0.4 * math.sin(ang), 1.5)):
                triggered = True
                break
        self.assertTrue(triggered)
        self.assertEqual(len(exp.blacklist), 1)
        self.assertEqual(exp.blacklist[0].reason, "anti_loop_stall_escape")

    def test_astar_avoids_corridor_pillar_with_clearance(self) -> None:
        cfg = ExplorerConfig(
            box_min_world=(0.0, 0.0, 0.2),
            box_max_world=(20.0, 8.0, 3.5),
            resolution_m=0.25,
            safe_clearance_m=0.65,
        )
        exp = NativeFrontierExplorer(cfg)
        pillar = (6.0, 4.0, 0.45)
        for rx in (2.5, 4.5, 6.0, 8.0):
            for ry in (2.5, 5.5):
                pts = _simulate_room_scan((rx, ry), (0.5, 19.5), (0.5, 7.5), pillar=pillar)
                exp.update_scan((rx, ry, 1.5), pts)
        plan = exp.select_next_goal((2.5, 4.0, 1.5), now_s=10.0)
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertGreater(plan.target_world[0], 9.0)
        for wx, wy, _, _ in plan.waypoints_world:
            self.assertGreater(math.hypot(wx - pillar[0], wy - pillar[1]), 0.85)

    def test_custom_polygon_bounds_restricts_frontiers(self) -> None:
        cfg = ExplorerConfig(box_min_world=(0.0, 0.0, 0.2), box_max_world=(20.0, 20.0, 3.5), resolution_m=0.25)
        exp = NativeFrontierExplorer(cfg)
        poly = [(2.0, 2.0), (10.0, 2.0), (10.0, 10.0), (2.0, 10.0)]
        exp.set_polygon_bounds(poly)
        pts = _simulate_room_scan((6.0, 6.0), (0.5, 19.5), (0.5, 19.5))
        exp.update_scan((6.0, 6.0, 1.5), pts)
        frontiers = exp.find_frontiers()
        for f in frontiers:
            cx, cy = f.centroid_world
            self.assertGreaterEqual(cx, 1.75)
            self.assertLessEqual(cx, 10.25)
            self.assertGreaterEqual(cy, 1.75)
            self.assertLessEqual(cy, 10.25)


if __name__ == "__main__":
    unittest.main()
