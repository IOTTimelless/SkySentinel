"""Unit tests for sky_sentinel_navigation package (arbitration, recovery, corridor monitor)."""
from pathlib import Path
import unittest

import numpy as np

from sky_sentinel_mapping.core.volume import RADIUS, Volume
from sky_sentinel_navigation import (
    RouteArbitrator,
    detect_corridor_obstruction,
    recover,
)

REPO = Path(__file__).resolve().parents[2]
TUNNEL_BT = REPO / "config/maps/zone_c/tunnel.bt"


class NavigationPackageTest(unittest.TestCase):
    def test_route_arbitrator_rejects_stale_and_revokes(self):
        vol = Volume(TUNNEL_BT)
        arb = RouteArbitrator(vol)
        arb.set_goal("A1")
        start = [0.0, 0.0, 1.5]
        goal = [0.5, 0.0, 1.5]
        route = [start, goal]

        # Wrong goal_id rejected
        dec = arb.validate_candidate(
            goal_id="A2",
            revision=0,
            map_version=vol.version_id,
            route=route,
            current_pos=start,
            goal_pos=goal,
        )
        self.assertFalse(dec.accepted)
        self.assertEqual(dec.reason, "stale_goal_or_revision")

        # Valid candidate accepted
        dec = arb.validate_candidate(
            goal_id="A1",
            revision=0,
            map_version=vol.version_id,
            route=route,
            current_pos=start,
            goal_pos=goal,
        )
        self.assertTrue(dec.accepted)
        self.assertEqual(dec.route_version, 1)
        self.assertGreater(dec.min_clearance_m, 0.0)

        # Bumping revision rejects stale response and revokes active route
        arb.bump_revision()
        stale = arb.validate_candidate(
            goal_id="A1",
            revision=0,
            map_version=vol.version_id,
            route=route,
            current_pos=start,
            goal_pos=goal,
        )
        self.assertFalse(stale.accepted)
        self.assertTrue(arb.revoke())
        self.assertIsNone(arb.active_route)
        self.assertEqual(arb.revocation_count, 1)

    def test_corridor_monitor_and_bounded_recovery(self):
        path = [[0.0, 0.0, 1.5], [1.5, 0.0, 1.5]]
        pts = np.array([[0.8, 0.0, 1.5], [0.82, 0.02, 1.5], [0.79, -0.02, 1.52]])
        hit = detect_corridor_obstruction(pts, path, RADIUS)
        self.assertIsNotNone(hit)
        self.assertAlmostEqual(float(hit[0]), 0.8, delta=0.05)

        vol = Volume(TUNNEL_BT)
        detour = recover(vol, [0.0, 0.0, 1.5], [0.6, 0.0, 1.5])
        self.assertIsNotNone(detour)


if __name__ == "__main__":
    unittest.main()
