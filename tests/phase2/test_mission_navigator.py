"""Unit tests for Phase 2 MissionNavigator (Mode B 3D layered planning + dynamic obstacle revocation)."""
from pathlib import Path
import unittest

import rclpy

from sky_sentinel_navigation.application.mission_navigator import MissionNavigator


TUNNEL_BT = Path('/workspace/SkySentinel/docs/validation/m2/tunnel.bt')


class TestMissionNavigator(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def test_plan_and_dynamic_obstacle_revocation(self):
        if not TUNNEL_BT.is_file():
            self.skipTest(f'OctoMap fixture missing: {TUNNEL_BT}')
        nav = MissionNavigator(TUNNEL_BT, origin_world=(4.0, 14.0, 0.055))
        r1 = nav.plan_world_route(
            'g1',
            start_world=(4.0, 14.0, 1.555),
            goal_world=(6.0, 14.0, 1.555),
            goal_yaw_rad=0.0,
        )
        self.assertTrue(r1.feasible, r1.reason)
        self.assertEqual(r1.path_revision, 1)
        self.assertGreater(len(r1.waypoints_world), 0)
        self.assertGreater(r1.min_clearance_m, 0.0)
        self.assertTrue(nav.active_route_clear())

        # Inject a dynamic obstacle block right on the planned route midpoint using Volume grid indices
        mid_pt = nav.arbitrator.active_route[len(nav.arbitrator.active_route) // 2]
        block_keys = []
        res = nav.volume.res
        ox, oy, oz = nav.volume.origin
        for dx in (-0.2, 0.0, 0.2):
            for dy in (-0.2, 0.0, 0.2):
                for dz in (-0.2, 0.0, 0.2):
                    block_keys.append((
                        int((mid_pt[0] + dx - ox) // res),
                        int((mid_pt[1] + dy - oy) // res),
                        int((mid_pt[2] + dz - oz) // res),
                    ))
        nav.apply_dynamic_obstacles(block_keys)
        self.assertFalse(nav.active_route_clear())
        self.assertTrue(nav.revoke_active_route())

        # Replan around the dynamic obstacle with bumped revision
        r2 = nav.plan_world_route(
            'g1_replan',
            start_world=(4.0, 14.0, 1.555),
            goal_world=(6.0, 14.0, 1.555),
            goal_yaw_rad=0.0,
        )
        self.assertTrue(r2.feasible, r2.reason)
        self.assertEqual(r2.path_revision, 2)
        self.assertGreater(r2.min_clearance_m, 0.0)


if __name__ == '__main__':
    unittest.main()
