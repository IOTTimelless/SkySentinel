"""Unit tests for Phase 2 unified motion backend (path tracker, version arbitration, fail-closed gates)."""
import math
import unittest

from sky_sentinel_motion.core.models import AdapterMode, ControlAuthorizationError, get_motion_config_dir
from sky_sentinel_motion.core.path_tracker import (
    GOAL_STATUS_SUCCEEDED,
    PathRequest,
    TunnelEnvelope,
    UnifiedPathTracker,
)


class TestUnifiedPathTracker(unittest.TestCase):
    def test_stale_revision_rejected_and_revocation_clean(self):
        tracker = UnifiedPathTracker(envelope=TunnelEnvelope(), max_lead_distance_m=0.5)
        ok, msg = tracker.submit_path(
            PathRequest(goal_id='g1', path_revision=2, waypoints=[(5.0, 14.0, 1.5, 0.0)]),
            current_pose_world=(4.0, 14.0, 1.5, 0.0),
            sim_time_s=10.0,
        )
        self.assertTrue(ok, msg)
        self.assertEqual(tracker.active_revision, 2)

        # Stale revision (<= 2) must be rejected
        ok2, msg2 = tracker.submit_path(
            PathRequest(goal_id='stale', path_revision=2, waypoints=[(6.0, 14.0, 1.5, 0.0)]),
            current_pose_world=(4.2, 14.0, 1.5, 0.0),
            sim_time_s=10.5,
        )
        self.assertFalse(ok2)
        self.assertIn('stale_path_revision', msg2)
        self.assertEqual(tracker.active_goal_id, 'g1')

        # Newer revision atomically revokes old route from current pose (no jump)
        ok3, msg3 = tracker.submit_path(
            PathRequest(goal_id='g2', path_revision=3, waypoints=[(4.2, 15.0, 1.5, 1.57)]),
            current_pose_world=(4.2, 14.0, 1.5, 0.0),
            sim_time_s=11.0,
        )
        self.assertTrue(ok3, msg3)
        self.assertEqual(tracker.active_goal_id, 'g2')
        tick = tracker.step((4.2, 14.0, 1.5, 0.0), 0.0, 11.05)
        self.assertLess(math.dist(tick.setpoint_world[:3], (4.2, 14.0, 1.5)), 0.1)

    def test_out_of_envelope_rejected(self):
        tracker = UnifiedPathTracker(envelope=TunnelEnvelope())
        ok, msg = tracker.submit_path(
            PathRequest(goal_id='oob', path_revision=1, waypoints=[(45.0, 14.0, 1.5, 0.0)]),
            current_pose_world=(4.0, 14.0, 1.5, 0.0),
            sim_time_s=1.0,
        )
        self.assertFalse(ok)
        self.assertIn('waypoint_out_of_envelope', msg)

    def test_feedback_driven_convergence_and_pause_resume(self):
        tracker = UnifiedPathTracker(envelope=TunnelEnvelope(), max_lead_distance_m=0.5)
        req = PathRequest(
            goal_id='t1',
            path_revision=1,
            waypoints=[(4.3, 14.0, 1.5, 0.0), (4.6, 14.0, 1.5, 0.5)],
            max_speed_mps=0.5,
            yaw_rate_radps=1.0,
            position_tolerance_m=0.12,
            yaw_tolerance_rad=0.08,
            settle_speed_mps=0.10,
            settle_time_s=0.4,
            timeout_s=20.0,
        )
        ok, _ = tracker.submit_path(req, (4.0, 14.0, 1.5, 0.0), 0.0)
        self.assertTrue(ok)

        # Pause holds setpoint
        tracker.pause((4.1, 14.0, 1.5, 0.0))
        t_paused = tracker.step((4.1, 14.0, 1.5, 0.0), 0.0, 0.2)
        self.assertEqual(t_paused.detail, 'paused')
        self.assertAlmostEqual(t_paused.setpoint_world[0], 4.1, places=4)

        # Resume and simulate converging robot pose
        tracker.resume(0.2)
        pose = (4.1, 14.0, 1.5, 0.0)
        sim_t = 0.2
        succeeded = False
        for _ in range(120):
            sim_t += 0.05
            tick = tracker.step(pose, 0.05, sim_t)
            if tick.goal_status == 'SUCCEEDED':
                succeeded = True
                break
            # Simulate smooth tracking toward reference
            sx, sy, sz, syaw = tick.setpoint_world
            pose = (
                pose[0] + 0.5 * (sx - pose[0]),
                pose[1] + 0.5 * (sy - pose[1]),
                pose[2] + 0.5 * (sz - pose[2]),
                pose[3] + 0.5 * (syaw - pose[3]),
            )
        self.assertTrue(succeeded)
        self.assertLess(math.dist(pose[:3], (4.6, 14.0, 1.5)), 0.12)

    def test_timeout_aborts_path(self):
        tracker = UnifiedPathTracker(envelope=TunnelEnvelope())
        ok, _ = tracker.submit_path(
            PathRequest(goal_id='stuck', path_revision=1, waypoints=[(6.0, 14.0, 1.5, 0.0)], timeout_s=2.0),
            current_pose_world=(4.0, 14.0, 1.5, 0.0),
            sim_time_s=0.0,
        )
        self.assertTrue(ok)
        tick = tracker.step((4.0, 14.0, 1.5, 0.0), 0.0, 2.5)
        self.assertEqual(tick.goal_status, 'ABORTED')
        self.assertIn('path_timeout', tick.detail)

    def test_goal_reached_uses_succeeded_constant(self):
        from pathlib import Path
        self.assertEqual(GOAL_STATUS_SUCCEEDED, 'SUCCEEDED')
        root = Path(__file__).resolve().parents[2] / 'drone_ws/src/sky_sentinel_motion/sky_sentinel_motion'
        for rel in (
            'backends/kinematic/driver_node.py',
            'backends/px4_sitl/sitl_motion_node.py',
        ):
            src = (root / rel).read_text(encoding='utf-8')
            self.assertIn('GOAL_STATUS_SUCCEEDED', src, rel)
            self.assertNotIn("== 'REACHED'", src, rel)

    def test_core_models_has_no_ament_index_import_and_resolves_config(self):
        import os
        import tempfile
        from pathlib import Path
        from unittest import mock

        models_path = (
            Path(__file__).resolve().parents[2]
            / 'drone_ws/src/sky_sentinel_motion/sky_sentinel_motion/core/models.py'
        )
        self.assertNotIn('ament_index_python', models_path.read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as td:
            cfg = Path(td) / 'share' / 'sky_sentinel_motion' / 'config'
            cfg.mkdir(parents=True)
            with mock.patch.dict(os.environ, {'AMENT_PREFIX_PATH': td, 'SKY_SENTINEL_INSTALL_ROOT': ''}):
                self.assertEqual(get_motion_config_dir(), cfg)
        self.assertTrue(get_motion_config_dir().is_dir())


class TestUnifiedMotionInterfaceTypes(unittest.TestCase):
    def test_msgs_and_srvs_importable(self):
        from sky_sentinel_msgs.msg import MotionStatus
        from sky_sentinel_msgs.srv import ExecutePath, MotionCommand

        st = MotionStatus()
        self.assertEqual(st.active_path_revision, 0)
        req = ExecutePath.Request()
        req.path_revision = 5
        self.assertEqual(req.path_revision, 5)
        cmd = MotionCommand.Request()
        cmd.command = 'TAKEOFF'
        self.assertEqual(cmd.command, 'TAKEOFF')


if __name__ == '__main__':
    unittest.main()
