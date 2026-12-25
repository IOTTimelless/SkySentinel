"""Unit tests for UnifiedSITLMotionNode continuous EV loss grace period."""
from __future__ import annotations

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[2]
for rel in ('drone_ws/src/sky_sentinel_mapping', 'drone_ws/src/sky_sentinel_motion'):
    p = str(ROOT / rel)
    if p not in sys.path:
        sys.path.insert(0, p)

_ROS_STUBS = {
    name: MagicMock()
    for name in (
        'builtin_interfaces',
        'builtin_interfaces.msg',
        'geometry_msgs',
        'geometry_msgs.msg',
        'nav_msgs',
        'nav_msgs.msg',
        'px4_msgs',
        'px4_msgs.msg',
        'quadrotor_msgs',
        'quadrotor_msgs.msg',
        'rclpy',
        'rclpy.callback_groups',
        'rclpy.clock',
        'rclpy.executors',
        'rclpy.node',
        'rclpy.qos',
        'rosgraph_msgs',
        'rosgraph_msgs.msg',
        'sensor_msgs',
        'sensor_msgs.msg',
        'sky_sentinel_msgs',
        'sky_sentinel_msgs.msg',
        'sky_sentinel_msgs.srv',
        'std_msgs',
        'std_msgs.msg',
        'tf2_ros',
        'visualization_msgs',
        'visualization_msgs.msg',
    )
}
_ROS_STUBS['rclpy.node'].Node = type('Node', (), {})

with patch.dict(sys.modules, _ROS_STUBS):
    from sky_sentinel_motion.backends.px4_sitl import sitl_motion_node as smn


def _make_node(motion_state: str = 'EXECUTING_PATH') -> tuple[smn.UnifiedSITLMotionNode, dict]:
    node = smn.UnifiedSITLMotionNode.__new__(smn.UnifiedSITLMotionNode)
    topics = {
        'vehicle_land_detected': {
            'landed': 'False',
            'at_rest': 'False',
            'ground_contact': 'False',
            'maybe_landed': 'False',
        },
        'estimator_aid_src_ev_pos': {
            'fused': 'True',
            'time_last_fuse': '10000000',
        },
        'estimator_status_flags': {
            'cs_ev_pos': 'True',
        },
        'trajectory_setpoint': {
            'timestamp': '10000000',
        },
        'vehicle_command_ack': {
            'timestamp': '0',
        },
    }
    node.health = SimpleNamespace(evaluate=lambda _now: SimpleNamespace(active_failures=[]))
    node._sitl_attached = True
    node._sitl_handle = SimpleNamespace(read=lambda name: topics[name])
    node._dds_gid = 'gid-0'
    node.adapter = SimpleNamespace(
        state=SimpleNamespace(),
        get_pending_command=lambda: None,
    )
    node._last_uorb_poll_wall = -1.0
    node._ev_fused = False
    node._ev_last_fuse_s = 0.0
    node._ev_ever_fused = False
    node._ev_lost_since = None
    node._uorb_ev_active = False
    node._uorb_ev_ever_active = False
    node._uorb_ev_inactive_since = None
    node._uorb_target_ever_fresh = False
    node._uorb_target_stale_since = None
    node._motion_state = motion_state
    node._land_cmd_sent = False
    node._attitude_wall_s = 100.0
    node._tilt_rad = 0.0
    node.max_tilt_rad = 0.45
    node._last_setpoint_world = None
    node._lio_world_pose = None
    return node, topics


class TestSitlEvLossGrace(unittest.TestCase):
    def _poll(self, node: smn.UnifiedSITLMotionNode, now_wall: float, sim_s: float) -> list[str]:
        node._attitude_wall_s = now_wall
        with (
            patch.object(smn, 'verify_single_dds_participant', return_value='gid-0'),
            patch.object(
                smn,
                'evaluate_trajectory_setpoint_freshness',
                return_value=([], 10_000_000 + int(now_wall * 1000), now_wall),
            ),
            patch.object(smn, 'evaluate_uorb_feedback_failures', return_value=[]),
        ):
            return node._poll_uorb_and_safety(now_wall, sim_s)

    def test_short_ev_unfused_jitter_recovers_and_resets_timer(self):
        node, topics = _make_node()
        # Healthy fusion establishes baseline.
        self.assertEqual(self._poll(node, 100.0, 10.0), [])
        self.assertTrue(node._ev_ever_fused)
        self.assertIsNone(node._ev_lost_since)

        # Transient unfused jitter (< 1.5s) does not trigger ev_lost.
        topics['estimator_aid_src_ev_pos']['fused'] = 'False'
        self.assertNotIn('ev_lost', self._poll(node, 100.25, 10.25))
        self.assertEqual(node._ev_lost_since, 100.25)
        self.assertNotIn('ev_lost', self._poll(node, 101.25, 11.25))

        # Recovery clears the timer completely.
        topics['estimator_aid_src_ev_pos'] = {'fused': 'True', 'time_last_fuse': '11500000'}
        self.assertNotIn('ev_lost', self._poll(node, 101.50, 11.50))
        self.assertIsNone(node._ev_lost_since)

        # A subsequent short jitter starts a fresh 1.5s window instead of accumulating.
        topics['estimator_aid_src_ev_pos']['fused'] = 'False'
        self.assertNotIn('ev_lost', self._poll(node, 102.00, 12.00))
        self.assertNotIn('ev_lost', self._poll(node, 102.60, 12.60))

    def test_short_last_fuse_lag_recovers_without_ev_lost(self):
        node, topics = _make_node()
        self.assertEqual(self._poll(node, 100.0, 10.0), [])

        # time_last_fuse lags sim_s by > 0.9s for 1.0s (< 1.5s), then recovers.
        topics['estimator_aid_src_ev_pos'] = {'fused': 'True', 'time_last_fuse': '10000000'}
        self.assertNotIn('ev_lost', self._poll(node, 101.20, 11.20))
        self.assertNotIn('ev_lost', self._poll(node, 102.20, 12.20))

        topics['estimator_aid_src_ev_pos'] = {'fused': 'True', 'time_last_fuse': '12500000'}
        self.assertNotIn('ev_lost', self._poll(node, 102.50, 12.50))
        self.assertIsNone(node._ev_lost_since)

    def test_continuous_ev_loss_ge_1_5s_triggers_ev_lost_fail_closed(self):
        node, topics = _make_node()
        self.assertEqual(self._poll(node, 100.0, 10.0), [])

        topics['estimator_aid_src_ev_pos']['fused'] = 'False'
        self.assertNotIn('ev_lost', self._poll(node, 100.25, 10.25))
        self.assertNotIn('ev_lost', self._poll(node, 101.00, 11.00))
        self.assertIn('ev_lost', self._poll(node, 101.75, 11.75))

        # Same fail-closed behavior for sustained time_last_fuse lag >= 1.5s.
        node2, topics2 = _make_node()
        self.assertEqual(self._poll(node2, 200.0, 20.0), [])
        topics2['estimator_aid_src_ev_pos'] = {'fused': 'True', 'time_last_fuse': '20000000'}
        self.assertNotIn('ev_lost', self._poll(node2, 201.00, 21.00))
        self.assertIn('ev_lost', self._poll(node2, 202.50, 22.50))

    def test_initial_unfused_grace_and_timeout_fail_closed(self):
        node, topics = _make_node(motion_state='TAKEOFF')
        topics['estimator_aid_src_ev_pos'] = {'fused': 'False', 'time_last_fuse': '0'}

        # Single poll before fusion begins does not falsely trigger ev_lost.
        self.assertNotIn('ev_lost', self._poll(node, 50.0, 5.0))
        self.assertNotIn('ev_lost', self._poll(node, 50.5, 5.5))
        # Exceeding initial 1.5s grace without ever fusing fails closed.
        self.assertIn('ev_lost', self._poll(node, 51.5, 6.5))

    def test_inactive_or_land_cmd_sent_resets_ev_lost_timer(self):
        node, topics = _make_node(motion_state='EXECUTING_PATH')
        self.assertEqual(self._poll(node, 100.0, 10.0), [])
        topics['estimator_aid_src_ev_pos']['fused'] = 'False'
        self.assertNotIn('ev_lost', self._poll(node, 100.25, 10.25))
        self.assertIsNotNone(node._ev_lost_since)

        node._land_cmd_sent = True
        self.assertNotIn('ev_lost', self._poll(node, 102.00, 12.00))
        self.assertIsNone(node._ev_lost_since)


if __name__ == '__main__':
    unittest.main()
