"""Unit tests for UnifiedSITLMotionNode stale_px4_target / ev_inactive grace periods.

These cover the fix that aligns the stale_px4_target and ev_inactive grace-period
gating with the already-correct ev_lost pattern (see tests/m062/test_sitl_ev_grace.py):
previously the `elif self._uorb_target_ever_fresh:` / `elif self._uorb_ev_ever_active:`
guards meant NO grace was granted the very first time either failure was observed
(i.e. before the PX4 trajectory setpoint / EV fusion flag had ever been "fresh"/
"active"), so a single 0.2s uORB poll right after entering active control -- before
FUEL/the native explorer had published its first /planning/pos_cmd -- aborted the
whole Mode A run immediately. This mirrors the real safety_failure:stale_px4_target
aborts recorded in logs/runtime/zone_a_exploration_*/sitl_motion.log.
"""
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


def _make_node(motion_state: str = 'EXECUTING_PATH') -> smn.UnifiedSITLMotionNode:
    node = smn.UnifiedSITLMotionNode.__new__(smn.UnifiedSITLMotionNode)
    node.health = SimpleNamespace(evaluate=lambda _now: SimpleNamespace(active_failures=[]))
    node._sitl_attached = True
    node._sitl_handle = SimpleNamespace(read=lambda _name: {})
    node._dds_gid = 'gid-0'
    node.adapter = SimpleNamespace(
        state=SimpleNamespace(),
        get_pending_command=lambda: None,
    )
    node._last_uorb_poll_wall = -1.0
    node._ev_fused = True
    node._ev_last_fuse_s = 0.0
    node._ev_ever_fused = True
    node._ev_lost_since = None
    node._uorb_ev_active = True
    node._uorb_ev_ever_active = False
    node._uorb_ev_inactive_since = None
    node._uorb_target_ever_fresh = False
    node._uorb_target_stale_since = None
    node._uorb_target_last_timestamp_us = None
    node._uorb_target_last_change_wall = None
    node._motion_state = motion_state
    node._land_cmd_sent = False
    node._attitude_wall_s = 100.0
    node._tilt_rad = 0.0
    node.max_tilt_rad = 0.45
    node._last_setpoint_world = None
    node._lio_world_pose = None
    return node


class TestUorbTargetAndEvInactiveGrace(unittest.TestCase):
    def _poll(self, node, now_wall: float, sim_s: float, uorb_failures: list[str]) -> list[str]:
        node._attitude_wall_s = now_wall
        target_failure = 'stale_px4_target' in uorb_failures
        with (
            patch.object(smn, 'verify_single_dds_participant', return_value='gid-0'),
            patch.object(
                smn,
                'evaluate_trajectory_setpoint_freshness',
                return_value=([
                    'stale_px4_target',
                ] if target_failure else [], 1 if target_failure else 2, now_wall),
            ),
            patch.object(
                smn,
                'evaluate_uorb_feedback_failures',
                return_value=[f for f in uorb_failures if f != 'stale_px4_target'],
            ),
        ):
            return node._poll_uorb_and_safety(now_wall, sim_s)

    # -- stale_px4_target ---------------------------------------------------

    def test_initial_stale_target_grace_and_timeout_fail_closed(self):
        # Entering active control before the first /planning/pos_cmd lands:
        # stale_px4_target is reported by evaluate_uorb_feedback_failures from
        # poll 1, and must NOT abort within the initial 1.5s grace window.
        node = _make_node(motion_state='TAKEOFF')
        self.assertNotIn('stale_px4_target', self._poll(node, 50.0, 5.0, ['stale_px4_target']))
        self.assertFalse(node._uorb_target_ever_fresh)
        self.assertIsNotNone(node._uorb_target_stale_since)
        self.assertNotIn('stale_px4_target', self._poll(node, 50.5, 5.5, ['stale_px4_target']))
        # Still never-fresh after 1.5s without recovery: now fails closed.
        self.assertIn('stale_px4_target', self._poll(node, 51.5, 6.5, ['stale_px4_target']))

    def test_short_stale_target_jitter_recovers_and_resets_timer(self):
        node = _make_node()
        self.assertNotIn('stale_px4_target', self._poll(node, 100.0, 10.0, []))
        self.assertTrue(node._uorb_target_ever_fresh)
        self.assertIsNone(node._uorb_target_stale_since)

        self.assertNotIn('stale_px4_target', self._poll(node, 100.25, 10.25, ['stale_px4_target']))
        self.assertIsNotNone(node._uorb_target_stale_since)

        # Recovery within the grace window clears the timer completely.
        self.assertNotIn('stale_px4_target', self._poll(node, 100.5, 10.5, []))
        self.assertIsNone(node._uorb_target_stale_since)

    def test_continuous_stale_target_ge_1_5s_after_fresh_fails_closed(self):
        node = _make_node()
        self.assertNotIn('stale_px4_target', self._poll(node, 100.0, 10.0, []))
        self.assertNotIn('stale_px4_target', self._poll(node, 100.25, 10.25, ['stale_px4_target']))
        self.assertNotIn('stale_px4_target', self._poll(node, 101.0, 11.0, ['stale_px4_target']))
        self.assertIn('stale_px4_target', self._poll(node, 101.75, 11.75, ['stale_px4_target']))

    # -- ev_inactive ----------------------------------------------------------

    def test_initial_ev_inactive_grace_and_timeout_fail_closed(self):
        node = _make_node(motion_state='TAKEOFF')
        self.assertNotIn('ev_inactive', self._poll(node, 50.0, 5.0, ['ev_inactive']))
        self.assertFalse(node._uorb_ev_ever_active)
        self.assertIsNotNone(node._uorb_ev_inactive_since)
        self.assertNotIn('ev_inactive', self._poll(node, 50.5, 5.5, ['ev_inactive']))
        self.assertIn('ev_inactive', self._poll(node, 51.5, 6.5, ['ev_inactive']))

    def test_short_ev_inactive_jitter_recovers_and_resets_timer(self):
        node = _make_node()
        self.assertNotIn('ev_inactive', self._poll(node, 100.0, 10.0, []))
        self.assertTrue(node._uorb_ev_ever_active)
        self.assertIsNone(node._uorb_ev_inactive_since)

        self.assertNotIn('ev_inactive', self._poll(node, 100.25, 10.25, ['ev_inactive']))
        self.assertIsNotNone(node._uorb_ev_inactive_since)

        self.assertNotIn('ev_inactive', self._poll(node, 100.5, 10.5, []))
        self.assertIsNone(node._uorb_ev_inactive_since)


class TestTrajectorySetpointClockDomainFreshness(unittest.TestCase):
    def test_px4_hrt_timestamp_is_not_compared_with_sim_time(self):
        inst = SimpleNamespace(read=lambda _name: {'timestamp': '900000000'})
        failures, timestamp, changed = smn.evaluate_trajectory_setpoint_freshness(
            inst,
            100.0,
            previous_timestamp_us=None,
            last_change_wall=None,
            max_age_wall_s=0.3,
        )
        self.assertEqual(failures, [])
        self.assertEqual(timestamp, 900000000)
        self.assertEqual(changed, 100.0)

    def test_unchanged_px4_timestamp_fails_after_local_wall_timeout(self):
        inst = SimpleNamespace(read=lambda _name: {'timestamp': '900000000'})
        failures, timestamp, changed = smn.evaluate_trajectory_setpoint_freshness(
            inst,
            100.4,
            previous_timestamp_us=900000000,
            last_change_wall=100.0,
            max_age_wall_s=0.3,
        )
        self.assertEqual(failures, ['stale_px4_target'])
        self.assertEqual(timestamp, 900000000)
        self.assertEqual(changed, 100.0)

    def test_missing_px4_timestamp_fails_closed(self):
        inst = SimpleNamespace(read=lambda _name: {})
        failures, timestamp, changed = smn.evaluate_trajectory_setpoint_freshness(
            inst,
            100.0,
            previous_timestamp_us=None,
            last_change_wall=None,
        )
        self.assertEqual(failures, ['stale_px4_target'])
        self.assertEqual(timestamp, 0)
        self.assertEqual(changed, 100.0)


if __name__ == '__main__':
    unittest.main()
