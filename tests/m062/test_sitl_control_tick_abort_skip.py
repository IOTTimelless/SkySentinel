"""Unit tests for UnifiedSITLMotionNode skipping the safety self-check once ABORTED.

Covers the fix for the "simulation supervisor exited unexpectedly (code=1)" crash:
previously `_on_control_tick` called `safety_guard.evaluate()` (-> `sitl_instance.check()`,
which has fail-closed `require()` assertions with no try/except) on every tick
regardless of motion state, including after the node had already entered ABORTED.
A transient, momentary assertion failure there (e.g. real logs show
`RuntimeError: agent socket mismatch`) propagated as an uncaught exception out of
the rclpy timer callback and killed the whole sitl_motion process, which
scripts/sitl_runtime.py and scripts/skysentinel_runtime.py then reported to the
user as a generic "simulation supervisor exited unexpectedly (code=1)".

These tests verify the control-flow fix directly: `safety_guard.evaluate()` must
not be called at all once `_motion_state == 'ABORTED'`, and must still be called
normally in other active-control states.
"""
from __future__ import annotations

import threading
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


def _make_tick_node(motion_state: str) -> smn.UnifiedSITLMotionNode:
    node = smn.UnifiedSITLMotionNode.__new__(smn.UnifiedSITLMotionNode)
    node._lock = threading.Lock()
    node._poll_tf = lambda now_wall: None
    # Isolate this test from the (separately tested) uORB grace-period logic.
    node._poll_uorb_and_safety = lambda now_wall, sim_s: []
    node._sim_time_s = 10.0
    node._last_step_sim_s = None
    node._lio_world_vel = (0.0, 0.0, 0.0)
    node._lio_world_pose = (1.0, 2.0, 0.5, 0.0)
    node._sitl_attached = True
    node._sitl_handle = SimpleNamespace(preflight_verdict=None)
    node._px4_origin_world = (0.0, 0.0, 0.0)
    node._tunnel_bounds = SimpleNamespace(contains=lambda _p: True)
    node._tunnel_traj_report = None
    node._land_cmd_sent = False
    node._motion_state = motion_state
    node._abort_phase = smn.AbortPhase.SAFE_EXIT_COMPLETE
    node.health = SimpleNamespace(evaluate=lambda _now: SimpleNamespace(active_failures=[]))
    node.safety_guard = MagicMock()
    node.safety_guard.evaluate.return_value = SimpleNamespace(allow_control=True, blocking_reasons=[])
    node.adapter = SimpleNamespace(
        state=SimpleNamespace(
            is_armed=False, is_offboard=False, landed=True, nav_state=0, arming_state=0,
        ),
    )
    node.tracker = SimpleNamespace(
        step=lambda *_a, **_k: SimpleNamespace(
            setpoint_world=(1.0, 2.0, 0.5, 0.0), detail='holding', goal_status='RUNNING',
        ),
    )
    node._publish_world_setpoint = lambda *_a, **_k: None
    node._publish_status = lambda *_a, **_k: None
    return node


class TestAbortedSkipsSafetySelfCheck(unittest.TestCase):
    def test_safety_guard_not_evaluated_once_aborted(self):
        node = _make_tick_node('ABORTED')
        node._on_control_tick()
        node.safety_guard.evaluate.assert_not_called()

    def test_safety_guard_still_evaluated_in_active_control_state(self):
        node = _make_tick_node('READY_HOVER')
        node._on_control_tick()
        node.safety_guard.evaluate.assert_called_once()

    def test_aborted_state_still_runs_step_abort_cleanup(self):
        # The fix must only skip the safety self-check, not the ABORTED
        # state's own recovery/handover step.
        node = _make_tick_node('ABORTED')
        node._abort_phase = smn.AbortPhase.MISSION_ABORTED
        node.adapter.state.is_armed = True
        node.adapter.request_land = MagicMock()
        node._on_control_tick()
        node.adapter.request_land.assert_called_once()
        self.assertEqual(node._abort_phase, smn.AbortPhase.HANDOVER_REQUESTED)


if __name__ == '__main__':
    unittest.main()
