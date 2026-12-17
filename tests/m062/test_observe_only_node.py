"""ROS 2 integration unit test verifying OBSERVE_ONLY creates zero /fmu/in/* control publishers."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

PKG_SRC = Path(__file__).resolve().parents[2] / 'drone_ws/src/sky_sentinel_motion'
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))


class TestObserveOnlyNode(unittest.TestCase):
    def test_observe_only_node_has_zero_control_publishers(self):
        try:
            import rclpy
            from sky_sentinel_motion.core.models import ControlAuthorizationError, SetpointCommandENU
            from sky_sentinel_motion.backends.observe_only.observe_node import CONTROL_TOPICS_MONITORED, MotionTestNode
        except ImportError as exc:
            self.skipTest(f'ROS 2 / px4_msgs environment not sourced: {exc}')

        rclpy.init()
        node = None
        try:
            node = MotionTestNode()
            self.assertEqual(node.mode.value, 'OBSERVE_ONLY')
            self.assertFalse(node.enable_real_control)
            self.assertEqual(node.adapter.control_publisher_topics, [])

            for topic in CONTROL_TOPICS_MONITORED:
                pubs = node.get_publishers_info_by_topic(topic)
                own_pubs = [p for p in pubs if p.node_name == node.get_name()]
                self.assertEqual(own_pubs, [], f'OBSERVE_ONLY must not publish on {topic}')

            with self.assertRaises(ControlAuthorizationError):
                node.adapter.request_arm(1.0)
            with self.assertRaises(ControlAuthorizationError):
                node.adapter.publish_setpoint(SetpointCommandENU(position_enu=(0.0, 0.0, 1.0)), 1.0)
        finally:
            if node is not None:
                node.recorder.close()
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
