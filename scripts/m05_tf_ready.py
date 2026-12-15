#!/usr/bin/env python3
"""Check that the simulation alignment and all sensor TF edges exist."""
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

def main():
    rclpy.init(); node = Node('m05_tf_ready'); buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = time.monotonic() + 2.5
    frames = ('body', 'mid360_s1_sensor', 'ros_imu_link', 'camera_link', 'camera_optical_frame')
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if all(buffer.can_transform('world', f, Time()) for f in frames):
                return 0
        return 1
    finally:
        node.destroy_node(); rclpy.shutdown()
if __name__ == '__main__': raise SystemExit(main())
