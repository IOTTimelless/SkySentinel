#!/usr/bin/env python3
"""Publish one initial simulation world alignment derived from Gazebo ground truth.

This is not a replacement for real-world localization: it pins the local LIO
frame to the measured stationary SITL pose ONCE at startup using sim-time
stamped Ground Truth (/sky_sentinel/gt/imu_pose) and carries LIO drift thereafter.
Dynamic Ground Truth correction of LIO after initialization is strictly prohibited.
"""
from collections import deque
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from m05_world_math import anchor_from_sample, stable_anchor


def _stamp_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


class WorldAnchor(Node):
    def __init__(self):
        super().__init__('m05_world_anchor')
        self.gt_buffer = deque(maxlen=200)
        self.samples = []
        self.gt_positions = []
        self.published = False
        self.max_dt_ns = 50_000_000  # 50 ms max sim-time difference for initial static pairing
        self.required_samples = 5
        self.imu_z = float(os.environ.get('M05_IMU_Z', '0.0'))
        self.publisher = StaticTransformBroadcaster(self)
        self.gt_sub = self.create_subscription(Odometry, '/sky_sentinel/gt/imu_pose', self.on_gt, 50)
        self.odom_sub = self.create_subscription(Odometry, '/Odometry', self.on_odom, 20)

    def on_gt(self, msg):
        if self.published:
            return
        if msg.header.frame_id != 'world':
            return
        t_ns = _stamp_ns(msg)
        if t_ns <= 0:
            return
        self.gt_buffer.append((t_ns, msg))

    def _find_nearest_gt(self, target_ns: int):
        best = None
        best_dt = None
        for t_ns, msg in self.gt_buffer:
            dt = abs(t_ns - target_ns)
            if best_dt is None or dt < best_dt:
                best_dt = dt
                best = msg
        if best is None or best_dt > self.max_dt_ns:
            return None
        return best

    def on_odom(self, msg):
        if self.published:
            return
        if msg.header.frame_id != 'camera_init' or msg.child_frame_id != 'body':
            return
        odom_ns = _stamp_ns(msg)
        if odom_ns <= 0:
            return
        gt_msg = self._find_nearest_gt(odom_ns)
        if gt_msg is None:
            return

        gp = gt_msg.pose.pose.position
        gq = gt_msg.pose.pose.orientation
        lp = msg.pose.pose.position
        lq = msg.pose.pose.orientation
        vals = [gp.x, gp.y, gp.z, gq.x, gq.y, gq.z, gq.w, lp.x, lp.y, lp.z, lq.x, lq.y, lq.z, lq.w]
        if not all(math.isfinite(v) for v in vals):
            return

        # /sky_sentinel/gt/imu_pose is already the ros_imu_link world pose, so imu_z offset is 0.0.
        self.gt_positions.append([gp.x, gp.y, gp.z])
        self.samples.append(
            anchor_from_sample(
                [gp.x, gp.y, gp.z],
                [gq.x, gq.y, gq.z, gq.w],
                [lp.x, lp.y, lp.z],
                [lq.x, lq.y, lq.z, lq.w],
                0.0,
            )
        )
        if len(self.samples) < self.required_samples:
            return

        if np.max(np.linalg.norm(np.array(self.gt_positions) - self.gt_positions[0], axis=1)) > 0.02:
            self.get_logger().error('world alignment failed: vehicle moved during calibration')
            raise ValueError('vehicle moved during calibration')

        position, quaternion = stable_anchor(self.samples, 0.04)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = 'world'
        tf_msg.child_frame_id = 'camera_init'
        tf_msg.transform.translation.x, tf_msg.transform.translation.y, tf_msg.transform.translation.z = map(float, position)
        tf_msg.transform.rotation.x, tf_msg.transform.rotation.y, tf_msg.transform.rotation.z, tf_msg.transform.rotation.w = map(float, quaternion)
        self.publisher.sendTransform(tf_msg)
        self.published = True
        # Permanently detach from Ground Truth and Odometry after one-shot static alignment.
        self.destroy_subscription(self.gt_sub)
        self.destroy_subscription(self.odom_sub)
        self.gt_buffer.clear()
        self.get_logger().info(
            f'one-shot initial simulation alignment from sim-time GT and LIO: {position.tolist()} {quaternion.tolist()}'
        )


def main():
    rclpy.init()
    node = WorldAnchor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
