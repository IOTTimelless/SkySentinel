"""One-shot static simulation world anchor node (world -> camera_init).

Pins the local LIO frame (camera_init) to Gazebo world ONCE at startup using
sim-time stamped Ground Truth (/sky_sentinel/gt/imu_pose) and permanently
detaches from GT and Odometry afterward. Dynamic GT correction is prohibited.
"""
from __future__ import annotations

from collections import deque
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from sky_sentinel_mapping.core.world_math import anchor_from_sample, stable_anchor


def _stamp_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


class WorldAnchor(Node):
    """One-shot static TF broadcaster establishing world -> camera_init."""

    def __init__(self, node_name: str = "sky_sentinel_world_anchor"):
        super().__init__(node_name)
        self.declare_parameter("gt_topic", "/sky_sentinel/gt/imu_pose")
        self.declare_parameter("odom_topic", "/Odometry")
        self.declare_parameter("max_dt_ns", 50_000_000)
        self.declare_parameter("required_samples", 5)
        self.declare_parameter("gt_motion_tolerance_m", 0.02)
        self.declare_parameter("anchor_tolerance_m", 0.04)

        self.gt_buffer = deque(maxlen=200)
        self.samples = []
        self.gt_positions = []
        self.published = False
        self.max_dt_ns = int(self.get_parameter("max_dt_ns").value)
        self.required_samples = int(self.get_parameter("required_samples").value)
        self.gt_motion_tolerance_m = float(
            self.get_parameter("gt_motion_tolerance_m").value
        )
        self.anchor_tolerance_m = float(
            self.get_parameter("anchor_tolerance_m").value
        )
        self.imu_z = float(os.environ.get("M05_IMU_Z", "0.0"))

        gt_topic = str(self.get_parameter("gt_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)

        self.publisher = StaticTransformBroadcaster(self)
        self.gt_sub = self.create_subscription(Odometry, gt_topic, self.on_gt, 50)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.on_odom, 20)

    def on_gt(self, msg: Odometry):
        if self.published:
            return
        if msg.header.frame_id != "world":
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

    def on_odom(self, msg: Odometry):
        if self.published:
            return
        if msg.header.frame_id != "camera_init" or msg.child_frame_id != "body":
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
        vals = [
            gp.x, gp.y, gp.z, gq.x, gq.y, gq.z, gq.w,
            lp.x, lp.y, lp.z, lq.x, lq.y, lq.z, lq.w,
        ]
        if not all(math.isfinite(v) for v in vals):
            return

        # /sky_sentinel/gt/imu_pose is already ros_imu_link world pose, so imu_z offset is 0.0.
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

        if (
            np.max(
                np.linalg.norm(
                    np.array(self.gt_positions) - self.gt_positions[0], axis=1
                )
            )
            > self.gt_motion_tolerance_m
        ):
            self.get_logger().error(
                "world alignment failed: vehicle moved during calibration"
            )
            raise ValueError("vehicle moved during calibration")

        position, quaternion = stable_anchor(self.samples, self.anchor_tolerance_m)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = "world"
        tf_msg.child_frame_id = "camera_init"
        tf_msg.transform.translation.x = float(position[0])
        tf_msg.transform.translation.y = float(position[1])
        tf_msg.transform.translation.z = float(position[2])
        tf_msg.transform.rotation.x = float(quaternion[0])
        tf_msg.transform.rotation.y = float(quaternion[1])
        tf_msg.transform.rotation.z = float(quaternion[2])
        tf_msg.transform.rotation.w = float(quaternion[3])
        self.publisher.sendTransform(tf_msg)
        self.published = True
        # Permanently detach from Ground Truth and Odometry after one-shot static alignment.
        self.destroy_subscription(self.gt_sub)
        self.destroy_subscription(self.odom_sub)
        self.gt_buffer.clear()
        self.get_logger().info(
            f"one-shot initial simulation alignment from sim-time GT and LIO: "
            f"{position.tolist()} {quaternion.tolist()}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = WorldAnchor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
