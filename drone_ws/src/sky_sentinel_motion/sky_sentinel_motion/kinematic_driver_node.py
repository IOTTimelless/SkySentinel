"""Kinematic Gazebo sensor driver for M1 Mode A validation WITHOUT PX4 motion control.

This driver NEVER publishes to any /fmu/in/* topic and is used only when PX4 SITL is
not running. It moves the Gazebo iris_mid360 sensor rig via /set_entity_state along
FUEL's /planning/pos_cmd trajectory so the real Mid-360 Gazebo plugin produces authentic
industrial tunnel point clouds across Zones A-H for closed-loop FUEL validation.
"""
from __future__ import annotations

import math
import time
from typing import List, Optional

from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from dataclasses import dataclass


@dataclass(frozen=True)
class KinematicAnchor:
    """Fixed one-shot camera_init -> world anchor for kinematic simulation backend."""

    origin_x: float = 4.0
    origin_y: float = 14.0
    origin_z: float = 0.055
    yaw_rad: float = 0.0

    def camera_init_to_world(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        c = math.cos(self.yaw_rad)
        s = math.sin(self.yaw_rad)
        return (
            self.origin_x + c * x - s * y,
            self.origin_y + s * x + c * y,
            self.origin_z + z,
        )


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class GazeboKinematicDriver(Node):
    """Moves iris_mid360 kinematically in Gazebo and publishes camera_init Odom + registered cloud.

    Explicitly a simulation-only KINEMATIC backend (NOT real localization / NOT PX4 control).
    Uses lidar_to_base_z_offset = 0.16 m because its reference point is iris_mid360 base_link.
    """

    def __init__(self) -> None:
        super().__init__("sky_sentinel_kinematic_driver")

        self.declare_parameter("entity_name", "iris_mid360")
        self.declare_parameter("origin_x", 4.0)
        self.declare_parameter("origin_y", 14.0)
        self.declare_parameter("origin_z", 0.055)
        self.declare_parameter("initial_hover_z_cam", 1.45)
        self.declare_parameter("sensor_z_offset", 0.16)
        self.declare_parameter("lidar_to_base_z_offset", 0.16)
        self.declare_parameter("max_speed_mps", 1.0)
        self.declare_parameter("min_z_cam", 0.6)
        self.declare_parameter("max_z_cam", 3.0)
        self.declare_parameter("lidar_topic", "/livox/lidar/pointcloud")

        self.entity_name = str(self.get_parameter("entity_name").value)
        self.anchor = KinematicAnchor(
            origin_x=float(self.get_parameter("origin_x").value),
            origin_y=float(self.get_parameter("origin_y").value),
            origin_z=float(self.get_parameter("origin_z").value),
            yaw_rad=0.0,
        )
        # Prefer explicit lidar_to_base_z_offset if overridden, else sensor_z_offset (both 0.16 m).
        explicit_offset = float(self.get_parameter("lidar_to_base_z_offset").value)
        legacy_offset = float(self.get_parameter("sensor_z_offset").value)
        self.sensor_z_offset = legacy_offset if abs(legacy_offset - 0.16) > 1e-6 else explicit_offset
        self.max_speed_mps = float(self.get_parameter("max_speed_mps").value)
        self.min_z_cam = float(self.get_parameter("min_z_cam").value)
        self.max_z_cam = float(self.get_parameter("max_z_cam").value)
        lidar_topic = str(self.get_parameter("lidar_topic").value)

        # Current state in camera_init frame.
        self.pos_cam = [0.0, 0.0, float(self.get_parameter("initial_hover_z_cam").value)]
        self.vel_cam = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.target_cam = list(self.pos_cam)
        self.target_yaw = 0.0
        self.has_pos_cmd = False
        self._last_step_wall = time.monotonic()
        self._pending_future = None

        self.odom_pub = self.create_publisher(Odometry, "/Odometry", 20)
        self.cloud_pub = self.create_publisher(PointCloud2, "/cloud_registered", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.set_state_cli = self.create_client(SetEntityState, "/set_entity_state")

        self.create_subscription(PositionCommand, "/planning/pos_cmd", self._pos_cmd_cb, 20)
        self.create_subscription(PointCloud2, lidar_topic, self._lidar_cb, 10)

        self.create_timer(0.05, self._step)  # 20 Hz kinematic update + Odom + TF
        self.get_logger().info(
            "GazeboKinematicDriver started (NO PX4 control; entity=%s, init_cam=%s)"
            % (self.entity_name, self.pos_cam)
        )

    def _pos_cmd_cb(self, msg: PositionCommand) -> None:
        if msg.trajectory_flag == PositionCommand.TRAJECTORY_STATUS_EMPTY:
            return
        tx = float(msg.position.x)
        ty = float(msg.position.y)
        tz = max(self.min_z_cam, min(self.max_z_cam, float(msg.position.z)))
        if not all(math.isfinite(v) for v in (tx, ty, tz, float(msg.yaw))):
            return
        self.target_cam = [tx, ty, tz]
        self.target_yaw = float(msg.yaw)
        self.has_pos_cmd = True

    def _step(self) -> None:
        now_wall = time.monotonic()
        dt = max(0.005, min(0.2, now_wall - self._last_step_wall))
        self._last_step_wall = now_wall

        dx = self.target_cam[0] - self.pos_cam[0]
        dy = self.target_cam[1] - self.pos_cam[1]
        dz = self.target_cam[2] - self.pos_cam[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        max_step = self.max_speed_mps * dt

        if dist > 1e-4:
            scale = min(1.0, max_step / dist)
            step_x, step_y, step_z = dx * scale, dy * scale, dz * scale
            self.pos_cam[0] += step_x
            self.pos_cam[1] += step_y
            self.pos_cam[2] += step_z
            self.vel_cam = [step_x / dt, step_y / dt, step_z / dt]
        else:
            self.vel_cam = [0.0, 0.0, 0.0]

        dyaw = math.atan2(
            math.sin(self.target_yaw - self.yaw), math.cos(self.target_yaw - self.yaw)
        )
        max_dyaw = 1.2 * dt
        if abs(dyaw) > max_dyaw:
            self.yaw += math.copysign(max_dyaw, dyaw)
        else:
            self.yaw = self.target_yaw

        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = _yaw_to_quat(self.yaw)

        # Publish /Odometry in camera_init -> body (matches FAST-LIO2 contract).
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "camera_init"
        odom.child_frame_id = "body"
        odom.pose.pose.position.x = self.pos_cam[0]
        odom.pose.pose.position.y = self.pos_cam[1]
        odom.pose.pose.position.z = self.pos_cam[2]
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.vel_cam[0]
        odom.twist.twist.linear.y = self.vel_cam[1]
        odom.twist.twist.linear.z = self.vel_cam[2]
        self.odom_pub.publish(odom)

        # Broadcast camera_init -> body TF.
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = "camera_init"
        tf_msg.child_frame_id = "body"
        tf_msg.transform.translation.x = self.pos_cam[0]
        tf_msg.transform.translation.y = self.pos_cam[1]
        tf_msg.transform.translation.z = self.pos_cam[2]
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        # Move Gazebo sensor rig asynchronously via /set_entity_state.
        if self.set_state_cli.service_is_ready() and (
            self._pending_future is None or self._pending_future.done()
        ):
            wx, wy, wz = self.anchor.camera_init_to_world(*self.pos_cam)
            req = SetEntityState.Request()
            state = EntityState()
            state.name = self.entity_name
            state.reference_frame = "world"
            state.pose.position.x = wx
            state.pose.position.y = wy
            state.pose.position.z = wz
            state.pose.orientation.x = qx
            state.pose.orientation.y = qy
            state.pose.orientation.z = qz
            state.pose.orientation.w = qw
            req.state = state
            self._pending_future = self.set_state_cli.call_async(req)

    def _lidar_cb(self, msg: PointCloud2) -> None:
        # Transform real Gazebo Mid-360 sensor-frame cloud to camera_init frame.
        c = math.cos(self.yaw)
        s = math.sin(self.yaw)
        px, py, pz = self.pos_cam[0], self.pos_cam[1], self.pos_cam[2] + self.sensor_z_offset
        out_pts: List[tuple[float, float, float]] = []
        idx = 0
        for pt in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            idx += 1
            if idx % 2 != 0:
                continue
            lx, ly, lz = float(pt[0]), float(pt[1]), float(pt[2])
            r2 = lx * lx + ly * ly + lz * lz
            if r2 < 0.25 or r2 > 144.0:
                continue
            wx = px + c * lx - s * ly
            wy = py + s * lx + c * ly
            wz = pz + lz
            out_pts.append((wx, wy, wz))
        if not out_pts:
            return
        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = "camera_init"
        cloud_out = point_cloud2.create_cloud_xyz32(header, out_pts)
        self.cloud_pub.publish(cloud_out)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = GazeboKinematicDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
