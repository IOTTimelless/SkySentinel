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
from sky_sentinel_msgs.msg import MotionStatus
from sky_sentinel_msgs.srv import ExecutePath, MotionCommand
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from dataclasses import dataclass

from ...core.path_tracker import (
    GOAL_STATUS_SUCCEEDED,
    PathRequest,
    TunnelEnvelope,
    UnifiedPathTracker,
    wrap_angle,
)
from ...core.ports import MotionBackendMode, MotionFeedback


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


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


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
        self.declare_parameter("initial_x_cam", 0.0)
        self.declare_parameter("initial_y_cam", 0.0)
        self.declare_parameter("external_trajectory_enabled", True)
        self.declare_parameter("enforce_external_ownership", False)
        self.declare_parameter("sensor_z_offset", 0.16)
        self.declare_parameter("lidar_to_base_z_offset", 0.16)
        self.declare_parameter("max_speed_mps", 1.0)
        self.declare_parameter("min_z_cam", 0.6)
        self.declare_parameter("max_z_cam", 3.0)
        self.declare_parameter("vertical_policy", "legacy")
        self.declare_parameter("lidar_topic", "/livox/lidar/pointcloud")
        self.declare_parameter("envelope_bounds", [0.6, 1.5, 0.20, 39.4, 26.5, 3.40])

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
        self.pos_cam = [
            float(self.get_parameter(name).value)
            for name in ("initial_x_cam", "initial_y_cam", "initial_hover_z_cam")
        ]
        self.vel_cam = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.target_cam = list(self.pos_cam)
        self.target_yaw = 0.0
        self.has_pos_cmd = False
        self._last_step_wall = time.monotonic()
        self._pending_future = None

        self.odom_pub = self.create_publisher(Odometry, "/Odometry", 20)
        self.cloud_pub = self.create_publisher(PointCloud2, "/cloud_registered", 10)
        self.status_pub = self.create_publisher(MotionStatus, "/sky_sentinel/motion/status", 20)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.set_state_cli = self.create_client(SetEntityState, "/set_entity_state")

        # Unified motion interface state (shared contract with sitl_motion_node)
        raw_env = [float(v) for v in self.get_parameter("envelope_bounds").value]
        if len(raw_env) == 6 and all(math.isfinite(v) for v in raw_env) and raw_env[0] < raw_env[3] and raw_env[1] < raw_env[4] and raw_env[2] < raw_env[5]:
            envelope = TunnelEnvelope(
                min_x=raw_env[0], min_y=raw_env[1], min_z=raw_env[2],
                max_x=raw_env[3], max_y=raw_env[4], max_z=raw_env[5],
            )
        else:
            envelope = TunnelEnvelope()
        self.tracker = UnifiedPathTracker(
            envelope=envelope,
            default_max_speed_mps=self.max_speed_mps,
            default_max_vz_mps=max(0.5, self.max_speed_mps * 0.6),
            default_yaw_rate_radps=1.2,
            max_lead_distance_m=1.0,
        )
        self._vertical_policy = str(self.get_parameter("vertical_policy").value)
        if self._vertical_policy not in ("legacy", "disabled", "a_zone_pad"):
            raise ValueError("invalid kinematic vertical policy")
        self._vertical_deadline = None
        self._motion_state = "LANDED" if self._vertical_policy == "a_zone_pad" else "READY_HOVER"
        self._state_detail = "kinematic ready"
        self._external_traj_enabled = bool(self.get_parameter("external_trajectory_enabled").value)
        self._enforce_external_ownership = bool(self.get_parameter("enforce_external_ownership").value)
        self._last_external_wall = 0.0
        self._sim_elapsed_s = 0.0

        self.create_subscription(PositionCommand, "/planning/pos_cmd", self._pos_cmd_cb, 20)
        self.create_subscription(PointCloud2, lidar_topic, self._lidar_cb, 10)
        self.create_service(MotionCommand, "/sky_sentinel/motion/command", self._handle_motion_command)
        self.create_service(ExecutePath, "/sky_sentinel/motion/execute_path", self._handle_execute_path)

        self._step_timer = self.create_timer(0.05, self._step)  # 20 Hz kinematic update + Odom + TF + MotionStatus
        self.get_logger().info(
            "GazeboKinematicDriver started (NO PX4 control; unified /sky_sentinel/motion/* enabled; entity=%s, init_cam=%s)"
            % (self.entity_name, self.pos_cam)
        )

    @property
    def backend_mode(self) -> MotionBackendMode:
        return MotionBackendMode.KINEMATIC

    def get_feedback(self) -> MotionFeedback:
        wx, wy, wz, wyaw = self._world_pose()
        return MotionFeedback(
            backend=MotionBackendMode.KINEMATIC.value,
            state=self._motion_state,
            armed=False,
            offboard_active=False,
            landed=self._motion_state == "LANDED",
            ekf_ev_active=False,
            position_world_enu=(wx, wy, wz),
            yaw_rad=wyaw,
            velocity_world_enu=(float(self.vel_cam[0]), float(self.vel_cam[1]), float(self.vel_cam[2])),
            active_goal_id=self.tracker.active_goal_id,
            active_path_version=int(self.tracker.active_revision),
            active_waypoint_index=int(self.tracker.waypoint_index),
            total_waypoints=int(self.tracker.total_waypoints),
            goal_status=self.tracker.goal_status,
            goal_reached=(self.tracker.goal_status == GOAL_STATUS_SUCCEEDED),
            control_authorized=True,
            abort_phase='NONE',
            health_ok=True,
            message=self._state_detail,
        )

    def _world_pose(self) -> tuple[float, float, float, float]:
        wx, wy, wz = self.anchor.camera_init_to_world(*self.pos_cam)
        return (wx, wy, wz, self.yaw)

    def _world_to_cam(self, wx: float, wy: float, wz: float) -> tuple[float, float, float]:
        return (
            float(wx) - self.anchor.origin_x,
            float(wy) - self.anchor.origin_y,
            float(wz) - self.anchor.origin_z,
        )

    def _handle_motion_command(self, req: MotionCommand.Request, resp: MotionCommand.Response) -> MotionCommand.Response:
        cmd = str(req.command).strip().upper()
        cur_w = self._world_pose()
        if self._enforce_external_ownership and self._external_traj_enabled and cmd != "DISABLE_EXTERNAL_TRAJ":
            resp.motion_state = self._motion_state
            resp.message = "external trajectory owns Motion"
            return resp
        if cmd in ("TAKEOFF", "LAND") and self._vertical_policy != "legacy":
            return self._start_pad_motion(cmd, cur_w, resp)
        if self._vertical_deadline is not None and cmd not in ("HOVER", "ABORT"):
            resp.motion_state = self._motion_state
            resp.message = "vertical motion in progress"
            return resp
        if cmd in ("HOVER", "ABORT"):
            self._vertical_deadline = None
        if cmd == "TAKEOFF":
            target_z = float(req.target_z_world) if req.target_z_world > 0.3 else 1.5
            cx, cy, cz = self._world_to_cam(cur_w[0], cur_w[1], target_z)
            self.target_cam = [cx, cy, max(self.min_z_cam, min(self.max_z_cam, cz))]
            self._motion_state = "READY_HOVER"
            self._state_detail = f"kinematic hover z={target_z:.2f}m"
            resp.accepted = True
        elif cmd == "HOVER":
            self.tracker.cancel(cur_w, reason=req.reason or "hover")
            self.target_cam = list(self.pos_cam)
            self.target_yaw = self.yaw
            self._motion_state = "READY_HOVER"
            self._state_detail = "holding hover"
            resp.accepted = True
        elif cmd == "PAUSE":
            self.tracker.pause(cur_w)
            self.target_cam = list(self.pos_cam)
            self.target_yaw = self.yaw
            self._motion_state = "PAUSED"
            self._state_detail = req.reason or "paused"
            resp.accepted = True
        elif cmd == "RESUME":
            self.tracker.resume(self._sim_elapsed_s)
            self._motion_state = "EXECUTING_PATH" if self.tracker.active_request else "READY_HOVER"
            self._state_detail = "resumed"
            resp.accepted = True
        elif cmd == "CANCEL_PATH":
            self.tracker.cancel(cur_w, reason=req.reason or "cancelled")
            self.target_cam = list(self.pos_cam)
            self.target_yaw = self.yaw
            self._motion_state = "READY_HOVER"
            self._state_detail = req.reason or "cancelled"
            resp.accepted = True
        elif cmd == "ENABLE_EXTERNAL_TRAJ":
            if self._enforce_external_ownership and (
                self._motion_state != "READY_HOVER" or self.count_publishers("/planning/pos_cmd") != 1
            ):
                resp.motion_state = self._motion_state
                resp.message = "external trajectory requires READY_HOVER and one publisher"
                return resp
            self._last_external_wall = time.monotonic()
            self.tracker.cancel(cur_w, reason="external_traj")
            self._external_traj_enabled = True
            self._motion_state = "EXTERNAL_TRAJ"
            self._state_detail = "tracking /planning/pos_cmd"
            resp.accepted = True
        elif cmd == "DISABLE_EXTERNAL_TRAJ":
            if self._external_traj_enabled:
                self._external_traj_enabled = False
                self.target_cam = list(self.pos_cam)
                self.target_yaw = self.yaw
                self._motion_state = "READY_HOVER"
                self._state_detail = "external traj disabled"
            resp.accepted = True
        elif cmd == "LAND":
            self.tracker.cancel(cur_w, reason="landing")
            self.target_cam = [self.pos_cam[0], self.pos_cam[1], 0.0]
            self.pos_cam[2] = 0.0
            self._motion_state = "LANDED"
            self._state_detail = "kinematic landed"
            resp.accepted = True
        elif cmd == "ABORT":
            self.tracker.abort(cur_w, reason=req.reason or "aborted")
            self.target_cam = list(self.pos_cam)
            self.target_yaw = self.yaw
            self._motion_state = "ABORTED"
            self._state_detail = req.reason or "aborted"
            resp.accepted = True
        else:
            resp.accepted = False
            resp.motion_state = self._motion_state
            resp.message = f"unknown command: {cmd}"
            return resp

        resp.motion_state = self._motion_state
        resp.message = self._state_detail
        return resp

    def _start_pad_motion(self, command, pose, response):
        response.motion_state = self._motion_state
        if self._vertical_policy != "a_zone_pad":
            response.message = "vertical motion requires the A-zone pad profile"
            return response
        x, y, z, yaw = pose
        if (math.hypot(x - 4.0, y - 14.0) > 0.05 or not 0.054 <= z <= 1.001
                or self.count_publishers("/planning/pos_cmd") != 0 or not self.set_state_cli.service_is_ready()):
            response.message = "outside the certified pad or Gazebo ownership unavailable"
            return response
        expected_state = "LANDED" if command == "TAKEOFF" else "READY_HOVER"
        if self._motion_state != expected_state:
            response.message = f"{command} requires {expected_state}"
            return response
        goal_height = 1.0 if command == "TAKEOFF" else 0.055
        self.tracker.cancel(pose, reason=command.lower())
        self.target_cam = list(self._world_to_cam(x, y, goal_height))
        self.target_yaw = yaw
        self._motion_state = "TAKING_OFF" if command == "TAKEOFF" else "LANDING"
        self._vertical_deadline = time.monotonic() + 12.0
        self._state_detail = f"moving vertically to world Z={goal_height:.3f} m"
        response.accepted = True
        response.motion_state = self._motion_state
        response.message = self._state_detail
        return response

    def _handle_execute_path(self, req: ExecutePath.Request, resp: ExecutePath.Response) -> ExecutePath.Response:
        if self._enforce_external_ownership and self._external_traj_enabled:
            resp.active_revision = self.tracker.active_revision
            resp.message = "external trajectory owns Motion"
            return resp
        if self._vertical_policy == "a_zone_pad":
            resp.active_revision = self.tracker.active_revision
            resp.message = "the vertical pad profile only permits pad commands"
            return resp
        frame = str(req.frame_id or "world").strip()
        wps: list[tuple[float, float, float, float]] = []
        for p in req.waypoints:
            yaw = _quat_to_yaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            if frame == "camera_init":
                wx, wy, wz = self.anchor.camera_init_to_world(p.position.x, p.position.y, p.position.z)
                wps.append((wx, wy, wz, wrap_angle(yaw)))
            elif frame == "world":
                wps.append((float(p.position.x), float(p.position.y), float(p.position.z), wrap_angle(yaw)))
            else:
                resp.accepted = False
                resp.active_revision = self.tracker.active_revision
                resp.message = f"unsupported frame_id: {frame}"
                return resp

        path_req = PathRequest(
            goal_id=str(req.goal_id or f"rev_{req.path_revision}"),
            path_revision=int(req.path_revision),
            waypoints=wps,
            max_speed_mps=float(req.max_speed_mps) if req.max_speed_mps > 0.0 else self.max_speed_mps,
            max_vz_mps=max(0.5, self.max_speed_mps * 0.6),
            yaw_rate_radps=float(req.yaw_rate_radps) if req.yaw_rate_radps > 0.0 else 1.2,
            position_tolerance_m=float(req.position_tolerance_m) if req.position_tolerance_m > 0.0 else 0.15,
            yaw_tolerance_rad=float(req.yaw_tolerance_rad) if req.yaw_tolerance_rad > 0.0 else 0.08,
            settle_speed_mps=0.15,
            settle_time_s=float(req.settle_time_s) if req.settle_time_s > 0.0 else 0.25,
            timeout_s=float(req.timeout_s) if req.timeout_s > 0.0 else 60.0,
        )
        ok, msg = self.tracker.submit_path(path_req, self._world_pose(), self._sim_elapsed_s)
        if ok:
            self._motion_state = "EXECUTING_PATH"
            self._state_detail = f"executing goal={path_req.goal_id} rev={path_req.path_revision}"
        resp.accepted = ok
        resp.active_revision = self.tracker.active_revision
        resp.message = msg
        return resp

    def _pos_cmd_cb(self, msg: PositionCommand) -> None:
        if (not self._external_traj_enabled) or (self.tracker.active_request is not None):
            return
        if msg.trajectory_flag == PositionCommand.TRAJECTORY_STATUS_EMPTY:
            return
        tx = float(msg.position.x)
        ty = float(msg.position.y)
        tz = max(self.min_z_cam, min(self.max_z_cam, float(msg.position.z)))
        if not all(math.isfinite(v) for v in (tx, ty, tz, float(msg.yaw))):
            return
        self._last_external_wall = time.monotonic()
        self.target_cam = [tx, ty, tz]
        self.target_yaw = float(msg.yaw)
        self.has_pos_cmd = True

    def _step(self) -> None:
        now_wall = time.monotonic()
        dt = max(0.005, min(0.2, now_wall - self._last_step_wall))
        self._last_step_wall = now_wall
        self._sim_elapsed_s += dt
        if self._enforce_external_ownership and self._external_traj_enabled and (
            now_wall - self._last_external_wall > 8.0 or self.count_publishers("/planning/pos_cmd") != 1
        ):
            self._external_traj_enabled = False
            self.target_cam = list(self.pos_cam)
            self.target_yaw = self.yaw
            self._motion_state = "READY_HOVER"
            self._state_detail = "external trajectory unavailable; holding current pose"

        if self.tracker.active_request is not None:
            speed = math.sqrt(sum(v * v for v in self.vel_cam))
            tick = self.tracker.step(self._world_pose(), speed, self._sim_elapsed_s)
            sx, sy, sz, syaw = tick.setpoint_world
            cx, cy, cz = self._world_to_cam(sx, sy, sz)
            self.target_cam = [cx, cy, max(self.min_z_cam, min(self.max_z_cam, cz))]
            self.target_yaw = syaw
            self._state_detail = tick.detail
            if tick.goal_status == GOAL_STATUS_SUCCEEDED:
                self._motion_state = "READY_HOVER"
            elif tick.goal_status == "ABORTED":
                self._motion_state = "ABORTED"

        vertical = self._vertical_deadline is not None
        if vertical:
            future = self._pending_future
            if (now_wall >= self._vertical_deadline or not self.set_state_cli.service_is_ready()
                    or self.count_publishers("/planning/pos_cmd") != 0):
                self._vertical_deadline = None
                self.target_cam = list(self.pos_cam)
                self._motion_state = "ABORTED"
                self._state_detail = "vertical motion lost Gazebo service, exclusivity or deadline"
            elif math.dist(self.pos_cam, self.target_cam) < 0.0001 and future is not None and future.done():
                try:
                    result = future.result()
                except Exception as exc:  # keep a failed Gazebo service from killing the driver
                    result = None
                    self.get_logger().error("vertical Gazebo request failed: %s", exc)
                self._vertical_deadline = None
                if result is not None and result.success:
                    self._motion_state = "LANDED" if self._motion_state == "LANDING" else "READY_HOVER"
                    self._state_detail = f"Gazebo accepted pad pose, world Z={self._world_pose()[2]:.3f} m"
                else:
                    self._motion_state = "ABORTED"
                    self._state_detail = "Gazebo rejected the vertical terminal pose"

        dx = self.target_cam[0] - self.pos_cam[0]
        dy = self.target_cam[1] - self.pos_cam[1]
        dz = self.target_cam[2] - self.pos_cam[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        max_step = (min(self.max_speed_mps, 0.20) if vertical else self.max_speed_mps) * dt
        if vertical and self._pending_future is not None and not self._pending_future.done():
            max_step = 0.0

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

        # Publish unified MotionStatus
        st = MotionStatus()
        st.header.stamp = stamp
        st.header.frame_id = "world"
        st.backend_mode = "KINEMATIC"
        st.motion_state = self._motion_state
        st.abort_phase = "NONE"
        st.armed = False
        st.offboard_active = False
        st.landed = self._motion_state == "LANDED"
        st.failsafe = False
        st.ekf_ev_active = False
        st.health_ok = True
        wx, wy, wz = self.anchor.camera_init_to_world(*self.pos_cam)
        st.world_pose.position.x = wx
        st.world_pose.position.y = wy
        st.world_pose.position.z = wz
        st.world_pose.orientation.x = qx
        st.world_pose.orientation.y = qy
        st.world_pose.orientation.z = qz
        st.world_pose.orientation.w = qw
        st.velocity_world.x = float(self.vel_cam[0])
        st.velocity_world.y = float(self.vel_cam[1])
        st.velocity_world.z = float(self.vel_cam[2])
        st.active_goal_id = self.tracker.active_goal_id
        st.active_path_revision = int(self.tracker.active_revision)
        st.active_waypoint_index = int(self.tracker.waypoint_index)
        st.total_waypoints = int(self.tracker.total_waypoints)
        st.goal_status = self.tracker.goal_status
        if self.tracker.active_request is not None:
            fw = self.tracker.active_request.waypoints[-1]
            st.distance_to_goal_m = float(math.dist((wx, wy, wz), fw[:3]))
            st.yaw_error_rad = float(abs(wrap_angle(fw[3] - self.yaw)))
        st.detail = self._state_detail
        self.status_pub.publish(st)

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
        node._step_timer.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
