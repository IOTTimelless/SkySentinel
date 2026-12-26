"""SkySentinel Native Autonomous Exploration ROS 2 Node.

Replaces the closed Underlay FUEL loop with a deterministic, loop-free
frontier exploration engine that drives Motion exclusively through the
typed /sky_sentinel/motion/execute_path and /sky_sentinel/motion/command
services while preserving full status/command compatibility with Gateway,
Web GCS, QGC, and RViz2.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.clock import Clock as RclClock
from rclpy.clock import ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from geometry_msgs.msg import Point, Pose
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker

from sky_sentinel_msgs.msg import MotionStatus
from sky_sentinel_msgs.srv import ExecutePath, ExplorationCommand, MotionCommand

from sky_sentinel_exploration.core.control_isolation import audit_control_isolation
from sky_sentinel_exploration.core.frontier_explorer import (
    ExplorationPlan,
    ExplorerConfig,
    FREE,
    NativeFrontierExplorer,
    OCCUPIED,
    UNKNOWN,
)
from sky_sentinel_exploration.core.termination_policy import (
    ExplorationHistory,
    TerminationReason,
    TrajectoryRecord,
)
from sky_sentinel_exploration.core.tunnel_zones import (
    ExplorationCoverageTracker,
    primary_tunnel_zone,
)


def _yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _parse_xyz_cloud(msg: PointCloud2) -> List[Tuple[float, float, float]]:
    """Fast NumPy extraction of (x, y, z) points from a PointCloud2 message."""
    if msg.width * msg.height == 0 or not msg.data:
        return []
    offsets: Dict[str, int] = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            offsets[f.name] = f.offset
    if len(offsets) < 3:
        return []
    step = int(msg.point_step)
    if step < 12:
        return []
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    n_pts = raw.size // step
    if n_pts == 0:
        return []
    view = raw[: n_pts * step].reshape((n_pts, step))
    dt = np.dtype("<f4") if not msg.is_bigendian else np.dtype(">f4")
    xs = view[:, offsets["x"] : offsets["x"] + 4].copy().view(dt).reshape(-1)
    ys = view[:, offsets["y"] : offsets["y"] + 4].copy().view(dt).reshape(-1)
    zs = view[:, offsets["z"] : offsets["z"] + 4].copy().view(dt).reshape(-1)
    arr = np.column_stack((xs, ys, zs))
    return arr.tolist()


class NativeExplorerNode(Node):
    """Autonomous frontier exploration node using Motion ExecutePath service."""

    def __init__(self) -> None:
        super().__init__("native_explorer_node")

        self.declare_parameter("origin_x", 4.0)
        self.declare_parameter("origin_y", 14.0)
        self.declare_parameter("origin_z", 0.055)
        self.declare_parameter("box_min_world_x", 1.0)
        self.declare_parameter("box_min_world_y", 3.0)
        self.declare_parameter("box_min_world_z", 0.2)
        self.declare_parameter("box_max_world_x", 38.0)
        self.declare_parameter("box_max_world_y", 25.0)
        self.declare_parameter("box_max_world_z", 3.5)
        self.declare_parameter("cruise_z_m", 1.85)
        self.declare_parameter("max_speed_mps", 0.80)
        self.declare_parameter("safe_clearance_m", 0.65)
        self.declare_parameter("resolution_m", 0.25)
        self.declare_parameter("coverage_target_ratio", 0.85)
        self.declare_parameter("no_frontier_idle_s", 5.0)
        self.declare_parameter("max_duration_s", 0.0)
        self.declare_parameter("auto_trigger", False)
        self.declare_parameter("report_path", "")
        self.declare_parameter("enable_real_control", False)

        self.origin_world = (
            float(self.get_parameter("origin_x").value),
            float(self.get_parameter("origin_y").value),
            float(self.get_parameter("origin_z").value),
        )
        box_min = (
            float(self.get_parameter("box_min_world_x").value),
            float(self.get_parameter("box_min_world_y").value),
            float(self.get_parameter("box_min_world_z").value),
        )
        box_max = (
            float(self.get_parameter("box_max_world_x").value),
            float(self.get_parameter("box_max_world_y").value),
            float(self.get_parameter("box_max_world_z").value),
        )
        self.cruise_z_m = float(self.get_parameter("cruise_z_m").value)
        self.max_speed_mps = float(self.get_parameter("max_speed_mps").value)
        self.no_frontier_idle_s = float(self.get_parameter("no_frontier_idle_s").value)
        self.max_duration_s = float(self.get_parameter("max_duration_s").value)
        self.auto_trigger = bool(self.get_parameter("auto_trigger").value)
        self.report_path = str(self.get_parameter("report_path").value or "").strip()
        self.enable_real_control = bool(self.get_parameter("enable_real_control").value)

        self.explorer_cfg = ExplorerConfig(
            box_min_world=box_min,
            box_max_world=box_max,
            resolution_m=float(self.get_parameter("resolution_m").value),
            cruise_z_m=self.cruise_z_m,
            safe_clearance_m=float(self.get_parameter("safe_clearance_m").value),
            coverage_target_ratio=float(self.get_parameter("coverage_target_ratio").value),
        )
        self.explorer = NativeFrontierExplorer(self.explorer_cfg)
        self.coverage = ExplorationCoverageTracker(
            box_min_world=box_min,
            box_max_world=box_max,
            cell_size_m=0.5,
        )
        self.history = ExplorationHistory()

        # Runtime state
        self._start_wall_s = time.monotonic()
        self._triggered_wall_s: Optional[float] = None
        self._sim_time_s: Optional[float] = None
        self._latest_world_pose: Optional[Tuple[float, float, float]] = None
        self._motion_state: str = "UNKNOWN"
        self._motion_detail: str = ""
        self._motion_active_revision: int = 0
        self._path_revision: int = 0
        self._traj_seq: int = 0

        self._triggered: bool = False
        self._terminated: bool = False
        self._run_id: int = 0
        self._termination_reason: str = TerminationReason.NONE.value
        self._termination_detail: str = ""
        self._isolation_ok: bool = True
        self._isolation_reasons: List[str] = []

        self._active_plan: Optional[ExplorationPlan] = None
        self._plan_sent_wall_s: float = 0.0
        self._pending_exec_future = None
        self._pending_termination: Optional[Tuple[str, str]] = None
        self._handover_ascent_sent_s: float = 0.0
        self._handover_target_z: float = 2.15
        self._post_handover_descent_run_id: int = -1
        self._no_frontier_since_s: Optional[float] = None
        self._last_replan_wall_s: float = 0.0
        self._last_map_pub_wall_s: float = 0.0

        self._counts = {
            "odom": 0,
            "cloud_registered": 0,
            "sdf_map_local": 0,
            "bspline": 0,
            "pos_cmd": 0,
            "executed_paths": 0,
        }

        # Publishers & Services (100% compatible with Gateway / Web GCS / QGC / RViz2)
        self.status_pub = self.create_publisher(String, "/sky_sentinel/mode_a/status", 10)
        self.frontier_pub = self.create_publisher(Marker, "/planning_vis/frontier", 10)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.map_slice_pub = self.create_publisher(OccupancyGrid, "/sky_sentinel/exploration/occupancy_grid", map_qos)

        self.command_srv = self.create_service(
            ExplorationCommand,
            "/sky_sentinel/mode_a/command",
            self._command_cb,
        )
        self.exec_path_client = self.create_client(ExecutePath, "/sky_sentinel/motion/execute_path")
        self.motion_cmd_client = self.create_client(MotionCommand, "/sky_sentinel/motion/command")

        # Subscriptions
        self.create_subscription(Clock, "/clock", self._clock_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/Odometry", self._odom_cb, 20)
        self.create_subscription(PointCloud2, "/cloud_registered", self._cloud_cb, 5)
        self.create_subscription(MotionStatus, "/sky_sentinel/motion/status", self._motion_status_cb, 10)
        self.create_subscription(String, "/sky_sentinel/navigation/map_handover", self._map_handover_cb, 10)

        self.create_timer(0.5, self._tick, clock=RclClock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f"NativeExplorerNode ready: bounds=X[{box_min[0]},{box_max[0]}] Y[{box_min[1]},{box_max[1]}], "
            f"cruise_z={self.cruise_z_m}m, max_speed={self.max_speed_mps}m/s, clearance={self.explorer_cfg.safe_clearance_m}m"
        )

    def _elapsed_wall_s(self) -> float:
        return time.monotonic() - self._start_wall_s

    def _explore_elapsed_s(self) -> float:
        if self._triggered_wall_s is None:
            return 0.0
        return time.monotonic() - self._triggered_wall_s

    def _clock_cb(self, msg: Clock) -> None:
        self._sim_time_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def _odom_cb(self, msg: Odometry) -> None:
        self._counts["odom"] += 1
        p = msg.pose.pose.position
        wx = float(p.x) + self.origin_world[0]
        wy = float(p.y) + self.origin_world[1]
        wz = float(p.z) + self.origin_world[2]
        self._latest_world_pose = (wx, wy, wz)
        self.explorer.mark_robot_free(wx, wy)
        zone = self.coverage.update_robot_pose(wx, wy, wz)
        self.history.record_zone(self._elapsed_wall_s(), zone, (wx, wy, wz))

    def _cloud_cb(self, msg: PointCloud2) -> None:
        self._counts["cloud_registered"] += 1
        if self._latest_world_pose is None:
            return
        raw_pts = _parse_xyz_cloud(msg)
        if not raw_pts:
            return
        ox, oy, oz = self.origin_world
        world_pts = [(p[0] + ox, p[1] + oy, p[2] + oz) for p in raw_pts]
        self.explorer.update_scan(self._latest_world_pose, world_pts)
        # Update 2D coverage tracker (0.5m cells) for consistent GCS metrics
        self.coverage.update_observed_points(
            world_pts[::4],
            robot_world=self._latest_world_pose,
            max_ray_m=6.0,
        )

    def _motion_status_cb(self, msg: MotionStatus) -> None:
        self._motion_state = str(msg.motion_state or "UNKNOWN")
        self._motion_detail = str(msg.detail or "")
        self._motion_active_revision = int(msg.active_path_revision)

    def _map_handover_cb(self, msg: String) -> None:
        """Automatically descend into the certified planning layer after snapshot handover."""
        if not self._terminated or self._termination_reason not in (
            TerminationReason.COVERAGE_TARGET_REACHED.value,
            TerminationReason.NO_FRONTIER_IDLE.value,
        ):
            return
        if self._post_handover_descent_run_id == self._run_id:
            return
        if self._latest_world_pose is None or self._motion_state != "READY_HOVER":
            return
        if not self.exec_path_client.service_is_ready():
            return
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(payload, dict) or payload.get("state") != "SETTLING_ALTITUDE":
            return
        target_z = payload.get("recommended_hover_z_world")
        if target_z is None:
            return
        try:
            target_z_f = float(target_z)
        except (TypeError, ValueError):
            return
        if not math.isfinite(target_z_f):
            return

        rx, ry, rz = self._latest_world_pose
        self._post_handover_descent_run_id = self._run_id
        self._path_revision = max(self._path_revision, self._motion_active_revision) + 1
        req = ExecutePath.Request()
        req.goal_id = f"native_post_handover_descent_{self._run_id}_{self._path_revision}"
        req.path_revision = self._path_revision
        req.frame_id = "world"
        req.max_speed_mps = 0.40
        req.yaw_rate_radps = 0.60
        req.position_tolerance_m = 0.08
        req.yaw_tolerance_rad = 1.57
        req.settle_time_s = 0.30
        req.timeout_s = 12.0
        pose = Pose()
        pose.position.x = float(rx)
        pose.position.y = float(ry)
        pose.position.z = target_z_f
        pose.orientation.w = 1.0
        req.waypoints.append(pose)
        self._pending_exec_future = self.exec_path_client.call_async(req)
        self.get_logger().info(
            f"[NATIVE_EXPLORE] Post-handover descent z={rz:.2f}m -> {target_z_f:.2f}m into certified planning layer"
        )

    def _send_motion_cancel(self) -> None:
        if not self.motion_cmd_client.service_is_ready():
            return
        req = MotionCommand.Request()
        req.command = "CANCEL_PATH"
        self.motion_cmd_client.call_async(req)

    def _send_execute_path(self, plan: ExplorationPlan) -> None:
        if not self.exec_path_client.service_is_ready():
            self.get_logger().warn("ExecutePath service not ready yet; will retry.")
            return
        self._path_revision = max(self._path_revision, self._motion_active_revision) + 1
        self._traj_seq += 1

        req = ExecutePath.Request()
        req.goal_id = f"native_explore_{self._traj_seq}"
        req.path_revision = self._path_revision
        req.frame_id = "world"
        req.max_speed_mps = self.max_speed_mps
        req.yaw_rate_radps = 0.85
        req.position_tolerance_m = 0.55
        req.yaw_tolerance_rad = 0.65
        req.settle_time_s = 0.10
        req.timeout_s = max(35.0, plan.path_length_m / max(0.35, self.max_speed_mps * 0.35) + 25.0)

        for wx, wy, wz, yaw in plan.waypoints_world:
            pose = Pose()
            pose.position.x = float(wx)
            pose.position.y = float(wy)
            pose.position.z = float(wz)
            qx, qy, qz, qw = _yaw_to_quat(yaw)
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            req.waypoints.append(pose)

        self._active_plan = plan
        self._plan_sent_wall_s = time.monotonic()
        self._pending_exec_future = self.exec_path_client.call_async(req)
        self._counts["executed_paths"] += 1
        self._counts["bspline"] = self._counts["executed_paths"]

        if self._latest_world_pose is not None:
            sx, sy, sz = self._latest_world_pose
            ex, ey, ez = plan.target_world
            self.history.record_trajectory(
                TrajectoryRecord(
                    traj_id=self._traj_seq,
                    timestamp_s=self._elapsed_wall_s(),
                    start_cam=(sx - self.origin_world[0], sy - self.origin_world[1], sz - self.origin_world[2]),
                    end_cam=(ex - self.origin_world[0], ey - self.origin_world[1], ez - self.origin_world[2]),
                    start_world=(sx, sy, sz),
                    end_world=(ex, ey, ez),
                    start_zone=primary_tunnel_zone(sx, sy),
                    end_zone=primary_tunnel_zone(ex, ey),
                    num_ctrl_pts=len(plan.waypoints_world),
                    displacement_m=plan.path_length_m,
                )
            )
        self.get_logger().info(
            f"[NATIVE_EXPLORE] Dispatched rev={self._path_revision} -> target=({plan.target_world[0]:.2f}, "
            f"{plan.target_world[1]:.2f}, {plan.target_world[2]:.2f}), wps={len(plan.waypoints_world)}, "
            f"len={plan.path_length_m:.2f}m, cluster={plan.cluster_size}, score={plan.score:.2f}"
        )

    def _command_cb(
        self,
        request: ExplorationCommand.Request,
        response: ExplorationCommand.Response,
    ) -> ExplorationCommand.Response:
        raw_cmd = str(request.command or "").strip()
        polygon: Optional[List[Tuple[float, float]]] = None
        if raw_cmd.upper().startswith("START:"):
            cmd = "START"
            try:
                payload = json.loads(raw_cmd[6:])
                pts = payload.get("polygon") if isinstance(payload, dict) else None
                if isinstance(pts, list) and len(pts) >= 3:
                    polygon = [(float(p[0]), float(p[1])) for p in pts]
            except Exception as exc:
                self.get_logger().warn(f"Failed to parse custom exploration polygon: {exc}")
        else:
            cmd = raw_cmd.upper()

        if cmd == "START":
            if self._terminated:
                # Allow fresh re-run without restarting the whole simulation stack!
                self._reset_session()
            if self._triggered:
                response.accepted = False
                response.state = "RUNNING"
                response.message = "exploration already running"
                return response
            if self._latest_world_pose is None:
                response.accepted = False
                response.state = "WAITING_ODOM"
                response.message = "odometry not ready"
                return response
            if polygon:
                self.explorer.set_polygon_bounds(polygon)
                self.get_logger().info(f"Applied custom exploration polygon ({len(polygon)} vertices)")
            else:
                self.explorer.set_polygon_bounds(None)
            self._run_id += 1
            self._triggered = True
            self._triggered_wall_s = time.monotonic()
            self._no_frontier_since_s = None
            self.history.record_event(
                self._elapsed_wall_s(),
                "NATIVE_EXPLORATION_STARTED",
                f"Started native frontier exploration run={self._run_id} at world={self._latest_world_pose}",
            )
            self.status_pub.publish(String(data=json.dumps(self.build_report())))
            response.accepted = True
            response.state = "RUNNING"
            response.message = "native frontier exploration started"
            return response

        if cmd in ("CANCEL", "RELEASE"):
            self._terminate(
                "CANCELLED_BY_GCS" if cmd == "CANCEL" else TerminationReason.MANUAL_ABORT.value,
                f"Exploration stopped by {cmd}",
            )
            self._send_motion_cancel()
            response.accepted = True
            response.state = "TERMINATED"
            response.message = f"exploration stopped by {cmd}"
            return response

        response.accepted = False
        response.state = "RUNNING" if self._triggered and not self._terminated else "IDLE"
        response.message = f"unsupported exploration command: {raw_cmd}"
        return response

    def _reset_session(self) -> None:
        """Reset session flags to support starting a fresh exploration run."""
        self._terminated = False
        self._triggered = False
        self._termination_reason = TerminationReason.NONE.value
        self._termination_detail = ""
        self._active_plan = None
        self._pending_exec_future = None
        self._pending_termination = None
        self._handover_ascent_sent_s = 0.0
        self._no_frontier_since_s = None
        self.explorer.blacklist.clear()
        self.explorer._pose_history.clear()

    def _begin_handover_ascent(self, reason: str, detail: str) -> None:
        """Climb ~0.38 m into already-scanned upper free space before map handover.

        Mid-360 mounted atop the UAV has a -7 deg downward blind cone directly
        underneath the latest cruise pose, leaving UNKNOWN voxels ~0.6 m below
        the vehicle. A short vertical ascent places the hover pose well inside
        certified 3D free space (clearance > MIN_HANDOVER_CLEARANCE_M).
        """
        if self._pending_termination is not None or self._terminated:
            return
        if self._latest_world_pose is None or not self.exec_path_client.service_is_ready():
            self._send_motion_cancel()
            self._terminate(reason, detail)
            return
        rx, ry, rz = self._latest_world_pose
        # Climb high enough (up to 2.50 m inside the 3.5 m tunnel ceiling) so the
        # Mid-360's downward blind cone below the cruise plane clears MIN_HANDOVER_CLEARANCE_M.
        max_safe_z = min(2.55, float(self.explorer_cfg.box_max_world[2]) - 0.90)
        target_z = min(max(rz + 0.45, 2.45), max_safe_z)
        if rz >= target_z - 0.05:
            self._send_motion_cancel()
            self._terminate(reason, detail)
            return

        self._pending_termination = (reason, detail)
        self._handover_ascent_sent_s = time.monotonic()
        self._handover_target_z = target_z
        self._active_plan = None

        self._path_revision = max(self._path_revision, self._motion_active_revision) + 1
        req = ExecutePath.Request()
        req.goal_id = f"native_handover_ascent_{self._run_id}_{self._path_revision}"
        req.path_revision = self._path_revision
        req.frame_id = "world"
        req.max_speed_mps = 0.50
        req.yaw_rate_radps = 0.60
        req.position_tolerance_m = 0.18
        req.yaw_tolerance_rad = 1.57
        req.settle_time_s = 0.30
        req.timeout_s = 12.0
        pose = Pose()
        pose.position.x = float(rx)
        pose.position.y = float(ry)
        pose.position.z = float(target_z)
        pose.orientation.w = 1.0
        req.waypoints.append(pose)
        self._pending_exec_future = self.exec_path_client.call_async(req)
        self.get_logger().info(
            f"[NATIVE_EXPLORE] Pre-handover ascent z={rz:.2f}m -> {target_z:.2f}m before {reason}"
        )

    def _terminate(self, reason: str, detail: str) -> None:
        if self._terminated:
            return
        self._pending_termination = None
        self._terminated = True
        self._termination_reason = reason
        self._termination_detail = detail
        self._active_plan = None
        self.history.record_event(self._elapsed_wall_s(), f"TERMINATED:{reason}", detail)
        self.get_logger().warn(f"[NATIVE_EXPLORE] Terminated: {reason} ({detail})")
        self._write_report()

    def _publish_frontier_markers(self) -> None:
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "native_frontiers"
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.scale.x = self.explorer.res
        marker.scale.y = self.explorer.res
        marker.scale.z = 0.20
        marker.color = ColorRGBA(r=0.18, g=0.83, b=0.75, a=0.85)
        for cluster in self.explorer.last_frontiers:
            for ix, iy in cluster.cells:
                wx, wy = self.explorer.grid_to_world(ix, iy)
                marker.points.append(Point(x=wx, y=wy, z=self.cruise_z_m))
        self.frontier_pub.publish(marker)

    def _publish_occupancy_grid(self) -> None:
        """Publish live tri-state 2D occupancy grid for Web GCS & QGC visualization."""
        msg = OccupancyGrid()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(self.explorer.res)
        msg.info.width = int(self.explorer.width)
        msg.info.height = int(self.explorer.height)
        msg.info.origin.position.x = float(self.explorer.x_min)
        msg.info.origin.position.y = float(self.explorer.y_min)
        msg.info.origin.position.z = float(self.cruise_z_m)
        msg.info.origin.orientation.w = 1.0

        # Map UNKNOWN(-1) -> -1, FREE(0) -> 0, OCCUPIED(1) -> 100
        g = self.explorer.grid
        out = np.full(g.shape, -1, dtype=np.int8)
        out[g == FREE] = 0
        out[g == OCCUPIED] = 100
        msg.data = out.reshape(-1).tolist()
        self.map_slice_pub.publish(msg)

    def build_report(self) -> Dict[str, object]:
        cov_summary = self.coverage.summary(self._explore_elapsed_s() if self._triggered else self._elapsed_wall_s())
        grid_stats = self.explorer.coverage_stats()
        # Use grid_stats coverage_ratio if custom polygon is active, otherwise max of both
        if self.explorer.polygon_world is not None:
            cov_summary["coverage_ratio"] = grid_stats["coverage_ratio"]
            cov_summary["covered_area_m2"] = grid_stats["covered_area_m2"]
            cov_summary["total_box_area_m2"] = grid_stats["total_area_m2"]
        else:
            if grid_stats["coverage_ratio"] > cov_summary.get("coverage_ratio", 0.0):
                cov_summary["coverage_ratio"] = grid_stats["coverage_ratio"]
                cov_summary["covered_area_m2"] = grid_stats["covered_area_m2"]

        active_clusters = len(self.explorer.last_frontiers)
        active_cells = sum(c.size for c in self.explorer.last_frontiers)
        return {
            "backend": "native",
            "run_id": self._run_id,
            "enable_real_control": self.enable_real_control,
            "triggered": self._triggered,
            "terminated": self._terminated,
            "termination_reason": self._termination_reason,
            "termination_detail": self._termination_detail,
            "handover_pending": False,
            "sim_time_s": round(self._sim_time_s, 3) if self._sim_time_s is not None else None,
            "timestamp_wall_elapsed_s": round(self._explore_elapsed_s() if self._triggered else self._elapsed_wall_s(), 2),
            "latest_odom_world": [round(v, 3) for v in self._latest_world_pose] if self._latest_world_pose else None,
            "active_frontier_clusters": active_clusters,
            "active_frontier_cells": active_cells,
            "blacklist_count": len(self.explorer.blacklist),
            "current_goal_world": [round(v, 3) for v in self._active_plan.target_world] if self._active_plan else None,
            "custom_polygon_active": self.explorer.polygon_world is not None,
            "motion_state": self._motion_state,
            "counts": dict(self._counts),
            "coverage": cov_summary,
            "grid_stats": grid_stats,
            "isolation_audit": {
                "ok": self._isolation_ok,
                "reasons": list(self._isolation_reasons),
                "enable_real_control": self.enable_real_control,
            },
            "history": self.history.to_dict(),
        }

    def _write_report(self) -> None:
        if not self.report_path:
            return
        try:
            out = Path(self.report_path)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(self.build_report(), indent=2), encoding="utf-8")
        except OSError as exc:
            self.get_logger().warn(f"Failed writing exploration report: {exc}")

    def _tick(self) -> None:
        now = time.monotonic()

        # Periodically publish live 2D occupancy grid & frontier markers (1 Hz)
        if now - self._last_map_pub_wall_s >= 1.0:
            self._last_map_pub_wall_s = now
            self._publish_occupancy_grid()
            self._publish_frontier_markers()

        # Check isolation (ensure real control remains false)
        self._isolation_ok = not self.enable_real_control
        self._isolation_reasons = [] if self._isolation_ok else ["enable_real_control_must_be_false"]

        # Auto-trigger if requested
        if self.auto_trigger and not self._triggered and not self._terminated:
            if self._latest_world_pose is not None and self._motion_state == "READY_HOVER":
                self._triggered = True
                self._triggered_wall_s = now

        # Check async ExecutePath response
        if self._pending_exec_future is not None and self._pending_exec_future.done():
            fut = self._pending_exec_future
            self._pending_exec_future = None
            try:
                res = fut.result()
                if res is not None and not res.accepted:
                    self.get_logger().warn(f"ExecutePath rejected: {res.message}")
                    if self._active_plan is not None:
                        tx, ty, _ = self._active_plan.target_world
                        self.explorer.add_blacklist(tx, ty, now, reason=f"exec_rejected:{res.message}")
                        self._active_plan = None
            except Exception as exc:
                self.get_logger().warn(f"ExecutePath call failed: {exc}")
                self._active_plan = None

        if self._triggered and not self._terminated and self._latest_world_pose is not None:
            # 1. Motion safety abort check
            if self._motion_state in ("ABORTED", "LANDED"):
                self._terminate(
                    TerminationReason.SAFETY_VIOLATION.value,
                    f"Motion stopped unexpectedly (state={self._motion_state}, detail={self._motion_detail})",
                )
            elif self._pending_termination is not None:
                elapsed_ascent = now - self._handover_ascent_sent_s
                rz = self._latest_world_pose[2]
                settled = (
                    self._motion_state == "READY_HOVER"
                    and abs(rz - self._handover_target_z) <= 0.20
                )
                if settled or elapsed_ascent >= 20.0:
                    reason, detail = self._pending_termination
                    self._terminate(reason, detail)
            else:
                # 2. Optional max duration check (disabled when <= 0)
                if self.max_duration_s > 0.0 and self._explore_elapsed_s() >= self.max_duration_s:
                    self._send_motion_cancel()
                    self._terminate(
                        TerminationReason.MAX_DURATION_REACHED.value,
                        f"Reached max_duration_s={self.max_duration_s:.1f}s",
                    )
                # 3. Coverage target reached check
                elif self.explorer.coverage_ratio() >= self.explorer_cfg.coverage_target_ratio:
                    self._begin_handover_ascent(
                        TerminationReason.COVERAGE_TARGET_REACHED.value,
                        f"Coverage reached {self.explorer.coverage_ratio() * 100.0:.1f}%",
                    )
                else:
                    self._step_exploration(now)

        # Publish status at 2 Hz and persist report
        report = self.build_report()
        self.status_pub.publish(String(data=json.dumps(report)))
        if self._triggered:
            self._write_report()

    def _step_exploration(self, now: float) -> None:
        """Core loop-free frontier selection and in-flight safety monitor."""
        assert self._latest_world_pose is not None
        rx, ry, _rz = self._latest_world_pose

        # Anti-loop circling watchdog
        if self.explorer.record_progress(now, self._latest_world_pose):
            self.get_logger().warn(
                f"[NATIVE_EXPLORE] Anti-loop watchdog triggered near ({rx:.2f}, {ry:.2f}); "
                "blacklisting local area and forcing escape replan."
            )
            self._active_plan = None

        # Check active goal progress
        need_replan = self._active_plan is None
        if self._active_plan is not None:
            tx, ty, _tz = self._active_plan.target_world
            dist_to_goal = math.hypot(tx - rx, ty - ry)
            goal_age = now - self._plan_sent_wall_s
            dynamic_timeout_s = max(
                self.explorer_cfg.goal_timeout_s,
                self._active_plan.path_length_m / max(0.35, self.max_speed_mps * 0.35) + 25.0,
            )

            if dist_to_goal <= self.explorer_cfg.goal_reach_tolerance_m:
                # Reached viewpoint -> blacklist it so we never revisit/loop here
                self.explorer.add_blacklist(tx, ty, now, reason="visited", radius_m=1.6)
                self._active_plan = None
                need_replan = True
            elif goal_age >= 1.5 and dist_to_goal <= 2.2 and self.explorer.is_area_explored(tx, ty, radius_m=1.5):
                # Frontier already cleared in-flight by LiDAR -> advance immediately without stopping
                self.explorer.add_blacklist(tx, ty, now, reason="cleared_in_flight", radius_m=1.6)
                self._active_plan = None
                need_replan = True
            elif goal_age > 2.5 and self._motion_state == "READY_HOVER":
                # Motion finished trajectory early or settled near target
                self.explorer.add_blacklist(tx, ty, now, reason="motion_settled", radius_m=1.6)
                self._active_plan = None
                need_replan = True
            elif goal_age >= dynamic_timeout_s:
                self.get_logger().warn(f"[NATIVE_EXPLORE] Goal ({tx:.2f}, {ty:.2f}) timed out after {goal_age:.1f}s; blacklisting.")
                self.explorer.add_blacklist(tx, ty, now, reason="goal_timeout", radius_m=2.0)
                self._active_plan = None
                need_replan = True
            elif goal_age >= 1.5 and not self.explorer.path_remains_safe(self._active_plan.waypoints_world):
                self.get_logger().warn("[NATIVE_EXPLORE] Active path blocked by newly observed obstacle; replanning.")
                self._active_plan = None
                need_replan = True

        if not need_replan or (now - self._last_replan_wall_s) < 0.8:
            return

        self._last_replan_wall_s = now
        plan = self.explorer.select_next_goal(self._latest_world_pose, now)
        if plan is not None:
            self._no_frontier_since_s = None
            self._send_execute_path(plan)
            return

        # No reachable un-blacklisted frontier found
        if self._no_frontier_since_s is None:
            self._no_frontier_since_s = now
            self.get_logger().info("[NATIVE_EXPLORE] No reachable frontier found; waiting to confirm completion.")
        elif (now - self._no_frontier_since_s) >= self.no_frontier_idle_s:
            self._begin_handover_ascent(
                TerminationReason.NO_FRONTIER_IDLE.value,
                f"All reachable frontiers explored (coverage={self.explorer.coverage_ratio() * 100.0:.1f}%, "
                f"blacklisted={len(self.explorer.blacklist)})",
            )


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = NativeExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._write_report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
