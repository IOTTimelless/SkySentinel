"""ROS 2 Mode A exploration supervisor: history recording, coverage evaluation, termination & isolation."""
from __future__ import annotations

import json
import math
from pathlib import Path
import signal
import time
from typing import Dict, List, Optional, Tuple

from bspline.msg import Bspline
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from sky_sentinel_msgs.msg import MotionStatus
from sky_sentinel_msgs.srv import ExplorationCommand, MotionCommand
from visualization_msgs.msg import Marker

from sky_sentinel_exploration.core.control_isolation import (
    FORBIDDEN_PX4_CONTROL_TOPICS,
    audit_control_isolation,
)
from sky_sentinel_exploration.core.termination_policy import (
    ExplorationHistory,
    TerminationConfig,
    TerminationEvaluator,
    TerminationReason,
    TrajectoryRecord,
)
from sky_sentinel_exploration.core.tunnel_zones import (
    ExplorationCoverageTracker,
    WorldAnchor,
    primary_tunnel_zone,
)


HANDOVER_REASONS = {TerminationReason.COVERAGE_TARGET_REACHED, TerminationReason.NO_FRONTIER_IDLE}


class ModeAExplorationSupervisor(Node):
    """Supervises reused Underlay Mode A FUEL stack without issuing PX4 control commands."""

    def __init__(self) -> None:
        super().__init__("mode_a_exploration_supervisor")

        self.declare_parameter("enable_real_control", False)
        self.declare_parameter("auto_trigger", True)
        self.declare_parameter("trigger_delay_s", 3.0)
        self.declare_parameter("retrigger_interval_s", 0.0)
        self.declare_parameter("origin_x", 4.0)
        self.declare_parameter("origin_y", 14.0)
        self.declare_parameter("origin_z", 0.055)
        self.declare_parameter("origin_yaw", 0.0)
        self.declare_parameter("box_min_world_x", 1.0)
        self.declare_parameter("box_min_world_y", 3.0)
        self.declare_parameter("box_min_world_z", 0.2)
        self.declare_parameter("box_max_world_x", 38.0)
        self.declare_parameter("box_max_world_y", 25.0)
        self.declare_parameter("box_max_world_z", 3.5)
        self.declare_parameter("max_duration_s", 120.0)
        self.declare_parameter("no_frontier_idle_s", 18.0)
        self.declare_parameter("planning_stall_s", 30.0)
        self.declare_parameter("coverage_target_ratio", 0.85)
        self.declare_parameter("min_exploration_s_before_idle_stop", 12.0)
        self.declare_parameter("report_path", "")
        self.declare_parameter("shutdown_on_terminate", False)
        self.declare_parameter("wait_for_map_handover", False)

        self.enable_real_control = bool(self.get_parameter("enable_real_control").value)
        self.auto_trigger = bool(self.get_parameter("auto_trigger").value)
        self.trigger_delay_s = float(self.get_parameter("trigger_delay_s").value)
        self.retrigger_interval_s = float(self.get_parameter("retrigger_interval_s").value)
        self.report_path = str(self.get_parameter("report_path").value or "").strip()
        self.shutdown_on_terminate = bool(self.get_parameter("shutdown_on_terminate").value)
        self.wait_for_map_handover = self.get_parameter("wait_for_map_handover").value
        self._handover_deadline = None
        self._release_future = None

        self.anchor = WorldAnchor(
            origin_x=float(self.get_parameter("origin_x").value),
            origin_y=float(self.get_parameter("origin_y").value),
            origin_z=float(self.get_parameter("origin_z").value),
            yaw_rad=float(self.get_parameter("origin_yaw").value),
        )
        self.coverage = ExplorationCoverageTracker(
            cell_size_m=0.5,
            voxel_size_m=0.25,
            box_min_world=(
                float(self.get_parameter("box_min_world_x").value),
                float(self.get_parameter("box_min_world_y").value),
                float(self.get_parameter("box_min_world_z").value),
            ),
            box_max_world=(
                float(self.get_parameter("box_max_world_x").value),
                float(self.get_parameter("box_max_world_y").value),
                float(self.get_parameter("box_max_world_z").value),
            ),
        )
        self.history = ExplorationHistory()
        self.termination = TerminationEvaluator(
            TerminationConfig(
                max_duration_s=float(self.get_parameter("max_duration_s").value),
                no_frontier_idle_s=float(self.get_parameter("no_frontier_idle_s").value),
                planning_stall_s=float(self.get_parameter("planning_stall_s").value),
                coverage_target_ratio=float(self.get_parameter("coverage_target_ratio").value),
                min_exploration_s_before_idle_stop=float(
                    self.get_parameter("min_exploration_s_before_idle_stop").value
                ),
            )
        )

        self._wall_start = time.monotonic()
        self._sim_time_s: Optional[float] = None
        self._first_data_wall_s: Optional[float] = None
        self._triggered: bool = False
        self._last_trigger_wall_s: float = 0.0
        self._terminated: bool = False
        self._terminal_report_sent = False
        self.exit_requested = False
        self._cancelled = False

        self._latest_odom_cam: Optional[Tuple[float, float, float]] = None
        self._latest_odom_world: Optional[Tuple[float, float, float]] = None
        self._odom_count: int = 0
        self._cloud_count: int = 0
        self._sdf_map_count: int = 0
        self._pos_cmd_count: int = 0
        self._bspline_count: int = 0
        self._frontier_clusters: Dict[int, int] = {}
        self._last_pos_cmd_speed: float = 0.0
        self._last_pos_cmd_flag: int = 0
        self._last_isolation: Optional[Dict[str, object]] = None
        self._last_cloud_ingest_wall: float = 0.0
        self._motion_state: str = ""
        self._motion_message: str = ""

        # Publishers: ONLY trigger goal for FUEL waypoint_generator and status JSON.
        # NEVER publishes to /fmu/in/*.
        self.trigger_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        self.status_pub = self.create_publisher(String, "/sky_sentinel/mode_a/status", 10)
        self.command_srv = self.create_service(ExplorationCommand, "/sky_sentinel/mode_a/command", self._command_cb)

        if self.wait_for_map_handover:
            self._motion_client = self.create_client(MotionCommand, "/sky_sentinel/motion/command")

        # Subscriptions to existing Mode A / FAST-LIO2 topics.
        self.create_subscription(Clock, "/clock", self._clock_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/Odometry", self._odom_cb, 20)
        self.create_subscription(PointCloud2, "/cloud_registered", self._cloud_cb, 5)
        self.create_subscription(PointCloud2, "/sdf_map/occupancy_local", self._sdf_map_cb, 5)
        self.create_subscription(Bspline, "/planning/bspline", self._bspline_cb, 10)
        self.create_subscription(PositionCommand, "/planning/pos_cmd", self._pos_cmd_cb, 20)
        self.create_subscription(Marker, "/planning_vis/frontier", self._frontier_cb, 50)
        self.create_subscription(MotionStatus, "/sky_sentinel/motion/status", self._motion_status_cb, 10)

        self.create_timer(1.0, self._tick)
        self.get_logger().info(
            "ModeAExplorationSupervisor started (enable_real_control=%s, auto_trigger=%s)"
            % (self.enable_real_control, self.auto_trigger)
        )

    def _elapsed_wall_s(self) -> float:
        return time.monotonic() - self._wall_start

    def _clock_cb(self, msg: Clock) -> None:
        self._sim_time_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def _odom_cb(self, msg: Odometry) -> None:
        self._odom_count += 1
        p = msg.pose.pose.position
        self._latest_odom_cam = (float(p.x), float(p.y), float(p.z))
        wx, wy, wz = self.anchor.camera_init_to_world(p.x, p.y, p.z)
        self._latest_odom_world = (wx, wy, wz)
        zone = self.coverage.update_robot_pose(wx, wy, wz)
        self.history.record_zone(self._elapsed_wall_s(), zone, (wx, wy, wz))
        if self._first_data_wall_s is None and self._cloud_count > 0:
            self._first_data_wall_s = time.monotonic()

    def _cloud_cb(self, msg: PointCloud2) -> None:
        self._cloud_count += 1
        if self._first_data_wall_s is None and self._odom_count > 0:
            self._first_data_wall_s = time.monotonic()
        # Downsample cloud ingestion rate to ~2 Hz to keep supervisor CPU overhead minimal.
        now = time.monotonic()
        if now - self._last_cloud_ingest_wall < 0.5:
            return
        self._last_cloud_ingest_wall = now
        pts_world: List[Tuple[float, float, float]] = []
        idx = 0
        for pt in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            idx += 1
            if idx % 4 != 0:
                continue
            pts_world.append(self.anchor.camera_init_to_world(float(pt[0]), float(pt[1]), float(pt[2])))
        if pts_world:
            self.coverage.update_observed_points(pts_world, robot_world=self._latest_odom_world)

    def _sdf_map_cb(self, msg: PointCloud2) -> None:
        self._sdf_map_count += 1
        pts_world: List[Tuple[float, float, float]] = []
        idx = 0
        for pt in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            idx += 1
            if idx % 3 != 0:
                continue
            pts_world.append(self.anchor.camera_init_to_world(float(pt[0]), float(pt[1]), float(pt[2])))
        if pts_world:
            self.coverage.update_observed_points(pts_world, robot_world=None)

    def _frontier_cb(self, msg: Marker) -> None:
        if msg.ns != "frontier":
            return
        n_pts = len(msg.points)
        if msg.action == Marker.DELETE or n_pts == 0:
            self._frontier_clusters.pop(int(msg.id), None)
        else:
            self._frontier_clusters[int(msg.id)] = n_pts
        active = len(self._frontier_clusters)
        total_cells = sum(self._frontier_clusters.values())
        self.termination.notify_frontiers(active)
        self.history.record_frontier_count(self._elapsed_wall_s(), active, total_cells)

    def _bspline_cb(self, msg: Bspline) -> None:
        self._bspline_count += 1
        if not msg.pos_pts:
            return
        p0 = msg.pos_pts[0]
        p1 = msg.pos_pts[-1]
        start_cam = (float(p0.x), float(p0.y), float(p0.z))
        end_cam = (float(p1.x), float(p1.y), float(p1.z))
        start_world = self.anchor.camera_init_to_world(*start_cam)
        end_world = self.anchor.camera_init_to_world(*end_cam)
        disp = math.sqrt(
            (end_cam[0] - start_cam[0]) ** 2
            + (end_cam[1] - start_cam[1]) ** 2
            + (end_cam[2] - start_cam[2]) ** 2
        )
        now_s = self._elapsed_wall_s()
        rec = TrajectoryRecord(
            traj_id=int(msg.traj_id),
            timestamp_s=now_s,
            start_cam=start_cam,
            end_cam=end_cam,
            start_world=start_world,
            end_world=end_world,
            start_zone=primary_tunnel_zone(start_world[0], start_world[1]),
            end_zone=primary_tunnel_zone(end_world[0], end_world[1]),
            num_ctrl_pts=len(msg.pos_pts),
            displacement_m=disp,
        )
        self.history.record_trajectory(rec)
        self.termination.notify_trajectory(now_s, displacement_m=disp)
        self.get_logger().info(
            "FUEL B-spline #%d: %s -> %s (disp=%.2fm, pts=%d, world_end=(%.2f,%.2f,%.2f))"
            % (
                rec.traj_id,
                rec.start_zone,
                rec.end_zone,
                rec.displacement_m,
                rec.num_ctrl_pts,
                end_world[0],
                end_world[1],
                end_world[2],
            )
        )

    def _pos_cmd_cb(self, msg: PositionCommand) -> None:
        self._pos_cmd_count += 1
        vx, vy, vz = float(msg.velocity.x), float(msg.velocity.y), float(msg.velocity.z)
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        self._last_pos_cmd_speed = speed
        self._last_pos_cmd_flag = int(msg.trajectory_flag)
        self.termination.notify_command_speed(self._elapsed_wall_s(), speed)

    def _motion_status_cb(self, msg: MotionStatus) -> None:
        self._motion_state = str(msg.motion_state or "").strip().upper()
        self._motion_message = str(msg.detail or "").strip()

    def _run_isolation_audit(self) -> Tuple[bool, str]:
        px4_counts: Dict[str, int] = {}
        px4_nodes: Dict[str, List[str]] = {}
        for topic in FORBIDDEN_PX4_CONTROL_TOPICS:
            infos = self.get_publishers_info_by_topic(topic)
            px4_counts[topic] = len(infos)
            px4_nodes[topic] = [str(info.node_name).lstrip("/") for info in infos]
        active_nodes = [name for name, _ns in self.get_node_names_and_namespaces()]
        res = audit_control_isolation(
            enable_real_control=self.enable_real_control,
            px4_topic_pub_counts=px4_counts,
            active_node_names=active_nodes,
            px4_topic_pub_nodes=px4_nodes,
        )
        self._last_isolation = res.to_dict()
        return (res.ok, "; ".join(res.reasons))

    def _send_trigger(self) -> None:
        if self._latest_odom_cam is None:
            return
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = "camera_init"
        goal.pose.position.x = self._latest_odom_cam[0]
        goal.pose.position.y = self._latest_odom_cam[1]
        goal.pose.position.z = self._latest_odom_cam[2]
        goal.pose.orientation.w = 1.0
        self.trigger_pub.publish(goal)
        self._last_trigger_wall_s = time.monotonic()
        if not self._triggered:
            self._triggered = True
            self.termination.start(self._elapsed_wall_s())
            self.history.record_event(
                self._elapsed_wall_s(),
                "FUEL_TRIGGERED",
                f"Published /move_base_simple/goal at camera_init={self._latest_odom_cam}",
            )
            self.get_logger().info("Published Mode A exploration trigger on /move_base_simple/goal")

    def _command_cb(self, request, response):
        command = str(request.command).strip().upper()
        if command == 'START':
            if self._terminated:
                response.accepted = False; response.state = 'TERMINATED'; response.message = 'exploration_already_terminated'; return response
            if self._triggered:
                response.state = 'EXPLORING'
                response.message = 'exploration_already_started'
                return response
            isolation_ok, detail = self._run_isolation_audit()
            if not isolation_ok:
                response.state = 'BLOCKED'
                response.message = detail
                return response
            if self._latest_odom_cam is None:
                response.accepted = False; response.state = 'WAITING_FOR_ODOMETRY'; response.message = 'no_odometry_feedback'; return response
            self.auto_trigger = False
            self._send_trigger()
            response.accepted = True; response.state = 'EXPLORING'; response.message = 'exploration_triggered'; return response
        if command == "RELEASE":
            if (not self._handover_pending() or time.monotonic() >= self._handover_deadline
                    or self._release_future is not None):
                response.message = "no pending map handover"
                return response
            if not self._motion_client.service_is_ready():
                response.message = "Motion command service unavailable"
                return response
            release = MotionCommand.Request(command="DISABLE_EXTERNAL_TRAJ", reason="map handover")
            self._release_future = self._motion_client.call_async(release)
            response.accepted = True
            response.state = "RELEASING"
            response.message = "Motion hold requested"
            return response
        if command in ('CANCEL', 'STOP'):
            self._terminated = True
            self._cancelled = True
            self.history.record_event(self._elapsed_wall_s(), 'CANCELLED_BY_GCS', 'exploration command')
            response.accepted = True; response.state = 'CANCELLED'; response.message = 'exploration_cancel_requested'; return response
        response.accepted = False; response.state = 'IDLE' if not self._triggered else 'EXPLORING'; response.message = f'unsupported_command:{command}'; return response

    def _handover_pending(self):
        return self._handover_deadline is not None and not self._cancelled

    def _can_exit(self, now):
        if not self._handover_pending() or now >= self._handover_deadline:
            return True
        if self._release_future is None or not self._release_future.done():
            return False
        try:
            result = self._release_future.result()
        except Exception as exc:
            self.get_logger().error(f"Motion hold failed: {exc}")
            self._release_future = None
            return False
        return result is not None and result.accepted

    def build_report(self) -> Dict[str, object]:
        elapsed = self._elapsed_wall_s()
        cov = self.coverage.summary(elapsed)
        return {
            "timestamp_wall_elapsed_s": round(elapsed, 3),
            "sim_time_s": round(self._sim_time_s, 3) if self._sim_time_s is not None else None,
            "enable_real_control": self.enable_real_control,
            "triggered": self._triggered,
            "terminated": self._terminated,
            "handover_pending": self._handover_pending(),
            "termination_reason": "CANCELLED_BY_GCS" if self._cancelled else self.termination.reason.value,
            "termination_detail": self.termination.detail,
            "counts": {
                "odom": self._odom_count,
                "cloud_registered": self._cloud_count,
                "sdf_map_local": self._sdf_map_count,
                "bspline": self._bspline_count,
                "pos_cmd": self._pos_cmd_count,
            },
            "active_frontier_clusters": len(self._frontier_clusters),
            "active_frontier_cells": sum(self._frontier_clusters.values()),
            "last_pos_cmd_speed_mps": round(self._last_pos_cmd_speed, 3),
            "last_pos_cmd_flag": self._last_pos_cmd_flag,
            "latest_odom_world": (
                [round(v, 3) for v in self._latest_odom_world]
                if self._latest_odom_world is not None
                else None
            ),
            "isolation_audit": self._last_isolation,
            "coverage": cov,
            "history": self.history.to_dict(),
        }

    def write_report(self) -> None:
        if not self.report_path:
            return
        path = Path(self.report_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.build_report(), indent=2, ensure_ascii=False))

    def _tick(self) -> None:
        iso_ok, iso_detail = self._run_isolation_audit()
        now_wall = time.monotonic()

        if (
            self.auto_trigger
            and not self._triggered
            and iso_ok
            and self._first_data_wall_s is not None
            and (now_wall - self._first_data_wall_s) >= self.trigger_delay_s
        ):
            self._send_trigger()
        elif (
            self.auto_trigger
            and self._triggered
            and not self._terminated
            and self.retrigger_interval_s > 0.0
            and self._bspline_count == 0
            and (now_wall - self._last_trigger_wall_s) >= self.retrigger_interval_s
        ):
            self._send_trigger()

        safety_ok = iso_ok
        safety_detail = iso_detail
        if safety_ok and self._triggered and not self._terminated and self._motion_state in ("ABORTED", "LANDED"):
            safety_ok = False
            safety_detail = f"motion_state={self._motion_state}" + (
                f" ({self._motion_message})" if self._motion_message else ""
            )

        cov_summary = self.coverage.summary(self._elapsed_wall_s())
        terminated, reason, detail = self.termination.evaluate(
            now_s=self._elapsed_wall_s(),
            coverage_ratio=float(cov_summary["coverage_ratio"]),
            safety_ok=safety_ok,
            safety_detail=safety_detail,
        )
        if terminated and not self._terminated:
            self._terminated = True
            if self.wait_for_map_handover and reason in HANDOVER_REASONS:
                self._handover_deadline = now_wall + 35.0
            self.history.record_event(self._elapsed_wall_s(), f"TERMINATED:{reason.value}", detail)
            self.get_logger().info(f"Mode A exploration terminated: {reason.value} ({detail})")

        report = self.build_report()
        status_msg = String()
        status_msg.data = json.dumps(report, ensure_ascii=False)
        self.status_pub.publish(status_msg)
        self.write_report()

        if (self._terminated and self.shutdown_on_terminate and self._terminal_report_sent
                and self._can_exit(now_wall)):
            self.get_logger().info("Shutting down supervisor after report flush.")
            self.exit_requested = True
        self._terminal_report_sent = self._terminated


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = ModeAExplorationSupervisor()
    try:
        while rclpy.ok() and not node.exit_requested:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        prev_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
        prev_sigterm = signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            node.write_report()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        finally:
            signal.signal(signal.SIGINT, prev_sigint)
            signal.signal(signal.SIGTERM, prev_sigterm)


if __name__ == "__main__":
    main()
