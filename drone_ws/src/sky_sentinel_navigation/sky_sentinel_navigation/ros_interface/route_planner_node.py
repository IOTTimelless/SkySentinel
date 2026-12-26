"""Serve certified routes from a configured or freshly explored map."""
import base64
import json
import math
import time
import zlib
from subprocess import CalledProcessError
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sky_sentinel_mapping.core.snapshot import verify_snapshot_metadata
from sky_sentinel_mapping.core.volume import HEIGHTS, RADIUS, STEP, Volume
from sky_sentinel_mapping.ros_interface.occupancy_grid_adapter import layers_to_occupancy_grids
from sky_sentinel_msgs.msg import MotionStatus, NavigationMapSlice
from sky_sentinel_msgs.srv import ExplorationCommand, PlanRoute
from sky_sentinel_navigation.application.mission_navigator import MissionNavigator

MOTION_STATUS = "/sky_sentinel/motion/status"
MODE_A_TRAJECTORY = "/planning/pos_cmd"
SNAPSHOT_SERVICE = "/sky_sentinel/mapping/save_snapshot"
SUCCESSFUL_EXPLORATION = {"COVERAGE_TARGET_REACHED", "NO_FRONTIER_IDLE"}
MIN_HANDOVER_CLEARANCE_M = 0.12
# Require extra clearance before requesting RELEASE so braking drift does not drop below MIN_HANDOVER_CLEARANCE_M.
MIN_PROBE_CLEARANCE_M = 0.25


class RoutePlannerNode(Node):
    def __init__(self):
        super().__init__("sky_sentinel_route_planner")
        self.declare_parameter("map_bt_path", "")
        self.declare_parameter("use_exploration_snapshot", False)
        self.declare_parameter("slice_height_m", 2.0)
        self.declare_parameter("expected_origin_xyz", [4.0, 14.0, 0.055])
        path = str(self.get_parameter("map_bt_path").value).strip()
        self.exploration_snapshot = self.get_parameter("use_exploration_snapshot").value
        self.default_slice_height_m = float(self.get_parameter("slice_height_m").value)
        raw_origin = self.get_parameter("expected_origin_xyz").value
        self.expected_origin_xyz = tuple(float(v) for v in raw_origin)
        if len(self.expected_origin_xyz) != 3:
            raise ValueError("expected_origin_xyz must contain exactly 3 floats")
        if self.exploration_snapshot == bool(path):
            raise ValueError("set exactly one of map_bt_path and use_exploration_snapshot")
        self.navigator = None
        self.map_slice = None
        self.map_layers_payload = None
        self.handover_status = {"state": "WAITING_FOR_EXPLORATION", "reason": ""}
        self.handover_run_id = None
        self.handover_deadline = None
        self.next_probe_time = 0.0
        self.capture_retries = 0
        self.snapshot_request = None
        self.release_request = None
        self.motion_sample = None
        self.create_service(PlanRoute, "/sky_sentinel/navigation/plan_route", self.plan)
        self.map_pub = self.create_publisher(
            NavigationMapSlice, "/sky_sentinel/navigation/map_slice", 1
        )
        layers_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_layers_pub = self.create_publisher(
            String, "/sky_sentinel/navigation/map_layers", layers_qos
        )
        self.create_timer(1.0, self.publish_map_slice)
        if self.exploration_snapshot:
            self.handover_pub = self.create_publisher(
                String, "/sky_sentinel/navigation/map_handover", 10
            )
            self.snapshot_client = self.create_client(Trigger, SNAPSHOT_SERVICE)
            self.exploration_client = self.create_client(ExplorationCommand, "/sky_sentinel/mode_a/command")
            self.create_subscription(MotionStatus, MOTION_STATUS, self.on_motion, 10)
            self.create_subscription(String, "/sky_sentinel/mode_a/status", self.on_exploration, 10)
            self.create_timer(0.2, self.advance_handover, clock=Clock(clock_type=ClockType.STEADY_TIME))
        else:
            if not Path(path).is_file():
                raise ValueError("map_bt_path must point to a readable OctoMap .bt snapshot")
            self.bind_map(MissionNavigator(Path(path)))

    def update_map_views(self, vol, origin_world):
        """Publish OccupancyGrid slice and tri-state layer views without binding a planner."""
        def _cam_to_world(pt):
            return (
                float(pt[0]) + float(origin_world[0]),
                float(pt[1]) + float(origin_world[1]),
                float(pt[2]) + float(origin_world[2]),
            )

        # Default slice matches the active flight layer (nearest certified HEIGHT).
        height = min(HEIGHTS, key=lambda h: abs(h - self.default_slice_height_m))
        grid = next(layers_to_occupancy_grids(vol, heights=(height,)))
        position = grid.info.origin.position
        position.x, position.y, position.z = _cam_to_world((position.x, position.y, height))
        grid.header.frame_id = "world"
        self.map_slice = NavigationMapSlice(map_version=vol.version_id, grid=grid)

        # Publish all certified height layers compressed with zlib+base64 so the GCS
        # renders the exact tri-state (UNKNOWN / FREE / OCCUPIED) safety semantics
        # at the user's target altitude without altering NavigationMapSlice.msg.
        layers = []
        for z_cam, values, res, origin_xy, _frame in vol.slice_arrays(
            edge_margin=STEP / 2, heights=HEIGHTS
        ):
            wx, wy, wz = _cam_to_world((origin_xy[0], origin_xy[1], z_cam))
            compressed = base64.b64encode(zlib.compress(values.tobytes(), level=6)).decode("ascii")
            layers.append({
                "z_cam": float(z_cam),
                "z_world": round(float(wz), 4),
                "data_b64": compressed,
                "free_cells": int(np.sum(values == 0)),
                "occupied_cells": int(np.sum(values == 100)),
                "unknown_cells": int(np.sum(values == -1)),
            })
        nz, ny, nx = vol.cells.shape
        x0, y0, z0 = _cam_to_world(tuple(float(v) for v in vol.origin))
        x1, y1, z1 = _cam_to_world((
            float(vol.origin[0]) + nx * float(vol.res),
            float(vol.origin[1]) + ny * float(vol.res),
            float(vol.origin[2]) + nz * float(vol.res),
        ))
        self.map_layers_payload = json.dumps({
            "map_version": vol.version_id,
            "frame_id": "world",
            "resolution": float(vol.res),
            "width": int(nx),
            "height": int(ny),
            "origin_world": [round(x0, 4), round(y0, 4), round(z0, 4)],
            "world_anchor": [round(float(v), 4) for v in origin_world],
            "bounds_world": {
                "x_min": round(x0, 4), "x_max": round(x1, 4),
                "y_min": round(y0, 4), "y_max": round(y1, 4),
                "z_min_slice": round(_cam_to_world((0, 0, HEIGHTS[0]))[2], 4),
                "z_max_slice": round(_cam_to_world((0, 0, HEIGHTS[-1]))[2], 4),
            },
            "robot_radius_m": float(RADIUS),
            "default_z_world": round(_cam_to_world((0, 0, height))[2], 4),
            "encoding": "zlib+base64:int8",
            "layers": layers,
        }, ensure_ascii=False)
        self.map_layers_pub.publish(String(data=self.map_layers_payload))

    def bind_map(self, navigator):
        self.update_map_views(navigator.volume, navigator.origin)
        self.navigator = navigator

    def publish_map_slice(self):
        if self.map_slice is not None:
            self.map_slice.grid.header.stamp = self.get_clock().now().to_msg()
            self.map_pub.publish(self.map_slice)
        if self.map_layers_payload is not None:
            self.map_layers_pub.publish(String(data=self.map_layers_payload))

    def set_handover_status(self, state, reason):
        if state != self.handover_status["state"]:
            self.get_logger().info(f"Map handover {state}: {reason}")
        self.handover_status.update(state=state, reason=reason)

    def on_motion(self, msg):
        self.motion_sample = (time.monotonic(), msg)

    def _reset_handover_for_new_run(self, prev_state, run_id):
        if self.snapshot_request is not None:
            self.snapshot_client.remove_pending_request(self.snapshot_request)
            self.snapshot_request = None
        if self.release_request is not None:
            self.exploration_client.remove_pending_request(self.release_request)
            self.release_request = None
        self.handover_deadline = None
        self.capture_retries = 0
        self.next_probe_time = 0.0
        self.handover_run_id = run_id
        self.handover_status = {"state": "WAITING_FOR_EXPLORATION", "reason": ""}
        self.get_logger().info(
            f"Map handover reset from {prev_state} to WAITING_FOR_EXPLORATION (run_id={run_id})"
        )

    def on_exploration(self, msg):
        try:
            report = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(report, dict):
            return
        state = self.handover_status["state"]
        run_id = report.get("run_id")
        if run_id is not None:
            if self.handover_run_id is None:
                self.handover_run_id = run_id
            elif run_id != self.handover_run_id:
                self._reset_handover_for_new_run(state, run_id)
                state = self.handover_status["state"]
        if not report.get("terminated"):
            if report.get("triggered") and state in ("FAILED", "READY"):
                self._reset_handover_for_new_run(state, run_id)
            return
        reason = report.get("termination_reason")
        if reason == "CANCELLED_BY_GCS" and state not in ("READY", "FAILED"):
            self.set_handover_status("FAILED", "exploration cancelled")
            return
        if state != "WAITING_FOR_EXPLORATION":
            return
        self.handover_status.update(exploration_reason=reason,
                                    coverage=report.get("coverage", {}).get("coverage_ratio"))
        counts = report.get("counts", {})
        if (not report.get("triggered") or reason not in SUCCESSFUL_EXPLORATION
                or not report.get("isolation_audit", {}).get("ok")):
            self.set_handover_status("FAILED", f"exploration did not qualify: {reason}")
            return
        # The exploration supervisor can publish its terminal report before the
        # final trajectory and command counters have arrived at this subscriber.
        # Keep the handover pending and accept a subsequent terminal snapshot
        # once the required evidence is present. Failing on the first transient
        # report made a valid run depend on callback scheduling.
        required_counts = (
            ("cloud_registered", "odom", "executed_paths")
            if report.get("backend") == "native"
            else ("sdf_map_local", "bspline", "pos_cmd")
        )
        if not all(counts.get(key, 0) > 0 for key in required_counts):
            self.handover_status["handover_pending"] = True
            self.handover_status["last_probe_error"] = "waiting for final exploration counters"
            return
        self.handover_deadline = time.monotonic() + 35.0
        if report.get("handover_pending"):
            self.set_handover_status("PROBING", "looking for a certified handover pose along Mode A trajectory")
        else:
            self.set_handover_status("WAITING_FOR_HOVER", "waiting for Mode A release and Motion feedback")

    def motion_pose(self, *, trajectory_publishers, state):
        if (self.motion_sample is None or self.count_publishers(MODE_A_TRAJECTORY) != trajectory_publishers
                or self.count_publishers(MOTION_STATUS) != 1):
            return None
        received, msg = self.motion_sample
        if (time.monotonic() - received > 1.0 or msg.header.frame_id != "world"
                or msg.backend_mode not in ("KINEMATIC", "SITL_CONTROL")
                or msg.motion_state != state
                or not msg.health_ok or msg.failsafe):
            return None
        p = msg.world_pose.position
        return (p.x, p.y, p.z) if all(map(math.isfinite, (p.x, p.y, p.z))) else None

    def released_hover(self):
        return self.motion_pose(trajectory_publishers=0, state="READY_HOVER")

    def probe_handover(self):
        if self.snapshot_request is None:
            if time.monotonic() < self.next_probe_time:
                return
            if self.snapshot_client.service_is_ready():
                self.snapshot_request = self.snapshot_client.call_async(Trigger.Request())
            return
        if not self.snapshot_request.done():
            return
        request = self.snapshot_request
        self.snapshot_request = None
        try:
            path, _, origin = self.check_snapshot(request.result())
            volume = Volume(Path(path))
        except (CalledProcessError, RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
            self.handover_status["last_probe_error"] = str(exc)
            # Back off after a failed snapshot so octomap_server is not saturated at 5 Hz.
            self.next_probe_time = time.monotonic() + 1.0
            return
        if len(np.unique(volume.cells)) == 3:
            # Keep the latest tri-state map visible in the GCS even while PROBING or if handover fails.
            # This does not bind self.navigator, so planning remains gated on handover READY.
            self.update_map_views(volume, origin)
            self.publish_map_slice()
        pose = self.motion_pose(trajectory_publishers=1, state="EXTERNAL_TRAJ")
        if pose is None:
            self.next_probe_time = time.monotonic() + 0.2
            return
        clearance = volume.clearance(tuple(p - o for p, o in zip(pose, origin)))
        self.handover_status.update(probe_clearance_m=clearance, probe_world=pose)
        best = self.handover_status.get("best_probe_clearance_m")
        if best is None or clearance > best:
            self.handover_status.update(best_probe_clearance_m=clearance, best_probe_world=pose)
        if clearance <= MIN_PROBE_CLEARANCE_M or not self.exploration_client.service_is_ready():
            self.next_probe_time = time.monotonic() + 0.2
            return
        self.release_request = self.exploration_client.call_async(ExplorationCommand.Request(command="RELEASE"))
        self.set_handover_status("RELEASING", "requesting Mode A hold at certified clearance")

    def advance_handover(self):
        self.handover_pub.publish(String(data=json.dumps(self.handover_status)))
        state = self.handover_status["state"]
        if state not in ("PROBING", "RELEASING", "WAITING_FOR_HOVER", "CAPTURING", "SETTLING_ALTITUDE"):
            return
        if time.monotonic() >= self.handover_deadline:
            if state == "SETTLING_ALTITUDE":
                pose = self.released_hover()
                z_max = self.handover_status.get("z_max_slice_world")
                if pose is not None and z_max is not None and pose[2] <= float(z_max) - 0.02:
                    self.handover_status["hover_world"] = pose
                    self.handover_status["clearance_m"] = self.navigator.volume.clearance(
                        self.navigator.world_to_cam(pose)
                    )
                    self.set_handover_status("READY", "certified exploration snapshot bound")
                    return
                if pose is not None:
                    self.handover_status["altitude_warning"] = (
                        f"hover z={pose[2]:.2f}m still exceeds max slice {float(z_max):.2f}m"
                        if z_max is not None
                        else f"hover z={pose[2]:.2f}m descent timed out"
                    )
                    self.get_logger().warn(
                        f"Post-handover altitude settlement timed out: {self.handover_status['altitude_warning']}"
                    )
                self.set_handover_status(
                    "READY",
                    "certified exploration snapshot bound (descent timed out; verify altitude before planning)",
                )
                return
            if self.snapshot_request is not None:
                self.snapshot_client.remove_pending_request(self.snapshot_request)
            if self.release_request is not None:
                self.exploration_client.remove_pending_request(self.release_request)
            self.set_handover_status("FAILED", f"handover timed out during {state}")
            return
        if state == "SETTLING_ALTITUDE":
            pose = self.released_hover()
            target_z = self.handover_status.get("recommended_hover_z_world")
            z_max = self.handover_status.get("z_max_slice_world")
            if (
                pose is not None
                and target_z is not None
                and z_max is not None
                and abs(pose[2] - float(target_z)) <= 0.12
                and pose[2] <= float(z_max) - 0.02
            ):
                self.handover_status["hover_world"] = pose
                self.handover_status["clearance_m"] = self.navigator.volume.clearance(
                    self.navigator.world_to_cam(pose)
                )
                self.handover_status["settled_layer_z_world"] = round(pose[2], 3)
                self.handover_status.pop("altitude_warning", None)
                self.set_handover_status("READY", "certified exploration snapshot bound")
            return
        if state == "PROBING":
            self.probe_handover()
            return
        if state == "RELEASING":
            if self.release_request is None:
                return
            if self.release_request.done():
                try:
                    ack = self.release_request.result()
                except Exception as exc:
                    self.set_handover_status("FAILED", f"Mode A release failed: {exc}")
                    return
                if ack is not None and ack.accepted:
                    self.handover_deadline = time.monotonic() + 18.0
                    self.capture_retries = 0
                    self.next_probe_time = 0.0
                    self.set_handover_status("WAITING_FOR_HOVER", "waiting for Mode A release and Motion feedback")
                else:
                    self.set_handover_status("FAILED", ack.message if ack is not None else "Mode A release returned no response")
            return
        if state == "WAITING_FOR_HOVER":
            if time.monotonic() < self.next_probe_time:
                return
            if self.released_hover() is not None and self.snapshot_client.service_is_ready():
                self.snapshot_request = self.snapshot_client.call_async(Trigger.Request())
                self.set_handover_status("CAPTURING", "capturing the released hover map")
            return
        if self.snapshot_request is None or not self.snapshot_request.done():
            return
        request = self.snapshot_request
        self.snapshot_request = None
        try:
            self.activate_snapshot(request.result())
        except (CalledProcessError, RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
            msg = str(exc).lower()
            transient = ("timed out" in msg or "unavailable" in msg or "no response" in msg)
            if transient and self.capture_retries < 2 and time.monotonic() + 2.0 < self.handover_deadline:
                self.capture_retries += 1
                self.handover_status["last_probe_error"] = str(exc)
                self.next_probe_time = time.monotonic() + 1.0
                self.set_handover_status("WAITING_FOR_HOVER", f"retrying released hover capture ({self.capture_retries}/2)")
                return
            self.set_handover_status("FAILED", str(exc))

    def check_snapshot(self, response):
        if response is None:
            raise ValueError("snapshot service returned no response")
        if not response.success:
            raise RuntimeError(response.message)
        path, digest = response.message.split("|", 1)
        metadata = verify_snapshot_metadata(path)
        stamp_s, stamp_ns = metadata["stamp"]
        age = self.get_clock().now().nanoseconds * 1e-9 - (stamp_s + stamp_ns * 1e-9)
        if digest != metadata["version"] or not 0.0 <= age <= 2.0:
            raise ValueError("snapshot digest mismatch or stale map")
        origin = tuple(float(v) for v in metadata["world_from_map_xyz"])
        if any(abs(a - b) > 1e-6 for a, b in zip(origin, self.expected_origin_xyz)) or metadata["world_from_map_yaw_rad"] != 0.0:
            raise ValueError("snapshot frame differs from the KINEMATIC world anchor")
        return path, metadata, origin

    def _select_certified_descent_z_world(self, navigator, hover_world):
        """Return a swept-sphere-safe world Z inside [z_min_slice, z_max_slice] when hovering too high."""
        z_min_slice = float(navigator.cam_to_world((0.0, 0.0, HEIGHTS[0]))[2])
        z_max_slice = float(navigator.cam_to_world((0.0, 0.0, HEIGHTS[-1]))[2])
        if hover_world[2] <= z_max_slice - 0.05:
            return None, z_max_slice
        hover_cam = navigator.world_to_cam(hover_world)
        # Prefer staying just below the upper planning slice with margin for hover jitter.
        candidates = (
            HEIGHTS[-1] - 0.10,
            HEIGHTS[-1] - 0.15,
            HEIGHTS[-1] - 0.25,
            HEIGHTS[-2] if len(HEIGHTS) >= 2 else HEIGHTS[0],
        )
        seen = set()
        for cand_cam_z in candidates:
            key = round(float(cand_cam_z), 3)
            if key in seen:
                continue
            seen.add(key)
            cand_world_z = float(navigator.cam_to_world((0.0, 0.0, cand_cam_z))[2])
            if not (z_min_slice + 0.05 <= cand_world_z <= z_max_slice - 0.05):
                continue
            cand_cam = [hover_cam[0], hover_cam[1], float(cand_cam_z)]
            if (
                navigator.volume.clearance(cand_cam) > MIN_HANDOVER_CLEARANCE_M
                and navigator.volume.segment(hover_cam, cand_cam) > 0.0
            ):
                return round(cand_world_z, 3), z_max_slice
        return None, z_max_slice

    def activate_snapshot(self, response):
        path, metadata, origin = self.check_snapshot(response)
        digest = metadata["version"]
        navigator = MissionNavigator(Path(path), origin_world=origin)
        try:
            hover = self.released_hover()
            if hover is None:
                raise ValueError("Motion no longer holds an exclusive healthy hover")
            if len(np.unique(navigator.volume.cells)) != 3:
                raise ValueError("snapshot must contain UNKNOWN, FREE and OCCUPIED")
            clearance = navigator.volume.clearance(navigator.world_to_cam(hover))
            self.handover_status.update(snapshot_digest=digest, hover_world=hover, clearance_m=clearance)
            if clearance <= MIN_HANDOVER_CLEARANCE_M:
                raise ValueError(f"handover hover clearance {clearance:.3f} m is below the required margin")
            self.bind_map(navigator)
        except Exception:
            navigator.planner.close()
            raise
        self.handover_status["map_version"] = navigator.volume.version_id
        self.handover_status["snapshot_path"] = str(path)
        descent_z, z_max_slice = self._select_certified_descent_z_world(navigator, hover)
        self.handover_status["z_max_slice_world"] = round(z_max_slice, 4)
        self.handover_status.pop("altitude_warning", None)
        if descent_z is not None:
            self.handover_status["recommended_hover_z_world"] = descent_z
            self.handover_deadline = time.monotonic() + 20.0
            self.set_handover_status(
                "SETTLING_ALTITUDE",
                f"descending from {hover[2]:.2f}m to certified layer {descent_z:.2f}m",
            )
            self.publish_map_slice()
            return
        self.handover_status.pop("recommended_hover_z_world", None)
        self.set_handover_status("READY", "certified exploration snapshot bound")
        self.publish_map_slice()

    @staticmethod
    def yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def plan(self, req, res):
        if self.navigator is None or (self.exploration_snapshot and self.count_publishers(MODE_A_TRAJECTORY)):
            res.message = "navigation map unavailable or Mode A trajectory source still present"
            return res
        res.map_version = self.navigator.volume.version_id
        if req.frame_id != "world" or (req.map_version and req.map_version != res.map_version):
            res.message = "unsupported_frame_or_map_version"
            return res
        s, g = req.start.position, req.goal.position
        out = self.navigator.plan_world_route(
            req.goal_id, (s.x, s.y, s.z), (g.x, g.y, g.z),
            self.yaw(req.goal.orientation), simplify_min_dist_m=0.0,
        )
        res.feasible = out.feasible
        res.path_revision = out.path_revision
        res.message = out.reason
        res.map_version = out.map_version
        res.min_clearance_m = out.min_clearance_m
        res.length_m = out.length_m
        for x, y, z, yaw in out.waypoints_world:
            p = Pose()
            p.position.x, p.position.y, p.position.z = x, y, z
            p.orientation.z, p.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            res.waypoints.append(p)
        return res

    def destroy_node(self):
        if self.navigator is not None:
            self.navigator.planner.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RoutePlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
