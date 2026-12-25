"""Formal ROS 2 autonomous industrial inspection mission node (M5)."""
import json
import math
from pathlib import Path
from threading import Event, Lock, Thread
import time
from typing import List, Optional, Tuple

from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sky_sentinel_msgs.msg import DeviceInspectionRecord, MissionSummary, MotionStatus
from sky_sentinel_msgs.srv import ExecutePath, InspectDevice, MotionCommand, TriggerMission
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from sky_sentinel_mission.application.inspection_executor import (
    DeviceInspectionExecutor,
    InspectionMissionEngine,
)
from sky_sentinel_mission.core.inspection_models import (
    DeviceLifecycleState,
    InspectionMissionReport,
    InspectionTargetSpec,
    PerceptionSnapshot,
)
from sky_sentinel_mission.core.inspection_scheduler import InspectionScheduler
from sky_sentinel_mission.core.observation_planner import ObservationPlanner, wrap_angle


def load_mission_config(config_path: Path) -> dict:
    data = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    targets: List[InspectionTargetSpec] = []
    for item in data.get('targets', []):
        targets.append(
            InspectionTargetSpec(
                device_id=str(item['device_id']),
                device_type=str(item['device_type']),
                world_position=tuple(float(v) for v in item['world_position']),
                observation_pose=tuple(float(v) for v in item['observation_pose']),
                priority=int(item.get('priority', 1)),
                inspection_requirements=str(item.get('inspection_requirements', 'standard_visual_check')),
                timeout_sec=float(item.get('timeout_sec', 60.0)),
                retry_limit=int(item.get('retry_limit', 2)),
                waypoints_to_target=[tuple(float(v) for v in wp) for wp in item.get('waypoints_to_target', [])],
                initial_yaw_offset_rad=float(item.get('initial_yaw_offset_rad', 0.0)),
            )
        )
    home = tuple(float(v) for v in data.get('home_pose', [4.0, 14.0, 1.5, 0.0]))
    return {
        'mission_id': str(data.get('mission_id', 'skysentinel_m5_mission')),
        'home_pose': home,
        'return_waypoints': [tuple(float(v) for v in wp) for wp in data.get('return_waypoints', [])],
        'cruise_speed_mps': float(data.get('cruise_speed_mps', 1.8)),
        'targets': targets,
    }


class InspectionMissionNode(Node):
    """Executes multi-target industrial inspection over ROS 2 motion & perception interfaces."""

    def __init__(self) -> None:
        super().__init__('sky_sentinel_inspection_mission_node')
        self.declare_parameter('mission_config', '')
        self.declare_parameter('output_dir', 'logs/m5_mission')
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('perception_service', '/sky_sentinel/perception/inspect_device')
        # Mission owns sequencing only; movement is delegated through typed Motion services.
        self.declare_parameter('motion_interface', 'unified')
        self.declare_parameter('motion_status_topic', '/sky_sentinel/motion/status')
        self.declare_parameter('motion_command_service', '/sky_sentinel/motion/command')
        self.declare_parameter('motion_execute_path_service', '/sky_sentinel/motion/execute_path')
        self.declare_parameter('auto_takeoff', True)
        self.declare_parameter('auto_land', True)
        self.declare_parameter('map_bt_path', '')
        self.declare_parameter('use_exploration_snapshot', False)
        self.declare_parameter('require_navigation', False)
        self.declare_parameter('navigation_only', False)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('cruise_speed_mps', 2.0)
        self.declare_parameter('origin_x', 4.0)
        self.declare_parameter('origin_y', 14.0)
        self.declare_parameter('origin_z', 0.055)

        self._origin = (
            float(self.get_parameter('origin_x').value),
            float(self.get_parameter('origin_y').value),
            float(self.get_parameter('origin_z').value),
        )
        self._motion_interface = str(self.get_parameter('motion_interface').value).strip().lower()
        if self._motion_interface != 'unified':
            raise ValueError('direct /planning/pos_cmd control is retired; use the unified Motion backend')
        self._auto_takeoff = bool(self.get_parameter('auto_takeoff').value)
        self._auto_land = bool(self.get_parameter('auto_land').value)
        self._navigator = None
        self._require_navigation = bool(self.get_parameter('require_navigation').value)
        self._navigation_only = bool(self.get_parameter('navigation_only').value)
        if self._navigation_only and (not self._require_navigation or self._auto_takeoff or self._auto_land):
            raise ValueError('navigation_only requires certified routes and forbids automatic takeoff and landing')
        self._use_exploration_snapshot = bool(self.get_parameter('use_exploration_snapshot').value)
        self._bound_snapshot_path: str = ''
        map_bt = str(self.get_parameter('map_bt_path').value).strip()
        if map_bt and Path(map_bt).is_file():
            try:
                from sky_sentinel_navigation.application.mission_navigator import MissionNavigator

                self._navigator = MissionNavigator(Path(map_bt), origin_world=self._origin)
                self._bound_snapshot_path = map_bt
                self.get_logger().info(f'Loaded Mode B MissionNavigator with OctoMap: {map_bt}')
            except Exception as exc:
                self.get_logger().warn(f'Failed to initialize MissionNavigator({map_bt}): {exc}')

        self._lock = Lock()
        self._stop_event = Event()
        self._mission_active = False
        self._mission_thread: Optional[Thread] = None
        self._cb_group = ReentrantCallbackGroup()
        self._current_pose: Optional[Tuple[float, float, float, float]] = None
        self._latest_motion_status: Optional[MotionStatus] = None
        self._motion_received_at = 0.0
        self._path_revision: int = 0
        self._mission_state = 'IDLE'
        self._active_scheduler: Optional[InspectionScheduler] = None
        self._last_report = None

        odom_topic = str(self.get_parameter('odom_topic').value)
        perc_srv = str(self.get_parameter('perception_service').value)
        motion_status_topic = str(self.get_parameter('motion_status_topic').value)
        motion_cmd_srv = str(self.get_parameter('motion_command_service').value)
        motion_exec_srv = str(self.get_parameter('motion_execute_path_service').value)

        self._odom_sub = self.create_subscription(
            Odometry, odom_topic, self._on_odom, 10, callback_group=self._cb_group
        )
        self._motion_status_sub = self.create_subscription(
            MotionStatus, motion_status_topic, self._on_motion_status, 20, callback_group=self._cb_group
        )
        self._handover_sub = None
        if self._use_exploration_snapshot and self._navigator is None:
            self._handover_sub = self.create_subscription(
                String,
                '/sky_sentinel/navigation/map_handover',
                self._on_map_handover,
                10,
                callback_group=self._cb_group,
            )
        self._state_pub = self.create_publisher(String, '/sky_sentinel/mission/state', 10)
        self.create_timer(0.5, self._publish_state, callback_group=self._cb_group)
        self._summary_pub = self.create_publisher(MissionSummary, '/sky_sentinel/mission/summary', 10)
        self._marker_pub = self.create_publisher(MarkerArray, '/sky_sentinel/mission/inspection_markers', 10)
        self._path_pub = self.create_publisher(NavPath, '/sky_sentinel/mission/planned_path', 10)
        self._perc_client = self.create_client(InspectDevice, perc_srv, callback_group=self._cb_group)
        self._motion_cmd_client = self.create_client(MotionCommand, motion_cmd_srv, callback_group=self._cb_group)
        self._motion_exec_client = self.create_client(ExecutePath, motion_exec_srv, callback_group=self._cb_group)
        self._trigger_srv = self.create_service(
            TriggerMission,
            '/sky_sentinel/mission/trigger',
            self._handle_trigger,
            callback_group=self._cb_group,
        )
        self.get_logger().info(
            f'InspectionMissionNode ready (motion_interface={self._motion_interface}): '
            f'trigger=/sky_sentinel/mission/trigger, motion_status={motion_status_topic}, perception={perc_srv}'
        )

    def _on_map_handover(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if payload.get('state') != 'READY':
            return
        snapshot_path = str(payload.get('snapshot_path') or '').strip()
        if not snapshot_path or not Path(snapshot_path).is_file():
            return
        with self._lock:
            if self._mission_active or snapshot_path == self._bound_snapshot_path:
                return
        try:
            from sky_sentinel_navigation.application.mission_navigator import MissionNavigator

            navigator = MissionNavigator(Path(snapshot_path), origin_world=self._origin)
        except Exception as exc:
            self.get_logger().warn(f'Failed to bind handover snapshot {snapshot_path}: {exc}')
            return
        with self._lock:
            if self._mission_active:
                navigator.planner.close()
                return
            old_nav = self._navigator
            self._navigator = navigator
            self._bound_snapshot_path = snapshot_path
        if old_nav is not None:
            try:
                old_nav.planner.close()
            except Exception:
                pass
        self.get_logger().info(f'Bound exploration handover snapshot for inspection: {snapshot_path}')

    def _on_motion_status(self, msg: MotionStatus) -> None:
        p = msg.world_pose.position
        q = msg.world_pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._latest_motion_status = msg
            self._motion_received_at = time.monotonic()
            if abs(p.x) + abs(p.y) + abs(p.z) > 1e-4:
                self._current_pose = (float(p.x), float(p.y), float(p.z), float(yaw))

    def latest_motion_status(self) -> Optional[MotionStatus]:
        with self._lock:
            return self._latest_motion_status

    def _kinematic_motion(self) -> Optional[MotionStatus]:
        with self._lock:
            motion = self._latest_motion_status
            if (motion is not None and time.monotonic() - self._motion_received_at < 1.0
                    and motion.backend_mode == 'KINEMATIC' and motion.header.frame_id == 'world'
                    and motion.health_ok and not motion.failsafe):
                return motion
        return None

    def _wait_future(self, client, fut, timeout_s: float, *, cancel_aware: bool = False) -> bool:
        deadline = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < deadline:
            if self._stop_event.is_set():
                break
            if cancel_aware and self._active_scheduler and self._active_scheduler.cancelled:
                break
            time.sleep(0.02)
        if not fut.done():
            client.remove_pending_request(fut)
            return False
        return True

    def call_motion_command(self, command: str, target_z: float = 0.0, reason: str = '', timeout_s: float = 15.0) -> Tuple[bool, str]:
        if not self._motion_cmd_client.wait_for_service(timeout_sec=5.0):
            return False, 'motion_command_service_unavailable'
        req = MotionCommand.Request()
        req.command = str(command)
        req.target_z_world = float(target_z)
        req.reason = str(reason)
        fut = self._motion_cmd_client.call_async(req)
        if not self._wait_future(self._motion_cmd_client, fut, timeout_s, cancel_aware=(command != 'CANCEL_PATH')):
            return False, f'motion_command_timeout:{command}'
        resp = fut.result()
        return bool(resp.accepted), str(resp.message)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            # Never overwrite fresh authoritative MotionStatus.world_pose with /Odometry
            # offset by the static default origin (which differs in Zone C).
            if self._latest_motion_status is not None and (time.monotonic() - self._motion_received_at) < 1.0:
                return
            self._current_pose = (
                float(p.x) + self._origin[0],
                float(p.y) + self._origin[1],
                float(p.z) + self._origin[2],
                float(yaw),
            )

    def current_pose(self) -> Optional[Tuple[float, float, float, float]]:
        with self._lock:
            return self._current_pose

    def _fly_segment_unified(
        self,
        waypoints: List[Tuple[float, float, float]],
        final_pose: Tuple[float, float, float, float],
        speed_mps: float,
        timeout_sec: float,
        goal_id: str = 'segment',
    ) -> Tuple[bool, str]:
        """Execute 3D route through unified /sky_sentinel/motion/execute_path (KINEMATIC or PX4 SITL)."""
        if not self._motion_exec_client.wait_for_service(timeout_sec=5.0):
            return False, 'motion_execute_path_unavailable'
        wait_pose = time.monotonic() + 8.0
        while self.current_pose() is None and time.monotonic() < wait_pose:
            time.sleep(0.05)
        start_pose = self.current_pose()
        if start_pose is None:
            return False, 'no_pose_feedback'

        if self._navigation_only and self._kinematic_motion() is None:
            return False, 'stale_or_unhealthy_kinematic_motion'
        pts: List[Tuple[float, float, float, float]] = []
        if self._require_navigation and self._navigator is None:
            return False, 'no_certified_navigation_map'
        if self._navigator is not None and (self._require_navigation or not waypoints):
            options = {'simplify_min_dist_m': 0.0} if self._navigation_only else {}
            planned = self._navigator.plan_world_route(
                goal_id, start_pose[:3], final_pose[:3], final_pose[3], **options
            )
            if planned.feasible and planned.waypoints_world:
                pts = planned.waypoints_world
            elif self._require_navigation:
                return False, f'navigation_rejected:{planned.reason}'

        if not pts:
            prev = start_pose
            for wx, wy, wz in waypoints:
                yaw = math.atan2(wy - prev[1], wx - prev[0]) if math.hypot(wx - prev[0], wy - prev[1]) > 0.05 else prev[3]
                pts.append((wx, wy, wz, yaw))
                prev = (wx, wy, wz, yaw)
            pts.append(final_pose)

        # Publish RViz planned path
        path_msg = NavPath()
        path_msg.header.frame_id = 'world'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for px, py, pz, _ in [start_pose] + pts:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = px, py, pz
            path_msg.poses.append(ps)
        self._path_pub.publish(path_msg)

        st0 = self.latest_motion_status()
        base_rev = int(st0.active_path_revision) if st0 is not None else 0
        self._path_revision = max(self._path_revision, base_rev) + 1
        rev = self._path_revision

        req = ExecutePath.Request()
        req.goal_id = str(goal_id)
        req.path_revision = int(rev)
        req.frame_id = 'world'
        for px, py, pz, pyaw in pts:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = float(px), float(py), float(pz)
            pose.orientation.z = math.sin(pyaw * 0.5)
            pose.orientation.w = math.cos(pyaw * 0.5)
            req.waypoints.append(pose)
        req.max_speed_mps = float(speed_mps)
        req.yaw_rate_radps = 0.65
        req.position_tolerance_m = 0.18
        req.yaw_tolerance_rad = 0.12
        req.settle_time_s = 0.5
        req.timeout_s = float(timeout_sec)

        fut = self._motion_exec_client.call_async(req)
        if not self._wait_future(self._motion_exec_client, fut, 10.0, cancel_aware=True):
            return False, 'execute_path_call_timeout'
        resp = fut.result()
        if not resp.accepted:
            return False, f'execute_path_rejected:{resp.message}'

        # Feedback-driven arrival wait (real MotionStatus from FAST-LIO2/PX4 or KINEMATIC)
        deadline = time.monotonic() + max(timeout_sec * 2.2, 45.0)
        while time.monotonic() < deadline:
            if self._active_scheduler and self._active_scheduler.cancelled:
                self.call_motion_command('CANCEL_PATH', reason='mission_cancelled')
                return False, 'mission_cancelled'
            st = self._kinematic_motion() if self._navigation_only else self.latest_motion_status()
            if st is None and self._navigation_only:
                self.call_motion_command('CANCEL_PATH', reason='stale_or_unhealthy_kinematic_motion')
                return False, 'stale_or_unhealthy_kinematic_motion'
            if st is not None and int(st.active_path_revision) > rev:
                return False, 'path_replaced_by_another_request'
            if st is not None and int(st.active_path_revision) == rev:
                if st.motion_state == 'ABORTED' or st.goal_status == 'ABORTED':
                    return False, f'motion_aborted:{st.detail}'
                if st.goal_status == 'CANCELLED':
                    return False, f'motion_cancelled:{st.detail}'
                if st.goal_status == 'SUCCEEDED' and st.motion_state == 'READY_HOVER':
                    return True, 'arrived_verified'
            time.sleep(0.05)
        self.call_motion_command('CANCEL_PATH', reason='navigation_timeout')
        return False, 'navigation_timeout'

    def fly_segment(
        self,
        waypoints: List[Tuple[float, float, float]],
        final_pose: Tuple[float, float, float, float],
        speed_mps: float = 2.0,
        timeout_sec: float = 35.0,
        goal_id: str = 'segment',
    ) -> Tuple[bool, str]:
        """Execute a route through Navigation's typed Motion service contract."""
        if not self._motion_exec_client.service_is_ready():
            return False, 'motion_execute_path_unavailable'
        return self._fly_segment_unified(waypoints, final_pose, speed_mps, timeout_sec, goal_id=goal_id)

    def call_perception(
        self,
        inspection_id: str,
        target: InspectionTargetSpec,
        pose: Tuple[float, float, float, float],
        artifacts_dir: Path,
    ) -> PerceptionSnapshot:
        if not self._perc_client.wait_for_service(timeout_sec=5.0):
            return PerceptionSnapshot(success=False, inspection_id=inspection_id, diagnostic_message='perception_service_unavailable')
        # Give Gazebo camera 0.55s to render fresh frame at aligned hover pose
        t_wait = time.monotonic() + 0.55
        while time.monotonic() < t_wait:
            if self._stop_event.is_set() or (self._active_scheduler and self._active_scheduler.cancelled):
                return PerceptionSnapshot(success=False, inspection_id=inspection_id, diagnostic_message='mission_cancelled')
            time.sleep(0.05)

        req = InspectDevice.Request()
        req.inspection_id = inspection_id
        req.mission_id = str(self._active_scheduler.mission_id) if self._active_scheduler is not None else ''
        req.device_id = target.device_id
        req.expected_device_type = target.device_type
        req.save_artifacts = True
        req.output_dir = str(artifacts_dir)
        req.camera_pose_world.header.frame_id = 'world'
        req.camera_pose_world.pose.position.x = float(pose[0])
        req.camera_pose_world.pose.position.y = float(pose[1])
        req.camera_pose_world.pose.position.z = float(pose[2])
        req.camera_pose_world.pose.orientation.z = math.sin(pose[3] * 0.5)
        req.camera_pose_world.pose.orientation.w = math.cos(pose[3] * 0.5)

        fut = self._perc_client.call_async(req)
        if not self._wait_future(self._perc_client, fut, 10.0, cancel_aware=True):
            return PerceptionSnapshot(success=False, inspection_id=inspection_id, diagnostic_message='perception_service_timeout')
        resp = fut.result()
        if resp is None:
            return PerceptionSnapshot(success=False, inspection_id=inspection_id, diagnostic_message='perception_service_timeout')
        r = resp.result
        stamp = float(r.image_timestamp.sec) + float(r.image_timestamp.nanosec) * 1e-9
        return PerceptionSnapshot(
            success=bool(resp.success),
            inspection_id=r.inspection_id or inspection_id,
            device_type=r.device_type,
            detection_status=r.detection_status,
            device_state=r.device_state,
            anomaly_type=r.anomaly_type,
            diagnostic_status=r.diagnostic_status,
            confidence=float(r.confidence),
            estimated_reading=float(r.estimated_reading),
            quality_acceptable=bool(r.quality.acceptable),
            quality_reason=r.quality.reason,
            image_timestamp_sec=stamp,
            image_path=r.image_path,
            annotated_image_path=r.annotated_image_path,
            diagnostic_message=r.diagnostic_message or resp.message,
            inference_time_ms=float(r.inference_time_ms),
        )

    def publish_mission_markers(self, targets: List[InspectionTargetSpec], outcomes: dict) -> None:
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        for idx, t in enumerate(targets):
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp = now
            m.ns = 'inspection_targets'
            m.id = idx + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = t.world_position
            m.scale.x = m.scale.y = m.scale.z = 0.45
            out = outcomes.get(t.device_id)
            if out is None:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.05, 0.78, 0.92, 0.90  # Sci-Fi cyan (pending)
            elif out.lifecycle_state == DeviceLifecycleState.ANOMALY_DETECTED:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.98, 0.14, 0.10, 1.0  # Red (anomaly)
            elif out.lifecycle_state == DeviceLifecycleState.COMPLETED:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.10, 0.92, 0.35, 1.0  # Green (normal)
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.98, 0.55, 0.05, 1.0  # Orange (failed/skipped)
            arr.markers.append(m)
        self._marker_pub.publish(arr)

    def run_mission_from_config(
        self,
        config_path: Path,
        output_dir: Path,
        override_perceive_fn=None,
    ) -> Tuple[InspectionMissionReport, Optional[Tuple[Path, Path, Path]]]:
        cfg = load_mission_config(config_path)
        self._mission_state = 'INSPECTING'
        self._last_report = None
        artifacts_dir = output_dir / 'artifacts'
        checkpoint_path = output_dir / f"{cfg['mission_id']}_checkpoint.json"
        speed = float(cfg.get('cruise_speed_mps', self.get_parameter('cruise_speed_mps').value))

        scheduler = InspectionScheduler(
            mission_id=cfg['mission_id'],
            targets=cfg['targets'],
            start_xy=(cfg['home_pose'][0], cfg['home_pose'][1]),
            checkpoint_path=checkpoint_path,
        )
        self._active_scheduler = scheduler
        planner = ObservationPlanner()
        outcomes_map = {}
        self.publish_mission_markers(cfg['targets'], outcomes_map)

        def nav_fn(target: InspectionTargetSpec, pose: Tuple[float, float, float, float]) -> Tuple[bool, str]:
            return self.fly_segment(
                target.waypoints_to_target,
                pose,
                speed_mps=speed,
                timeout_sec=target.timeout_sec,
                goal_id=f'nav_{target.device_id}',
            )

        def align_fn(target: InspectionTargetSpec, pose: Tuple[float, float, float, float]) -> Tuple[bool, str]:
            return self.fly_segment(
                [],
                pose,
                speed_mps=max(0.35, speed * 0.5),
                timeout_sec=25.0,
                goal_id=f'align_{target.device_id}',
            )

        def perc_fn(insp_id: str, target: InspectionTargetSpec, pose: Tuple[float, float, float, float]) -> PerceptionSnapshot:
            if override_perceive_fn is not None:
                return override_perceive_fn(insp_id, target, pose, artifacts_dir)
            return self.call_perception(insp_id, target, pose, artifacts_dir)

        def return_home_fn(home_pose: Tuple[float, float, float, float]) -> Tuple[bool, str]:
            self._mission_state = 'RETURNING'
            ok, reason = self.fly_segment(
                cfg['return_waypoints'],
                home_pose,
                speed_mps=speed,
                timeout_sec=90.0,
                goal_id='return_home',
            )
            if not ok:
                return False, reason
            if self._motion_interface == 'unified' and self._auto_land and self._motion_cmd_client.service_is_ready():
                land_ok, land_msg = self.call_motion_command('LAND', reason='mission_complete')
                if not land_ok:
                    return False, f'land_rejected:{land_msg}'
                land_deadline = time.monotonic() + 65.0
                while time.monotonic() < land_deadline:
                    st = self.latest_motion_status()
                    if st is not None:
                        if st.motion_state == 'LANDED' and st.landed and not st.armed:
                            return True, 'returned_landed_disarmed'
                        if st.motion_state == 'ABORTED':
                            return False, f'land_aborted:{st.detail}'
                    time.sleep(0.1)
                return False, 'land_timeout'
            return True, reason

        # Unified takeoff gate before multi-target inspection
        if self._motion_interface == 'unified' and self._auto_takeoff and self._motion_cmd_client.service_is_ready():
            st_init = self.latest_motion_status()
            if st_init is None or st_init.motion_state in ('IDLE', 'LANDED'):
                to_ok, to_msg = self.call_motion_command(
                    'TAKEOFF', target_z=float(cfg['home_pose'][2]), reason=f"mission:{cfg['mission_id']}"
                )
                if not to_ok:
                    raise RuntimeError(f'Unified TAKEOFF rejected: {to_msg}')
                to_deadline = time.monotonic() + 75.0
                while time.monotonic() < to_deadline:
                    st = self.latest_motion_status()
                    if st is not None:
                        if st.motion_state == 'READY_HOVER':
                            break
                        if st.motion_state == 'ABORTED':
                            raise RuntimeError(f'Unified TAKEOFF aborted: {st.detail}')
                    time.sleep(0.1)
                else:
                    raise RuntimeError('Unified TAKEOFF wait timed out')

        executor = DeviceInspectionExecutor(
            planner=planner,
            navigate_fn=nav_fn,
            align_fn=align_fn,
            perceive_fn=perc_fn,
            is_cancelled_fn=lambda: scheduler.cancelled,
            navigation_only=self._navigation_only,
        )
        engine = InspectionMissionEngine(
            scheduler=scheduler,
            executor=executor,
            return_home_fn=return_home_fn,
            home_pose=cfg['home_pose'],
            report_dir=output_dir,
        )
        report, report_paths = engine.run(resume_checkpoint=True, strict_outcomes=self._require_navigation)
        for rec in report.records:
            outcomes_map[rec.device_id] = rec
        self.publish_mission_markers(cfg['targets'], outcomes_map)
        self._publish_summary(report, report_paths)
        self._last_report = report
        self._mission_state = report.mission_state
        return report, report_paths

    def _publish_summary(self, report: InspectionMissionReport, report_paths) -> None:
        msg = MissionSummary()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.mission_id = report.mission_id
        msg.mission_state = report.mission_state
        msg.mission_start_time = float(report.mission_start_time)
        msg.mission_end_time = float(report.mission_end_time)
        msg.total_devices = int(report.total_devices)
        msg.completed_devices = int(report.completed_devices)
        msg.abnormal_devices = int(report.abnormal_devices)
        msg.failed_devices = int(report.failed_devices)
        msg.skipped_devices = int(report.skipped_devices)
        msg.inspection_duration = float(report.inspection_duration)
        if report_paths is not None:
            msg.report_json_path = str(report_paths[0])
            msg.report_markdown_path = str(report_paths[1])
        for rec in report.records:
            r = DeviceInspectionRecord()
            r.device_id = rec.device_id
            r.device_type = rec.device_type
            r.lifecycle_state = rec.lifecycle_state.value
            r.observation_pose.position.x = float(rec.observation_pose[0])
            r.observation_pose.position.y = float(rec.observation_pose[1])
            r.observation_pose.position.z = float(rec.observation_pose[2])
            r.retry_count = int(rec.retry_count)
            r.failure_reason = rec.failure_reason
            r.duration_sec = float(rec.duration_sec)
            msg.records.append(r)
        self._summary_pub.publish(msg)

    def _publish_state(self):
        scheduler = self._active_scheduler
        report = self._last_report
        payload = {'state': self._mission_state, 'active': self._mission_active,
                   'navigation_only': self._navigation_only}
        if scheduler is not None:
            payload['mission_id'] = scheduler.mission_id
            payload['remaining'] = [target.device_id for target in scheduler.remaining_targets()]
            payload['outcomes'] = {
                record.device_id: {'state': record.lifecycle_state.value, 'reason': record.failure_reason}
                for record in scheduler.ordered_outcomes()
            }
            if self._mission_active and scheduler.paused:
                payload['state'] = 'PAUSED'
        if report is not None:
            payload['returned_home'] = report.returned_home
        self._state_pub.publish(String(data=json.dumps(payload)))

    def _handle_trigger(self, request: TriggerMission.Request, response: TriggerMission.Response):
        cmd = request.command.strip().upper()
        with self._lock:
            active = self._mission_active
            state = self._mission_state
            scheduler = self._active_scheduler
        terminal_states = ('COMPLETED', 'PARTIAL', 'FAILED', 'ABORTED', 'CANCELLED', 'IDLE')
        if cmd in ('CANCEL', 'PAUSE', 'RESUME') and not active:
            response.message = 'no_active_mission'
            response.current_state = state
            return response
        if cmd in ('PAUSE', 'RESUME') and state in terminal_states:
            response.accepted = False
            response.message = f'mission_not_pausable_in_{state}'
            response.current_state = state
            return response
        if cmd == 'CANCEL':
            if scheduler is not None:
                scheduler.cancel()
            if self._motion_interface == 'unified' and self._motion_cmd_client.service_is_ready():
                self.call_motion_command('CANCEL_PATH', reason='mission_cancelled')
            response.accepted = True
            response.message = 'cancellation_requested'
            response.current_state = 'CANCELLING'
            return response
        if cmd == 'PAUSE' and scheduler is not None:
            scheduler.pause()
            if self._motion_interface == 'unified' and self._motion_cmd_client.service_is_ready():
                self.call_motion_command('PAUSE', reason='mission_paused')
            response.accepted = True
            response.message = 'mission_paused'
            response.current_state = 'PAUSED'
            return response
        if cmd == 'RESUME' and scheduler is not None:
            scheduler.resume()
            if self._motion_interface == 'unified' and self._motion_cmd_client.service_is_ready():
                self.call_motion_command('RESUME', reason='mission_resumed')
            response.accepted = True
            response.message = 'mission_resumed'
            response.current_state = state
            return response
        if cmd == 'START':
            if self._navigation_only:
                motion = self._kinematic_motion()
                if motion is None or motion.motion_state != 'READY_HOVER':
                    response.message = 'navigation_only_requires_healthy_kinematic_hover'
                    response.current_state = self._mission_state
                    return response
            if self._require_navigation and self._navigator is None:
                response.message = 'no_certified_navigation_map'
                response.current_state = self._mission_state
                return response
            cfg_path = Path(request.mission_config_path or str(self.get_parameter('mission_config').value))
            if not cfg_path.is_file():
                response.accepted = False
                response.message = f'mission_config_not_found: {cfg_path}'
                response.current_state = self._mission_state
                return response
            with self._lock:
                if self._mission_active or (self._mission_thread is not None and self._mission_thread.is_alive()):
                    response.accepted = False
                    response.message = 'mission_already_running'
                    response.current_state = self._mission_state
                    return response
                self._stop_event.clear()
                self._mission_active = True
                self._mission_state = 'INSPECTING'
                out_dir = Path(str(self.get_parameter('output_dir').value))
                worker = Thread(
                    target=self._run_mission_worker,
                    args=(cfg_path, out_dir),
                    name='sky_sentinel_mission_worker',
                    daemon=False,
                )
                self._mission_thread = worker
            worker.start()
            response.accepted = True
            response.message = 'mission_started'
            response.current_state = 'INSPECTING'
            return response
        response.accepted = False
        response.message = f'unsupported_command: {cmd}'
        response.current_state = state
        return response

    def _run_mission_worker(self, cfg_path: Path, out_dir: Path) -> None:
        try:
            self.run_mission_from_config(cfg_path, out_dir)
        except Exception as exc:
            self._mission_state = 'FAILED'
            self.get_logger().error(f'mission_failed:{exc}')
        finally:
            with self._lock:
                self._mission_active = False
                self._mission_thread = None

    def stop_worker(self, timeout: float = 5.0) -> None:
        self._stop_event.set()
        with self._lock:
            scheduler = self._active_scheduler
            worker = self._mission_thread
        if scheduler is not None:
            scheduler.cancel()
        if worker is not None and worker.is_alive():
            worker.join(timeout=timeout)

    def destroy_node(self):
        self.stop_worker(timeout=5.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = InspectionMissionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_worker(timeout=5.0)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
