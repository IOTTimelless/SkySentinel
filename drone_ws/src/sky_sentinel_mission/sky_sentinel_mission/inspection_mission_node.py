"""Formal ROS 2 autonomous industrial inspection mission node (M5)."""
import math
from pathlib import Path
from threading import Lock
import time
from typing import List, Optional, Tuple

from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from quadrotor_msgs.msg import PositionCommand
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sky_sentinel_msgs.msg import DeviceInspectionRecord, MissionSummary, MotionStatus
from sky_sentinel_msgs.srv import ExecutePath, InspectDevice, MotionCommand, TriggerMission
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from sky_sentinel_mission.inspection_executor import (
    DeviceInspectionExecutor,
    InspectionMissionEngine,
)
from sky_sentinel_mission.inspection_models import (
    DeviceLifecycleState,
    InspectionMissionReport,
    InspectionTargetSpec,
    PerceptionSnapshot,
)
from sky_sentinel_mission.inspection_scheduler import InspectionScheduler
from sky_sentinel_mission.observation_planner import ObservationPlanner, wrap_angle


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
        self.declare_parameter('output_dir', '/workspace/SkySentinel/logs/m5_mission')
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('pos_cmd_topic', '/planning/pos_cmd')
        self.declare_parameter('perception_service', '/sky_sentinel/perception/inspect_device')
        self.declare_parameter('motion_interface', 'unified')  # unified | legacy_pos_cmd
        self.declare_parameter('motion_status_topic', '/sky_sentinel/motion/status')
        self.declare_parameter('motion_command_service', '/sky_sentinel/motion/command')
        self.declare_parameter('motion_execute_path_service', '/sky_sentinel/motion/execute_path')
        self.declare_parameter('auto_takeoff', True)
        self.declare_parameter('auto_land', True)
        self.declare_parameter('map_bt_path', '')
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
        self._auto_takeoff = bool(self.get_parameter('auto_takeoff').value)
        self._auto_land = bool(self.get_parameter('auto_land').value)
        self._navigator = None
        map_bt = str(self.get_parameter('map_bt_path').value).strip()
        if map_bt and Path(map_bt).is_file():
            try:
                from sky_sentinel_navigation.mission_navigator import MissionNavigator

                self._navigator = MissionNavigator(Path(map_bt), origin_world=self._origin)
                self.get_logger().info(f'Loaded Mode B MissionNavigator with OctoMap: {map_bt}')
            except Exception as exc:
                self.get_logger().warn(f'Failed to initialize MissionNavigator({map_bt}): {exc}')

        self._lock = Lock()
        self._cb_group = ReentrantCallbackGroup()
        self._current_pose: Optional[Tuple[float, float, float, float]] = None
        self._latest_motion_status: Optional[MotionStatus] = None
        self._path_revision: int = 0
        self._mission_state = 'IDLE'
        self._active_scheduler: Optional[InspectionScheduler] = None

        odom_topic = str(self.get_parameter('odom_topic').value)
        pos_cmd_topic = str(self.get_parameter('pos_cmd_topic').value)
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
        self._cmd_pub = self.create_publisher(PositionCommand, pos_cmd_topic, 10)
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

    def _on_motion_status(self, msg: MotionStatus) -> None:
        p = msg.world_pose.position
        q = msg.world_pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._latest_motion_status = msg
            if abs(p.x) + abs(p.y) + abs(p.z) > 1e-4:
                self._current_pose = (float(p.x), float(p.y), float(p.z), float(yaw))

    def latest_motion_status(self) -> Optional[MotionStatus]:
        with self._lock:
            return self._latest_motion_status

    def call_motion_command(self, command: str, target_z: float = 0.0, reason: str = '', timeout_s: float = 15.0) -> Tuple[bool, str]:
        if not self._motion_cmd_client.wait_for_service(timeout_sec=5.0):
            return False, 'motion_command_service_unavailable'
        req = MotionCommand.Request()
        req.command = str(command)
        req.target_z_world = float(target_z)
        req.reason = str(reason)
        fut = self._motion_cmd_client.call_async(req)
        deadline = time.monotonic() + timeout_s
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return False, f'motion_command_timeout:{command}'
        resp = fut.result()
        return bool(resp.accepted), str(resp.message)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._current_pose = (
                float(p.x) + self._origin[0],
                float(p.y) + self._origin[1],
                float(p.z) + self._origin[2],
                float(yaw),
            )

    def current_pose(self) -> Optional[Tuple[float, float, float, float]]:
        with self._lock:
            return self._current_pose

    def _publish_pos_cmd(self, x: float, y: float, z: float, yaw: float) -> None:
        """Convert world ENU setpoint to camera_init frame for unified motion backend."""
        cmd = PositionCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'camera_init'
        cmd.position.x = float(x - self._origin[0])
        cmd.position.y = float(y - self._origin[1])
        cmd.position.z = float(z - self._origin[2])
        cmd.yaw = float(yaw)
        cmd.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        self._cmd_pub.publish(cmd)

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

        pts: List[Tuple[float, float, float, float]] = []
        if self._navigator is not None and not waypoints:
            planned = self._navigator.plan_world_route(goal_id, start_pose[:3], final_pose[:3], final_pose[3])
            if planned.feasible and planned.waypoints_world:
                pts = planned.waypoints_world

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
        req_deadline = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < req_deadline:
            time.sleep(0.02)
        if not fut.done():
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
            st = self.latest_motion_status()
            if st is not None and int(st.active_path_revision) >= rev:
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
        """Fly smoothly via unified Motion backend (preferred) or legacy /planning/pos_cmd."""
        if self._motion_interface == 'unified' and self._motion_exec_client.service_is_ready():
            return self._fly_segment_unified(waypoints, final_pose, speed_mps, timeout_sec, goal_id=goal_id)

        wait_odom = time.monotonic() + 5.0
        while self.current_pose() is None and time.monotonic() < wait_odom:
            time.sleep(0.05)
        start_pose = self.current_pose()
        if start_pose is None:
            return False, 'no_pose_feedback'

        pts: List[Tuple[float, float, float, float]] = []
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

        dt = 0.05
        deadline = time.monotonic() + timeout_sec
        cur = start_pose
        for gx, gy, gz, gyaw in pts:
            dist = math.sqrt((gx - cur[0]) ** 2 + (gy - cur[1]) ** 2 + (gz - cur[2]) ** 2)
            yaw_diff = abs(wrap_angle(gyaw - cur[3]))
            steps = max(1, int(math.ceil(max(dist / max(0.2, speed_mps), yaw_diff / 1.1) / dt)))
            for s in range(1, steps + 1):
                if time.monotonic() > deadline:
                    return False, 'navigation_timeout'
                if self._active_scheduler and self._active_scheduler.cancelled:
                    return False, 'mission_cancelled'
                alpha = s / float(steps)
                ix = cur[0] + (gx - cur[0]) * alpha
                iy = cur[1] + (gy - cur[1]) * alpha
                iz = cur[2] + (gz - cur[2]) * alpha
                iyaw = wrap_angle(cur[3] + wrap_angle(gyaw - cur[3]) * alpha)
                self._publish_pos_cmd(ix, iy, iz, iyaw)
                time.sleep(dt)
            cur = (gx, gy, gz, gyaw)

        # Hold and verify feedback convergence
        settle_deadline = min(deadline, time.monotonic() + 6.0)
        while time.monotonic() < settle_deadline:
            self._publish_pos_cmd(*final_pose)
            time.sleep(0.05)
            p = self.current_pose()
            if p is not None:
                pos_err = math.sqrt((p[0] - final_pose[0]) ** 2 + (p[1] - final_pose[1]) ** 2 + (p[2] - final_pose[2]) ** 2)
                yaw_err = abs(wrap_angle(p[3] - final_pose[3]))
                if pos_err <= 0.15 and yaw_err <= 0.08:
                    return True, 'arrived_verified'
        return False, 'pose_convergence_timeout'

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
            if self._motion_interface != 'unified' or not self._motion_exec_client.service_is_ready():
                self._publish_pos_cmd(*pose)
            time.sleep(0.05)

        req = InspectDevice.Request()
        req.inspection_id = inspection_id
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
        wait_deadline = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < wait_deadline:
            time.sleep(0.02)
        resp = fut.result() if fut.done() else None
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
        )
        engine = InspectionMissionEngine(
            scheduler=scheduler,
            executor=executor,
            return_home_fn=return_home_fn,
            home_pose=cfg['home_pose'],
            report_dir=output_dir,
        )
        report, report_paths = engine.run(resume_checkpoint=True)
        for rec in report.records:
            outcomes_map[rec.device_id] = rec
        self.publish_mission_markers(cfg['targets'], outcomes_map)
        self._publish_summary(report, report_paths)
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

    def _handle_trigger(self, request: TriggerMission.Request, response: TriggerMission.Response):
        cmd = request.command.strip().upper()
        if cmd == 'CANCEL':
            if self._active_scheduler:
                self._active_scheduler.cancel()
            if self._motion_interface == 'unified' and self._motion_cmd_client.service_is_ready():
                self.call_motion_command('CANCEL_PATH', reason='mission_cancelled')
            response.accepted = True
            response.message = 'cancellation_requested'
            response.current_state = 'ABORTED'
            return response
        if cmd == 'PAUSE' and self._active_scheduler:
            self._active_scheduler.pause()
            if self._motion_interface == 'unified' and self._motion_cmd_client.service_is_ready():
                self.call_motion_command('PAUSE', reason='mission_paused')
            response.accepted = True
            response.message = 'mission_paused'
            response.current_state = 'PAUSED'
            return response
        if cmd == 'RESUME' and self._active_scheduler:
            self._active_scheduler.resume()
            if self._motion_interface == 'unified' and self._motion_cmd_client.service_is_ready():
                self.call_motion_command('RESUME', reason='mission_resumed')
            response.accepted = True
            response.message = 'mission_resumed'
            response.current_state = self._mission_state
            return response
        if cmd == 'START':
            cfg_path = Path(request.mission_config_path or str(self.get_parameter('mission_config').value))
            if not cfg_path.is_file():
                response.accepted = False
                response.message = f'mission_config_not_found: {cfg_path}'
                response.current_state = self._mission_state
                return response
            out_dir = Path(str(self.get_parameter('output_dir').value))
            report, _ = self.run_mission_from_config(cfg_path, out_dir)
            response.accepted = True
            response.message = f'mission_{report.mission_state.lower()}'
            response.current_state = report.mission_state
            return response
        response.accepted = False
        response.message = f'unsupported_command: {cmd}'
        response.current_state = self._mission_state
        return response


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
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
