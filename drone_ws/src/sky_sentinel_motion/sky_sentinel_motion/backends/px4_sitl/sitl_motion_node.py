"""Unified PX4 SITL motion execution node for SkySentinel Phase 2.

Implements the same typed ROS 2 motion interface as GazeboKinematicDriver:
- Publishes:  /sky_sentinel/motion/status       (sky_sentinel_msgs/msg/MotionStatus)
- Services:   /sky_sentinel/motion/command      (sky_sentinel_msgs/srv/MotionCommand)
              /sky_sentinel/motion/execute_path (sky_sentinel_msgs/srv/ExecutePath)
- Optional:   /planning/pos_cmd                 (quadrotor_msgs/msg/PositionCommand,
                                                 only when EXTERNAL_TRAJ is explicitly enabled)

Safety guarantees:
- Fail-closed by default: mode=OBSERVE_ONLY, enable_real_control=false, enable_sitl_control=false.
- OBSERVE_ONLY creates ZERO /fmu/in/* control publishers.
- SITL_CONTROL requires container isolation, verified PX4 SITL binary & safety policy,
  unique DDS participant, active FAST-LIO2 EV fusion, and SafetyGuard authorization.
- Ground Truth is NEVER used for control or arrival convergence (evaluation & viz only).
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
from threading import Lock
import time
from typing import Any, Optional, Tuple

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleAttitude
from quadrotor_msgs.msg import PositionCommand
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock as RclpyClock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2
from sky_sentinel_msgs.msg import MotionStatus
from sky_sentinel_msgs.srv import ExecutePath, MotionCommand
import tf2_ros

from ...core.health_monitor import HealthMonitor
from ...core.models import (
    PX4Constants,
    REPO_ROOT,
    AdapterMode,
    CommandLifecycleState,
    ControlAuthorizationError,
    SetpointCommandENU,
    VehicleStateSnapshot,
    get_motion_config_dir,
    transform_point,
)
from ...core.path_tracker import (
    GOAL_STATUS_SUCCEEDED,
    PathRequest,
    TunnelEnvelope,
    UnifiedPathTracker,
    wrap_angle,
)
from ...core.ports import MotionBackendMode, MotionFeedback
from ...core.safety_guard import SafetyGuard
from ...core.state_machine import AbortPhase
from ...core.trajectory_manager import TrajectoryBounds, TrajectoryValidationReport
from ...monitoring.telemetry_recorder import TelemetryRecorder
from ...monitoring.visualizer import MotionVisualizer
from ...ros_interface.conversions import (
    CONTROL_TOPICS_MONITORED,
    feedback_to_motion_status_msg,
    quat_to_yaw as _quat_to_yaw,
    yaw_to_quat as _yaw_to_quat,
)
from .executor import (
    evaluate_trajectory_setpoint_freshness,
    evaluate_uorb_feedback_failures,
    verify_single_dds_participant,
)
from .instance import BIN, PX4, Instance, SITLRuntimeHandle, connections, digest, fields, require
from .preflight import run_live_preflight
from .px4_adapter import SITLPX4Adapter


class UnifiedSITLMotionNode(Node):
    """Unified PX4 SITL motion server exposing /sky_sentinel/motion/* interfaces."""

    EV_LOST_GRACE_S: float = 1.5

    def __init__(self) -> None:
        super().__init__('sky_sentinel_sitl_motion_node')

        cfg_dir = get_motion_config_dir()
        default_policy = str(cfg_dir / 'px4_safety_policy.json')

        self.declare_parameter('mode', AdapterMode.OBSERVE_ONLY.value)
        self.declare_parameter('enable_real_control', False)
        self.declare_parameter('enable_sitl_control', False)
        self.declare_parameter('auto_write_px4_parameters', False)
        self.declare_parameter('px4_policy_path', default_policy)
        self.declare_parameter('px4_workdir', '')
        self.declare_parameter('telemetry_dir', str(REPO_ROOT / 'logs/phase2_sitl_motion'))
        self.declare_parameter('test_id', f'phase2_sitl_{int(time.time())}')
        self.declare_parameter('control_rate_hz', 22.0)
        self.declare_parameter('lidar_topic', '/livox/lidar/pointcloud')
        self.declare_parameter('imu_topic', '/drone/imu/data')
        self.declare_parameter('lio_odom_topic', '/Odometry')
        self.declare_parameter('gt_imu_topic', '/sky_sentinel/gt/imu_pose')
        self.declare_parameter('default_max_speed_mps', 0.45)
        self.declare_parameter('default_max_vz_mps', 0.30)
        self.declare_parameter('external_traj_max_speed_mps', 0.75)
        self.declare_parameter('external_traj_max_vz_mps', 0.45)
        self.declare_parameter('default_yaw_rate_radps', 0.60)
        self.declare_parameter('land_handover_z', 0.25)
        self.declare_parameter('max_tilt_rad', 0.45)
        self.declare_parameter('max_tracking_err_m', 1.20)
        self.declare_parameter('sitl_hover_thrust', 0.78)
        self.declare_parameter('sitl_loss_action', 4)

        mode_str = str(self.get_parameter('mode').value).upper()
        self.mode = AdapterMode(mode_str)
        self.enable_real_control = bool(self.get_parameter('enable_real_control').value)
        self.enable_sitl_control = bool(self.get_parameter('enable_sitl_control').value)
        self.auto_write_px4_parameters = bool(self.get_parameter('auto_write_px4_parameters').value)

        # Fail-closed gate: real hardware control is forbidden; SITL_CONTROL requires explicit opt-in.
        if self.enable_real_control:
            raise ControlAuthorizationError('enable_real_control=true is forbidden in Phase 2 SITL-only mode')
        if self.mode == AdapterMode.SITL_CONTROL and not self.enable_sitl_control:
            raise ControlAuthorizationError(
                'SITL_CONTROL requested while enable_sitl_control=false; refusing to start'
            )

        self._lock = Lock()
        self._cb_group = ReentrantCallbackGroup()

        self.health = HealthMonitor()
        self.safety_guard = SafetyGuard(
            owner_node=self.get_name(),
            mode=AdapterMode.OBSERVE_ONLY,  # Starts read-only until runtime verification passes
            enable_real_control=False,
            auto_write_px4_parameters=self.auto_write_px4_parameters,
        )
        self.adapter = SITLPX4Adapter(
            self,
            mode=AdapterMode.OBSERVE_ONLY,
            enable_real_control=False,
            authorization_check=self.safety_guard.authorize_action,
            on_status_cb=self._on_px4_status,
            on_local_pos_cb=self._on_px4_local_pos,
        )
        self.tracker = UnifiedPathTracker(
            envelope=TunnelEnvelope(),
            default_max_speed_mps=float(self.get_parameter('default_max_speed_mps').value),
            default_max_vz_mps=float(self.get_parameter('default_max_vz_mps').value),
            default_yaw_rate_radps=float(self.get_parameter('default_yaw_rate_radps').value),
            max_lead_distance_m=0.35,
        )
        self.land_handover_z = float(self.get_parameter('land_handover_z').value)
        self.external_traj_max_speed_mps = float(self.get_parameter('external_traj_max_speed_mps').value)
        self.external_traj_max_vz_mps = float(self.get_parameter('external_traj_max_vz_mps').value)
        self.max_tilt_rad = float(self.get_parameter('max_tilt_rad').value)
        self.max_tracking_err_m = float(self.get_parameter('max_tracking_err_m').value)
        self._tunnel_bounds = TrajectoryBounds(
            x_min=0.6, x_max=39.4, y_min=1.5, y_max=26.5, z_min=0.0, z_max=3.4
        )
        self._tunnel_traj_report = TrajectoryValidationReport(
            valid=True,
            geometry_audit={'source': 'phase2_tunnel_envelope_and_layered_planner'},
        )

        telemetry_dir = Path(str(self.get_parameter('telemetry_dir').value))
        test_id = str(self.get_parameter('test_id').value)
        self.recorder = TelemetryRecorder(
            test_id=test_id,
            mode=self.mode.value,
            config_version='phase2-unified-sitl-v1',
            output_dir=telemetry_dir,
        )
        self.visualizer = MotionVisualizer(self, frame_id='world')

        # TF2 one-shot world -> camera_init anchor
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._world_to_camera_init: Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]] = None
        self._anchor_yaw: float = 0.0
        self._px4_origin_world: Optional[Tuple[float, float, float]] = None

        # Runtime state
        self._sim_time_s: float = 0.0
        self._lio_world_pose: Optional[Tuple[float, float, float, float]] = None
        self._lio_world_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_lio_pose_for_vel: Optional[Tuple[float, float, float, float]] = None
        self._attitude_wall_s: float = 0.0
        self._tilt_rad: float = 0.0

        self._sitl_handle: Optional[SITLRuntimeHandle] = None
        self._dds_gid: Optional[str] = None
        self._sitl_attached: bool = False
        self._last_uorb_poll_wall: float = 0.0
        self._last_ack_ts: int = 0
        self._ev_fused: bool = False
        self._ev_last_fuse_s: float = 0.0
        self._ev_ever_fused: bool = False
        self._ev_lost_since: Optional[float] = None
        self._uorb_ev_active: bool = False
        self._uorb_ev_ever_active: bool = False
        self._uorb_ev_inactive_since: Optional[float] = None
        self._uorb_target_ever_fresh: bool = False
        self._uorb_target_stale_since: Optional[float] = None
        self._uorb_target_last_timestamp_us: Optional[int] = None
        self._uorb_target_last_change_wall: Optional[float] = None

        # High-level motion state machine
        self._motion_state: str = 'IDLE'
        self._abort_phase: AbortPhase = AbortPhase.NONE
        self._state_detail: str = 'initialized'
        self._state_entered_sim_s: float = 0.0
        self._takeoff_target_z: float = 1.5
        self._takeoff_cmd_pose: Optional[Tuple[float, float, float, float]] = None
        self._takeoff_settle_since: Optional[float] = None
        self._land_cmd_pose: Optional[Tuple[float, float, float, float]] = None
        self._land_settle_since: Optional[float] = None
        self._land_cmd_sent: bool = False
        self._last_setpoint_world: Optional[Tuple[float, float, float, float]] = None
        self._last_step_sim_s: Optional[float] = None

        # External trajectory tracking (for Mode A FUEL /planning/pos_cmd)
        self._ext_traj_target_world: Optional[Tuple[float, float, float, float]] = None
        self._ext_traj_stamp_sim_s: float = 0.0
        self._ext_traj_cmd_pose: Optional[Tuple[float, float, float, float]] = None

        # ROS 2 Subscriptions
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._clock_sub = self.create_subscription(Clock, '/clock', self._on_clock, sensor_qos, callback_group=self._cb_group)
        self._lidar_sub = self.create_subscription(
            PointCloud2, str(self.get_parameter('lidar_topic').value), self._on_lidar, 10, callback_group=self._cb_group
        )
        self._imu_sub = self.create_subscription(
            Imu, str(self.get_parameter('imu_topic').value), self._on_imu, 10, callback_group=self._cb_group
        )
        self._lio_sub = self.create_subscription(
            Odometry, str(self.get_parameter('lio_odom_topic').value), self._on_lio_odom, 10, callback_group=self._cb_group
        )
        # GT is strictly for offline scoring & visualization, NEVER control/arrival.
        self._gt_sub = self.create_subscription(
            Odometry, str(self.get_parameter('gt_imu_topic').value), self._on_gt_imu, 10, callback_group=self._cb_group
        )
        self._att_sub = self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude', self._on_attitude, qos_profile_sensor_data, callback_group=self._cb_group
        )
        self._ext_pos_cmd_sub = self.create_subscription(
            PositionCommand, '/planning/pos_cmd', self._on_ext_pos_cmd, 20, callback_group=self._cb_group
        )

        # Unified Motion Status Publisher + Services
        self._status_pub = self.create_publisher(MotionStatus, '/sky_sentinel/motion/status', 20)
        self._cmd_srv = self.create_service(
            MotionCommand, '/sky_sentinel/motion/command', self._handle_motion_command, callback_group=self._cb_group
        )
        self._exec_path_srv = self.create_service(
            ExecutePath, '/sky_sentinel/motion/execute_path', self._handle_execute_path, callback_group=self._cb_group
        )

        rate_hz = max(10.0, float(self.get_parameter('control_rate_hz').value))
        self._steady_clock = RclpyClock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(
            1.0 / rate_hz,
            self._on_control_tick,
            callback_group=self._cb_group,
            clock=self._steady_clock,
        )
        self.get_logger().info(
            f'UnifiedSITLMotionNode started mode={self.mode.value} enable_sitl_control={self.enable_sitl_control}'
        )

    @staticmethod
    def _stamp_to_ns(stamp: Any) -> int:
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def _on_clock(self, msg: Clock) -> None:
        sim_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        self._sim_time_s = sim_s
        self.health.update_clock(sim_s, time.monotonic())

    def _on_lidar(self, msg: PointCloud2) -> None:
        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        self.health.update_lidar(stamp_ns * 1e-9, time.monotonic(), int(msg.width) * int(msg.height))

    def _on_imu(self, msg: Imu) -> None:
        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        self.health.update_imu(
            stamp_ns * 1e-9,
            time.monotonic(),
            (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z),
            (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z),
        )

    def _on_attitude(self, msg: VehicleAttitude) -> None:
        q = [float(v) for v in msg.q]
        self._attitude_wall_s = time.monotonic()
        self._tilt_rad = 2.0 * math.asin(min(1.0, math.hypot(q[1], q[2])))

    def _on_lio_odom(self, msg: Odometry) -> None:
        wall_t = time.monotonic()
        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        sim_s = stamp_ns * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        pos_cam = (float(p.x), float(p.y), float(p.z))
        quat = (float(q.x), float(q.y), float(q.z), float(q.w))
        self.health.update_lio(sim_s, wall_t, pos_cam, quat)

        if self._world_to_camera_init is not None:
            t_wc, q_wc = self._world_to_camera_init
            p_w = transform_point(t_wc, q_wc, pos_cam)
            yaw_cam = _quat_to_yaw(*quat)
            yaw_w = wrap_angle(self._anchor_yaw + yaw_cam)
            pos_w = (float(p_w[0]), float(p_w[1]), float(p_w[2]), yaw_w)
            if self._last_lio_pose_for_vel is not None:
                dt_v = sim_s - self._last_lio_pose_for_vel[3]
                if 0.005 < dt_v < 0.5:
                    self._lio_world_vel = (
                        (pos_w[0] - self._last_lio_pose_for_vel[0]) / dt_v,
                        (pos_w[1] - self._last_lio_pose_for_vel[1]) / dt_v,
                        (pos_w[2] - self._last_lio_pose_for_vel[2]) / dt_v,
                    )
            self._last_lio_pose_for_vel = (pos_w[0], pos_w[1], pos_w[2], sim_s)
            self._lio_world_pose = pos_w
            self.recorder.record_lio_world(stamp_ns, wall_t, pos_w[:3], ref_point='body')
            self.visualizer.publish_lio_point(pos_w[:3], msg.header.stamp)

    def _on_gt_imu(self, msg: Odometry) -> None:
        # Evaluation & visualization ONLY
        wall_t = time.monotonic()
        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        p = msg.pose.pose.position
        pos_w = (float(p.x), float(p.y), float(p.z))
        self.recorder.record_gt_pose(stamp_ns, wall_t, pos_w, ref_point='ros_imu_link')
        self.visualizer.publish_gt_point(pos_w, msg.header.stamp)

    def _on_px4_status(self, snap: VehicleStateSnapshot) -> None:
        self.health.update_px4_status(
            snap.sim_time_s,
            snap.wall_time_s,
            nav_state=snap.nav_state,
            failsafe=snap.failsafe,
            gcs_connection_lost=snap.gcs_connection_lost,
        )
        self.recorder.record_px4_status(
            int(round(snap.sim_time_s * 1e9)),
            snap.wall_time_s,
            snap.nav_state,
            snap.arming_state,
            snap.failsafe,
        )

    def _on_px4_local_pos(self, snap: VehicleStateSnapshot) -> None:
        self.health.update_px4_local_position(
            snap.sim_time_s,
            snap.wall_time_s,
            xy_valid=snap.xy_valid,
            z_valid=snap.z_valid,
            position_ned=snap.position_ned,
            dead_reckoning=snap.dead_reckoning,
            xy_reset_counter=snap.xy_reset_counter,
            z_reset_counter=snap.z_reset_counter,
            heading_reset_counter=snap.heading_reset_counter,
            on_ground_disarmed=(snap.arming_state == PX4Constants.ARMING_STATE_STANDBY and bool(snap.landed)),
        )
        if self._px4_origin_world is None and snap.xy_valid and snap.z_valid and self._lio_world_pose is not None:
            px4_enu = snap.position_enu_local
            self._px4_origin_world = (
                self._lio_world_pose[0] - px4_enu[0],
                self._lio_world_pose[1] - px4_enu[1],
                self._lio_world_pose[2] - px4_enu[2],
            )
            self.get_logger().info(f'Calibrated one-shot PX4 local ENU origin in world: {self._px4_origin_world}')

        pos_w = None
        if self._px4_origin_world is not None and snap.xy_valid and snap.z_valid:
            px4_enu = snap.position_enu_local
            pos_w = (
                self._px4_origin_world[0] + px4_enu[0],
                self._px4_origin_world[1] + px4_enu[1],
                self._px4_origin_world[2] + px4_enu[2],
            )
            self.visualizer.publish_px4_point(pos_w, self.get_clock().now().to_msg())

        self.recorder.record_px4_local(
            int(round(snap.sim_time_s * 1e9)),
            snap.wall_time_s,
            snap.position_ned,
            pos_world_enu=pos_w,
            xy_valid=snap.xy_valid,
            z_valid=snap.z_valid,
        )

    def _on_ext_pos_cmd(self, msg: PositionCommand) -> None:
        if msg.trajectory_flag == PositionCommand.TRAJECTORY_STATUS_EMPTY:
            return
        if self._world_to_camera_init is None:
            return
        tx, ty, tz, tyaw = float(msg.position.x), float(msg.position.y), float(msg.position.z), float(msg.yaw)
        if not all(math.isfinite(v) for v in (tx, ty, tz, tyaw)):
            return
        t_wc, q_wc = self._world_to_camera_init
        p_w = transform_point(t_wc, q_wc, (tx, ty, tz))
        cx, cy, cz = self.tracker.envelope.clamp(float(p_w[0]), float(p_w[1]), float(p_w[2]))
        self._ext_traj_target_world = (cx, cy, cz, wrap_angle(self._anchor_yaw + tyaw))
        self._ext_traj_stamp_sim_s = self._sim_time_s

    def _poll_tf(self, now_wall: float) -> None:
        if self._world_to_camera_init is None:
            try:
                tf = self._tf_buffer.lookup_transform('world', 'camera_init', rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation
                self._world_to_camera_init = (
                    (float(t.x), float(t.y), float(t.z)),
                    (float(q.x), float(q.y), float(q.z), float(q.w)),
                )
                self._anchor_yaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
                self.health.update_tf_status(True, now_wall)
                self.get_logger().info(f'Locked one-shot world->camera_init TF: t={self._world_to_camera_init[0]}')
            except Exception:
                self.health.update_tf_status(False, now_wall)
        else:
            self.health.update_tf_status(True, now_wall)

        external_pubs: dict[str, list[str]] = {}
        own_name = self.get_name()
        for topic in CONTROL_TOPICS_MONITORED:
            infos = self.get_publishers_info_by_topic(topic)
            others = [info.node_name for info in infos if info.node_name != own_name]
            if others:
                external_pubs[topic] = others
        self.health.update_control_publishers(external_pubs, now_wall)

    def _ensure_sitl_attached(self) -> Tuple[bool, str]:
        """Verify SITL environment, unique DDS participant, PX4 params, and attach SITL publishers."""
        if self.mode != AdapterMode.SITL_CONTROL or not self.enable_sitl_control:
            return False, 'SITL_CONTROL not enabled (fail-closed)'
        if self._sitl_attached:
            return True, 'already_attached'

        px4_workdir = str(self.get_parameter('px4_workdir').value).strip()
        if not px4_workdir:
            return False, 'px4_workdir parameter is required for SITL_CONTROL'
        policy_path = Path(str(self.get_parameter('px4_policy_path').value))

        try:
            handle = SITLRuntimeHandle(
                Path(px4_workdir),
                policy_path,
                sitl_hover=float(self.get_parameter('sitl_hover_thrust').value),
                sitl_loss_action=int(self.get_parameter('sitl_loss_action').value),
            )
            gid = verify_single_dds_participant(self, False)
            vs = self.adapter.state
            require(
                vs.arming_state == PX4Constants.ARMING_STATE_STANDBY
                and not vs.is_offboard
                and vs.pre_flight_checks_pass
                and not vs.failsafe,
                f'PX4 not ready: arm={vs.arming_state} nav={vs.nav_state} preflight={vs.pre_flight_checks_pass} fs={vs.failsafe}',
            )
            require(self._lio_world_pose is not None and self._px4_origin_world is not None, 'origin not calibrated')
            health = self.health.evaluate(time.monotonic())
            require(health.overall_healthy, f'unhealthy: {health.active_failures}')
            require(handle.read('vehicle_land_detected').get('landed') == 'True', 'vehicle not landed')
            require(handle.read('estimator_aid_src_ev_pos').get('fused') == 'True', 'EV not fused')

            handle.configure_sitl_params()
            guard = SafetyGuard(mode=AdapterMode.SITL_CONTROL, owner_node=self.get_name())
            self.adapter.attach_sitl(handle, guard)

            def authorize(action: str) -> Tuple[bool, str]:
                if action == 'vehicle_command:LAND' and self._motion_state == 'ABORTED':
                    handle.check()
                    ok = (
                        verify_single_dds_participant(self, True) == gid
                        and vs.is_armed
                        and vs.xy_valid
                        and vs.z_valid
                        and time.monotonic() - vs.wall_time_s < 0.8
                        and vs.nav_state in (2, 14)
                    )
                    return ok, 'SITL abort handover'
                return guard.authorize_action(action)

            self.adapter.set_authorization_check(authorize)
            self.safety_guard = guard
            self._sitl_handle = handle
            self._dds_gid = gid
            self._last_ack_ts = int(handle.read('vehicle_command_ack').get('timestamp', 0))
            self._sitl_attached = True
            self.get_logger().info(f'Attached verified PX4 SITL backend (gid={gid[:12]}...)')
            return True, 'attached'
        except Exception as exc:
            return False, f'sitl_attach_failed: {exc}'

    def _world_to_px4_local_enu(self, pose_w: Tuple[float, float, float, float]) -> SetpointCommandENU:
        assert self._px4_origin_world is not None
        ox, oy, oz = self._px4_origin_world
        return SetpointCommandENU(
            position_enu=(pose_w[0] - ox, pose_w[1] - oy, pose_w[2] - oz),
            yaw_enu=wrap_angle(pose_w[3]),
            frame_id='px4_local_enu',
        )

    def _publish_world_setpoint(self, pose_w: Tuple[float, float, float, float], sim_s: float) -> None:
        self._last_setpoint_world = pose_w
        cmd_enu = self._world_to_px4_local_enu(pose_w)
        self.adapter.publish_setpoint(cmd_enu, sim_s)
        stamp_ns = int(round(sim_s * 1e9))
        self.recorder.record_target_and_setpoint(stamp_ns, time.monotonic(), pose_w[:3])

    def _enter_abort(self, reason: str, sim_s: float) -> None:
        if self._motion_state == 'ABORTED':
            return
        self.get_logger().error(f'SITL MOTION ABORT: {reason}')
        self._motion_state = 'ABORTED'
        self._abort_phase = AbortPhase.MISSION_ABORTED
        self._state_detail = reason
        self._state_entered_sim_s = sim_s
        if self._lio_world_pose is not None:
            self.tracker.abort(self._lio_world_pose, reason=reason)
        self.recorder.record_event(int(round(sim_s * 1e9)), time.monotonic(), 'abort', reason)

    def _handle_motion_command(self, req: MotionCommand.Request, resp: MotionCommand.Response) -> MotionCommand.Response:
        cmd = str(req.command).strip().upper()
        with self._lock:
            if self.mode == AdapterMode.OBSERVE_ONLY:
                resp.accepted = False
                resp.motion_state = self._motion_state
                resp.message = 'OBSERVE_ONLY mode forbids motion commands'
                return resp

            sim_s = self._sim_time_s
            if cmd == 'TAKEOFF':
                if self._motion_state not in ('IDLE', 'LANDED'):
                    resp.accepted = False
                    resp.motion_state = self._motion_state
                    resp.message = f'cannot takeoff from state={self._motion_state}'
                    return resp
                ok, detail = self._ensure_sitl_attached()
                if not ok:
                    resp.accepted = False
                    resp.motion_state = self._motion_state
                    resp.message = detail
                    return resp
                target_z = float(req.target_z_world) if req.target_z_world > 0.3 else 1.5
                self._takeoff_target_z = max(0.5, min(3.0, target_z))
                self._motion_state = 'OFFBOARD_PRESTREAM'
                self._abort_phase = AbortPhase.NONE
                self._state_entered_sim_s = sim_s
                self._takeoff_cmd_pose = self._lio_world_pose
                self._takeoff_settle_since = None
                self._state_detail = f'prestream for takeoff z={self._takeoff_target_z:.2f}m'
                resp.accepted = True
                resp.motion_state = self._motion_state
                resp.message = self._state_detail
                return resp

            if cmd == 'HOVER':
                if self._motion_state in ('EXECUTING_PATH', 'EXTERNAL_TRAJ', 'PAUSED', 'READY_HOVER') and self._lio_world_pose:
                    self.tracker.cancel(self._lio_world_pose, reason=req.reason or 'hover_command')
                    self._motion_state = 'READY_HOVER'
                    self._state_detail = 'holding hover'
                    resp.accepted = True
                    resp.motion_state = self._motion_state
                    resp.message = 'holding hover'
                    return resp
                resp.accepted = False
                resp.motion_state = self._motion_state
                resp.message = f'cannot hover from {self._motion_state}'
                return resp

            if cmd == 'PAUSE':
                if self._motion_state == 'EXECUTING_PATH' and self._lio_world_pose:
                    self.tracker.pause(self._lio_world_pose)
                    self._motion_state = 'PAUSED'
                    self._state_detail = req.reason or 'paused'
                    resp.accepted = True
                    resp.motion_state = self._motion_state
                    resp.message = 'paused'
                    return resp
                resp.accepted = False
                resp.motion_state = self._motion_state
                resp.message = f'cannot pause from {self._motion_state}'
                return resp

            if cmd == 'RESUME':
                if self._motion_state == 'PAUSED':
                    self.tracker.resume(sim_s)
                    self._motion_state = 'EXECUTING_PATH'
                    self._state_detail = 'resumed'
                    resp.accepted = True
                    resp.motion_state = self._motion_state
                    resp.message = 'resumed'
                    return resp
                resp.accepted = False
                resp.motion_state = self._motion_state
                resp.message = f'cannot resume from {self._motion_state}'
                return resp

            if cmd == 'CANCEL_PATH':
                if self._lio_world_pose is not None:
                    self.tracker.cancel(self._lio_world_pose, reason=req.reason or 'cancelled')
                if self._motion_state in ('EXECUTING_PATH', 'PAUSED', 'EXTERNAL_TRAJ'):
                    self._motion_state = 'READY_HOVER'
                self._state_detail = req.reason or 'path_cancelled'
                resp.accepted = True
                resp.motion_state = self._motion_state
                resp.message = 'path cancelled; holding hover'
                return resp

            if cmd == 'ENABLE_EXTERNAL_TRAJ':
                if self._motion_state not in ('READY_HOVER', 'EXECUTING_PATH'):
                    resp.accepted = False
                    resp.motion_state = self._motion_state
                    resp.message = f'cannot enable external traj from {self._motion_state}'
                    return resp
                if self._lio_world_pose is not None:
                    self.tracker.cancel(self._lio_world_pose, reason='switch_to_external_traj')
                    self._ext_traj_cmd_pose = self._lio_world_pose
                self._motion_state = 'EXTERNAL_TRAJ'
                self._state_detail = 'tracking gated /planning/pos_cmd'
                resp.accepted = True
                resp.motion_state = self._motion_state
                resp.message = self._state_detail
                return resp

            if cmd == 'DISABLE_EXTERNAL_TRAJ':
                if self._motion_state == 'EXTERNAL_TRAJ':
                    if self._lio_world_pose is not None:
                        self.tracker.hold_pose(self._lio_world_pose)
                    self._motion_state = 'READY_HOVER'
                    self._state_detail = 'external traj disabled; holding hover'
                    resp.accepted = True
                    resp.motion_state = self._motion_state
                    resp.message = self._state_detail
                    return resp
                resp.accepted = True
                resp.motion_state = self._motion_state
                resp.message = 'already disabled'
                return resp

            if cmd == 'LAND':
                if self._motion_state not in ('READY_HOVER', 'EXECUTING_PATH', 'PAUSED', 'EXTERNAL_TRAJ'):
                    resp.accepted = False
                    resp.motion_state = self._motion_state
                    resp.message = f'cannot land from {self._motion_state}'
                    return resp
                assert self._lio_world_pose is not None
                self.tracker.cancel(self._lio_world_pose, reason='landing')
                self._motion_state = 'LANDING'
                self._land_cmd_pose = self._lio_world_pose
                self._land_settle_since = None
                self._land_cmd_sent = False
                self._state_entered_sim_s = sim_s
                self._state_detail = f'descending to handover z={self.land_handover_z:.2f}m'
                resp.accepted = True
                resp.motion_state = self._motion_state
                resp.message = self._state_detail
                return resp

            if cmd == 'ABORT':
                self._enter_abort(req.reason or 'operator_abort', sim_s)
                resp.accepted = True
                resp.motion_state = self._motion_state
                resp.message = self._state_detail
                return resp

            resp.accepted = False
            resp.motion_state = self._motion_state
            resp.message = f'unknown command: {cmd}'
            return resp

    def _handle_execute_path(self, req: ExecutePath.Request, resp: ExecutePath.Response) -> ExecutePath.Response:
        with self._lock:
            if self.mode == AdapterMode.OBSERVE_ONLY:
                resp.accepted = False
                resp.active_revision = self.tracker.active_revision
                resp.message = 'OBSERVE_ONLY mode forbids ExecutePath'
                return resp
            if self._motion_state not in ('READY_HOVER', 'EXECUTING_PATH', 'PAUSED', 'EXTERNAL_TRAJ'):
                resp.accepted = False
                resp.active_revision = self.tracker.active_revision
                resp.message = f'vehicle not airborne/ready: state={self._motion_state}'
                return resp
            if self._lio_world_pose is None or self._world_to_camera_init is None:
                resp.accepted = False
                resp.active_revision = self.tracker.active_revision
                resp.message = 'localization_not_ready'
                return resp

            frame = str(req.frame_id or 'world').strip()
            wps: list[Tuple[float, float, float, float]] = []
            for p in req.waypoints:
                yaw = _quat_to_yaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                if frame == 'camera_init':
                    t_wc, q_wc = self._world_to_camera_init
                    pw = transform_point(t_wc, q_wc, (p.position.x, p.position.y, p.position.z))
                    wps.append((float(pw[0]), float(pw[1]), float(pw[2]), wrap_angle(self._anchor_yaw + yaw)))
                elif frame == 'world':
                    wps.append((float(p.position.x), float(p.position.y), float(p.position.z), wrap_angle(yaw)))
                else:
                    resp.accepted = False
                    resp.active_revision = self.tracker.active_revision
                    resp.message = f'unsupported frame_id: {frame}'
                    return resp

            path_req = PathRequest(
                goal_id=str(req.goal_id or f'rev_{req.path_revision}'),
                path_revision=int(req.path_revision),
                waypoints=wps,
                max_speed_mps=float(req.max_speed_mps) if req.max_speed_mps > 0.0 else self.tracker.default_max_speed_mps,
                max_vz_mps=self.tracker.default_max_vz_mps,
                yaw_rate_radps=float(req.yaw_rate_radps) if req.yaw_rate_radps > 0.0 else self.tracker.default_yaw_rate_radps,
                position_tolerance_m=float(req.position_tolerance_m) if req.position_tolerance_m > 0.0 else 0.18,
                yaw_tolerance_rad=float(req.yaw_tolerance_rad) if req.yaw_tolerance_rad > 0.0 else 0.10,
                settle_speed_mps=0.12,
                settle_time_s=float(req.settle_time_s) if req.settle_time_s > 0.0 else 0.8,
                timeout_s=float(req.timeout_s) if req.timeout_s > 0.0 else 90.0,
            )
            ok, msg = self.tracker.submit_path(path_req, self._lio_world_pose, self._sim_time_s)
            if ok:
                self._motion_state = 'EXECUTING_PATH'
                self._state_detail = f'executing goal={path_req.goal_id} rev={path_req.path_revision}'
            resp.accepted = ok
            resp.active_revision = self.tracker.active_revision
            resp.message = msg
            return resp

    def _poll_uorb_and_safety(self, now_wall: float, sim_s: float) -> list[str]:
        """Poll uORB landed/EV/ACK and aggregate runtime safety checks."""
        failures: list[str] = []
        health = self.health.evaluate(now_wall)
        if self._sitl_attached:
            failures.extend(health.active_failures)

        if self._sitl_handle is None or not self._sitl_attached:
            return failures

        vs = self.adapter.state
        try:
            if verify_single_dds_participant(self, True) != self._dds_gid:
                failures.append('dds_participant_changed')
        except Exception as exc:
            failures.append(f'dds_check:{exc}')

        if now_wall - self._last_uorb_poll_wall >= 0.20:
            self._last_uorb_poll_wall = now_wall
            try:
                land = self._sitl_handle.read('vehicle_land_detected')
                for k in ('landed', 'at_rest', 'ground_contact', 'maybe_landed'):
                    setattr(vs, k, land.get(k) == 'True')
                ev = self._sitl_handle.read('estimator_aid_src_ev_pos')
                self._ev_fused = ev.get('fused') == 'True'
                self._ev_last_fuse_s = int(ev.get('time_last_fuse', 0)) * 1e-6
                flags = self._sitl_handle.read('estimator_status_flags')
                self._uorb_ev_active = flags.get('cs_ev_pos') == 'True'

                in_offboard_flight = self._motion_state in (
                    'TAKEOFF',
                    'READY_HOVER',
                    'EXECUTING_PATH',
                    'PAUSED',
                    'EXTERNAL_TRAJ',
                ) or (self._motion_state == 'LANDING' and not self._land_cmd_sent)
                if in_offboard_flight:
                    target_failures, self._uorb_target_last_timestamp_us, self._uorb_target_last_change_wall = (
                        evaluate_trajectory_setpoint_freshness(
                            self._sitl_handle,
                            now_wall,
                            previous_timestamp_us=getattr(self, '_uorb_target_last_timestamp_us', None),
                            last_change_wall=getattr(self, '_uorb_target_last_change_wall', None),
                            max_age_wall_s=1.5,
                        )
                    )
                    uorb_failures = target_failures + evaluate_uorb_feedback_failures(
                        self._sitl_handle, sim_s, max_age_s=1.5, max_lead_s=0.5, check_setpoint_age=False
                    )
                    if 'ev_inactive' not in uorb_failures:
                        self._uorb_ev_ever_active = True
                        self._uorb_ev_inactive_since = None
                    else:
                        # Grant the same initial grace window regardless of whether EV
                        # fusion was ever active before, mirroring ev_lost's unconditional
                        # grace below (sitl_motion_node.py ev_lost block). Without this,
                        # the very first poll after entering active control -- before EV
                        # fusion has ever reported active -- aborted immediately.
                        if self._uorb_ev_inactive_since is None:
                            self._uorb_ev_inactive_since = now_wall
                        if (now_wall - self._uorb_ev_inactive_since) < 1.5:
                            uorb_failures = [f for f in uorb_failures if f != 'ev_inactive']
                    if 'stale_px4_target' not in uorb_failures:
                        self._uorb_target_ever_fresh = True
                        self._uorb_target_stale_since = None
                    else:
                        # Same fix as ev_inactive above: grant the initial grace window
                        # even if the PX4 trajectory setpoint has never been fresh yet
                        # (e.g. FUEL/native explorer has not published its first
                        # /planning/pos_cmd within one 0.2s poll of entering active
                        # control). This is what caused most real stale_px4_target aborts.
                        if self._uorb_target_stale_since is None:
                            self._uorb_target_stale_since = now_wall
                        if (now_wall - self._uorb_target_stale_since) < 1.5:
                            uorb_failures = [f for f in uorb_failures if f != 'stale_px4_target']
                    failures.extend(uorb_failures)
            except Exception as exc:
                failures.append(f'uorb_poll:{exc}')

        in_active_control = self._motion_state in (
            'TAKEOFF',
            'READY_HOVER',
            'EXECUTING_PATH',
            'PAUSED',
            'EXTERNAL_TRAJ',
            'LANDING',
        )
        if in_active_control and not self._land_cmd_sent:
            ev_healthy = self._ev_fused and abs(self._ev_last_fuse_s - sim_s) <= 0.9
            if ev_healthy:
                self._ev_ever_fused = True
                self._ev_lost_since = None
            else:
                if self._ev_lost_since is None:
                    self._ev_lost_since = now_wall
                if (now_wall - self._ev_lost_since) >= self.EV_LOST_GRACE_S:
                    failures.append('ev_lost')
            if now_wall - self._attitude_wall_s > 1.0 or self._tilt_rad > self.max_tilt_rad:
                failures.append(f'attitude_tilt:{self._tilt_rad:.2f}')
            if self._last_setpoint_world is not None and self._lio_world_pose is not None:
                err = math.dist(self._lio_world_pose[:3], self._last_setpoint_world[:3])
                if err > self.max_tracking_err_m:
                    failures.append(f'tracking_err:{err:.2f}m')
        else:
            self._ev_lost_since = None

        pending = self.adapter.get_pending_command()
        if pending is not None:
            try:
                ack = self._sitl_handle.read('vehicle_command_ack')
                ts = int(ack.get('timestamp', 0))
                if (
                    ts > self._last_ack_ts
                    and int(ack.get('command', -1)) == pending.command_id
                    and ts * 1e-6 >= pending.sent_time_s - 0.1
                ):
                    self._last_ack_ts = ts
                    self.adapter.on_command_ack(pending.command_id, int(ack['result']), sim_s)
                    self.recorder.record_event(int(round(sim_s * 1e9)), now_wall, 'ack', json.dumps(ack))
            except Exception:
                pass

        return failures

    def _on_control_tick(self) -> None:
        now_wall = time.monotonic()
        with self._lock:
            self._poll_tf(now_wall)
            sim_s = self._sim_time_s
            dt = 0.045 if self._last_step_sim_s is None else max(0.0, min(0.20, sim_s - self._last_step_sim_s))
            self._last_step_sim_s = sim_s

            failures = self._poll_uorb_and_safety(now_wall, sim_s)
            vs = self.adapter.state
            speed_mps = math.sqrt(sum(v * v for v in self._lio_world_vel))

            # Once the node has already aborted, do not keep re-running the safety
            # self-check: safety_guard.evaluate() -> sitl_instance.check() contains
            # fail-closed require() assertions with no try/except, and a transient
            # false-positive there (e.g. an EV socket momentarily reporting a mismatch
            # right after abort) raises an uncaught RuntimeError that crashes this
            # rclpy timer callback and kills the whole sitl_motion process -- which is
            # what surfaced to the user as "simulation supervisor exited unexpectedly
            # (code=1)". The vehicle is already safely stopped in ABORTED; nothing more
            # needs to be gated by this evaluation.
            if (
                self._sitl_attached
                and self._sitl_handle is not None
                and self._lio_world_pose is not None
                and self._motion_state != 'ABORTED'
            ):
                health_snap = self.health.evaluate(now_wall)
                verdict = self.safety_guard.evaluate(
                    preflight=self._sitl_handle.preflight_verdict,
                    health=health_snap,
                    trajectory_report=self._tunnel_traj_report,
                    operator_authorized=True,
                    coordinate_origin_calibrated=(self._px4_origin_world is not None),
                    current_pos_world_enu=self._lio_world_pose[:3],
                    bounds=self._tunnel_bounds,
                    sitl_instance=self._sitl_handle,
                )
                if not verdict.allow_control and self._motion_state not in ('IDLE', 'LANDED', 'ABORTED'):
                    if not (self._motion_state == 'LANDING' and self._land_cmd_sent):
                        failures.extend(verdict.blocking_reasons)

            if self._sitl_attached and self._motion_state not in ('IDLE', 'LANDED', 'ABORTED') and failures:
                if not (self._motion_state == 'LANDING' and self._land_cmd_sent):
                    self._enter_abort('safety_failure:' + ','.join(sorted(set(failures))), sim_s)

            # Execute state machine step
            if self._sitl_attached and self._lio_world_pose is not None and self._px4_origin_world is not None:
                if self._motion_state == 'OFFBOARD_PRESTREAM':
                    assert self._takeoff_cmd_pose is not None
                    self._publish_world_setpoint(self._takeoff_cmd_pose, sim_s)
                    if sim_s - self._state_entered_sim_s >= 1.5:
                        self.adapter.request_arm(sim_s)
                        self._motion_state = 'ARMING'
                        self._state_entered_sim_s = sim_s
                        self._state_detail = 'arming requested'

                elif self._motion_state == 'ARMING':
                    assert self._takeoff_cmd_pose is not None
                    self._publish_world_setpoint(self._takeoff_cmd_pose, sim_s)
                    self.adapter.poll_command_lifecycle(sim_s)
                    if vs.is_armed and not vs.is_offboard and self.adapter.get_pending_command() is None:
                        self.adapter.request_offboard_mode(sim_s)
                        self._state_detail = 'offboard mode requested'
                    elif vs.is_armed and vs.is_offboard:
                        self._motion_state = 'TAKEOFF'
                        self._state_entered_sim_s = sim_s
                        self._takeoff_cmd_pose = self._lio_world_pose
                        self._state_detail = f'ascending to z={self._takeoff_target_z:.2f}m'
                    elif sim_s - self._state_entered_sim_s > 12.0:
                        self._enter_abort('arm_or_offboard_timeout', sim_s)

                elif self._motion_state == 'TAKEOFF':
                    assert self._takeoff_cmd_pose is not None
                    tx, ty, tz, tyaw = self._takeoff_cmd_pose
                    cur_z = self._lio_world_pose[2]
                    if tz - cur_z <= 0.20:
                        tz = min(self._takeoff_target_z, tz + 0.30 * dt)
                    self._takeoff_cmd_pose = (tx, ty, tz, tyaw)
                    self._publish_world_setpoint(self._takeoff_cmd_pose, sim_s)

                    z_err = abs(self._lio_world_pose[2] - self._takeoff_target_z)
                    xy_err = math.hypot(self._lio_world_pose[0] - tx, self._lio_world_pose[1] - ty)
                    if z_err <= 0.12 and xy_err <= 0.18 and speed_mps <= 0.12:
                        if self._takeoff_settle_since is None:
                            self._takeoff_settle_since = sim_s
                        elif sim_s - self._takeoff_settle_since >= 0.8:
                            self.tracker.hold_pose((tx, ty, self._takeoff_target_z, tyaw))
                            self._motion_state = 'READY_HOVER'
                            self._state_detail = f'hovering at z={self._takeoff_target_z:.2f}m'
                    else:
                        self._takeoff_settle_since = None
                    if sim_s - self._state_entered_sim_s > 25.0:
                        self._enter_abort('takeoff_timeout', sim_s)

                elif self._motion_state in ('READY_HOVER', 'EXECUTING_PATH', 'PAUSED'):
                    tick = self.tracker.step(self._lio_world_pose, speed_mps, sim_s)
                    self._publish_world_setpoint(tick.setpoint_world, sim_s)
                    self._state_detail = tick.detail
                    if self._motion_state == 'EXECUTING_PATH':
                        if tick.goal_status == GOAL_STATUS_SUCCEEDED:
                            self._motion_state = 'READY_HOVER'
                        elif tick.goal_status == 'ABORTED':
                            self._enter_abort(tick.detail, sim_s)

                elif self._motion_state == 'EXTERNAL_TRAJ':
                    if self._ext_traj_cmd_pose is None:
                        self._ext_traj_cmd_pose = self._lio_world_pose
                    if (
                        self._ext_traj_target_world is not None
                        and (sim_s - self._ext_traj_stamp_sim_s) <= 1.5
                    ):
                        cx, cy, cz, cyaw = self._ext_traj_cmd_pose
                        gx, gy, gz, gyaw = self._ext_traj_target_world
                        lead = math.dist((cx, cy, cz), self._lio_world_pose[:3])
                        if lead <= 0.55 and dt > 0.0:
                            dx, dy, dz = gx - cx, gy - cy, gz - cz
                            d_xy = math.hypot(dx, dy)
                            step_xy = self.external_traj_max_speed_mps * dt
                            if d_xy > step_xy and d_xy > 1e-6:
                                cx += dx * (step_xy / d_xy)
                                cy += dy * (step_xy / d_xy)
                            else:
                                cx, cy = gx, gy
                            step_z = self.external_traj_max_vz_mps * dt
                            cz = cz + math.copysign(step_z, dz) if abs(dz) > step_z else gz
                            dyaw = wrap_angle(gyaw - cyaw)
                            step_yaw = self.tracker.default_yaw_rate_radps * dt
                            cyaw = wrap_angle(cyaw + math.copysign(step_yaw, dyaw) if abs(dyaw) > step_yaw else gyaw)
                            self._ext_traj_cmd_pose = (cx, cy, cz, cyaw)
                        self._state_detail = 'tracking external trajectory'
                    else:
                        self._state_detail = 'external traj stale; holding hover'
                    self._publish_world_setpoint(self._ext_traj_cmd_pose, sim_s)

                elif self._motion_state == 'LANDING':
                    if not self._land_cmd_sent:
                        assert self._land_cmd_pose is not None
                        lx, ly, lz, lyaw = self._land_cmd_pose
                        if lz > self.land_handover_z:
                            lz = max(self.land_handover_z, lz - 0.15 * dt)
                        self._land_cmd_pose = (lx, ly, lz, lyaw)
                        self._publish_world_setpoint(self._land_cmd_pose, sim_s)
                        if abs(self._lio_world_pose[2] - self.land_handover_z) <= 0.10 and speed_mps <= 0.10:
                            if self._land_settle_since is None:
                                self._land_settle_since = sim_s
                            elif sim_s - self._land_settle_since >= 0.6:
                                self.adapter.request_land(sim_s)
                                self._land_cmd_sent = True
                                self._state_detail = 'PX4 AUTO_LAND handed over'
                        else:
                            self._land_settle_since = None
                    else:
                        self.adapter.poll_command_lifecycle(sim_s)
                        if vs.landed and vs.arming_state == PX4Constants.ARMING_STATE_STANDBY:
                            self._motion_state = 'LANDED'
                            self._state_detail = 'landed and disarmed confirmed'

                elif self._motion_state == 'ABORTED':
                    self._step_abort(sim_s)

            self._publish_status(sim_s, len(failures) == 0)

    def _step_abort(self, sim_s: float) -> None:
        vs = self.adapter.state
        if self._abort_phase == AbortPhase.MISSION_ABORTED:
            if not vs.is_armed:
                self._abort_phase = AbortPhase.SAFE_EXIT_COMPLETE
                return
            try:
                self.adapter.request_land(sim_s)
                self._abort_phase = AbortPhase.HANDOVER_REQUESTED
            except Exception as exc:
                self._state_detail = f'{self._state_detail} (land_req_failed:{exc})'
                # Keep MISSION_ABORTED so the next tick retries handover instead of masking failure.
        elif self._abort_phase in (AbortPhase.HANDOVER_REQUESTED, AbortPhase.AWAITING_PX4_CONFIRMATION):
            self.adapter.poll_command_lifecycle(sim_s)
            if vs.nav_state in (PX4Constants.NAVIGATION_STATE_AUTO_LAND, PX4Constants.NAVIGATION_STATE_DESCEND):
                self._abort_phase = AbortPhase.AWAITING_PX4_CONFIRMATION
            if vs.landed and not vs.is_armed:
                self._abort_phase = AbortPhase.SAFE_EXIT_COMPLETE

    @property
    def backend_mode(self) -> MotionBackendMode:
        return MotionBackendMode(self.mode.value)

    def get_feedback(self, health_ok: bool = True) -> MotionFeedback:
        vs = self.adapter.state
        if self._lio_world_pose is not None:
            px, py, pz, pyaw = self._lio_world_pose
        else:
            px, py, pz, pyaw = (0.0, 0.0, 0.0, 0.0)
        dist_m = 0.0
        yaw_err = 0.0
        if self.tracker.active_request is not None and self._lio_world_pose is not None:
            fw = self.tracker.active_request.waypoints[-1]
            dist_m = float(math.dist(self._lio_world_pose[:3], fw[:3]))
            yaw_err = float(abs(wrap_angle(fw[3] - self._lio_world_pose[3])))
        return MotionFeedback(
            backend=self.mode.value,
            state=self._motion_state,
            armed=bool(vs.is_armed),
            offboard_active=bool(vs.is_offboard),
            landed=bool(vs.landed),
            failsafe=bool(vs.failsafe),
            ekf_ev_active=bool(self._uorb_ev_active or self._ev_fused),
            position_world_enu=(px, py, pz),
            yaw_rad=pyaw,
            velocity_world_enu=(
                float(self._lio_world_vel[0]),
                float(self._lio_world_vel[1]),
                float(self._lio_world_vel[2]),
            ),
            active_goal_id=self.tracker.active_goal_id,
            active_path_version=int(self.tracker.active_revision),
            active_waypoint_index=int(self.tracker.waypoint_index),
            total_waypoints=int(self.tracker.total_waypoints),
            goal_status=self.tracker.goal_status,
            distance_to_goal_m=dist_m,
            yaw_error_rad=yaw_err,
            goal_reached=(self.tracker.goal_status == GOAL_STATUS_SUCCEEDED),
            control_authorized=bool(self.safety_guard.last_verdict.allow_control),
            abort_phase=self._abort_phase.value,
            health_ok=bool(health_ok),
            message=self._state_detail,
        )

    def _publish_status(self, sim_s: float, health_ok: bool) -> None:
        msg = feedback_to_motion_status_msg(
            self.get_feedback(health_ok=health_ok), self.get_clock().now().to_msg()
        )
        self._status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UnifiedSITLMotionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._timer.cancel()
        executor.shutdown()
        try:
            summary = node.recorder.evaluate()
            if node.recorder.output_dir is not None:
                out = node.recorder.output_dir / f'{node.recorder.metadata.test_id}_summary.json'
                out.write_text(json.dumps(summary, indent=2), encoding='utf-8')
            node.recorder.close()
        except Exception as exc:
            print(f'[sitl_motion_node] Failed to write telemetry summary: {exc}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
