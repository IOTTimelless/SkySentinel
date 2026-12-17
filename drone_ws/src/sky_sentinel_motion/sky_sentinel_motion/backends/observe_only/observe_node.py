"""ROS 2 main node for SkySentinel M0.6.2 controlled motion test system.

Default runtime mode is OBSERVE_ONLY with enable_real_control=false:
- Subscribes to /clock, /livox/lidar, /livox/imu, /Odometry, /sky_sentinel/gt/*,
  and PX4 /fmu/out/* topics.
- Creates ZERO /fmu/in/* control publishers in OBSERVE_ONLY mode.
- Runs continuous HealthMonitor, SafetyGuard, TelemetryRecorder, and RViz2 MotionVisualizer.
- Strictly isolates Ground Truth away from control logic (evaluation & visualization only).
"""
from __future__ import annotations

import json
from pathlib import Path
import time
from typing import Any, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2
from sky_sentinel_msgs.msg import MotionStatus
import signal
import tf2_ros

from ...core.health_monitor import HealthMonitor
from ...core.models import (
    REPO_ROOT,
    UNDERLAY_ROOT,
    AdapterMode,
    ControlAuthorizationError,
    VehicleStateSnapshot,
    get_motion_config_dir,
    transform_point,
)
from ...core.ports import MotionBackendMode, MotionFeedback
from ...core.safety_guard import SafetyGuard
from ...core.state_machine import MotionFSMConfig, MotionStateMachine
from ...core.trajectory_manager import TrajectoryManager
from ...monitoring.telemetry_recorder import TelemetryRecorder
from ...monitoring.visualizer import MotionVisualizer
from ...ros_interface.conversions import CONTROL_TOPICS_MONITORED, feedback_to_motion_status_msg
from ..px4_sitl.preflight import run_live_preflight
from ..px4_sitl.px4_adapter import (
    SITLPX4Adapter,
    TOPIC_OFFBOARD_CONTROL_MODE,
    TOPIC_TRAJECTORY_SETPOINT,
    TOPIC_VEHICLE_COMMAND,
)


class MotionNode(Node):
    """Unified ROS 2 node for OBSERVE_ONLY integration and gated SITL_CONTROL."""

    def __init__(self):
        super().__init__('sky_sentinel_motion_node')

        cfg_dir = get_motion_config_dir()
        default_traj = str(cfg_dir / 'candidate_trajectory.json')
        default_policy = str(cfg_dir / 'px4_safety_policy.json')

        self.declare_parameter('mode', AdapterMode.OBSERVE_ONLY.value)
        self.declare_parameter('enable_real_control', False)
        self.declare_parameter('auto_write_px4_parameters', False)
        self.declare_parameter('trajectory_config', default_traj)
        self.declare_parameter('px4_policy_path', default_policy)
        self.declare_parameter('px4_root', str(UNDERLAY_ROOT / 'PX4-Autopilot'))
        self.declare_parameter('px4_workdir', '')
        self.declare_parameter('telemetry_dir', str(REPO_ROOT / 'logs/m062_telemetry'))
        self.declare_parameter('test_id', f'm062_observe_{int(time.time())}')
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('lidar_topic', '/livox/lidar/pointcloud')
        self.declare_parameter('imu_topic', '/drone/imu/data')
        self.declare_parameter('lio_odom_topic', '/Odometry')
        self.declare_parameter('gt_imu_topic', '/sky_sentinel/gt/imu_pose')

        mode_str = str(self.get_parameter('mode').value).upper()
        self.mode = AdapterMode(mode_str)
        self.enable_real_control = bool(self.get_parameter('enable_real_control').value)
        self.auto_write_px4_parameters = bool(self.get_parameter('auto_write_px4_parameters').value)

        # Hard fail-closed enforcement for M0.6.2
        if self.mode == AdapterMode.SITL_CONTROL and not self.enable_real_control:
            raise ControlAuthorizationError(
                'SITL_CONTROL mode requested while enable_real_control=false; refusing to start'
            )

        self.trajectory = TrajectoryManager.from_file(self.get_parameter('trajectory_config').value)
        self.trajectory_report = self.trajectory.validate()
        self.health = HealthMonitor()
        self.safety_guard = SafetyGuard(
            owner_node=self.get_name(),
            mode=self.mode,
            enable_real_control=self.enable_real_control,
            auto_write_px4_parameters=self.auto_write_px4_parameters,
        )

        # Run read-only PX4 binary/policy preflight (never writes PX4 params)
        policy_path = Path(str(self.get_parameter('px4_policy_path').value))
        px4_root = Path(str(self.get_parameter('px4_root').value))
        px4_workdir_str = str(self.get_parameter('px4_workdir').value).strip()
        px4_workdir = Path(px4_workdir_str) if px4_workdir_str else None
        self.preflight_verdict = (
            run_live_preflight(policy_path, px4_root, px4_workdir)
            if policy_path.is_file()
            else None
        )

        self.adapter = SITLPX4Adapter(
            self,
            mode=self.mode,
            enable_real_control=self.enable_real_control,
            authorization_check=self.safety_guard.authorize_action,
            on_status_cb=self._on_px4_status,
            on_local_pos_cb=self._on_px4_local_pos,
        )
        self.fsm = MotionStateMachine(self.adapter, self.trajectory, MotionFSMConfig())

        telemetry_dir = Path(str(self.get_parameter('telemetry_dir').value))
        test_id = str(self.get_parameter('test_id').value)
        self.recorder = TelemetryRecorder(
            test_id=test_id,
            mode=self.mode.value,
            config_version=self.trajectory.config_version,
            output_dir=telemetry_dir,
            px4_binary_sha256=(
                self.preflight_verdict.binary_info.get('sha256') if self.preflight_verdict else None
            ),
            px4_git_commit=(
                self.preflight_verdict.binary_info.get('git_commit') if self.preflight_verdict else None
            ),
        )
        self.visualizer = MotionVisualizer(self, frame_id='world')

        # TF2 listener for world -> camera_init (one-shot anchor established by m05_world_anchor.py)
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._world_to_camera_init: Optional[tuple[tuple[float, float, float], tuple[float, float, float, float]]] = None

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self._clock_sub = self.create_subscription(Clock, '/clock', self._on_clock, sensor_qos)
        self._lidar_sub = self.create_subscription(
            PointCloud2, str(self.get_parameter('lidar_topic').value), self._on_lidar, 10
        )
        self._imu_sub = self.create_subscription(
            Imu, str(self.get_parameter('imu_topic').value), self._on_imu, 10
        )
        self._lio_sub = self.create_subscription(
            Odometry, str(self.get_parameter('lio_odom_topic').value), self._on_lio_odom, 10
        )
        # Ground Truth subscription is STRICTLY routed to TelemetryRecorder & MotionVisualizer, NEVER to FSM/control.
        self._gt_sub = self.create_subscription(
            Odometry, str(self.get_parameter('gt_imu_topic').value), self._on_gt_imu, 10
        )

        # Read-only unified motion status publisher (NEVER publishes /fmu/in/*).
        self._status_pub = self.create_publisher(MotionStatus, '/sky_sentinel/motion/status', 20)

        self._latest_sim_s: float = 0.0
        self._latest_lio_world: Optional[tuple[float, float, float]] = None
        self._last_viz_wall_s: float = 0.0
        self._last_health_ok: bool = False
        self._last_guard_allowed: bool = False
        self._last_blocking_summary: str = 'observe_only'

        rate_hz = max(1.0, float(self.get_parameter('control_rate_hz').value))
        self._timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(
            f'SkySentinel MotionTestNode started in mode={self.mode.value} '
            f'(enable_real_control={self.enable_real_control}, '
            f'control_publishers={self.adapter.control_publisher_topics})'
        )

    @property
    def backend_mode(self) -> MotionBackendMode:
        return MotionBackendMode(self.mode.value)

    def get_feedback(self) -> MotionFeedback:
        vs = self.adapter.state
        pos = self._latest_lio_world if self._latest_lio_world is not None else (0.0, 0.0, 0.0)
        return MotionFeedback(
            backend=self.mode.value,
            state=self.fsm.state.value,
            armed=bool(vs.is_armed),
            offboard_active=bool(vs.is_offboard),
            landed=bool(vs.landed),
            failsafe=bool(vs.failsafe),
            position_world_enu=pos,
            yaw_rad=0.0,
            goal_status='OBSERVE_ONLY',
            control_authorized=bool(self._last_guard_allowed),
            abort_phase=self.fsm.abort_phase.value,
            health_ok=bool(self._last_health_ok),
            message=self._last_blocking_summary,
        )

    @staticmethod
    def _stamp_to_ns(stamp: Any) -> int:
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def _on_clock(self, msg: Clock) -> None:
        sim_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        self._latest_sim_s = sim_s
        self.health.update_clock(sim_s, time.monotonic())

    def _on_lidar(self, msg: PointCloud2) -> None:
        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        pt_count = int(msg.width) * int(msg.height)
        self.health.update_lidar(stamp_ns * 1e-9, time.monotonic(), pt_count)

    def _on_imu(self, msg: Imu) -> None:
        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        self.health.update_imu(
            stamp_ns * 1e-9,
            time.monotonic(),
            (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z),
            (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z),
        )

    def _on_lio_odom(self, msg: Odometry) -> None:
        wall_t = time.monotonic()
        stamp_ns = self._stamp_to_ns(msg.header.stamp)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        pos_cam = (float(p.x), float(p.y), float(p.z))
        quat = (float(q.x), float(q.y), float(q.z), float(q.w))
        self.health.update_lio(stamp_ns * 1e-9, wall_t, pos_cam, quat)

        if self._world_to_camera_init is not None:
            t_wc, q_wc = self._world_to_camera_init
            p_w = transform_point(t_wc, q_wc, pos_cam)
            pos_w = (float(p_w[0]), float(p_w[1]), float(p_w[2]))
            self._latest_lio_world = pos_w
            self.recorder.record_lio_world(stamp_ns, wall_t, pos_w, ref_point='body')
            self.visualizer.publish_lio_point(pos_w, msg.header.stamp)

    def _on_gt_imu(self, msg: Odometry) -> None:
        # Evaluation & visualization ONLY — never fed to HealthMonitor control input or FSM.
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
        )
        # Calibrate PX4 local origin once from validated LIO world pose (NEVER from GT)
        if not self.trajectory.has_validated_origin and self._latest_lio_world is not None and snap.xy_valid and snap.z_valid:
            loc_enu = snap.position_enu_local
            origin_w = (
                self._latest_lio_world[0] - loc_enu[0],
                self._latest_lio_world[1] - loc_enu[1],
                self._latest_lio_world[2] - loc_enu[2],
            )
            self.trajectory.set_validated_px4_origin_world_enu(origin_w)

        pos_w = None
        if self.trajectory.has_validated_origin and snap.xy_valid and snap.z_valid:
            pos_w = self.trajectory.px4_local_enu_to_world_enu(snap.position_enu_local)
            self.visualizer.publish_px4_point(pos_w, self.get_clock().now().to_msg())

        self.recorder.record_px4_local(
            int(round(snap.sim_time_s * 1e9)),
            snap.wall_time_s,
            snap.position_ned,
            pos_world_enu=pos_w,
            xy_valid=snap.xy_valid,
            z_valid=snap.z_valid,
        )

    def _poll_tf_and_control_graph(self, wall_t: float) -> None:
        # 1. Check TF world -> camera_init availability
        try:
            tf_msg = self._tf_buffer.lookup_transform('world', 'camera_init', rclpy.time.Time())
            t = tf_msg.transform.translation
            r = tf_msg.transform.rotation
            if self._world_to_camera_init is None:
                self._world_to_camera_init = (
                    (float(t.x), float(t.y), float(t.z)),
                    (float(r.x), float(r.y), float(r.z), float(r.w)),
                )
            self.health.update_tf_status(True, wall_t)
        except Exception:
            self.health.update_tf_status(self._world_to_camera_init is not None, wall_t)

        # 2. Continuous control-source uniqueness check via ROS 2 topic graph
        external_pubs: dict[str, list[str]] = {}
        own_name = self.get_name()
        for topic in CONTROL_TOPICS_MONITORED:
            infos = self.get_publishers_info_by_topic(topic)
            others = [info.node_name for info in infos if info.node_name != own_name]
            if others:
                external_pubs[topic] = others
        self.health.update_control_publishers(external_pubs, wall_t)

    def _on_timer(self) -> None:
        wall_t = time.monotonic()
        self._poll_tf_and_control_graph(wall_t)

        health_snap = self.health.evaluate(wall_t)
        guard_verdict = self.safety_guard.evaluate(
            preflight=self.preflight_verdict,
            health=health_snap,
            trajectory_report=self.trajectory_report,
            operator_authorized=False,
            coordinate_origin_calibrated=self.trajectory.has_validated_origin,
            current_pos_world_enu=self._latest_lio_world,
            bounds=self.trajectory.bounds,
        )

        # Advance FSM (in OBSERVE_ONLY it remains safely in IDLE / never publishes controls)
        self._last_health_ok = bool(health_snap.overall_healthy)
        self._last_guard_allowed = bool(guard_verdict.allow_control)
        self._last_blocking_summary = '; '.join(guard_verdict.blocking_reasons[:2]) or 'ok'
        self.fsm.tick(
            self._latest_sim_s,
            wall_t,
            precheck_ok=False,
            guard_allowed=guard_verdict.allow_control,
            guard_reasons=tuple(guard_verdict.blocking_reasons),
            health_failures=tuple(health_snap.active_failures),
        )
        self._status_pub.publish(
            feedback_to_motion_status_msg(self.get_feedback(), self.get_clock().now().to_msg())
        )

        # Periodic RViz2 target path, markers, and diagnostics (~2 Hz)
        if wall_t - self._last_viz_wall_s >= 0.5:
            self._last_viz_wall_s = wall_t
            stamp = self.get_clock().now().to_msg()
            self.visualizer.publish_target_trajectory(self.trajectory.dense_world_path(), stamp)
            self.visualizer.publish_markers(
                stamp=stamp,
                bounds=self.trajectory.bounds,
                current_target_world_enu=self.fsm.current_target_world_enu,
                fsm_state=self.fsm.state.value,
                abort_phase=self.fsm.abort_phase.value,
                mode=self.mode.value,
            )
            self.visualizer.publish_diagnostics(stamp, health_snap, self.fsm.state.value, guard_verdict.allow_control)
            self.recorder.record_health(
                int(round(self._latest_sim_s * 1e9)),
                wall_t,
                health_snap.overall_healthy,
                health_snap.active_failures,
            )

    def shutdown_and_summarize(self) -> dict[str, Any]:
        summary = self.recorder.evaluate()
        if self.recorder.output_dir is not None:
            out = self.recorder.output_dir / f'{self.recorder.metadata.test_id}_summary.json'
            out.write_text(json.dumps(summary, indent=2), encoding='utf-8')
        self.recorder.close()
        return summary


MotionTestNode = MotionNode


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = MotionNode()

    def _handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception as exc:
        if 'context is not valid' not in str(exc):
            raise
    finally:
        try:
            node.shutdown_and_summarize()
        except Exception as exc:
            print(f'[motion_node] Failed to write telemetry summary: {exc}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
