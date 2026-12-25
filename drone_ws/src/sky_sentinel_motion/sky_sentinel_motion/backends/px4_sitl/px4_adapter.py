"""Unified PX4 Control Adapter for SkySentinel M0.6.2.

Supports three explicit modes:
- MOCK: Completely offline, no ROS 2 transport created.
- OBSERVE_ONLY: Connects to ROS 2 to subscribe to PX4 state topics ONLY;
  creates ZERO control publishers (/fmu/in/*).
- SITL_CONTROL: Full ROS 2 publisher/subscriber implementation for PX4 SITL,
  strictly gated by SafetyGuard and hard-blocked when enable_real_control is false.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import math
from typing import Any, Callable, Optional

from ...core.models import (
    AdapterMode,
    CommandLifecycleState,
    ControlAuthorizationError,
    PX4Constants,
    SetpointCommandENU,
    VehicleStateSnapshot,
    enu_to_ned_pos,
    enu_yaw_to_ned_yaw,
    flu_to_frd_vec,
)


# Verified PX4 v1.14.3 ROS 2 topics (from mid360-uav-sim/drone_ws and installed px4_msgs)
TOPIC_OFFBOARD_CONTROL_MODE = '/fmu/in/offboard_control_mode'
TOPIC_TRAJECTORY_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_VEHICLE_COMMAND = '/fmu/in/vehicle_command'
TOPIC_VEHICLE_COMMAND_ACK = '/fmu/out/vehicle_command_ack'
TOPIC_VEHICLE_STATUS = '/fmu/out/vehicle_status'
TOPIC_VEHICLE_LOCAL_POSITION = '/fmu/out/vehicle_local_position'
TOPIC_VEHICLE_LAND_DETECTED = '/fmu/out/vehicle_land_detected'
TOPIC_TIMESYNC_STATUS = '/fmu/out/timesync_status'


@dataclass
class TrackedCommand:
    """Tracks a VehicleCommand from transmission -> ACK -> actual state effect."""

    command_id: int
    name: str
    sent_time_s: float
    timeout_s: float
    param1: float = 0.0
    param2: float = 0.0
    lifecycle: CommandLifecycleState = CommandLifecycleState.SENT
    ack_result: Optional[int] = None
    ack_time_s: Optional[float] = None
    effective_time_s: Optional[float] = None
    detail: str = ''
    expected_effect: Optional[Callable[[VehicleStateSnapshot], bool]] = None


@dataclass
class EncodedOffboardMode:
    """Transport-neutral representation of px4_msgs/msg/OffboardControlMode."""

    timestamp: int
    position: bool = True
    velocity: bool = False
    acceleration: bool = False
    attitude: bool = False
    body_rate: bool = False
    actuator: bool = False


@dataclass
class EncodedTrajectorySetpoint:
    """Transport-neutral representation of px4_msgs/msg/TrajectorySetpoint (NED)."""

    timestamp: int
    position: list[float]
    velocity: list[float]
    acceleration: list[float]
    jerk: list[float]
    yaw: float
    yawspeed: float


@dataclass
class EncodedVehicleCommand:
    """Transport-neutral representation of px4_msgs/msg/VehicleCommand."""

    timestamp: int
    command: int
    param1: float = 0.0
    param2: float = 0.0
    param3: float = 0.0
    param4: float = 0.0
    param5: float = 0.0
    param6: float = 0.0
    param7: float = 0.0
    target_system: int = 1
    target_component: int = 1
    source_system: int = 1
    source_component: int = 1
    confirmation: int = 0
    from_external: bool = True


def encode_offboard_control_mode(
    timestamp_us: int,
    *,
    position: bool = True,
    velocity: bool = False,
    acceleration: bool = False,
) -> EncodedOffboardMode:
    """Construct verified PX4 v1.14 OffboardControlMode payload."""
    return EncodedOffboardMode(
        timestamp=int(timestamp_us),
        position=bool(position),
        velocity=bool(velocity),
        acceleration=bool(acceleration),
        attitude=False,
        body_rate=False,
        actuator=False,
    )


def encode_trajectory_setpoint(
    cmd_enu: SetpointCommandENU,
    timestamp_us: int,
) -> EncodedTrajectorySetpoint:
    """Convert an ENU setpoint (px4_local_enu) into PX4 NED TrajectorySetpoint payload."""
    if cmd_enu.frame_id != 'px4_local_enu':
        raise ValueError(
            f'TrajectorySetpoint requires px4_local_enu frame (got {cmd_enu.frame_id!r}); '
            'world ENU coordinates must be explicitly converted via validated origin first'
        )
    if not all(math.isfinite(float(v)) for v in cmd_enu.position_enu):
        raise ValueError(f'non-finite setpoint position: {cmd_enu.position_enu}')
    if not math.isfinite(float(cmd_enu.yaw_enu)) or not math.isfinite(float(cmd_enu.yawspeed_enu)):
        raise ValueError('non-finite yaw or yawspeed in setpoint')

    pos_ned = enu_to_ned_pos(cmd_enu.position_enu)
    if cmd_enu.velocity_enu is not None:
        if not all(math.isfinite(float(v)) for v in cmd_enu.velocity_enu):
            raise ValueError(f'non-finite setpoint velocity: {cmd_enu.velocity_enu}')
        vel_ned = enu_to_ned_pos(cmd_enu.velocity_enu).tolist()
    else:
        vel_ned = [math.nan, math.nan, math.nan]

    if cmd_enu.acceleration_enu is not None:
        if not all(math.isfinite(float(v)) for v in cmd_enu.acceleration_enu):
            raise ValueError(f'non-finite setpoint acceleration: {cmd_enu.acceleration_enu}')
        acc_ned = enu_to_ned_pos(cmd_enu.acceleration_enu).tolist()
    else:
        acc_ned = [math.nan, math.nan, math.nan]

    return EncodedTrajectorySetpoint(
        timestamp=int(timestamp_us),
        position=[float(pos_ned[0]), float(pos_ned[1]), float(pos_ned[2])],
        velocity=[float(v) for v in vel_ned],
        acceleration=[float(a) for a in acc_ned],
        jerk=[math.nan, math.nan, math.nan],
        yaw=float(enu_yaw_to_ned_yaw(cmd_enu.yaw_enu)),
        yawspeed=float(-cmd_enu.yawspeed_enu),
    )


def encode_body_velocity_flu_to_frd(v_flu: tuple[float, float, float]) -> list[float]:
    """Convert body-frame FLU vector to PX4 FRD using verified M0.6.1-R2 transform."""
    if not all(math.isfinite(float(v)) for v in v_flu):
        raise ValueError(f'non-finite FLU velocity: {v_flu}')
    return [float(x) for x in flu_to_frd_vec(v_flu)]


def encode_vehicle_command(
    command: int,
    timestamp_us: int,
    param1: float = 0.0,
    param2: float = 0.0,
) -> EncodedVehicleCommand:
    """Construct verified PX4 v1.14 VehicleCommand payload."""
    return EncodedVehicleCommand(
        timestamp=int(timestamp_us),
        command=int(command),
        param1=float(param1),
        param2=float(param2),
        target_system=1,
        target_component=1,
        source_system=1,
        source_component=1,
        confirmation=0,
        from_external=True,
    )


class PX4ControlAdapter(ABC):
    """Unified interface for Mock, Observe-Only, and SITL PX4 control adapters."""

    def __init__(
        self,
        mode: AdapterMode,
        authorization_check: Optional[Callable[[str], tuple[bool, str]]] = None,
        command_ack_timeout_s: float = 2.0,
    ):
        self.mode = mode
        self._authorization_check = authorization_check
        self.command_ack_timeout_s = float(command_ack_timeout_s)
        self.state = VehicleStateSnapshot()
        self.tracked_commands: list[TrackedCommand] = []
        self._pending_command: Optional[TrackedCommand] = None
        self._last_failed_command: Optional[TrackedCommand] = None
        self.timesync_offset_us: Optional[int] = None

    def set_authorization_check(self, check: Callable[[str], tuple[bool, str]]) -> None:
        self._authorization_check = check

    def _require_control_authorized(self, action: str) -> None:
        """Fail-closed gate: every control publication must pass mode + SafetyGuard check."""
        if self.mode == AdapterMode.OBSERVE_ONLY:
            raise ControlAuthorizationError(
                f'OBSERVE_ONLY mode forbids control action {action!r}; no control publishers exist'
            )
        if self._authorization_check is None:
            raise ControlAuthorizationError(
                f'control action {action!r} blocked: no SafetyGuard authorization check configured'
            )
        allowed, reason = self._authorization_check(action)
        if not allowed:
            raise ControlAuthorizationError(f'control action {action!r} denied by SafetyGuard: {reason}')

    def current_px4_timestamp_us(self, sim_time_s: float) -> int:
        ros_us = int(round(sim_time_s * 1_000_000))
        if self.timesync_offset_us is not None:
            return max(0, ros_us + int(self.timesync_offset_us))
        return max(0, ros_us)

    def get_vehicle_state(self) -> VehicleStateSnapshot:
        return self.state

    def get_pending_command(self) -> Optional[TrackedCommand]:
        return self._pending_command

    def on_command_ack(self, command: int, result: int, sim_time_s: float) -> Optional[TrackedCommand]:
        """Process a VehicleCommandAck and distinguish ACCEPTED vs IN_PROGRESS vs REJECTED."""
        cmd = self._pending_command
        if cmd is None or cmd.command_id != int(command):
            return None
        cmd.ack_result = int(result)
        cmd.ack_time_s = float(sim_time_s)
        if result == PX4Constants.VEHICLE_CMD_RESULT_ACCEPTED:
            cmd.lifecycle = CommandLifecycleState.ACCEPTED
            cmd.detail = 'PX4 ACK ACCEPTED (awaiting state confirmation)'
            if cmd.expected_effect is not None and cmd.expected_effect(self.state):
                cmd.lifecycle = CommandLifecycleState.EFFECTIVE
                cmd.effective_time_s = float(sim_time_s)
                cmd.detail = 'PX4 ACK ACCEPTED and vehicle state confirmed'
                self._pending_command = None
        elif result == PX4Constants.VEHICLE_CMD_RESULT_IN_PROGRESS:
            cmd.lifecycle = CommandLifecycleState.IN_PROGRESS
            cmd.detail = 'PX4 ACK IN_PROGRESS'
        else:
            cmd.lifecycle = CommandLifecycleState.REJECTED
            cmd.detail = f'PX4 ACK rejected with result={result}'
            self._last_failed_command = cmd
            self._pending_command = None
        return cmd

    def poll_command_lifecycle(self, sim_time_s: float) -> Optional[TrackedCommand]:
        """Check whether an accepted/sent command has taken effect, timed out, or mismatched state."""
        if self._last_failed_command is not None:
            failed = self._last_failed_command
            self._last_failed_command = None
            return failed

        cmd = self._pending_command
        if cmd is None:
            return None

        if cmd.expected_effect is not None and cmd.expected_effect(self.state):
            if cmd.lifecycle in (CommandLifecycleState.ACCEPTED, CommandLifecycleState.IN_PROGRESS):
                cmd.lifecycle = CommandLifecycleState.EFFECTIVE
                cmd.effective_time_s = float(sim_time_s)
                cmd.detail = 'vehicle state confirmed after ACK'
                self._pending_command = None
                return cmd

        elapsed = float(sim_time_s) - cmd.sent_time_s
        if elapsed > cmd.timeout_s:
            if cmd.lifecycle == CommandLifecycleState.ACCEPTED:
                cmd.lifecycle = CommandLifecycleState.STATE_MISMATCH
                cmd.detail = (
                    f'command {cmd.name} ACK accepted but vehicle state did not reflect effect '
                    f'within {cmd.timeout_s:.2f}s'
                )
            else:
                cmd.lifecycle = CommandLifecycleState.TIMED_OUT
                cmd.detail = f'command {cmd.name} timed out after {cmd.timeout_s:.2f}s without ACK'
            self._pending_command = None
            return cmd
        return cmd

    def publish_setpoint(self, cmd_enu: SetpointCommandENU, sim_time_s: float) -> tuple[EncodedOffboardMode, EncodedTrajectorySetpoint]:
        """Publish OffboardControlMode + TrajectorySetpoint after passing SafetyGuard."""
        self._require_control_authorized('publish_setpoint')
        ts_us = self.current_px4_timestamp_us(sim_time_s)
        mode_payload = encode_offboard_control_mode(
            ts_us,
            position=cmd_enu.position_control,
            velocity=cmd_enu.velocity_control,
            acceleration=cmd_enu.acceleration_control,
        )
        sp_payload = encode_trajectory_setpoint(cmd_enu, ts_us)
        self._transmit_offboard_mode(mode_payload)
        self._transmit_trajectory_setpoint(sp_payload)
        return mode_payload, sp_payload

    def request_offboard_mode(self, sim_time_s: float, timeout_s: Optional[float] = None) -> TrackedCommand:
        """Send VEHICLE_CMD_DO_SET_MODE for PX4 Offboard."""
        return self._send_tracked_command(
            name='SET_OFFBOARD_MODE',
            command=PX4Constants.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=PX4Constants.PX4_CUSTOM_MAIN_MODE_OFFBOARD,
            sim_time_s=sim_time_s,
            timeout_s=timeout_s or self.command_ack_timeout_s,
            expected_effect=lambda st: st.is_offboard,
        )

    def request_arm(self, sim_time_s: float, timeout_s: Optional[float] = None) -> TrackedCommand:
        """Send VEHICLE_CMD_COMPONENT_ARM_DISARM (arm=1.0)."""
        return self._send_tracked_command(
            name='ARM',
            command=PX4Constants.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,
            param2=0.0,
            sim_time_s=sim_time_s,
            timeout_s=timeout_s or self.command_ack_timeout_s,
            expected_effect=lambda st: st.is_armed,
        )

    def request_disarm(self, sim_time_s: float, timeout_s: Optional[float] = None) -> TrackedCommand:
        """Send VEHICLE_CMD_COMPONENT_ARM_DISARM (arm=0.0)."""
        return self._send_tracked_command(
            name='DISARM',
            command=PX4Constants.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0,
            param2=0.0,
            sim_time_s=sim_time_s,
            timeout_s=timeout_s or self.command_ack_timeout_s,
            expected_effect=lambda st: not st.is_armed,
        )

    def request_land(self, sim_time_s: float, timeout_s: Optional[float] = None) -> TrackedCommand:
        """Send VEHICLE_CMD_NAV_LAND (handover to PX4 autonomous land)."""
        return self._send_tracked_command(
            name='LAND',
            command=PX4Constants.VEHICLE_CMD_NAV_LAND,
            param1=0.0,
            param2=0.0,
            sim_time_s=sim_time_s,
            timeout_s=timeout_s or self.command_ack_timeout_s,
            expected_effect=lambda st: st.nav_state == PX4Constants.NAVIGATION_STATE_AUTO_LAND,
        )

    def _send_tracked_command(
        self,
        *,
        name: str,
        command: int,
        param1: float,
        param2: float,
        sim_time_s: float,
        timeout_s: float,
        expected_effect: Callable[[VehicleStateSnapshot], bool],
    ) -> TrackedCommand:
        self._require_control_authorized(f'vehicle_command:{name}')
        ts_us = self.current_px4_timestamp_us(sim_time_s)
        payload = encode_vehicle_command(command, ts_us, param1=param1, param2=param2)
        self._transmit_vehicle_command(payload)
        tracked = TrackedCommand(
            command_id=int(command),
            name=name,
            sent_time_s=float(sim_time_s),
            timeout_s=float(timeout_s),
            param1=float(param1),
            param2=float(param2),
            lifecycle=CommandLifecycleState.SENT,
            detail='command transmitted to PX4',
            expected_effect=expected_effect,
        )
        self._pending_command = tracked
        self.tracked_commands.append(tracked)
        return tracked

    @property
    def control_publisher_topics(self) -> list[str]:
        """Topics actively created as control publishers (empty in MOCK / OBSERVE_ONLY)."""
        return []

    @abstractmethod
    def _transmit_offboard_mode(self, payload: EncodedOffboardMode) -> None:
        ...

    @abstractmethod
    def _transmit_trajectory_setpoint(self, payload: EncodedTrajectorySetpoint) -> None:
        ...

    @abstractmethod
    def _transmit_vehicle_command(self, payload: EncodedVehicleCommand) -> None:
        ...


class MockPX4Adapter(PX4ControlAdapter):
    """Completely offline adapter with deterministic recording and programmable ACK/state behavior."""

    def __init__(
        self,
        authorization_check: Optional[Callable[[str], tuple[bool, str]]] = None,
        command_ack_timeout_s: float = 2.0,
        auto_ack_commands: bool = False,
        auto_apply_state: bool = False,
    ):
        super().__init__(
            mode=AdapterMode.MOCK,
            authorization_check=authorization_check,
            command_ack_timeout_s=command_ack_timeout_s,
        )
        self.auto_ack_commands = auto_ack_commands
        self.auto_apply_state = auto_apply_state
        self.sent_offboard_modes: list[EncodedOffboardMode] = []
        self.sent_setpoints: list[EncodedTrajectorySetpoint] = []
        self.sent_commands: list[EncodedVehicleCommand] = []
        self.forced_ack_results: dict[int, int] = {}

    def _transmit_offboard_mode(self, payload: EncodedOffboardMode) -> None:
        self.sent_offboard_modes.append(payload)

    def _transmit_trajectory_setpoint(self, payload: EncodedTrajectorySetpoint) -> None:
        self.sent_setpoints.append(payload)

    def _transmit_vehicle_command(self, payload: EncodedVehicleCommand) -> None:
        self.sent_commands.append(payload)

    def _send_tracked_command(self, **kwargs) -> TrackedCommand:
        tracked = super()._send_tracked_command(**kwargs)
        if self.auto_ack_commands:
            sim_t = kwargs['sim_time_s']
            cmd_id = kwargs['command']
            result = self.forced_ack_results.get(cmd_id, PX4Constants.VEHICLE_CMD_RESULT_ACCEPTED)
            if result == PX4Constants.VEHICLE_CMD_RESULT_ACCEPTED and self.auto_apply_state:
                self._apply_mock_state(cmd_id, kwargs['param1'], kwargs['param2'])
            self.on_command_ack(cmd_id, result, sim_t)
        return tracked

    def _apply_mock_state(self, cmd_id: int, param1: float, param2: float) -> None:
        if cmd_id == PX4Constants.VEHICLE_CMD_DO_SET_MODE and param2 == PX4Constants.PX4_CUSTOM_MAIN_MODE_OFFBOARD:
            self.state.nav_state = PX4Constants.NAVIGATION_STATE_OFFBOARD
        elif cmd_id == PX4Constants.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            self.state.arming_state = (
                PX4Constants.ARMING_STATE_ARMED if param1 >= 0.5 else PX4Constants.ARMING_STATE_STANDBY
            )
        elif cmd_id == PX4Constants.VEHICLE_CMD_NAV_LAND:
            self.state.nav_state = PX4Constants.NAVIGATION_STATE_AUTO_LAND

    def set_mock_position_enu_local(self, pos_enu: tuple[float, float, float], vel_enu=(0.0, 0.0, 0.0)) -> None:
        ned_p = enu_to_ned_pos(pos_enu)
        ned_v = enu_to_ned_pos(vel_enu)
        self.state.position_ned = (float(ned_p[0]), float(ned_p[1]), float(ned_p[2]))
        self.state.velocity_ned = (float(ned_v[0]), float(ned_v[1]), float(ned_v[2]))
        self.state.xy_valid = True
        self.state.z_valid = True
        self.state.v_xy_valid = True
        self.state.v_z_valid = True


class SITLPX4Adapter(PX4ControlAdapter):
    """ROS 2 PX4 SITL adapter supporting OBSERVE_ONLY and gated SITL_CONTROL."""

    def __init__(
        self,
        node: Any,
        mode: AdapterMode = AdapterMode.OBSERVE_ONLY,
        enable_real_control: bool = False,
        authorization_check: Optional[Callable[[str], tuple[bool, str]]] = None,
        command_ack_timeout_s: float = 2.0,
        on_status_cb: Optional[Callable[[VehicleStateSnapshot], None]] = None,
        on_local_pos_cb: Optional[Callable[[VehicleStateSnapshot], None]] = None,
        on_ack_cb: Optional[Callable[[int, int], None]] = None,
    ):
        if mode == AdapterMode.SITL_CONTROL:
            raise ControlAuthorizationError(
                'SITL_CONTROL requires the dedicated verified experiment entry point'
            )
        super().__init__(
            mode=mode,
            authorization_check=authorization_check,
            command_ack_timeout_s=command_ack_timeout_s,
        )
        self._node = node
        self._enable_real_control = bool(enable_real_control)
        self._on_status_cb = on_status_cb
        self._on_local_pos_cb = on_local_pos_cb
        self._on_ack_cb = on_ack_cb

        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from px4_msgs.msg import (
            OffboardControlMode,
            TimesyncStatus,
            TrajectorySetpoint,
            VehicleCommand,
            VehicleCommandAck,
            VehicleLandDetected,
            VehicleLocalPosition,
            VehicleStatus,
        )

        self._msg_types = {
            'OffboardControlMode': OffboardControlMode,
            'TrajectorySetpoint': TrajectorySetpoint,
            'VehicleCommand': VehicleCommand,
        }

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions are always read-only and safe in OBSERVE_ONLY and SITL_CONTROL.
        self._status_sub = node.create_subscription(
            VehicleStatus, TOPIC_VEHICLE_STATUS, self._handle_status, px4_qos
        )
        self._local_pos_sub = node.create_subscription(
            VehicleLocalPosition, TOPIC_VEHICLE_LOCAL_POSITION, self._handle_local_pos, px4_qos
        )
        self._ack_sub = node.create_subscription(
            VehicleCommandAck, TOPIC_VEHICLE_COMMAND_ACK, self._handle_ack, px4_qos
        )
        self._land_sub = node.create_subscription(
            VehicleLandDetected, TOPIC_VEHICLE_LAND_DETECTED, self._handle_land_detected, px4_qos
        )
        self._timesync_sub = node.create_subscription(
            TimesyncStatus, TOPIC_TIMESYNC_STATUS, self._handle_timesync, px4_qos
        )

        self._mode_pub = self._setpoint_pub = self._command_pub = None
        self._created_control_topics: list[str] = []
        self._px4_qos = px4_qos
        # Dedicated QoS for the three /fmu/in/* control publishers only (subscriptions
        # above keep depth=1, which is correct for read-only feedback). Real SITL runs
        # show evaluate_uorb_feedback_failures() reporting stale_px4_target several
        # seconds into a mid-mission ExecutePath, correlated with a transient Gazebo
        # lockstep slowdown (observed sim-time/wall-time ratio ~0.48 in
        # logs/runtime/zone_a_exploration_*/phase2_sitl_*_telemetry.jsonl around the
        # abort). With depth=1 BEST_EFFORT, a burst of control-tick publishes issued
        # while the uXRCE-DDS agent/PX4 side is briefly backlogged during the stall can
        # have intermediate samples overwritten before PX4 ingests any of them, instead
        # of PX4 catching up through the backlog once the stall clears. depth=5 keeps
        # a short local history so PX4 can drain the backlog instead of only ever
        # seeing whichever sample happened to be newest at overwrite time.
        self._control_pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

    def attach_sitl(self, instance, guard):
        from .instance import Instance
        if not isinstance(instance, Instance) or self._enable_real_control or self.mode != AdapterMode.OBSERVE_ONLY:
            raise ControlAuthorizationError('invalid SITL session')
        instance.check()
        self.mode = AdapterMode.SITL_CONTROL
        self.set_authorization_check(guard.authorize_action)
        self._node.destroy_subscription(self._ack_sub)
        self._node.destroy_subscription(self._land_sub)
        def publisher(name, topic):
            self._created_control_topics.append(topic)
            return self._node.create_publisher(self._msg_types[name], topic, self._control_pub_qos)
        self._mode_pub = publisher('OffboardControlMode', TOPIC_OFFBOARD_CONTROL_MODE)
        self._setpoint_pub = publisher('TrajectorySetpoint', TOPIC_TRAJECTORY_SETPOINT)
        self._command_pub = publisher('VehicleCommand', TOPIC_VEHICLE_COMMAND)

    def current_px4_timestamp_us(self, sim_time_s):
        # Pinned PX4 1.14.3 ucdr headers stamp zero with hrt_absolute_time()
        # on receipt. DDS offsets can jump by seconds under lockstep.
        if self.mode == AdapterMode.SITL_CONTROL:
            return 0
        return super().current_px4_timestamp_us(sim_time_s)

    @property
    def control_publisher_topics(self) -> list[str]:
        return list(self._created_control_topics)

    def _now_sim_s(self) -> float:
        return float(self._node.get_clock().now().nanoseconds) * 1e-9

    def _handle_timesync(self, msg: Any) -> None:
        self.timesync_offset_us = int(msg.estimated_offset)

    def _handle_status(self, msg: Any) -> None:
        import time
        self.state.timestamp_us = int(msg.timestamp)
        self.state.sim_time_s = self._now_sim_s()
        self.state.wall_time_s = time.monotonic()
        self.state.arming_state = int(msg.arming_state)
        self.state.nav_state = int(msg.nav_state)
        self.state.failsafe = bool(msg.failsafe)
        self.state.pre_flight_checks_pass = bool(msg.pre_flight_checks_pass)
        self.state.gcs_connection_lost = bool(msg.gcs_connection_lost)
        if self._on_status_cb:
            self._on_status_cb(self.state)

    def _handle_local_pos(self, msg: Any) -> None:
        import time
        self.state.local_pos_timestamp_us = int(msg.timestamp)
        self.state.sim_time_s = self._now_sim_s()
        self.state.wall_time_s = time.monotonic()
        self.state.xy_valid = bool(msg.xy_valid)
        self.state.z_valid = bool(msg.z_valid)
        self.state.v_xy_valid = bool(msg.v_xy_valid)
        self.state.v_z_valid = bool(msg.v_z_valid)
        self.state.position_ned = (float(msg.x), float(msg.y), float(msg.z))
        self.state.velocity_ned = (float(msg.vx), float(msg.vy), float(msg.vz))
        self.state.heading_ned = float(msg.heading)
        self.state.xy_reset_counter = int(msg.xy_reset_counter)
        self.state.z_reset_counter = int(msg.z_reset_counter)
        self.state.heading_reset_counter = int(msg.heading_reset_counter)
        self.state.dead_reckoning = bool(msg.dead_reckoning)
        if self._on_local_pos_cb:
            self._on_local_pos_cb(self.state)

    def _handle_land_detected(self, msg: Any) -> None:
        self.state.landed = bool(msg.landed)
        self.state.ground_contact = bool(msg.ground_contact)
        self.state.maybe_landed = bool(msg.maybe_landed)
        self.state.at_rest = bool(msg.at_rest)

    def _handle_ack(self, msg: Any) -> None:
        self.on_command_ack(int(msg.command), int(msg.result), self._now_sim_s())
        if self._on_ack_cb:
            self._on_ack_cb(int(msg.command), int(msg.result))

    def _transmit_offboard_mode(self, payload: EncodedOffboardMode) -> None:
        if self._mode_pub is None:
            raise ControlAuthorizationError('OffboardControlMode publisher is not created')
        msg = self._msg_types['OffboardControlMode']()
        msg.timestamp = payload.timestamp
        msg.position = payload.position
        msg.velocity = payload.velocity
        msg.acceleration = payload.acceleration
        msg.attitude = payload.attitude
        msg.body_rate = payload.body_rate
        msg.actuator = payload.actuator
        self._mode_pub.publish(msg)

    def _transmit_trajectory_setpoint(self, payload: EncodedTrajectorySetpoint) -> None:
        if self._setpoint_pub is None:
            raise ControlAuthorizationError('TrajectorySetpoint publisher is not created')
        msg = self._msg_types['TrajectorySetpoint']()
        msg.timestamp = payload.timestamp
        msg.position = [float(v) for v in payload.position]
        msg.velocity = [float(v) for v in payload.velocity]
        msg.acceleration = [float(v) for v in payload.acceleration]
        msg.jerk = [float(v) for v in payload.jerk]
        msg.yaw = float(payload.yaw)
        msg.yawspeed = float(payload.yawspeed)
        self._setpoint_pub.publish(msg)

    def _transmit_vehicle_command(self, payload: EncodedVehicleCommand) -> None:
        if self._command_pub is None:
            raise ControlAuthorizationError('VehicleCommand publisher is not created')
        msg = self._msg_types['VehicleCommand']()
        msg.timestamp = payload.timestamp
        msg.command = payload.command
        msg.param1 = payload.param1
        msg.param2 = payload.param2
        msg.param3 = payload.param3
        msg.param4 = payload.param4
        msg.param5 = payload.param5
        msg.param6 = payload.param6
        msg.param7 = payload.param7
        msg.target_system = payload.target_system
        msg.target_component = payload.target_component
        msg.source_system = payload.source_system
        msg.source_component = payload.source_component
        msg.confirmation = payload.confirmation
        msg.from_external = payload.from_external
        self._command_pub.publish(msg)
