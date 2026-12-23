"""Shared constants, package resource helpers, and re-exports from formal ROS 2 packages.

Zero sys.path injection and zero dependency on repository scripts/.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
import math
import os
from pathlib import Path
from typing import Optional

from sky_sentinel_mapping.core.geometry import audit as audit_sdf_geometry
from sky_sentinel_mapping.core.time_align import (
    AlignmentResult,
    SeriesAudit,
    align_by_sim_timestamp,
    audit_timestamps,
)
from sky_sentinel_mapping.core.transforms import (
    C_ENU_TO_NED,
    C_FLU_TO_FRD,
    C_FRD_TO_FLU,
    C_NED_TO_ENU,
    OneShotWorldAnchorGuard,
    assert_same_reference_point,
    compose_se3,
    enu_flu_to_ned_frd_quat,
    enu_to_ned_pos,
    flu_to_frd_vec,
    frd_to_flu_vec,
    invert_se3,
    ned_frd_to_enu_flu_quat,
    ned_to_enu_pos,
    transform_point,
)


@dataclass
class PreflightVerdict:
    """Platform-neutral PX4 safety preflight verdict consumed by SafetyGuard."""

    allow_real_control: bool
    enable_real_control_config: bool
    binary_verified: bool
    runtime_version_verified: bool
    parameters_verified: bool
    blocking_reasons: list[str] = field(default_factory=list)
    binary_info: dict = field(default_factory=dict)
    runtime_version: dict = field(default_factory=dict)
    observed_parameters: dict = field(default_factory=dict)


class IsolatedSITLRuntime(ABC):
    """Abstract isolation contract for verified SITL runtime instances."""

    @abstractmethod
    def check(self) -> None:
        """Verify runtime process and peer isolation invariants; raise on mismatch."""


def get_motion_config_dir() -> Path:
    """Locate the installed or source config directory of sky_sentinel_motion without ROS runtime imports."""
    install_root = os.environ.get('SKY_SENTINEL_INSTALL_ROOT', '').strip()
    prefixes: list[str] = []
    if install_root:
        prefixes.append(install_root)
    ament_prefix = os.environ.get('AMENT_PREFIX_PATH', '').strip()
    if ament_prefix:
        prefixes.extend(p for p in ament_prefix.split(os.pathsep) if p)
    for prefix in prefixes:
        for rel in (
            Path('sky_sentinel_motion') / 'share' / 'sky_sentinel_motion' / 'config',
            Path('share') / 'sky_sentinel_motion' / 'config',
        ):
            cfg_dir = Path(prefix) / rel
            if cfg_dir.is_dir():
                return cfg_dir
    return Path(__file__).resolve().parents[2] / 'config'


def find_repo_root() -> Optional[Path]:
    """Best-effort repository root discovery for optional git metadata recording."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / '.git').exists():
            return parent
    for cand in (Path('/workspace/SkySentinel'), Path('/data/workspace/SkySentinel')):
        if (cand / '.git').exists():
            return cand
    return None


def find_underlay_root() -> Path:
    """Resolve the read-only Underlay root from SKY_SENTINEL_UNDERLAY_ROOT or default path."""
    env_val = os.environ.get('SKY_SENTINEL_UNDERLAY_ROOT', '').strip()
    if env_val:
        return Path(env_val)
    return Path('/workspace/mid360-uav-sim')


REPO_ROOT = find_repo_root() or Path(__file__).resolve().parent.parent
UNDERLAY_ROOT = find_underlay_root()


class AdapterMode(str, Enum):
    """Runtime modes for the PX4 control adapter."""

    MOCK = 'MOCK'
    OBSERVE_ONLY = 'OBSERVE_ONLY'
    SITL_CONTROL = 'SITL_CONTROL'


class CommandLifecycleState(str, Enum):
    """Distinguishes command transmission, PX4 ack, and actual vehicle state effect."""

    SENT = 'SENT'
    ACCEPTED = 'ACCEPTED'
    IN_PROGRESS = 'IN_PROGRESS'
    REJECTED = 'REJECTED'
    TIMED_OUT = 'TIMED_OUT'
    EFFECTIVE = 'EFFECTIVE'
    STATE_MISMATCH = 'STATE_MISMATCH'


class ControlAuthorizationError(PermissionError):
    """Raised when any control publication is attempted without passing SafetyGuard."""


class PX4Constants:
    """Verified PX4 v1.14.3 uORB constants from installed px4_msgs."""

    # VehicleStatus.arming_state
    ARMING_STATE_INIT = 0
    ARMING_STATE_STANDBY = 1
    ARMING_STATE_ARMED = 2
    ARMING_STATE_STANDBY_ERROR = 3

    # VehicleStatus.nav_state
    NAVIGATION_STATE_MANUAL = 0
    NAVIGATION_STATE_ALTCTL = 1
    NAVIGATION_STATE_POSCTL = 2
    NAVIGATION_STATE_AUTO_LOITER = 4
    NAVIGATION_STATE_AUTO_RTL = 5
    NAVIGATION_STATE_DESCEND = 12
    NAVIGATION_STATE_TERMINATION = 13
    NAVIGATION_STATE_OFFBOARD = 14
    NAVIGATION_STATE_AUTO_TAKEOFF = 17
    NAVIGATION_STATE_AUTO_LAND = 18

    # VehicleCommand.command
    VEHICLE_CMD_NAV_RETURN_TO_LAUNCH = 20
    VEHICLE_CMD_NAV_LAND = 21
    VEHICLE_CMD_DO_SET_MODE = 176
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400

    # VehicleCommandAck.result
    VEHICLE_CMD_RESULT_ACCEPTED = 0
    VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED = 1
    VEHICLE_CMD_RESULT_DENIED = 2
    VEHICLE_CMD_RESULT_UNSUPPORTED = 3
    VEHICLE_CMD_RESULT_FAILED = 4
    VEHICLE_CMD_RESULT_IN_PROGRESS = 5
    VEHICLE_CMD_RESULT_CANCELLED = 6

    # PX4 standard custom main modes for VEHICLE_CMD_DO_SET_MODE (param1=1, param2=main_mode)
    PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6.0


@dataclass
class VehicleStateSnapshot:
    """Unified vehicle state feedback consumed by FSM, HealthMonitor, and Telemetry."""

    timestamp_us: int = 0
    sim_time_s: float = 0.0
    wall_time_s: float = 0.0
    arming_state: int = PX4Constants.ARMING_STATE_STANDBY
    nav_state: int = PX4Constants.NAVIGATION_STATE_MANUAL
    failsafe: bool = False
    pre_flight_checks_pass: bool = False
    gcs_connection_lost: bool = False

    # VehicleLocalPosition (PX4 local NED)
    local_pos_timestamp_us: int = 0
    xy_valid: bool = False
    z_valid: bool = False
    v_xy_valid: bool = False
    v_z_valid: bool = False
    position_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    velocity_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    heading_ned: float = 0.0
    xy_reset_counter: int = 0
    z_reset_counter: int = 0
    heading_reset_counter: int = 0
    dead_reckoning: bool = False

    # VehicleLandDetected
    landed: bool = True
    ground_contact: bool = True
    maybe_landed: bool = True
    at_rest: bool = True

    # Derived ENU local position (relative to PX4 local origin, NOT world frame!)
    @property
    def position_enu_local(self) -> tuple[float, float, float]:
        enu = ned_to_enu_pos(self.position_ned)
        return (float(enu[0]), float(enu[1]), float(enu[2]))

    @property
    def velocity_enu_local(self) -> tuple[float, float, float]:
        enu = ned_to_enu_pos(self.velocity_ned)
        return (float(enu[0]), float(enu[1]), float(enu[2]))

    @property
    def is_armed(self) -> bool:
        return self.arming_state == PX4Constants.ARMING_STATE_ARMED

    @property
    def is_offboard(self) -> bool:
        return self.nav_state == PX4Constants.NAVIGATION_STATE_OFFBOARD


@dataclass
class SetpointCommandENU:
    """Control setpoint expressed in PX4-local ENU frame (converted from World ENU via validated origin)."""

    position_enu: tuple[float, float, float]
    velocity_enu: Optional[tuple[float, float, float]] = None
    acceleration_enu: Optional[tuple[float, float, float]] = None
    yaw_enu: float = 0.0
    yawspeed_enu: float = 0.0
    position_control: bool = True
    velocity_control: bool = False
    acceleration_control: bool = False
    frame_id: str = 'px4_local_enu'


def wrap_pi(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def enu_yaw_to_ned_yaw(yaw_enu: float) -> float:
    """Convert yaw angle from ENU (0=East, +CCW) to NED (0=North, +CW)."""
    return wrap_pi(math.pi / 2.0 - float(yaw_enu))


def ned_yaw_to_enu_yaw(yaw_ned: float) -> float:
    """Convert yaw angle from NED (0=North, +CW) to ENU (0=East, +CCW)."""
    return wrap_pi(math.pi / 2.0 - float(yaw_ned))


__all__ = [
    'REPO_ROOT',
    'get_motion_config_dir',
    'AdapterMode',
    'CommandLifecycleState',
    'ControlAuthorizationError',
    'PX4Constants',
    'VehicleStateSnapshot',
    'SetpointCommandENU',
    'wrap_pi',
    'enu_yaw_to_ned_yaw',
    'ned_yaw_to_enu_yaw',
    'C_ENU_TO_NED',
    'C_NED_TO_ENU',
    'C_FLU_TO_FRD',
    'C_FRD_TO_FLU',
    'enu_to_ned_pos',
    'ned_to_enu_pos',
    'flu_to_frd_vec',
    'frd_to_flu_vec',
    'enu_flu_to_ned_frd_quat',
    'ned_frd_to_enu_flu_quat',
    'transform_point',
    'compose_se3',
    'invert_se3',
    'assert_same_reference_point',
    'OneShotWorldAnchorGuard',
    'SeriesAudit',
    'AlignmentResult',
    'audit_timestamps',
    'align_by_sim_timestamp',
    'PreflightVerdict',
    'evaluate_preflight',
    'inspect_local_px4',
    'run_live_preflight',
    'audit_sdf_geometry',
]
