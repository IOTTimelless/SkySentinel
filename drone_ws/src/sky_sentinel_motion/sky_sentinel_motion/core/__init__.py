"""Core platform-agnostic motion models, state machine, safety guard, and path tracker."""
from .dds_time import dds_sample_us, epoch_sample_us
from .health_monitor import HealthLevel, HealthMonitor, HealthMonitorConfig, HealthSnapshot, SourceHealth
from .models import (
    AdapterMode,
    CommandLifecycleState,
    ControlAuthorizationError,
    IsolatedSITLRuntime,
    PX4Constants,
    PreflightVerdict,
    REPO_ROOT,
    SetpointCommandENU,
    UNDERLAY_ROOT,
    VehicleStateSnapshot,
    get_motion_config_dir,
)
from .path_tracker import PathRequest, TrackerTickResult, TunnelEnvelope, UnifiedPathTracker, wrap_angle
from .ports import (
    MotionBackendMode,
    MotionBackendProtocol,
    MotionCommandResult,
    MotionFeedback,
)
from .safety_guard import ControlOwnershipLease, SafetyGuard, SafetyGuardVerdict
from .state_machine import AbortPhase, MotionFSMConfig, MotionState, MotionStateMachine, StateTransitionRecord
from .trajectory_manager import (
    CoordinateOriginNotCalibratedError,
    TrajectoryBounds,
    TrajectoryManager,
    TrajectorySegment,
    TrajectoryValidationReport,
)

__all__ = [
    'AbortPhase',
    'AdapterMode',
    'CommandLifecycleState',
    'ControlAuthorizationError',
    'ControlOwnershipLease',
    'CoordinateOriginNotCalibratedError',
    'HealthLevel',
    'HealthMonitor',
    'HealthMonitorConfig',
    'HealthSnapshot',
    'IsolatedSITLRuntime',
    'MotionFSMConfig',
    'MotionState',
    'MotionStateMachine',
    'PX4Constants',
    'PathRequest',
    'PreflightVerdict',
    'REPO_ROOT',
    'SafetyGuard',
    'SafetyGuardVerdict',
    'SetpointCommandENU',
    'SourceHealth',
    'StateTransitionRecord',
    'TrackerTickResult',
    'TrajectoryBounds',
    'TrajectoryManager',
    'TrajectorySegment',
    'TrajectoryValidationReport',
    'TunnelEnvelope',
    'UNDERLAY_ROOT',
    'UnifiedPathTracker',
    'VehicleStateSnapshot',
    'dds_sample_us',
    'epoch_sample_us',
    'get_motion_config_dir',
    'wrap_angle',
]
