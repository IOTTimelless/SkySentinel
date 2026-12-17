"""SkySentinel unified motion control, safety guard, and execution backends.

Subpackages:
- ``core``: Platform-agnostic models, 13-state FSM, AbortPhase, SafetyGuard,
  HealthMonitor, TrajectoryManager, UnifiedPathTracker, and DDS clock helpers.
- ``backends``: Unified backend contract (``base``) plus ``kinematic``,
  ``observe_only``, and ``px4_sitl`` implementations.
- ``monitoring``: Telemetry recording and RViz2 motion visualization.
- ``ros_interface``: Shared ROS 2 topic constants and quaternion/yaw helpers.
"""
from .backends.base import (
    MotionBackendMode,
    MotionBackendProtocol,
    MotionCommandResult,
    MotionFeedback,
)
from .core import (
    AbortPhase,
    AdapterMode,
    CommandLifecycleState,
    ControlAuthorizationError,
    HealthLevel,
    HealthMonitor,
    HealthSnapshot,
    IsolatedSITLRuntime,
    MotionFSMConfig,
    MotionState,
    MotionStateMachine,
    PX4Constants,
    PathRequest,
    PreflightVerdict,
    SafetyGuard,
    SafetyGuardVerdict,
    SetpointCommandENU,
    TrajectoryBounds,
    TrajectoryManager,
    TunnelEnvelope,
    UnifiedPathTracker,
    VehicleStateSnapshot,
)

__all__ = [
    'AbortPhase',
    'AdapterMode',
    'CommandLifecycleState',
    'ControlAuthorizationError',
    'HealthLevel',
    'HealthMonitor',
    'HealthSnapshot',
    'IsolatedSITLRuntime',
    'MotionBackendMode',
    'MotionBackendProtocol',
    'MotionCommandResult',
    'MotionFSMConfig',
    'MotionFeedback',
    'MotionState',
    'MotionStateMachine',
    'PX4Constants',
    'PathRequest',
    'PreflightVerdict',
    'SafetyGuard',
    'SafetyGuardVerdict',
    'SetpointCommandENU',
    'TrajectoryBounds',
    'TrajectoryManager',
    'TunnelEnvelope',
    'UnifiedPathTracker',
    'VehicleStateSnapshot',
]
