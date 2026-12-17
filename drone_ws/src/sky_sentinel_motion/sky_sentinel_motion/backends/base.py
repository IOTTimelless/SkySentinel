"""Unified execution backend contract for SkySentinel Motion.

All motion backends (MOCK, KINEMATIC, OBSERVE_ONLY, SITL_CONTROL) share these
data models and runtime interface expectations so upper layers (Navigation and
Mission) never couple to Gazebo or PX4 implementation details.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Protocol, Sequence, Tuple, runtime_checkable


class MotionBackendMode(str, Enum):
    """Canonical execution backend modes."""

    MOCK = 'MOCK'
    KINEMATIC = 'KINEMATIC'
    OBSERVE_ONLY = 'OBSERVE_ONLY'
    SITL_CONTROL = 'SITL_CONTROL'


@dataclass
class MotionFeedback:
    """Normalized backend motion feedback reported via /sky_sentinel/motion/status."""

    backend: str
    state: str
    armed: bool
    offboard_active: bool
    landed: bool
    position_world_enu: Tuple[float, float, float]
    yaw_rad: float
    active_path_version: int = 0
    goal_reached: bool = False
    control_authorized: bool = False
    abort_phase: str = 'NONE'
    health_ok: bool = True
    message: str = ''


@dataclass
class MotionCommandResult:
    """Normalized result returned by backend command/path requests."""

    accepted: bool
    state: str
    message: str = ''
    blocking_reasons: list[str] = field(default_factory=list)


@runtime_checkable
class MotionBackendProtocol(Protocol):
    """Unified contract implemented by Motion execution backends."""

    @property
    def backend_mode(self) -> MotionBackendMode:
        """Return the active execution backend mode."""
        ...

    def get_feedback(self) -> MotionFeedback:
        """Return the latest normalized motion feedback snapshot."""
        ...

    def execute_waypoints(
        self,
        waypoints_world_enu: Sequence[Tuple[float, float, float]],
        *,
        path_version: int,
        target_yaw_rad: float | None = None,
    ) -> MotionCommandResult:
        """Submit a versioned world-ENU waypoint path for execution."""
        ...

    def abort(self, reason: str) -> MotionCommandResult:
        """Abort active motion safely and transition to fail-closed hold/land."""
        ...
