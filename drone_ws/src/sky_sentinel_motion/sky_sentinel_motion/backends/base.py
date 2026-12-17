"""Backward-compatible re-export of core motion backend ports.

Canonical definitions live in ``sky_sentinel_motion.core.ports``.
"""
from ..core.ports import (
    MotionBackendMode,
    MotionBackendProtocol,
    MotionCommandResult,
    MotionFeedback,
)

__all__ = [
    'MotionBackendMode',
    'MotionBackendProtocol',
    'MotionCommandResult',
    'MotionFeedback',
]
