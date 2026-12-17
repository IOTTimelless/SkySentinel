"""SkySentinel Mode A (FUEL) exploration adaptation, coverage tracking, and supervision."""
from .core import (
    ExplorationCoverageTracker,
    ExplorationHistory,
    IsolationCheckResult,
    TerminationConfig,
    TerminationEvaluator,
    TerminationReason,
    TrajectoryRecord,
    WorldAnchor,
    ZoneBounds,
    audit_control_isolation,
    classify_tunnel_zones,
    primary_tunnel_zone,
)

__all__ = [
    'ExplorationCoverageTracker',
    'ExplorationHistory',
    'IsolationCheckResult',
    'TerminationConfig',
    'TerminationEvaluator',
    'TerminationReason',
    'TrajectoryRecord',
    'WorldAnchor',
    'ZoneBounds',
    'audit_control_isolation',
    'classify_tunnel_zones',
    'primary_tunnel_zone',
]
