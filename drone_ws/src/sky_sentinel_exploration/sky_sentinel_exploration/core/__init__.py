"""Core exploration logic: control isolation audit, termination policy, and tunnel zone coverage."""
from .control_isolation import IsolationCheckResult, audit_control_isolation
from .termination_policy import (
    ExplorationHistory,
    TerminationConfig,
    TerminationEvaluator,
    TerminationReason,
    TrajectoryRecord,
)
from .tunnel_zones import (
    ExplorationCoverageTracker,
    WorldAnchor,
    ZoneBounds,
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
