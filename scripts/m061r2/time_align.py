"""Compatibility shim: canonical implementation lives in sky_sentinel_mapping.core.time_align."""
from sky_sentinel_mapping.core.time_align import (
    AlignmentResult,
    SeriesAudit,
    align_by_sim_timestamp,
    audit_timestamps,
)

__all__ = [
    "AlignmentResult",
    "SeriesAudit",
    "align_by_sim_timestamp",
    "audit_timestamps",
]
