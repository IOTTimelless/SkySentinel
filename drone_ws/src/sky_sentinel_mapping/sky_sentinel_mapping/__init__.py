"""SkySentinel mapping, coordinate anchoring, tri-state voxel map, and snapshot management."""

from sky_sentinel_mapping.world_math import anchor_from_sample, stable_anchor

try:
    from sky_sentinel_mapping.volume import (
        CELL_FREE,
        CELL_OCCUPIED,
        CELL_UNKNOWN,
        HEIGHTS,
        RADIUS,
        STEP,
        Volume,
        find_read_tree_binary,
    )
    from sky_sentinel_mapping.snapshot import save_snapshot, verify_snapshot_metadata
except ImportError:  # Allow pure-Python submodules (transforms/time_align/geometry) without ROS 2.
    pass

__all__ = [
    "CELL_UNKNOWN",
    "CELL_FREE",
    "CELL_OCCUPIED",
    "HEIGHTS",
    "RADIUS",
    "STEP",
    "Volume",
    "find_read_tree_binary",
    "save_snapshot",
    "verify_snapshot_metadata",
    "anchor_from_sample",
    "stable_anchor",
]
