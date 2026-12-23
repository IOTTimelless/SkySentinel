"""ROS 2 Octomap message adapter for sky_sentinel_mapping.core.snapshot."""
from __future__ import annotations

from pathlib import Path
from typing import Sequence

from sky_sentinel_mapping.core.snapshot import BinaryOctreeSnapshot, save_snapshot_bytes

_DEFAULT_EXTRA_SOURCE_DIRS = (Path("drone_ws/src/sky_sentinel_exploration"),)


def octomap_msg_to_snapshot(msg) -> BinaryOctreeSnapshot:
    """Convert an octomap_msgs.msg.Octomap message into a pure BinaryOctreeSnapshot."""
    raw_data = msg.data.tobytes() if hasattr(msg.data, "tobytes") else bytes(msg.data)
    return BinaryOctreeSnapshot(
        data=raw_data,
        resolution=float(msg.resolution),
        frame_id=str(msg.header.frame_id),
        stamp=(int(msg.header.stamp.sec), int(msg.header.stamp.nanosec)),
        octree_id=str(msg.id),
        binary=bool(msg.binary),
    )


def save_octomap_msg(
    msg,
    output: Path | str,
    *,
    world_from_map_xyz=(4.0, 14.0, 0.055),
    world_from_map_yaw_rad: float = 0.0,
    source: str = "Mid-360 native sensor rays, TF at cloud stamp",
    extra_source_dirs: Sequence[Path | str] = _DEFAULT_EXTRA_SOURCE_DIRS,
) -> dict:
    """Convert an Octomap ROS message and save it as a versioned .bt + .json snapshot."""
    return save_snapshot_bytes(
        octomap_msg_to_snapshot(msg),
        output,
        world_from_map_xyz=world_from_map_xyz,
        world_from_map_yaw_rad=world_from_map_yaw_rad,
        source=source,
        extra_source_dirs=extra_source_dirs,
    )
