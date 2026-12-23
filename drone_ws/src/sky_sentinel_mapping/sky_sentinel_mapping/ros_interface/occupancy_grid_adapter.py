"""ROS 2 OccupancyGrid adapter for pure-NumPy Volume slice projections."""
from __future__ import annotations

from typing import Iterable

from nav_msgs.msg import OccupancyGrid

from sky_sentinel_mapping.core.volume import HEIGHTS, STEP, Volume


def slice_to_occupancy_grid(
    values,
    resolution: float,
    origin_xy: tuple[float, float],
    frame_id: str = "camera_init",
) -> OccupancyGrid:
    """Convert a single pure-NumPy int8 (height, width) slice to OccupancyGrid."""
    grid = OccupancyGrid()
    grid.header.frame_id = frame_id
    grid.info.resolution = float(resolution)
    grid.info.height, grid.info.width = values.shape
    grid.info.origin.position.x = float(origin_xy[0])
    grid.info.origin.position.y = float(origin_xy[1])
    grid.info.origin.orientation.w = 1.0
    grid.data.frombytes(values.tobytes())
    return grid


def layers_to_occupancy_grids(
    volume: Volume,
    edge_margin: float = STEP / 2,
    heights: Iterable[float] = HEIGHTS,
):
    """Yield OccupancyGrid projections for a Volume without downgrading UNKNOWN to FREE."""
    for _z, values, res, origin_xy, frame_id in volume.slice_arrays(
        edge_margin=edge_margin,
        heights=heights,
    ):
        yield slice_to_occupancy_grid(values, res, origin_xy, frame_id=frame_id)
