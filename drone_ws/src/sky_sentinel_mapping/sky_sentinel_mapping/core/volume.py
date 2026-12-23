"""Tri-state 3D voxel volume, Euclidean Distance Transform, clearance checks, and six-layer projection.

Cell state semantics (immutable):
  0 = UNKNOWN (absent OcTree node; treated as non-free / blocked)
  1 = FREE    (known free voxel)
  2 = OCCUPIED (known occupied voxel)
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path
from typing import Iterable, Optional

import numpy as np
from scipy.ndimage import distance_transform_edt

CELL_UNKNOWN = 0
CELL_FREE = 1
CELL_OCCUPIED = 2

HEIGHTS = (1.0, 1.25, 1.5, 1.75, 2.0, 2.25)
RADIUS = 0.454  # Rounded up from M0.6.3 IMU-centred collision sphere.
STEP = 0.03


def find_read_tree_binary() -> Path:
    """Locate the installed C++ read_tree binary via ament_index or build tree."""
    env_override = os.environ.get("SKY_SENTINEL_READ_TREE_BIN")
    if env_override:
        p = Path(env_override)
        if p.is_file():
            return p

    try:
        from ament_index_python.packages import get_package_prefix

        prefix = Path(get_package_prefix("sky_sentinel_mapping"))
        candidate = prefix / "lib" / "sky_sentinel_mapping" / "read_tree"
        if candidate.is_file():
            return candidate
    except Exception:
        pass

    # Fallback: sibling build directory in development checkout
    for parent in Path(__file__).resolve().parents:
        for rel in (
            "drone_ws/install/sky_sentinel_mapping/lib/sky_sentinel_mapping/read_tree",
            "drone_ws/build/sky_sentinel_mapping/read_tree",
            "drone_ws/build/m2_tools/read_tree",
        ):
            candidate = parent / rel
            if candidate.is_file():
                return candidate

    raise FileNotFoundError(
        "read_tree binary not found; build sky_sentinel_mapping with colcon build"
    )


def apply_occupied_keys_to_volume(
    volume,
    keys: Iterable[Iterable[int]],
    *,
    invalidate_column_free: bool = True,
):
    """Apply occupied voxel keys (i, j, k) to a Volume (or duck-typed cells/refresh object)."""
    nz, ny, nx = volume.cells.shape
    columns = set()
    for key in keys:
        i, j, k = int(key[0]), int(key[1]), int(key[2])
        if 0 <= k < nz and 0 <= j < ny and 0 <= i < nx:
            columns.add((j, i))
    if invalidate_column_free and columns:
        for j, i in columns:
            col = volume.cells[:, j, i]
            col[col == CELL_FREE] = CELL_UNKNOWN
    for key in keys:
        i, j, k = int(key[0]), int(key[1]), int(key[2])
        if 0 <= k < nz and 0 <= j < ny and 0 <= i < nx:
            volume.cells[k, j, i] = CELL_OCCUPIED
    return volume.refresh()


class Volume:
    """Bounded tri-state 3D voxel grid with 3D EDT clearance and versioned digest."""

    def __init__(self, bt: Path | str, reader: Optional[Path | str] = None):
        bt_path = Path(bt)
        reader_path = Path(reader) if reader is not None else find_read_tree_binary()
        if not reader_path.is_file():
            raise FileNotFoundError(f"read_tree binary not found: {reader_path}")

        meta_path = bt_path.with_suffix(".json")
        meta = json.loads(meta_path.read_text())
        self.meta = meta
        self.bt_path = bt_path
        self.version = hashlib.sha256(bt_path.read_bytes()).hexdigest()
        if self.version != meta["version"] or meta["frame"] != "camera_init":
            raise ValueError("map integrity or frame mismatch")

        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp) / "voxels"
            grid = subprocess.check_output(
                [str(reader_path), str(bt_path), str(raw)], text=True
            ).split()
            self.res = float(grid[6])
            if abs(self.res - meta["resolution"]) > 1e-7:
                raise ValueError("resolution mismatch")
            self.origin = np.array(grid[:3], dtype=int) * self.res
            self.cells = np.fromfile(raw, dtype=np.uint8).reshape(
                tuple(map(int, grid[3:6]))[::-1]
            )
        self.base_cells = self.cells.copy()
        self.refresh()

    def refresh(self) -> str:
        """Recompute 3D EDT against non-free space (UNKNOWN and OCCUPIED) and update version_id."""
        # A 1-voxel shell represents out-of-map space (treated as UNKNOWN / blocked).
        inside = np.pad(self.cells == CELL_FREE, 1, constant_values=False)
        self.dist = distance_transform_edt(inside)[1:-1, 1:-1, 1:-1] * self.res
        self.version_id = (
            self.version
            + ":"
            + hashlib.sha256(self.cells.tobytes()).hexdigest()[:16]
        )
        return self.version_id

    def reset_to_base(self) -> str:
        """Restore cells to the immutable base snapshot and recompute EDT."""
        self.cells[:] = self.base_cells
        return self.refresh()

    def apply_occupied_keys(
        self,
        keys: Iterable[Iterable[int]],
        *,
        invalidate_column_free: bool = True,
    ) -> str:
        """Apply dynamic occupied voxel keys (i, j, k) and optionally invalidate occluded columns."""
        return apply_occupied_keys_to_volume(
            self, keys, invalidate_column_free=invalidate_column_free
        )

    def clearance(self, xyz) -> float:
        """Conservative lower bound on obstacle clearance (m) for sphere of RADIUS."""
        xyz_arr = np.asarray(xyz, dtype=float)
        ijk = np.floor((xyz_arr - self.origin) / self.res).astype(int)
        if np.any(ijk < 0) or np.any(ijk >= self.cells.shape[::-1]):
            return -RADIUS
        shift = float(np.linalg.norm(xyz_arr - (self.origin + (ijk + 0.5) * self.res)))
        return float(self.dist[tuple(ijk[::-1])] - self.res * math.sqrt(3) / 2 - shift - RADIUS)

    def segment(self, a, b) -> float:
        """Conservative swept-sphere clearance lower bound along segment [a, b]."""
        length = math.dist(a, b)
        n = max(1, math.ceil(length / STEP))
        # Distance to a closed obstacle is 1-Lipschitz between samples.
        return min(self.clearance(p) for p in np.linspace(a, b, n + 1)) - length / (2 * n)

    def layers(self, edge_margin: float = STEP / 2, heights: Iterable[float] = HEIGHTS):
        """Yield six-layer OccupancyGrid projections without downgrading UNKNOWN to FREE."""
        from nav_msgs.msg import OccupancyGrid

        for z in heights:
            k = math.floor((z - self.origin[2]) / self.res)
            grid = OccupancyGrid()
            grid.header.frame_id = "camera_init"
            grid.info.resolution = self.res
            grid.info.height, grid.info.width = self.cells.shape[1:]
            grid.info.origin.position.x, grid.info.origin.position.y = (
                float(self.origin[0]),
                float(self.origin[1]),
            )
            grid.info.origin.orientation.w = 1.0
            values = np.full(self.cells.shape[1:], -1, dtype=np.int8)
            if 0 <= k < len(self.cells):
                shift = abs(z - self.origin[2] - (k + 0.5) * self.res)
                # Extra half-edge allowance protects transitions between cells.
                safe = self.dist[k] > RADIUS + self.res * math.sqrt(3) / 2 + shift + edge_margin
                values[safe] = 0
                values[self.cells[k] == CELL_OCCUPIED] = 100
            grid.data.frombytes(values.tobytes())
            yield grid
