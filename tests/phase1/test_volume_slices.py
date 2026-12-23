"""Pure-Python (ROS-independent) unit tests for Volume.slice_arrays()."""
from __future__ import annotations

import unittest
from pathlib import Path

import numpy as np

from sky_sentinel_mapping.core.volume import (
    CELL_FREE,
    CELL_OCCUPIED,
    CELL_UNKNOWN,
    HEIGHTS,
    Volume,
    find_read_tree_binary,
)


class VolumeSliceArraysTest(unittest.TestCase):
    def test_slice_arrays_preserves_unknown_occupied_and_metadata(self):
        # Construct a synthetic Volume without invoking ROS or read_tree subprocess.
        vol = Volume.__new__(Volume)
        vol.version = "synthetic"
        vol.res = 0.2
        vol.origin = np.array([0.0, 0.0, 0.0], dtype=float)
        # 15 layers in Z (0.0..3.0m), 12x12 in XY so interior voxel has > RADIUS clearance.
        vol.cells = np.full((15, 12, 12), CELL_FREE, dtype=np.uint8)
        vol.cells[:, 0, :] = CELL_UNKNOWN
        vol.cells[6, 5, 5] = CELL_OCCUPIED
        vol.base_cells = vol.cells.copy()
        vol.refresh()

        slices = list(vol.slice_arrays())
        self.assertEqual(len(slices), len(HEIGHTS))
        for expected_z, (z, values, res, origin_xy, frame_id) in zip(HEIGHTS, slices):
            self.assertAlmostEqual(z, expected_z)
            self.assertEqual(values.dtype, np.int8)
            self.assertEqual(values.shape, (12, 12))
            self.assertAlmostEqual(res, 0.2)
            self.assertEqual(origin_xy, (0.0, 0.0))
            self.assertEqual(frame_id, "camera_init")
            # UNKNOWN border row must never be downgraded to FREE (0).
            self.assertTrue(np.all(values[0, :] == -1))

        # Layer covering z=1.25m is k = floor(1.25 / 0.2) = 6, where (5, 5) is OCCUPIED.
        z_125_values = slices[1][1]
        self.assertEqual(int(z_125_values[5, 5]), 100)

    def test_out_of_bounds_height_is_all_unknown(self):
        vol = Volume.__new__(Volume)
        vol.version = "synthetic"
        vol.res = 0.2
        vol.origin = np.array([0.0, 0.0, 0.0], dtype=float)
        vol.cells = np.full((4, 3, 3), CELL_FREE, dtype=np.uint8)
        vol.base_cells = vol.cells.copy()
        vol.refresh()

        slices = list(vol.slice_arrays(heights=(5.0,)))
        self.assertEqual(len(slices), 1)
        _z, values, _res, _origin_xy, frame_id = slices[0]
        self.assertEqual(frame_id, "camera_init")
        self.assertTrue(np.all(values == -1))

    def test_find_read_tree_binary_env_override_without_ament(self):
        fake = Path(__file__).resolve()
        import os

        prev = os.environ.get("SKY_SENTINEL_READ_TREE_BIN")
        try:
            os.environ["SKY_SENTINEL_READ_TREE_BIN"] = str(fake)
            self.assertEqual(find_read_tree_binary(), fake)
        finally:
            if prev is None:
                os.environ.pop("SKY_SENTINEL_READ_TREE_BIN", None)
            else:
                os.environ["SKY_SENTINEL_READ_TREE_BIN"] = prev


if __name__ == "__main__":
    unittest.main()
