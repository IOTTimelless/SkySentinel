"""Unit tests for the formal sky_sentinel_mapping ROS 2 package."""
from pathlib import Path
import unittest

import numpy as np

from sky_sentinel_mapping import (
    CELL_FREE,
    CELL_OCCUPIED,
    CELL_UNKNOWN,
    Volume,
    find_read_tree_binary,
    verify_snapshot_metadata,
)
from sky_sentinel_mapping.ros_interface.occupancy_grid_adapter import (
    layers_to_occupancy_grids,
)


REPO = Path(__file__).resolve().parents[2]
TUNNEL_BT = REPO / "config/maps/zone_c/tunnel.bt"


class MappingPackageTest(unittest.TestCase):
    def test_read_tree_binary_installed(self):
        binary = find_read_tree_binary()
        self.assertTrue(binary.is_file())
        self.assertEqual(binary.name, "read_tree")

    def test_volume_preserves_tristate_and_versioning(self):
        meta = verify_snapshot_metadata(TUNNEL_BT)
        self.assertEqual(meta["frame"], "camera_init")
        vol = Volume(TUNNEL_BT)
        unique = set(np.unique(vol.cells).tolist())
        self.assertEqual(unique, {CELL_UNKNOWN, CELL_FREE, CELL_OCCUPIED})

        base_version = vol.version_id
        # Verify UNKNOWN is never downgraded to FREE (0) in six-layer projections.
        layers = list(layers_to_occupancy_grids(vol))
        self.assertEqual(len(layers), 6)
        for grid in layers:
            arr = np.frombuffer(grid.data, dtype=np.int8)
            self.assertIn(-1, arr)

        # Apply an occupied key and verify version changes and reset restores base.
        free_idx = np.argwhere(vol.cells == CELL_FREE)[0]
        k, j, i = int(free_idx[0]), int(free_idx[1]), int(free_idx[2])
        updated_version = vol.apply_occupied_keys([(i, j, k)], invalidate_column_free=True)
        self.assertNotEqual(updated_version, base_version)
        self.assertEqual(vol.cells[k, j, i], CELL_OCCUPIED)

        restored_version = vol.reset_to_base()
        self.assertEqual(restored_version, base_version)


if __name__ == "__main__":
    unittest.main()
