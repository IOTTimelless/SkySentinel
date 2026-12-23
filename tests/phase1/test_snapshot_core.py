"""Pure-Python (ROS-independent) unit tests for core.snapshot."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from sky_sentinel_mapping.core.snapshot import (
    BinaryOctreeSnapshot,
    save_snapshot_bytes,
    verify_snapshot_metadata,
)


class SnapshotCoreTests(unittest.TestCase):
    def _valid_snapshot(self) -> BinaryOctreeSnapshot:
        return BinaryOctreeSnapshot(
            data=b"\x01\x02\x03\x04",
            resolution=0.2,
            frame_id="camera_init",
            stamp=(12, 345_000_000),
        )

    def test_writes_header_bytes_and_verifies_sha256(self):
        with tempfile.TemporaryDirectory() as tmp:
            bt_path = Path(tmp) / "map.bt"
            snap = self._valid_snapshot()
            meta = save_snapshot_bytes(
                snap,
                bt_path,
                world_from_map_xyz=(1.0, 2.0, 3.0),
                world_from_map_yaw_rad=0.25,
            )
            raw = bt_path.read_bytes()
            self.assertTrue(raw.startswith(b"# Octomap OcTree binary file\nid OcTree\n"))
            self.assertTrue(raw.endswith(snap.data))
            self.assertEqual(meta["version"], hashlib.sha256(raw).hexdigest())
            self.assertEqual(meta["frame"], "camera_init")
            self.assertEqual(meta["stamp"], [12, 345_000_000])
            self.assertEqual(meta["world_from_map_xyz"], [1.0, 2.0, 3.0])
            self.assertAlmostEqual(meta["world_from_map_yaw_rad"], 0.25)
            self.assertEqual(meta["source_files_sha256"], {})
            verified = verify_snapshot_metadata(bt_path)
            self.assertEqual(verified["version"], meta["version"])

    def test_verify_rejects_corrupted_bt_and_wrong_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            bt_path = Path(tmp) / "map.bt"
            save_snapshot_bytes(self._valid_snapshot(), bt_path)

            bt_path.write_bytes(bt_path.read_bytes() + b"\xff")
            with self.assertRaisesRegex(ValueError, "integrity or frame mismatch"):
                verify_snapshot_metadata(bt_path)

            bt_path2 = Path(tmp) / "map2.bt"
            save_snapshot_bytes(self._valid_snapshot(), bt_path2)
            meta_path = bt_path2.with_suffix(".json")
            meta = json.loads(meta_path.read_text())
            meta["frame"] = "world"
            meta_path.write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError, "integrity or frame mismatch"):
                verify_snapshot_metadata(bt_path2)

    def test_rejects_invalid_frame_binary_empty_and_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            cases = [
                BinaryOctreeSnapshot(b"\x01", 0.2, "world", (1, 0)),
                BinaryOctreeSnapshot(b"\x01", 0.2, "camera_init", (1, 0), binary=False),
                BinaryOctreeSnapshot(b"", 0.2, "camera_init", (1, 0)),
                BinaryOctreeSnapshot(b"\x01", 0.2, "camera_init", (1, 0), octree_id="ColorOcTree"),
            ]
            for idx, snap in enumerate(cases):
                with self.assertRaisesRegex(ValueError, "empty or incompatible snapshot"):
                    save_snapshot_bytes(snap, Path(tmp) / f"bad_{idx}.bt")

    def test_exclusive_create_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            bt_path = Path(tmp) / "map.bt"
            save_snapshot_bytes(self._valid_snapshot(), bt_path)
            with self.assertRaises(FileExistsError):
                save_snapshot_bytes(self._valid_snapshot(), bt_path)

    def test_extra_source_dirs_optional(self):
        with tempfile.TemporaryDirectory() as tmp:
            src_dir = Path(tmp) / "pkg"
            src_dir.mkdir()
            sample = src_dir / "a.py"
            sample.write_text("VALUE = 1\n")
            bt_path = Path(tmp) / "map.bt"
            meta = save_snapshot_bytes(
                self._valid_snapshot(),
                bt_path,
                extra_source_dirs=(src_dir,),
            )
            self.assertIn(str(sample), meta["source_files_sha256"])


if __name__ == "__main__":
    unittest.main()
