"""Targeted P2 fault-injection and override tests (no ROS/Gazebo/PX4 required)."""
from __future__ import annotations

from pathlib import Path
import sqlite3
import sys
import tempfile
import threading
import time
import unittest

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts"))
sys.path.insert(0, str(REPO_ROOT / "apps/ground_station/gateway"))

import archive_store as store_mod  # noqa: E402
import media_service  # noqa: E402
import skysentinel_runtime as rt  # noqa: E402


class TestFaultAndOverrides(unittest.TestCase):
    def test_apply_profile_overrides_valid_and_invalid(self) -> None:
        base = rt.read_profile(REPO_ROOT, "zone_c_inspection")
        out = rt.apply_profile_overrides(
            base,
            ros_domain_id=231,
            gcs_port=8791,
            gazebo_master_uri="http://127.0.0.1:11631",
            archive_dir="/tmp/custom_archive",
            evidence_dir="/tmp/custom_evidence",
        )
        self.assertEqual(out["ros_domain_id"], 231)
        self.assertEqual(out["gcs_port"], 8791)
        self.assertEqual(out["gazebo_master_uri"], "http://127.0.0.1:11631")
        self.assertEqual(out["archive_dir"], "/tmp/custom_archive")
        self.assertEqual(out["evidence_dir"], "/tmp/custom_evidence")
        # Original profile dict must not be mutated.
        self.assertEqual(base["gcs_port"], 8769)

        for bad_domain in (-1, 233, True):
            with self.assertRaises(SystemExit):
                rt.apply_profile_overrides(base, ros_domain_id=bad_domain)
        for bad_port in (0, 65536, False):
            with self.assertRaises(SystemExit):
                rt.apply_profile_overrides(base, gcs_port=bad_port)
        with self.assertRaises(SystemExit):
            rt.apply_profile_overrides(base, gazebo_master_uri="http://10.0.0.1:11345")

    def test_sqlite_lock_contention_waits_and_succeeds(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            archive = store_mod.ArchiveStore(Path(td))
            blocker = sqlite3.connect(str(archive.db_path), timeout=0.1, isolation_level=None)
            try:
                blocker.execute("BEGIN IMMEDIATE")
                done = threading.Event()
                errors: list[BaseException] = []

                def writer() -> None:
                    try:
                        archive.upsert_mission("m_busy", status="RUNNING", ros_time=1.0, metadata={})
                    except BaseException as exc:  # pragma: no cover - asserted empty
                        errors.append(exc)
                    finally:
                        done.set()

                t = threading.Thread(target=writer)
                t.start()
                time.sleep(0.25)
                self.assertFalse(done.is_set(), "writer should wait on busy_timeout while IMMEDIATE lock is held")
                blocker.execute("COMMIT")
                t.join(timeout=3.0)
                self.assertTrue(done.is_set())
                self.assertEqual(errors, [])
                row = [m for m in archive.list_missions() if m["mission_id"] == "m_busy"]
                self.assertEqual(len(row), 1)
                self.assertEqual(row[0]["status"], "RUNNING")
            finally:
                blocker.close()
                archive._db.close()

    def test_archive_write_failure_on_unwritable_dir(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            blocker_file = Path(td) / "not_a_dir"
            blocker_file.write_text("x", encoding="utf-8")
            with self.assertRaises((OSError, sqlite3.Error)):
                store_mod.ArchiveStore(blocker_file / "nested")

    def test_media_recorder_abnormal_interrupt_cleans_active_state(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / "interrupted.mp4"
            recorder = media_service.MediaRecorder()

            class FakeWriter:
                def __init__(self) -> None:
                    self.released = False

                def isOpened(self) -> bool:
                    return True

                def write(self, _frame) -> None:
                    raise ValueError("simulated bad frame")

                def release(self) -> None:
                    self.released = True

            writers: list[FakeWriter] = []

            class FakeArr:
                def reshape(self, _shape):
                    return self

                def __getitem__(self, _idx):
                    return self

            class FakeCV2:
                COLOR_RGB2BGR = 0

                @staticmethod
                def cvtColor(img, _code):
                    return img

                @staticmethod
                def VideoWriter_fourcc(*_chars: str) -> int:
                    return 0

                @staticmethod
                def VideoWriter(path: str, _fourcc: int, _fps: float, _size: tuple[int, int]) -> FakeWriter:
                    Path(path).write_bytes(b"partial")
                    w = FakeWriter()
                    writers.append(w)
                    return w

            class FakeNP:
                uint8 = "uint8"

                @staticmethod
                def frombuffer(_raw: bytes, dtype=None):
                    return FakeArr()

            meta = {"available": True, "width": 16, "height": 16, "step": 16 * 3, "encoding": "rgb8"}
            info = recorder.start(
                meta=meta,
                source={"sequence": 1},
                output_path=target,
                get_frame=lambda: (b"x" * (16 * 16 * 3), meta, {"sequence": 1}),
                cv2_mod=FakeCV2(),
                np_mod=FakeNP(),
                fps=5.0,
            )
            self.assertTrue(info["recording"])
            self.assertTrue(recorder.is_active)
            # Simulate abnormal shutdown while writer is running.
            recorder.shutdown()
            self.assertFalse(recorder.is_active)
            self.assertEqual(len(writers), 1)
            self.assertTrue(writers[0].released)
            self.assertFalse(target.exists())


if __name__ == "__main__":
    unittest.main()
