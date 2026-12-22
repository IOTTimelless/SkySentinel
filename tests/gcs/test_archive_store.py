import hashlib
import sqlite3
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

from apps.ground_station.gateway.archive_store import ArchiveStore


class ArchiveStoreTests(unittest.TestCase):
    def test_archive_is_idempotent_and_detects_missing_media(self):
        with tempfile.TemporaryDirectory() as directory:
            tmp_path = Path(directory)
            store = ArchiveStore(tmp_path / "archive")
            store.upsert_mission("m1", source_mode="KINEMATIC", ros_time=12.5)
            store.upsert_inspection("i1", mission_id="m1", device_id="T1", device_type="valve", status="COMPLETED", result={"device_state": "NORMAL"}, diagnostic_status="NORMAL", confidence=.91)
            asset = store.add_media(b"rgb evidence", kind="raw_image", mission_id="m1", inspection_id="i1", extension="jpg", ros_time=12.6, monotonic_ns=123)
            same = store.add_media(b"rgb evidence", kind="raw_image", mission_id="m1", inspection_id="i1", extension="jpg", ros_time=12.6, monotonic_ns=123)
            self.assertEqual(same["sha256"], hashlib.sha256(b"rgb evidence").hexdigest())
            self.assertEqual(len(list((tmp_path / "archive" / "media").iterdir())), 1)
            store.add_detection("i1", {"device_type": "valve", "device_state": "NORMAL", "anomaly_type": "NONE", "confidence": .91}, asset["asset_id"])
            store.add_detection("i1", {"device_type": "valve", "device_state": "NORMAL", "anomaly_type": "NONE", "confidence": .91}, asset["asset_id"])
            self.assertEqual(len(store.mission("m1")["inspections"][0]["detections"]), 1)
            self.assertEqual(store.mission("m1")["inspections"][0]["media"][0]["asset_id"], asset["asset_id"])
            self.assertEqual(store.integrity_scan(), [])
            Path(asset["path"]).write_bytes(b"tampered")
            issues = store.integrity_scan()
            self.assertEqual(issues[0]["issue"], "hash_or_size_mismatch")
            store.close()

    def test_reused_content_addressed_media_is_linked_to_each_inspection(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ArchiveStore(Path(directory) / "archive")
            store.upsert_mission("m1")
            store.upsert_mission("m2")
            store.upsert_inspection("i1", mission_id="m1", device_id="T1", device_type="valve", status="CAPTURED")
            store.upsert_inspection("i2", mission_id="m2", device_id="T1", device_type="valve", status="CAPTURED")
            first = store.add_media(b"same frame", kind="raw_image", mission_id="m1", inspection_id="i1", extension="jpg", ros_time=1.0, frame_id="camera_1")
            second = store.add_media(b"same frame", kind="raw_image", mission_id="m2", inspection_id="i2", extension="jpg", ros_time=2.0, frame_id="camera_2")
            self.assertEqual(first["asset_id"], second["asset_id"])
            first_media = store.mission("m1")["inspections"][0]["media"][0]
            second_media = store.mission("m2")["inspections"][0]["media"][0]
            self.assertEqual(first_media["inspection_id"], "i1")
            self.assertEqual(second_media["inspection_id"], "i2")
            self.assertEqual(first_media["ros_time"], 1.0)
            self.assertEqual(second_media["ros_time"], 2.0)
            self.assertEqual(first_media["frame_id"], "camera_1")
            self.assertEqual(second_media["frame_id"], "camera_2")
            store.close()


    def test_report_and_review(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ArchiveStore(Path(directory) / "archive")
            store.upsert_mission("m2")
            store.upsert_inspection("i2", mission_id="m2", device_id="T2", device_type="valve", status="ANOMALY_DETECTED", diagnostic_status="ANOMALY_SUSPECTED", confidence=.8)
            store.add_review("i2", "operator", "ACCEPT", "confirmed from image")
            path = store.write_report("m2")
            self.assertTrue(path.is_file())
            self.assertTrue((path.parent / "m2.json").is_file())

    def test_reopening_store_marks_abandoned_running_missions_interrupted(self):
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory) / "archive"
            first = ArchiveStore(archive)
            first.upsert_mission("abandoned", source_mode="KINEMATIC")
            first.close()

            reopened = ArchiveStore(archive)
            mission = reopened.mission("abandoned")
            self.assertEqual(mission["status"], "INTERRUPTED")
            self.assertIsNotNone(mission["ended_utc"])
            reopened.close()

    def test_event_insert_uses_full_schema_and_capture_can_be_unassigned(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ArchiveStore(Path(directory) / "archive")
            store.upsert_inspection("manual", mission_id=None, device_id="UNASSIGNED", device_type="unknown", status="CAPTURED")
            asset = store.add_media(b"capture", kind="raw_image", inspection_id="manual", extension="jpg")
            event_id = store.add_event("manual_capture", {"asset_id": asset["asset_id"]}, inspection_id="manual", monotonic_ns=123)
            self.assertTrue(event_id.startswith("event_"))
            store.close()

    def test_media_write_failure_is_reported_and_does_not_create_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ArchiveStore(Path(directory) / "archive")
            store.upsert_mission("m1")
            with patch("pathlib.Path.write_bytes", side_effect=OSError("read-only media volume")):
                with self.assertRaises(OSError):
                    store.add_media(b"frame", kind="raw_image", mission_id="m1", extension="jpg")
            self.assertEqual(store.mission("m1")["inspections"], [])
            store.close()

    def test_media_replace_failure_cleans_partial_and_keeps_final_path_absent(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "archive"
            store = ArchiveStore(root)
            store.upsert_mission("m1")
            with patch("pathlib.Path.replace", side_effect=OSError("media volume disappeared")):
                with self.assertRaises(OSError):
                    store.add_media(b"frame", kind="raw_image", mission_id="m1", extension="jpg")
            self.assertEqual(list((root / "media").iterdir()), [])
            self.assertEqual(store.mission("m1")["inspections"], [])
            store.close()

    def test_closed_database_is_reported_as_storage_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ArchiveStore(Path(directory) / "archive")
            store.close()
            with self.assertRaises(sqlite3.ProgrammingError):
                store.integrity_scan()
