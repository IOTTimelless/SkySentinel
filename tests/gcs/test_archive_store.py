import hashlib

from apps.ground_station.gateway.archive_store import ArchiveStore


def test_archive_is_idempotent_and_detects_missing_media(tmp_path):
    store = ArchiveStore(tmp_path / "archive")
    store.upsert_mission("m1", source_mode="KINEMATIC", ros_time=12.5)
    store.upsert_inspection("i1", mission_id="m1", device_id="T1", device_type="valve", status="COMPLETED", result={"device_state": "NORMAL"}, diagnostic_status="NORMAL", confidence=.91)
    asset = store.add_media(b"rgb evidence", kind="raw_image", mission_id="m1", inspection_id="i1", extension="jpg", ros_time=12.6, monotonic_ns=123)
    same = store.add_media(b"rgb evidence", kind="raw_image", mission_id="m1", inspection_id="i1", extension="jpg", ros_time=12.6, monotonic_ns=123)
    assert same["sha256"] == hashlib.sha256(b"rgb evidence").hexdigest()
    assert len(list((tmp_path / "archive" / "media").iterdir())) == 1
    store.add_detection("i1", {"device_type": "valve", "device_state": "NORMAL", "anomaly_type": "NONE", "confidence": .91}, asset["asset_id"])
    assert store.mission("m1")["inspections"][0]["media"][0]["asset_id"] == asset["asset_id"]
    assert store.integrity_scan() == []
    store.close()


def test_report_and_review(tmp_path):
    store = ArchiveStore(tmp_path / "archive")
    store.upsert_mission("m2")
    store.upsert_inspection("i2", mission_id="m2", device_id="T2", device_type="valve", status="ANOMALY_DETECTED", diagnostic_status="ANOMALY_SUSPECTED", confidence=.8)
    store.add_review("i2", "operator", "ACCEPT", "confirmed from image")
    path = store.write_report("m2")
    assert path.is_file()
    assert (path.parent / "m2.json").is_file()
