from __future__ import annotations

import os
from pathlib import Path
import sys
import time
import types

import pytest

from apps.ground_station.gateway.flightlog.service import FlightLogService
from apps.ground_station.gateway.flightlog.store import NativeUlogStore


class FakeDataset:
    name = "vehicle_local_position"
    multi_id = 0
    data = {"timestamp": [1_000_000, 1_100_000, 1_200_000], "x": [1.0, 1.0, 2.0]}


class FakeULog:
    start_timestamp = 1_000_000
    last_timestamp = 1_200_000
    data_list = [FakeDataset()]

    def __init__(self, _path: str) -> None:
        pass


def install_fake_pyulog(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(sys.modules, "pyulog", types.SimpleNamespace(ULog=FakeULog))


def create_log(root: Path) -> Path:
    path = root / "2026-12-24" / "10_00_00.ulg"
    path.parent.mkdir(parents=True)
    path.write_bytes(b"ULog\x01\x12\x35native")
    old = time.time() - 10
    os.utime(path, (old, old))
    return path


def test_native_store_lists_complete_log_and_real_series(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    install_fake_pyulog(monkeypatch)
    path = create_log(tmp_path)
    store = NativeUlogStore(tmp_path, quiet_s=1)

    rows = store.list()
    assert rows[0].status == "COMPLETE"
    assert rows[0].relative_path == "2026-12-24/10_00_00.ulg"
    series = store.series(rows[0].relative_path, "vehicle_local_position[0].x")
    assert series["samples"][1]["value"] == 1.0
    assert series["sample_rate_hz"] == 10.0


def test_path_and_limit_guards(tmp_path: Path) -> None:
    store = NativeUlogStore(tmp_path)
    with pytest.raises(ValueError):
        store.resolve("../secret.ulg")
    with pytest.raises(ValueError):
        store.series("missing.ulg", "x", limit=0)


def test_archive_correlation(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    install_fake_pyulog(monkeypatch)
    create_log(tmp_path / "logs")
    service = FlightLogService(tmp_path / "logs", tmp_path / "archive.sqlite3", quiet_s=1)
    rows = service.list(session_id="sess-1", mission_id="mission-1", plan_id="plan-1", scene="zone-c", mode="SITL_CONTROL")
    assert rows[0]["session_id"] == "sess-1"
    assert rows[0]["mission_id"] == "mission-1"
    assert rows[0]["mode"] == "SITL_CONTROL"


def test_fast_list_skips_ulog_parse_and_preserves_lazy_record(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    calls = {"parse": 0}

    class CountingULog(FakeULog):
        def __init__(self, _path: str) -> None:
            calls["parse"] += 1

    monkeypatch.setitem(sys.modules, "pyulog", types.SimpleNamespace(ULog=CountingULog))
    create_log(tmp_path / "logs")
    service = FlightLogService(tmp_path / "logs", tmp_path / "archive.sqlite3", quiet_s=1)

    rows = service.list(session_id="sess-fast")
    assert len(rows) == 1
    assert rows[0]["status"] == "COMPLETE"
    assert calls["parse"] == 0

    detail = service.record(rows[0]["relative_path"])
    assert detail["fields"] == ["vehicle_local_position[0].x", "vehicle_local_position[0].timestamp"] or "vehicle_local_position[0].x" in detail["fields"]
    assert detail["sha256"]
    assert calls["parse"] == 1

    # Subsequent fast list must preserve lazily parsed metadata and not re-parse.
    rows_after = service.list(session_id="sess-fast")
    assert rows_after[0]["sha256"] == detail["sha256"]
    assert rows_after[0]["duration_s"] == detail["duration_s"]
    assert "vehicle_local_position[0].x" in rows_after[0]["metadata"]["fields"]
    assert calls["parse"] == 1


def test_runtime_glob_pattern_discovers_session_ulogs(tmp_path: Path) -> None:
    p = tmp_path / "zone_c_20261226" / "px4_stack" / "px4" / "log" / "2026-12-26" / "10_00_00.ulg"
    p.parent.mkdir(parents=True)
    p.write_bytes(b"ULog\x01\x12\x35native")
    old = time.time() - 10
    os.utime(p, (old, old))
    # Unrelated .ulg outside pattern should be ignored when glob_pattern is scoped.
    other = tmp_path / "other" / "ignored.ulg"
    other.parent.mkdir(parents=True)
    other.write_bytes(b"ULog\x01\x12\x35native")
    os.utime(other, (old, old))

    store = NativeUlogStore(tmp_path, quiet_s=1, glob_pattern="*/px4_stack/px4/log/*/*.ulg")
    rows = store.fast_list()
    assert [r.relative_path for r in rows] == ["zone_c_20261226/px4_stack/px4/log/2026-12-26/10_00_00.ulg"]
