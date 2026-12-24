from pathlib import Path
import os
import time

from apps.ground_station.gateway.px4_ulog import ULOG_MAGIC, index_ulog

def test_incomplete_file_is_not_parsed(tmp_path):
    path = tmp_path / "active.ulg"
    path.write_bytes(ULOG_MAGIC)
    item = index_ulog(path, now=path.stat().st_mtime, quiet_s=3)
    assert item.status == "INCOMPLETE"

def test_invalid_header_is_rejected(tmp_path):
    path = tmp_path / "bad.ulg"
    path.write_bytes(b"bad")
    item = index_ulog(path, quiet_s=0, now=time.time() + 10)
    assert item.status == "INVALID"
