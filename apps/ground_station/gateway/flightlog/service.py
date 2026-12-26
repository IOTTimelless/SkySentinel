"""Application service combining native ULog discovery and SQLite correlation."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .archive import FlightLogArchive
from .store import NativeUlogStore


class FlightLogService:
    def __init__(self, log_root: str | Path, archive_db: str | Path, *, quiet_s: float = 3.0, glob_pattern: str = "**/*.ulg") -> None:
        self.store = NativeUlogStore(log_root, quiet_s=quiet_s, glob_pattern=glob_pattern)
        self.archive = FlightLogArchive(archive_db)

    def refresh(self, *, session_id: str = "", mission_id: str | None = None, plan_id: str | None = None, scene: str | None = None, mode: str | None = None) -> list[dict[str, Any]]:
        records = [item.as_dict() for item in self.store.list()]
        for record in records:
            self.archive.upsert(record, session_id=session_id, mission_id=mission_id, plan_id=plan_id, scene=scene, mode=mode)
        return records

    def _fast_refresh(self, *, session_id: str = "", mission_id: str | None = None, plan_id: str | None = None, scene: str | None = None, mode: str | None = None) -> list[dict[str, Any]]:
        records = [item.as_dict() for item in self.store.fast_list()]
        for record in records:
            self.archive.upsert(record, session_id=session_id, mission_id=mission_id, plan_id=plan_id, scene=scene, mode=mode)
        return records

    def list(self, **context: Any) -> list[dict[str, Any]]:
        # Use fast stat+magic discovery so listing large log archives returns immediately;
        # full pyulog parsing and SHA-256 hashing happen lazily on record()/series().
        discovered = self._fast_refresh(**context)
        discovered_paths = {item["relative_path"] for item in discovered}
        rows = [row for row in self.archive.list() if row["relative_path"] in discovered_paths]
        rows.sort(key=lambda row: row["relative_path"], reverse=True)
        for row in rows:
            row["metadata"] = json.loads(row.pop("metadata_json") or "{}")
        return rows

    def record(self, relative_path: str) -> dict[str, Any]:
        rec = self.store.record(relative_path).as_dict()
        self.archive.upsert(rec)
        return rec

    def series(self, relative_path: str, **kwargs: Any) -> dict[str, Any]:
        return self.store.series(relative_path, **kwargs)

    def file_path(self, relative_path: str) -> Path:
        record = self.store.record(relative_path)
        if record.status != "COMPLETE":
            raise ValueError(record.error or record.status)
        return self.store.resolve(relative_path)
