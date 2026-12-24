"""Application service combining native ULog discovery and SQLite correlation."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .archive import FlightLogArchive
from .store import NativeUlogStore


class FlightLogService:
    def __init__(self, log_root: str | Path, archive_db: str | Path, *, quiet_s: float = 3.0) -> None:
        self.store = NativeUlogStore(log_root, quiet_s=quiet_s)
        self.archive = FlightLogArchive(archive_db)

    def refresh(self, *, session_id: str = "", mission_id: str | None = None, plan_id: str | None = None, scene: str | None = None, mode: str | None = None) -> list[dict[str, Any]]:
        records = [item.as_dict() for item in self.store.list()]
        for record in records:
            self.archive.upsert(record, session_id=session_id, mission_id=mission_id, plan_id=plan_id, scene=scene, mode=mode)
        return records

    def list(self, **context: Any) -> list[dict[str, Any]]:
        self.refresh(**context)
        rows = self.archive.list()
        for row in rows:
            row["metadata"] = json.loads(row.pop("metadata_json") or "{}")
        return rows

    def record(self, relative_path: str) -> dict[str, Any]:
        return self.store.record(relative_path).as_dict()

    def series(self, relative_path: str, **kwargs: Any) -> dict[str, Any]:
        return self.store.series(relative_path, **kwargs)

    def file_path(self, relative_path: str) -> Path:
        record = self.store.record(relative_path)
        if record.status != "COMPLETE":
            raise ValueError(record.error or record.status)
        return self.store.resolve(relative_path)
