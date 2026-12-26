"""SQLite index for immutable PX4 ULog files and execution correlation."""
from __future__ import annotations

import json
from pathlib import Path
import sqlite3
import threading
from typing import Any


class FlightLogArchive:
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path).expanduser().resolve()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self.db = sqlite3.connect(self.path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        with self._lock:
            self.db.execute("PRAGMA busy_timeout=5000")
            self.db.execute("""CREATE TABLE IF NOT EXISTS flight_logs (
                relative_path TEXT PRIMARY KEY, filename TEXT NOT NULL, status TEXT NOT NULL,
                source TEXT NOT NULL, size_bytes INTEGER NOT NULL, sha256 TEXT,
                start_time_us INTEGER, end_time_us INTEGER, duration_s REAL,
                session_id TEXT, mission_id TEXT, plan_id TEXT, scene TEXT, mode TEXT,
                discovered_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP, metadata_json TEXT NOT NULL DEFAULT '{}'
            )""")
            self.db.commit()

    def upsert(self, record: dict[str, Any], *, session_id: str = "", mission_id: str | None = None, plan_id: str | None = None, scene: str | None = None, mode: str | None = None) -> None:
        with self._lock:
            existing = self.db.execute(
                "SELECT size_bytes, metadata_json FROM flight_logs WHERE relative_path=?",
                (record["relative_path"],),
            ).fetchone()
            meta = {"fields": record.get("fields", []), "error": record.get("error")}
            # Preserve already-parsed fields when fast listing scans an unchanged file.
            if (
                existing is not None
                and int(existing["size_bytes"]) == int(record["size_bytes"])
                and not meta["fields"]
            ):
                try:
                    prev_meta = json.loads(existing["metadata_json"] or "{}")
                    if prev_meta.get("fields"):
                        meta["fields"] = prev_meta["fields"]
                except (json.JSONDecodeError, TypeError):
                    pass
            self.db.execute("""INSERT INTO flight_logs
                (relative_path,filename,status,source,size_bytes,sha256,start_time_us,end_time_us,duration_s,session_id,mission_id,plan_id,scene,mode,metadata_json)
                VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)
                ON CONFLICT(relative_path) DO UPDATE SET filename=excluded.filename,status=excluded.status,source=excluded.source,size_bytes=excluded.size_bytes,sha256=COALESCE(excluded.sha256,flight_logs.sha256),start_time_us=COALESCE(excluded.start_time_us,flight_logs.start_time_us),end_time_us=COALESCE(excluded.end_time_us,flight_logs.end_time_us),duration_s=COALESCE(excluded.duration_s,flight_logs.duration_s),session_id=COALESCE(excluded.session_id,flight_logs.session_id),mission_id=COALESCE(excluded.mission_id,flight_logs.mission_id),plan_id=COALESCE(excluded.plan_id,flight_logs.plan_id),scene=COALESCE(excluded.scene,flight_logs.scene),mode=COALESCE(excluded.mode,flight_logs.mode),metadata_json=excluded.metadata_json
            """, (record["relative_path"], record["filename"], record["status"], record["source"], record["size_bytes"], record.get("sha256"), record.get("start_time_us"), record.get("end_time_us"), record.get("duration_s"), session_id or None, mission_id, plan_id, scene, mode, json.dumps(meta, ensure_ascii=False)))
            self.db.commit()

    def list(self) -> list[dict[str, Any]]:
        with self._lock:
            return [dict(row) for row in self.db.execute("SELECT * FROM flight_logs ORDER BY discovered_utc DESC")]

    def close(self) -> None:
        with self._lock:
            self.db.close()
