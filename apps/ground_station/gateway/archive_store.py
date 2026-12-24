"""Small, dependency-free persistent store for GCS-3 inspection evidence.

The store is deliberately independent from rclpy so it can be tested and used by
the HTTP gateway without making the browser or ROS nodes own archive semantics.
"""
from __future__ import annotations

import hashlib
import html
import json
import mimetypes
import sqlite3
import threading
import os
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class ArchiveStore:
    """SQLite metadata plus content-addressed media files.

    `record_id` values are caller supplied and unique, making retries idempotent.
    Existing media is never overwritten with different bytes.
    """

    def __init__(self, root: str | Path):
        self.root = Path(root).expanduser().resolve()
        self.media_dir = self.root / "media"
        self.report_dir = self.root / "reports"
        self.media_dir.mkdir(parents=True, exist_ok=True)
        self.report_dir.mkdir(parents=True, exist_ok=True)
        self.db_path = self.root / "archive.sqlite3"
        self._lock = threading.RLock()
        self._db = sqlite3.connect(self.db_path, check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        self._db.execute("PRAGMA journal_mode=WAL")
        self._db.execute("PRAGMA busy_timeout=5000")
        self._db.execute("PRAGMA foreign_keys=ON")
        self._create_schema()
        self._recover_open_missions()

    def _create_schema(self) -> None:
        with self._db:
            self._db.executescript(
                """
                CREATE TABLE IF NOT EXISTS flight_logs (
                    id TEXT PRIMARY KEY, metadata_json TEXT NOT NULL
                );
                CREATE TABLE IF NOT EXISTS mission_records (
                    mission_id TEXT PRIMARY KEY, started_utc TEXT NOT NULL,
                    ended_utc TEXT, ros_start REAL, ros_end REAL,
                    status TEXT NOT NULL, source_mode TEXT NOT NULL,
                    metadata_json TEXT NOT NULL DEFAULT '{}'
                );
                CREATE TABLE IF NOT EXISTS inspection_records (
                    inspection_id TEXT PRIMARY KEY, mission_id TEXT,
                    device_id TEXT NOT NULL, device_type TEXT NOT NULL,
                    started_utc TEXT NOT NULL, ended_utc TEXT,
                    status TEXT NOT NULL, diagnostic_status TEXT,
                    confidence REAL, result_json TEXT NOT NULL DEFAULT '{}',
                    FOREIGN KEY(mission_id) REFERENCES mission_records(mission_id)
                );
                CREATE TABLE IF NOT EXISTS media_assets (
                    asset_id TEXT PRIMARY KEY, mission_id TEXT,
                    inspection_id TEXT, kind TEXT NOT NULL, path TEXT NOT NULL,
                    sha256 TEXT NOT NULL, size_bytes INTEGER NOT NULL,
                    mime_type TEXT NOT NULL, ros_time REAL, captured_utc TEXT NOT NULL,
                    monotonic_ns INTEGER, frame_id TEXT, width INTEGER, height INTEGER,
                    duration_sec REAL, metadata_json TEXT NOT NULL DEFAULT '{}',
                    UNIQUE(sha256, kind),
                    FOREIGN KEY(mission_id) REFERENCES mission_records(mission_id),
                    FOREIGN KEY(inspection_id) REFERENCES inspection_records(inspection_id)
                );
                CREATE TABLE IF NOT EXISTS media_asset_links (
                    asset_id TEXT NOT NULL, mission_id TEXT, inspection_id TEXT,
                    captured_utc TEXT, ros_time REAL, monotonic_ns INTEGER, frame_id TEXT,
                    width INTEGER, height INTEGER, duration_sec REAL, metadata_json TEXT,
                    PRIMARY KEY(asset_id, mission_id, inspection_id),
                    FOREIGN KEY(asset_id) REFERENCES media_assets(asset_id),
                    FOREIGN KEY(mission_id) REFERENCES mission_records(mission_id),
                    FOREIGN KEY(inspection_id) REFERENCES inspection_records(inspection_id)
                );
                CREATE TABLE IF NOT EXISTS detection_results (
                    result_id TEXT PRIMARY KEY, inspection_id TEXT NOT NULL,
                    asset_id TEXT, detected_type TEXT NOT NULL, device_state TEXT NOT NULL,
                    anomaly_type TEXT NOT NULL, confidence REAL NOT NULL,
                    result_json TEXT NOT NULL, created_utc TEXT NOT NULL,
                    FOREIGN KEY(inspection_id) REFERENCES inspection_records(inspection_id),
                    FOREIGN KEY(asset_id) REFERENCES media_assets(asset_id)
                );
                CREATE TABLE IF NOT EXISTS review_records (
                    review_id TEXT PRIMARY KEY, inspection_id TEXT NOT NULL,
                    reviewer TEXT NOT NULL, decision TEXT NOT NULL, comment TEXT,
                    created_utc TEXT NOT NULL, FOREIGN KEY(inspection_id) REFERENCES inspection_records(inspection_id)
                );
                CREATE TABLE IF NOT EXISTS event_records (
                    event_id TEXT PRIMARY KEY, mission_id TEXT, inspection_id TEXT,
                    event_type TEXT NOT NULL, event_utc TEXT NOT NULL,
                    ros_time REAL, monotonic_ns INTEGER, payload_json TEXT NOT NULL,
                    FOREIGN KEY(mission_id) REFERENCES mission_records(mission_id),
                    FOREIGN KEY(inspection_id) REFERENCES inspection_records(inspection_id)
                );
                """
            )
            columns = {row[1] for row in self._db.execute("PRAGMA table_info(media_asset_links)")}
            for name, definition in (
                ("captured_utc", "TEXT"), ("ros_time", "REAL"),
                ("monotonic_ns", "INTEGER"), ("frame_id", "TEXT"),
                ("width", "INTEGER"), ("height", "INTEGER"),
                ("duration_sec", "REAL"), ("metadata_json", "TEXT"),
            ):
                if name not in columns:
                    self._db.execute(f"ALTER TABLE media_asset_links ADD COLUMN {name} {definition}")

    def save_flight_log(self, row: dict) -> None:
        with self._lock, self._db:
            self._db.execute("INSERT OR REPLACE INTO flight_logs VALUES (?,?)",
                             (row["id"], json.dumps(row, ensure_ascii=False)))

    def list_flight_logs(self) -> list[dict]:
        with self._lock:
            return [json.loads(row[0]) for row in self._db.execute(
                "SELECT metadata_json FROM flight_logs ORDER BY rowid DESC")]

    def flight_log(self, log_id: str) -> dict:
        with self._lock:
            row = self._db.execute("SELECT metadata_json FROM flight_logs WHERE id=?", (log_id,)).fetchone()
        if row is None:
            raise KeyError(log_id)
        return json.loads(row[0])

    def close(self) -> None:
        with self._lock:
            self._db.close()

    def _recover_open_missions(self) -> None:
        """Close missions left open by a Gateway/process interruption.

        A new Gateway cannot prove that an old REQUESTED/RUNNING mission is
        still active. Preserve its records and make the interruption explicit
        so the UI and reports never present an abandoned task as live.
        """
        self.interrupt_open_missions()

    def interrupt_open_missions(self) -> int:
        """Mark any open REQUESTED/RUNNING missions as INTERRUPTED and return count."""
        with self._lock, self._db:
            cursor = self._db.execute(
                "UPDATE mission_records SET status='INTERRUPTED', ended_utc=? "
                "WHERE status IN ('REQUESTED','RUNNING') AND ended_utc IS NULL",
                (utc_now(),),
            )
            return int(cursor.rowcount)

    def promote_mission_running(self, mission_id: str) -> bool:
        """Transition a REQUESTED mission to RUNNING without overwriting terminal states."""
        with self._lock, self._db:
            cursor = self._db.execute(
                "UPDATE mission_records SET status='RUNNING' "
                "WHERE mission_id=? AND status='REQUESTED' AND ended_utc IS NULL",
                (mission_id,),
            )
            return cursor.rowcount > 0

    def upsert_mission(self, mission_id: str, *, status: str = "RUNNING", source_mode: str = "KINEMATIC", ros_time: Optional[float] = None, metadata: Optional[Mapping[str, Any]] = None) -> None:
        with self._lock, self._db:
            self._db.execute(
                """INSERT INTO mission_records(mission_id,started_utc,ros_start,status,source_mode,metadata_json)
                   VALUES(?,?,?,?,?,?) ON CONFLICT(mission_id) DO UPDATE SET status=excluded.status, metadata_json=excluded.metadata_json""",
                (mission_id, utc_now(), ros_time, status, source_mode, json.dumps(metadata or {}, ensure_ascii=False)),
            )

    def finish_mission(self, mission_id: str, status: str, ros_time: Optional[float] = None) -> None:
        with self._lock, self._db:
            self._db.execute(
                "UPDATE mission_records SET status=?,ended_utc=?,ros_end=? "
                "WHERE mission_id=? AND ended_utc IS NULL",
                (status, utc_now(), ros_time, mission_id),
            )

    def mission_exists(self, mission_id: str) -> bool:
        """Return True if a mission_records row exists for mission_id."""
        with self._lock:
            row = self._db.execute(
                "SELECT 1 FROM mission_records WHERE mission_id=?",
                (mission_id,),
            ).fetchone()
            return row is not None

    def inspection_mission_id(self, inspection_id: str) -> Optional[str]:
        """Return the mission_id already bound to an inspection record, if any."""
        with self._lock:
            row = self._db.execute(
                "SELECT mission_id FROM inspection_records WHERE inspection_id=?",
                (inspection_id,),
            ).fetchone()
            return str(row["mission_id"]) if row and row["mission_id"] else None

    def upsert_inspection(self, inspection_id: str, *, mission_id: Optional[str], device_id: str, device_type: str, status: str, result: Optional[Mapping[str, Any]] = None, diagnostic_status: str = "UNKNOWN", confidence: float = 0.0) -> None:
        with self._lock, self._db:
            self._db.execute(
                """INSERT INTO inspection_records(inspection_id,mission_id,device_id,device_type,started_utc,status,diagnostic_status,confidence,result_json)
                   VALUES(?,?,?,?,?,?,?,?,?) ON CONFLICT(inspection_id) DO UPDATE SET status=excluded.status,ended_utc=excluded.ended_utc,diagnostic_status=excluded.diagnostic_status,confidence=excluded.confidence,result_json=excluded.result_json""",
                (inspection_id, mission_id, device_id, device_type, utc_now(), status, diagnostic_status, float(confidence), json.dumps(result or {}, ensure_ascii=False)),
            )
            self._db.execute("UPDATE inspection_records SET ended_utc=? WHERE inspection_id=? AND status IN ('COMPLETED','FAILED','ANOMALY_DETECTED','REVIEWED')", (utc_now(), inspection_id))

    def add_media(self, data: bytes, *, kind: str, mission_id: Optional[str] = None, inspection_id: Optional[str] = None, extension: str = ".bin", mime_type: Optional[str] = None, ros_time: Optional[float] = None, monotonic_ns: Optional[int] = None, frame_id: str = "", width: Optional[int] = None, height: Optional[int] = None, duration_sec: Optional[float] = None, metadata: Optional[Mapping[str, Any]] = None, asset_id: Optional[str] = None) -> dict[str, Any]:
        digest = hashlib.sha256(data).hexdigest()
        extension = extension if extension.startswith(".") else "." + extension
        path = self.media_dir / f"{digest}{extension}"
        with self._lock:
            if path.exists() and path.read_bytes() != data:
                raise IOError("content-addressed media collision")
            if not path.exists():
                partial = path.with_name(f".{path.name}.{os.getpid()}-{threading.get_ident()}.partial")
                try:
                    partial.write_bytes(data)
                    # Make the completed temporary file visible before the
                    # atomic rename. A failed write never creates a final
                    # media path that the database could later reference.
                    with partial.open("rb") as stream:
                        os.fsync(stream.fileno())
                    partial.replace(path)
                except OSError:
                    try:
                        partial.unlink(missing_ok=True)
                    except OSError:
                        pass
                    raise
            asset_id = asset_id or f"asset_{digest[:20]}"
            mime_type = mime_type or mimetypes.guess_type(str(path))[0] or "application/octet-stream"
            with self._db:
                captured_utc = utc_now()
                try:
                    self._db.execute(
                        """INSERT INTO media_assets(asset_id,mission_id,inspection_id,kind,path,sha256,size_bytes,mime_type,ros_time,captured_utc,monotonic_ns,frame_id,width,height,duration_sec,metadata_json)
                           VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?) ON CONFLICT(asset_id) DO NOTHING""",
                        (asset_id, mission_id, inspection_id, kind, str(path), digest, len(data), mime_type, ros_time, captured_utc, monotonic_ns, frame_id, width, height, duration_sec, json.dumps(metadata or {}, ensure_ascii=False)),
                    )
                except sqlite3.IntegrityError:
                    existing = self._db.execute("SELECT asset_id FROM media_assets WHERE sha256=? AND kind=?", (digest, kind)).fetchone()
                    if existing:
                        asset_id = existing["asset_id"]
                    else:
                        raise
                if mission_id is not None or inspection_id is not None:
                    self._db.execute(
                        "INSERT OR IGNORE INTO media_asset_links(asset_id,mission_id,inspection_id,captured_utc,ros_time,monotonic_ns,frame_id,width,height,duration_sec,metadata_json) VALUES(?,?,?,?,?,?,?,?,?,?,?)",
                        (asset_id, mission_id, inspection_id, captured_utc, ros_time, monotonic_ns, frame_id, width, height, duration_sec, json.dumps(metadata or {}, ensure_ascii=False)),
                    )
        return {"asset_id": asset_id, "path": str(path), "sha256": digest, "size_bytes": len(data), "mime_type": mime_type}

    def add_detection(self, inspection_id: str, result: Mapping[str, Any], asset_id: Optional[str] = None) -> str:
        if result.get("result_id"):
            result_id = str(result["result_id"])
        else:
            # Perception feedback can arrive through both the synchronous
            # service response and the ROS result topic.  Derive the default
            # identity from the inspection and payload so those retries are
            # idempotent instead of creating duplicate detections.
            canonical = json.dumps({"inspection_id": inspection_id, **dict(result)}, ensure_ascii=False, sort_keys=True)
            result_id = f"result_{hashlib.sha256(canonical.encode()).hexdigest()[:20]}"
        with self._lock, self._db:
            self._db.execute(
                "INSERT OR IGNORE INTO detection_results(result_id,inspection_id,asset_id,detected_type,device_state,anomaly_type,confidence,result_json,created_utc) VALUES(?,?,?,?,?,?,?,?,?)",
                (result_id, inspection_id, asset_id, str(result.get("device_type", "unknown")), str(result.get("device_state", "UNKNOWN")), str(result.get("anomaly_type", "UNKNOWN")), float(result.get("confidence", 0.0)), json.dumps(dict(result), ensure_ascii=False), utc_now()),
            )
        return result_id

    def add_review(self, inspection_id: str, reviewer: str, decision: str, comment: str = "") -> str:
        review_id = f"review_{uuid.uuid4().hex}"
        with self._lock, self._db:
            self._db.execute(
                "INSERT INTO review_records(review_id,inspection_id,reviewer,decision,comment,created_utc) VALUES(?,?,?,?,?,?)",
                (review_id, inspection_id, reviewer, decision, comment, utc_now()),
            )
        return review_id

    def add_event(self, event_type: str, payload: Mapping[str, Any], *, mission_id: Optional[str] = None, inspection_id: Optional[str] = None, ros_time: Optional[float] = None, monotonic_ns: Optional[int] = None) -> str:
        event_id = f"event_{uuid.uuid4().hex}"
        with self._lock, self._db:
            self._db.execute(
                "INSERT INTO event_records(event_id,mission_id,inspection_id,event_type,event_utc,ros_time,monotonic_ns,payload_json) VALUES(?,?,?,?,?,?,?,?)",
                (event_id, mission_id, inspection_id, event_type, utc_now(), ros_time, monotonic_ns, json.dumps(dict(payload), ensure_ascii=False)),
            )
        return event_id

    def list_missions(self) -> list[dict[str, Any]]:
        with self._lock:
            return [dict(row) for row in self._db.execute("SELECT * FROM mission_records ORDER BY started_utc DESC")]

    def list_events(self, limit: int = 500) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._db.execute("SELECT * FROM event_records ORDER BY event_utc DESC LIMIT ?", (limit,)).fetchall()
        return [dict(row) for row in rows]

    def mission(self, mission_id: str) -> dict[str, Any]:
        with self._lock:
            mission = self._db.execute("SELECT * FROM mission_records WHERE mission_id=?", (mission_id,)).fetchone()
            if not mission:
                raise KeyError(mission_id)
            inspections = [dict(row) for row in self._db.execute("SELECT * FROM inspection_records WHERE mission_id=? ORDER BY started_utc", (mission_id,))]
            for item in inspections:
                media_rows = [dict(row) for row in self._db.execute(
                    "SELECT DISTINCT media_assets.*, media_asset_links.captured_utc AS link_captured_utc, "
                    "media_asset_links.ros_time AS link_ros_time, media_asset_links.monotonic_ns AS link_monotonic_ns, "
                    "media_asset_links.frame_id AS link_frame_id, media_asset_links.width AS link_width, "
                    "media_asset_links.height AS link_height, media_asset_links.duration_sec AS link_duration_sec, "
                    "media_asset_links.metadata_json AS link_metadata_json FROM media_assets "
                    "LEFT JOIN media_asset_links ON media_asset_links.asset_id=media_assets.asset_id "
                    "WHERE media_assets.inspection_id=? OR media_asset_links.inspection_id=?",
                    (item["inspection_id"], item["inspection_id"]),
                )]
                for media in media_rows:
                    if media.get("link_captured_utc") is not None:
                        media["mission_id"] = mission_id
                        media["inspection_id"] = item["inspection_id"]
                        media["captured_utc"] = media.pop("link_captured_utc")
                        media["ros_time"] = media.pop("link_ros_time")
                        media["monotonic_ns"] = media.pop("link_monotonic_ns")
                        media["frame_id"] = media.pop("link_frame_id")
                        media["width"] = media.pop("link_width")
                        media["height"] = media.pop("link_height")
                        media["duration_sec"] = media.pop("link_duration_sec")
                        media["metadata_json"] = media.pop("link_metadata_json") or media["metadata_json"]
                    else:
                        for key in ("link_captured_utc", "link_ros_time", "link_monotonic_ns", "link_frame_id", "link_width", "link_height", "link_duration_sec", "link_metadata_json"):
                            media.pop(key, None)
                item["media"] = media_rows
                item["detections"] = [dict(row) for row in self._db.execute("SELECT * FROM detection_results WHERE inspection_id=?", (item["inspection_id"],))]
                item["reviews"] = [dict(row) for row in self._db.execute("SELECT * FROM review_records WHERE inspection_id=? ORDER BY created_utc", (item["inspection_id"],))]
            result = dict(mission)
            result["metadata"] = json.loads(result.pop("metadata_json") or "{}")
            result["inspections"] = inspections
            result["events"] = [dict(row) for row in self._db.execute("SELECT * FROM event_records WHERE mission_id=? ORDER BY event_utc", (mission_id,))]
            return result

    def integrity_scan(self) -> list[dict[str, Any]]:
        issues = []
        with self._lock:
            for row in self._db.execute("SELECT asset_id,path,sha256,size_bytes FROM media_assets"):
                path = Path(row["path"])
                if not path.is_file():
                    issues.append({"asset_id": row["asset_id"], "issue": "missing_file", "path": str(path)})
                    continue
                digest = hashlib.sha256(path.read_bytes()).hexdigest()
                if digest != row["sha256"] or path.stat().st_size != row["size_bytes"]:
                    issues.append({"asset_id": row["asset_id"], "issue": "hash_or_size_mismatch", "path": str(path)})
        return issues

    def media_path(self, asset_id: str) -> Path:
        with self._lock:
            row = self._db.execute("SELECT path FROM media_assets WHERE asset_id=?", (asset_id,)).fetchone()
        if not row:
            raise KeyError(asset_id)
        path = Path(row["path"]).resolve()
        if self.media_dir not in path.parents:
            raise ValueError("media path escaped archive root")
        return path

    def write_report(self, mission_id: str) -> Path:
        data = self.mission(mission_id)
        safe = html.escape
        rows = "".join(f"<tr><td>{safe(i['device_id'])}</td><td>{safe(i['device_type'])}</td><td>{safe(i['status'])}</td><td>{safe(i.get('diagnostic_status') or '')}</td><td>{float(i.get('confidence') or 0):.2f}</td></tr>" for i in data["inspections"])
        out = self.report_dir / f"{mission_id}.html"
        out.write_text(f"<!doctype html><meta charset='utf-8'><title>SkySentinel {safe(mission_id)}</title><h1>{safe(mission_id)}</h1><p>Status: {safe(data['status'])}</p><table><tr><th>Device</th><th>Type</th><th>Status</th><th>Diagnostic</th><th>Confidence</th></tr>{rows}</table>", encoding="utf-8")
        (self.report_dir / f"{mission_id}.json").write_text(json.dumps(data, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
        return out
