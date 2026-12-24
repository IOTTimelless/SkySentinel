"""Read-only discovery and extraction of native PX4 ULog files."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
import os
from pathlib import Path
import statistics
import time
from typing import Any

ULOG_MAGIC = b"ULog5"
MAX_LOG_BYTES = int(os.environ.get('GCS_MAX_FLIGHT_LOG_BYTES', str(2 * 1024 * 1024 * 1024)))


@dataclass(frozen=True)
class FlightLogRecord:
    relative_path: str
    filename: str
    status: str
    source: str
    size_bytes: int
    sha256: str | None
    start_time_us: int | None
    end_time_us: int | None
    duration_s: float | None
    fields: tuple[str, ...]
    error: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "relative_path": self.relative_path,
            "filename": self.filename,
            "status": self.status,
            "source": self.source,
            "size_bytes": self.size_bytes,
            "sha256": self.sha256,
            "start_time_us": self.start_time_us,
            "end_time_us": self.end_time_us,
            "duration_s": self.duration_s,
            "fields": list(self.fields),
            "error": self.error,
        }


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _json_value(value: Any) -> Any:
    if hasattr(value, "item"):
        value = value.item()
    if isinstance(value, (list, tuple)):
        return [_json_value(item) for item in value]
    if isinstance(value, (int, float, str, bool)) or value is None:
        return value
    return str(value)


def _parse(path: Path) -> tuple[int, int, tuple[str, ...]]:
    from pyulog import ULog

    log = ULog(str(path))
    fields = tuple(sorted(
        f"{dataset.name}[{dataset.multi_id}].{field}"
        for dataset in log.data_list
        for field in dataset.data
    ))
    return int(log.start_timestamp), int(log.last_timestamp), fields


def inspect_file(path: Path, *, quiet_s: float = 3.0, now: float | None = None) -> FlightLogRecord:
    relative = path.name
    size = path.stat().st_size
    if path.suffix.lower() != ".ulg":
        return FlightLogRecord(relative, path.name, "REJECTED", "PX4_ULOG", size, None, None, None, None, (), "expected .ulg")
    if size > MAX_LOG_BYTES:
        return FlightLogRecord(relative, path.name, "REJECTED", "PX4_ULOG", size, None, None, None, None, (), f"log exceeds {MAX_LOG_BYTES // (1024 * 1024)} MiB")
    now = time.time() if now is None else now
    if now - path.stat().st_mtime < quiet_s:
        return FlightLogRecord(relative, path.name, "INCOMPLETE", "PX4_ULOG", size, None, None, None, None, (), "file is still being written")
    with path.open("rb") as stream:
        if stream.read(len(ULOG_MAGIC)) != ULOG_MAGIC:
            return FlightLogRecord(relative, path.name, "INVALID", "PX4_ULOG", size, None, None, None, None, (), "invalid ULog header")
    try:
        start, end, fields = _parse(path)
    except Exception as exc:
        return FlightLogRecord(relative, path.name, "INVALID", "PX4_ULOG", size, None, None, None, None, (), f"{type(exc).__name__}: {exc}")
    return FlightLogRecord(relative, path.name, "COMPLETE", "PX4_ULOG", size, _sha256(path), start, end, max(0.0, (end - start) / 1_000_000), fields)


class NativeUlogStore:
    def __init__(self, root: str | Path, *, quiet_s: float = 3.0) -> None:
        self.root = Path(root).expanduser().resolve()
        self.quiet_s = quiet_s

    def _relative(self, path: Path) -> str:
        return path.relative_to(self.root).as_posix()

    def resolve(self, relative_path: str) -> Path:
        candidate = (self.root / relative_path).resolve()
        if self.root not in candidate.parents or candidate.suffix.lower() != ".ulg":
            raise ValueError("log path is outside the PX4 Logger directory")
        if not candidate.is_file():
            raise FileNotFoundError(relative_path)
        return candidate

    def list(self) -> list[FlightLogRecord]:
        if not self.root.is_dir():
            return []
        records = []
        for path in self.root.rglob("*.ulg"):
            if path.is_file():
                record = inspect_file(path, quiet_s=self.quiet_s)
                records.append(FlightLogRecord(
                    self._relative(path), record.filename, record.status, record.source,
                    record.size_bytes, record.sha256, record.start_time_us, record.end_time_us,
                    record.duration_s, record.fields, record.error,
                ))
        return sorted(records, key=lambda item: item.relative_path, reverse=True)

    def record(self, relative_path: str) -> FlightLogRecord:
        path = self.resolve(relative_path)
        item = inspect_file(path, quiet_s=self.quiet_s)
        return FlightLogRecord(self._relative(path), item.filename, item.status, item.source, item.size_bytes, item.sha256, item.start_time_us, item.end_time_us, item.duration_s, item.fields, item.error)

    def series(self, relative_path: str, field: str, *, start_us: int | None = None, end_us: int | None = None, limit: int = 5000) -> dict[str, Any]:
        if not 1 <= limit <= 20_000:
            raise ValueError("limit must be between 1 and 20000")
        path = self.resolve(relative_path)
        record = self.record(relative_path)
        if record.status != "COMPLETE":
            raise ValueError(record.error or record.status)
        if "." not in field:
            raise ValueError("field must use dataset[multi_id].name notation")
        dataset_id, field_name = field.split(".", 1)
        if not dataset_id.endswith("]") or "[" not in dataset_id:
            raise ValueError("field must include an explicit multi_id")
        dataset_name, multi_id_text = dataset_id.rsplit("[", 1)
        try:
            multi_id = int(multi_id_text[:-1])
        except ValueError as exc:
            raise ValueError("multi_id must be an integer") from exc
        from pyulog import ULog

        log = ULog(str(path))
        dataset = next((item for item in log.data_list if item.name == dataset_name and item.multi_id == multi_id), None)
        if dataset is None or field_name not in dataset.data:
            raise KeyError(field)
        timestamps = dataset.data.get("timestamp")
        if timestamps is None:
            raise ValueError("dataset has no timestamp")
        samples = []
        for timestamp, value in zip(timestamps, dataset.data[field_name]):
            timestamp = int(timestamp)
            if start_us is not None and timestamp < start_us:
                continue
            if end_us is not None and timestamp > end_us:
                continue
            samples.append({"t_us": timestamp, "value": _json_value(value)})
            if len(samples) >= limit:
                break
        numeric = [float(item["value"]) for item in samples if isinstance(item["value"], (int, float)) and math.isfinite(float(item["value"]))]
        timestamps = [item["t_us"] for item in samples]
        intervals = [b - a for a, b in zip(timestamps, timestamps[1:]) if b > a]
        stats: dict[str, Any] = {"min": None, "max": None, "mean": None, "rms": None, "stddev": None}
        if numeric:
            stats.update(min=min(numeric), max=max(numeric), mean=statistics.fmean(numeric), rms=math.sqrt(statistics.fmean(value * value for value in numeric)), stddev=statistics.pstdev(numeric) if len(numeric) > 1 else 0.0)
        return {"record": record.as_dict(), "field": field, "time_domain": "PX4_LOG_TIMESTAMP_US", "sample_count": len(samples), "sample_rate_hz": (1_000_000 / statistics.median(intervals)) if intervals else None, "stats": stats, "samples": samples}
