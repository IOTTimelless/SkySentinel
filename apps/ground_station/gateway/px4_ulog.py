"""Native PX4 ULog discovery and read-only indexing."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
from pathlib import Path
import time
from typing import Any

ULOG_MAGIC = bytes.fromhex("554c6f67011235")
MAX_ULO_BYTES = 512 * 1024 * 1024
DEFAULT_QUIET_S = 3.0

@dataclass(frozen=True)
class ULogIndex:
    path: Path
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
        return {"filename": self.path.name, "path": str(self.path), "status": self.status,
                "source": self.source, "size_bytes": self.size_bytes, "sha256": self.sha256,
                "start_time_us": self.start_time_us, "end_time_us": self.end_time_us,
                "duration_s": self.duration_s, "fields": list(self.fields), "error": self.error}

def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()

def _is_quiet(path: Path, quiet_s: float, now: float | None = None) -> bool:
    now = time.time() if now is None else now
    return now - path.stat().st_mtime >= quiet_s

def _read_ulog(path: Path) -> tuple[int, int, tuple[str, ...]]:
    from pyulog import ULog
    log = ULog(str(path))
    fields = {f"{dataset.name}[{dataset.multi_id}].{name}" for dataset in log.data_list for name in dataset.data}
    return int(log.start_timestamp), int(log.last_timestamp), tuple(sorted(fields))

def index_ulog(path: str | Path, *, quiet_s: float = DEFAULT_QUIET_S,
               now: float | None = None, source: str = "PX4_ULOG") -> ULogIndex:
    path = Path(path).expanduser().resolve()
    size = path.stat().st_size
    if path.suffix.lower() != ".ulg":
        return ULogIndex(path, "REJECTED", source, size, None, None, None, None, (), "expected .ulg")
    if size > MAX_ULO_BYTES:
        return ULogIndex(path, "REJECTED", source, size, None, None, None, None, (), "ULog exceeds 512 MiB limit")
    if not _is_quiet(path, quiet_s, now):
        return ULogIndex(path, "INCOMPLETE", source, size, None, None, None, None, (), "file is still being written")
    with path.open("rb") as stream:
        if stream.read(len(ULOG_MAGIC)) != ULOG_MAGIC:
            return ULogIndex(path, "INVALID", source, size, None, None, None, None, (), "invalid ULog header")
    try:
        start, end, fields = _read_ulog(path)
    except Exception as exc:
        return ULogIndex(path, "INCOMPLETE", source, size, None, None, None, None, (), f"{type(exc).__name__}: {exc}")
    return ULogIndex(path, "COMPLETE", source, size, sha256_file(path), start, end,
                     max(0.0, (end - start) / 1e6), fields)

class PX4ULogStore:
    def __init__(self, root: str | Path, *, quiet_s: float = DEFAULT_QUIET_S):
        self.root = Path(root).expanduser().resolve()
        self.quiet_s = quiet_s
        self.root.mkdir(parents=True, exist_ok=True)

    def scan(self) -> list[ULogIndex]:
        items = [index_ulog(path, quiet_s=self.quiet_s) for path in self.root.rglob("*.ulg") if path.is_file()]
        return sorted(items, key=lambda item: item.path.stat().st_mtime, reverse=True)

    def list(self) -> list[dict[str, Any]]:
        return [item.as_dict() for item in self.scan()]

    def open(self, path: str | Path):
        candidate = Path(path).expanduser().resolve()
        if candidate != self.root and self.root not in candidate.parents:
            raise ValueError("ULog path is outside configured PX4 logger directory")
        item = index_ulog(candidate, quiet_s=self.quiet_s)
        if item.status != "COMPLETE":
            raise ValueError(item.error or item.status)
        from pyulog import ULog
        return ULog(str(candidate))

def default_px4_log_root(underlay_root: str | Path) -> Path:
    return Path(underlay_root).expanduser().resolve() / "PX4-Autopilot/build/px4_sitl_default/log"
