"""OctoMap binary snapshot persistence and SHA-256 integrity verification (ROS-free)."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import subprocess
from typing import Optional, Sequence


@dataclass(frozen=True)
class BinaryOctreeSnapshot:
    """Platform-neutral binary OctoMap payload independent of ROS message classes."""

    data: bytes
    resolution: float
    frame_id: str
    stamp: tuple[int, int]
    octree_id: str = "OcTree"
    binary: bool = True


def _find_repo_root() -> Optional[Path]:
    for parent in Path(__file__).resolve().parents:
        if (parent / ".git").exists():
            return parent
    return None


def _hash_source_dirs(root: Optional[Path], extra_source_dirs: Sequence[Path]) -> dict[str, str]:
    hashes: dict[str, str] = {}
    for src_raw in extra_source_dirs:
        src = Path(src_raw)
        if not src.is_absolute() and root is not None:
            src = root / src
        if not src.is_dir():
            continue
        files = sorted(
            p for p in src.rglob("*") if p.is_file() and "__pycache__" not in p.parts
        )
        for path in files:
            key = str(path.relative_to(root)) if root is not None and path.is_relative_to(root) else str(path)
            hashes[key] = hashlib.sha256(path.read_bytes()).hexdigest()
    return hashes


def save_snapshot_bytes(
    snapshot: BinaryOctreeSnapshot,
    output: Path | str,
    *,
    world_from_map_xyz=(4.0, 14.0, 0.055),
    world_from_map_yaw_rad: float = 0.0,
    source: str = "Mid-360 native sensor rays, TF at cloud stamp",
    extra_source_dirs: Sequence[Path | str] = (),
) -> dict:
    """Validate and save a BinaryOctreeSnapshot to .bt + versioned .json metadata."""
    output_path = Path(output)
    if (
        not snapshot.binary
        or snapshot.octree_id != "OcTree"
        or snapshot.frame_id != "camera_init"
        or not snapshot.data
    ):
        raise ValueError("empty or incompatible snapshot")

    data = bytes(snapshot.data)
    # Count serialized children: two bytes per inner node, 2 bits per child.
    count = 1 + sum(bool(b & (3 << shift)) for b in data for shift in (0, 2, 4, 6))
    header = (
        f"# Octomap OcTree binary file\n"
        f"id OcTree\nsize {count}\nres {snapshot.resolution}\ndata\n"
    )
    raw = header.encode() + data

    root = _find_repo_root()
    source_checkout = None
    if root is not None:
        try:
            source_checkout = subprocess.check_output(
                ["git", "-C", str(root), "rev-parse", "HEAD"], text=True
            ).strip()
        except Exception:
            source_checkout = None
    source_files_sha256 = _hash_source_dirs(root, [Path(d) for d in extra_source_dirs])

    meta = dict(
        frame="camera_init",
        world_from_map_xyz=list(world_from_map_xyz),
        world_from_map_yaw_rad=float(world_from_map_yaw_rad),
        resolution=float(snapshot.resolution),
        stamp=[int(snapshot.stamp[0]), int(snapshot.stamp[1])],
        source=source,
        source_checkout=source_checkout,
        source_files_sha256=source_files_sha256,
        unknown="absent OcTree node; blocked",
        version=hashlib.sha256(raw).hexdigest(),
        converter_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("xb") as f:
        f.write(raw)
    output_path.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")
    return meta


def verify_snapshot_metadata(bt_path: Path | str) -> dict:
    """Verify SHA-256 digest and frame compatibility of a saved .bt snapshot."""
    bt = Path(bt_path)
    meta = json.loads(bt.with_suffix(".json").read_text())
    actual_sha = hashlib.sha256(bt.read_bytes()).hexdigest()
    if actual_sha != meta.get("version") or meta.get("frame") != "camera_init":
        raise ValueError("map integrity or frame mismatch")
    return meta
