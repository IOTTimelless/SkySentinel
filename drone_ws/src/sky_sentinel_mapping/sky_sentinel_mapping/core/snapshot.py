"""OctoMap binary snapshot persistence and SHA-256 integrity verification (ROS-node free)."""
from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path
from typing import Optional


def _find_repo_root() -> Optional[Path]:
    for parent in Path(__file__).resolve().parents:
        if (parent / ".git").exists():
            return parent
    return None


def save_snapshot(
    msg,
    output: Path | str,
    *,
    world_from_map_xyz=(4.0, 14.0, 0.055),
    world_from_map_yaw_rad: float = 0.0,
    source: str = "Mid-360 native sensor rays, TF at cloud stamp",
) -> dict:
    """Validate and save a binary OctoMap message to .bt + versioned .json metadata."""
    output_path = Path(output)
    if (
        not msg.binary
        or msg.id != "OcTree"
        or msg.header.frame_id != "camera_init"
        or not msg.data
    ):
        raise ValueError("empty or incompatible snapshot")

    data = msg.data.tobytes()
    # Count serialized children: two bytes per inner node, 2 bits per child.
    count = 1 + sum(bool(b & (3 << shift)) for b in data for shift in (0, 2, 4, 6))
    header = f"# Octomap OcTree binary file\nid OcTree\nsize {count}\nres {msg.resolution}\ndata\n"
    raw = header.encode() + data

    root = _find_repo_root()
    source_checkout = None
    source_files_sha256 = {}
    if root is not None:
        try:
            source_checkout = subprocess.check_output(
                ["git", "-C", str(root), "rev-parse", "HEAD"], text=True
            ).strip()
        except Exception:
            source_checkout = None
        src = root / "drone_ws/src/sky_sentinel_exploration"
        if src.is_dir():
            files = sorted(
                p for p in src.rglob("*") if p.is_file() and "__pycache__" not in p.parts
            )
            source_files_sha256 = {
                str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in files
            }

    meta = dict(
        frame="camera_init",
        world_from_map_xyz=list(world_from_map_xyz),
        world_from_map_yaw_rad=float(world_from_map_yaw_rad),
        resolution=float(msg.resolution),
        stamp=[int(msg.header.stamp.sec), int(msg.header.stamp.nanosec)],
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
