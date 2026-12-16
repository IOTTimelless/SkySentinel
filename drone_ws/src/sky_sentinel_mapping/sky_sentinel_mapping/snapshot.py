"""OctoMap binary snapshot persistence, SHA-256 integrity verification, and ROS 2 snapshot node."""
from __future__ import annotations

import hashlib
import json
import subprocess
import time
from pathlib import Path
from typing import Optional

import rclpy
from octomap_msgs.srv import GetOctomap
from rclpy.node import Node
from std_srvs.srv import Trigger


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


class MapSnapshotNode(Node):
    """ROS 2 service node that captures versioned OctoMap snapshots on demand."""

    def __init__(self):
        super().__init__("sky_sentinel_map_snapshot")
        self.declare_parameter("octomap_service", "/octomap_binary")
        self.declare_parameter("output_dir", "/tmp/sky_sentinel_maps")
        self.declare_parameter("world_from_map_xyz", [4.0, 14.0, 0.055])
        self.declare_parameter("world_from_map_yaw_rad", 0.0)

        self._octomap_service = str(self.get_parameter("octomap_service").value)
        self._output_dir = Path(str(self.get_parameter("output_dir").value))
        self._world_xyz = list(self.get_parameter("world_from_map_xyz").value)
        self._world_yaw = float(self.get_parameter("world_from_map_yaw_rad").value)

        self._client = self.create_client(GetOctomap, self._octomap_service)
        self._srv = self.create_service(
            Trigger, "/sky_sentinel/mapping/save_snapshot", self._on_save_snapshot
        )
        self._counter = 0

    def _on_save_snapshot(self, _request, response):
        if not self._client.wait_for_service(timeout_sec=2.0):
            response.success = False
            response.message = f"service unavailable: {self._octomap_service}"
            return response
        future = self._client.call_async(GetOctomap.Request())
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done() or future.result() is None:
            response.success = False
            response.message = "octomap_binary call timed out"
            return response
        self._counter += 1
        out_path = self._output_dir / f"snapshot_{self._counter:04d}.bt"
        try:
            meta = save_snapshot(
                future.result().map,
                out_path,
                world_from_map_xyz=self._world_xyz,
                world_from_map_yaw_rad=self._world_yaw,
            )
            response.success = True
            response.message = f"{out_path}|{meta['version']}"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MapSnapshotNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
