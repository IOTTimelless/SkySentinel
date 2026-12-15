"""Save the isolated M1 OctomapServer snapshot using its binary service."""
import argparse
import hashlib
import json
import subprocess
import time
from pathlib import Path

import rclpy
from octomap_msgs.srv import GetOctomap


def save_snapshot(msg, output):
    if not msg.binary or msg.id != "OcTree" or msg.header.frame_id != "camera_init" or not msg.data:
        raise ValueError("empty or incompatible snapshot")
    data = msg.data.tobytes()
    # Count serialized children: two bytes per inner node, 2 bits per child.
    count = 1 + sum(bool(b & (3 << shift)) for b in data for shift in (0, 2, 4, 6))
    header = f"# Octomap OcTree binary file\nid OcTree\nsize {count}\nres {msg.resolution}\ndata\n"
    raw = header.encode() + data
    root = Path(__file__).resolve().parents[2]
    src = root / "drone_ws/src/sky_sentinel_exploration"
    files = sorted(p for p in src.rglob("*") if p.is_file() and "__pycache__" not in p.parts)
    meta = dict(frame="camera_init", world_from_map_xyz=[4,14,0.055], world_from_map_yaw_rad=0,
                resolution=msg.resolution, stamp=[msg.header.stamp.sec,msg.header.stamp.nanosec],
                source="M1 gazebo_kinematic Mid-360 native sensor rays, TF at cloud stamp",
                source_checkout=subprocess.check_output(["git","-C",str(root),"rev-parse","HEAD"],text=True).strip() if (root/".git").exists() else None,
                source_files_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
                unknown="absent OcTree node; blocked", version=hashlib.sha256(raw).hexdigest(),
                converter_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    with output.open("xb") as f:
        f.write(raw)
    output.with_suffix(".json").write_text(json.dumps(meta,indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--wait", type=float, default=65)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("m2_capture")
    try:
        client = node.create_client(GetOctomap, "/octomap_binary")
        if not client.wait_for_service(timeout_sec=30):
            raise RuntimeError("octomap_binary unavailable")
        time.sleep(args.wait)
        future = client.call_async(GetOctomap.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or future.result() is None:
            raise TimeoutError("octomap_binary did not respond")
        save_snapshot(future.result().map, args.output)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
