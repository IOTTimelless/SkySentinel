"""CLI wrapper to save an OctoMap snapshot; canonical implementation lives in sky_sentinel_mapping.core.snapshot."""
import argparse
import time
from pathlib import Path

import rclpy
from octomap_msgs.srv import GetOctomap

from sky_sentinel_mapping.ros_interface.octomap_adapter import save_octomap_msg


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
        save_octomap_msg(future.result().map, args.output)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
