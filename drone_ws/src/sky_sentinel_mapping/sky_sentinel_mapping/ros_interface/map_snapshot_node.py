"""ROS 2 service node that captures versioned OctoMap snapshots on demand."""
from __future__ import annotations

from threading import Event
from pathlib import Path

import rclpy
from octomap_msgs.srv import GetOctomap
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from .octomap_adapter import save_octomap_msg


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

        self._map_client_group = MutuallyExclusiveCallbackGroup()
        self._client = self.create_client(
            GetOctomap, self._octomap_service, callback_group=self._map_client_group
        )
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
        completed = Event()
        future.add_done_callback(lambda _: completed.set())
        if not completed.wait(timeout=5.0):
            self._client.remove_pending_request(future)
            response.success = False
            response.message = "octomap_binary call timed out"
            return response
        self._counter += 1
        out_path = self._output_dir / f"snapshot_{self._counter:04d}.bt"
        try:
            result = future.result()
            if result is None:
                raise RuntimeError("empty octomap_binary response")
            meta = save_octomap_msg(
                result.map,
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
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
