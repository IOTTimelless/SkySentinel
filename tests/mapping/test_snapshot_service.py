"""ROS transport regression for the Mapping snapshot server."""
import subprocess
import sys
import time
from array import array

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("octomap_msgs")
from octomap_msgs.srv import GetOctomap
from std_srvs.srv import Trigger

from sky_sentinel_mapping.core.snapshot import verify_snapshot_metadata


def test_snapshot_service_can_receive_upstream_response(tmp_path):
    rclpy.init()
    fixture = rclpy.create_node("map_snapshot_fixture")

    def octomap_response(_request, response):
        response.map.binary = True
        response.map.id = "OcTree"
        response.map.header.frame_id = "camera_init"
        response.map.resolution = 0.15
        response.map.data = array("b", [9, 0])
        return response

    fixture.create_service(GetOctomap, "/snapshot_fixture/octomap", octomap_response)
    client = fixture.create_client(Trigger, "/sky_sentinel/mapping/save_snapshot")
    command = [
        sys.executable, "-c",
        "from sky_sentinel_mapping.ros_interface.map_snapshot_node import main; main()",
        "--ros-args", "-p", "octomap_service:=/snapshot_fixture/octomap",
        "-p", f"output_dir:={tmp_path}",
    ]
    try:
        with subprocess.Popen(command) as server:
            try:
                assert client.wait_for_service(timeout_sec=10)
                future = client.call_async(Trigger.Request())
                deadline = time.monotonic() + 8
                while not future.done() and time.monotonic() < deadline:
                    rclpy.spin_once(fixture, timeout_sec=0.1)
                assert future.done(), "Mapping returned no response"
                response = future.result()
                assert response.success, response.message
                path, digest = response.message.split("|")
                assert verify_snapshot_metadata(path)["version"] == digest
            finally:
                server.terminate()
    finally:
        fixture.destroy_node()
        rclpy.shutdown()
