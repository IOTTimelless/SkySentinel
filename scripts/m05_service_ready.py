#!/usr/bin/env python3
"""Check service availability using a fresh ROS context, not the CLI daemon."""
import rclpy
from gazebo_msgs.srv import SpawnEntity

def main():
    rclpy.init()
    node = rclpy.create_node('m05_spawn_service_probe')
    try:
        client = node.create_client(SpawnEntity, '/spawn_entity')
        return 0 if client.wait_for_service(timeout_sec=2.0) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    raise SystemExit(main())
