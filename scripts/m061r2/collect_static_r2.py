#!/usr/bin/env python3
"""Read-only ROS 2 static data collector for M0.6.1-R2.

Collects for a target Gazebo SIMULATION duration (--sim-seconds, default 120.0 s),
not wall-clock duration, and records sim-time stamped Ground Truth from
/sky_sentinel/gt/* alongside FAST-LIO, PX4, IMU, LiDAR metadata, /clock, and TF.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg
from px4_msgs.msg import TimesyncStatus, VehicleAttitude, VehicleLocalPosition, VehicleStatus
from tf2_msgs.msg import TFMessage


class StaticCollectorR2(Node):
    def __init__(self, output: Path):
        super().__init__('m061r2_static_collector')
        self.out = open(output, 'x', buffering=1)
        self.sim_ns: int | None = None
        self.first_sim_ns: int | None = None
        self.last_clock_wall: int | None = None
        self.counts: dict[str, int] = {}

        reliable_qos = QoSProfile(
            depth=50,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        static_tf_qos = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        sources = [
            ('/clock', Clock, qos_profile_sensor_data),
            ('/sky_sentinel/gt/model_pose', Odometry, reliable_qos),
            ('/sky_sentinel/gt/imu_pose', Odometry, reliable_qos),
            ('/sky_sentinel/gt/lidar_pose', Odometry, reliable_qos),
            ('/Odometry', Odometry, qos_profile_sensor_data),
            ('/fmu/out/vehicle_local_position', VehicleLocalPosition, qos_profile_sensor_data),
            ('/fmu/out/vehicle_status', VehicleStatus, qos_profile_sensor_data),
            ('/fmu/out/vehicle_attitude', VehicleAttitude, qos_profile_sensor_data),
            ('/fmu/out/timesync_status', TimesyncStatus, qos_profile_sensor_data),
            ('/drone/imu/data', Imu, qos_profile_sensor_data),
            ('/livox/lidar', CustomMsg, qos_profile_sensor_data),
            ('/tf', TFMessage, qos_profile_sensor_data),
            ('/tf_static', TFMessage, static_tf_qos),
        ]

        for topic, msg_type, qos in sources:
            self.create_subscription(
                msg_type,
                topic,
                lambda msg, t=topic: self.record(t, msg),
                qos,
            )

    @property
    def sim_elapsed_s(self) -> float:
        if self.first_sim_ns is None or self.sim_ns is None:
            return 0.0
        return (self.sim_ns - self.first_sim_ns) / 1e9

    def record(self, topic: str, msg) -> None:
        wall = time.monotonic_ns()
        if topic == '/clock':
            self.sim_ns = int(msg.clock.sec) * 1_000_000_000 + int(msg.clock.nanosec)
            if self.first_sim_ns is None and self.sim_ns > 0:
                self.first_sim_ns = self.sim_ns
            self.last_clock_wall = wall

        data = message_to_ordereddict(msg)
        if topic == '/livox/lidar':
            data.pop('points', None)  # Keep header, timebase, point_num without raw point payload

        self.out.write(
            json.dumps(
                {
                    'topic': topic,
                    'sim_receive_ns': self.sim_ns,
                    'monotonic_receive_ns': wall,
                    'clock_age_ns': None if self.last_clock_wall is None else wall - self.last_clock_wall,
                    'data': data,
                },
                allow_nan=True,
                separators=(',', ':'),
            )
            + '\n'
        )
        self.counts[topic] = self.counts.get(topic, 0) + 1


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('output', help='Output JSONL path (must not already exist)')
    parser.add_argument('--sim-seconds', type=float, default=120.0, help='Target Gazebo simulation duration (s)')
    parser.add_argument('--max-wall-seconds', type=float, default=600.0, help='Safety wall-clock timeout (s)')
    args = parser.parse_args()
    if args.sim_seconds <= 0:
        raise ValueError('--sim-seconds must be positive')

    rclpy.init()
    node = StaticCollectorR2(Path(args.output))
    wall_start = time.monotonic()
    last_report = wall_start
    try:
        while node.sim_elapsed_s < args.sim_seconds:
            if time.monotonic() - wall_start > args.max_wall_seconds:
                raise RuntimeError(
                    f'wall-clock timeout ({args.max_wall_seconds}s) reached at sim_elapsed={node.sim_elapsed_s:.2f}s'
                )
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_report >= 20.0:
                print(
                    f'[collect_static_r2] sim_elapsed={node.sim_elapsed_s:.1f}/{args.sim_seconds:.1f}s '
                    f'wall={now - wall_start:.1f}s gt_imu={node.counts.get("/sky_sentinel/gt/imu_pose", 0)} '
                    f'odom={node.counts.get("/Odometry", 0)}',
                    flush=True,
                )
                last_report = now

        summary = {
            'sim_duration_s': node.sim_elapsed_s,
            'wall_duration_s': time.monotonic() - wall_start,
            'rtf': node.sim_elapsed_s / max(time.monotonic() - wall_start, 1e-6),
            'counts': node.counts,
        }
        print(json.dumps(summary, indent=2), flush=True)
    finally:
        node.out.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
