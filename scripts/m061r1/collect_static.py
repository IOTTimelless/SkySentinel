#!/usr/bin/env python3
"""Read-only ROS subscriber: preserve raw messages, /clock and receive times."""
import argparse
import json
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosgraph_msgs.msg import Clock
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, VehicleAttitude, TimesyncStatus
from tf2_msgs.msg import TFMessage

class Collector(Node):
    def __init__(self, output):
        super().__init__('m061r1_static_collector')
        self.out = open(output, 'x', buffering=1)
        self.sim_ns = None
        self.last_clock_wall = None
        self.counts = {}
        sources = [('/clock',Clock),('/gazebo/model_states',ModelStates),('/Odometry',Odometry),
                   ('/fmu/out/vehicle_local_position',VehicleLocalPosition),('/fmu/out/vehicle_status',VehicleStatus),
                   ('/fmu/out/vehicle_attitude',VehicleAttitude),('/fmu/out/timesync_status',TimesyncStatus),
                   ('/drone/imu/data',Imu),('/livox/lidar',CustomMsg),('/tf',TFMessage),('/tf_static',TFMessage)]
        for topic, typ in sources:
            # Sensor QoS matches best-effort and reliable publishers; static TF needs transient local.
            qos = qos_profile_sensor_data
            if topic == '/tf_static':
                from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
                qos = QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(typ,topic,lambda msg,t=topic: self.record(t,msg),qos)
    def record(self, topic, msg):
        wall = time.monotonic_ns()
        if topic == '/clock':
            self.sim_ns = msg.clock.sec * 10**9 + msg.clock.nanosec
            self.last_clock_wall = wall
        data = message_to_ordereddict(msg)
        if topic == '/livox/lidar':
            data.pop('points', None)  # preserve timestamps and metadata without massive point payload
        self.out.write(json.dumps({'topic':topic,'sim_receive_ns':self.sim_ns,'monotonic_receive_ns':wall,
                                  'clock_age_ns':None if self.last_clock_wall is None else wall-self.last_clock_wall,
                                  'data':data},allow_nan=True,separators=(',',':'))+'\n')
        self.counts[topic] = self.counts.get(topic,0)+1

def main():
    p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--seconds',type=float,default=120)
    a=p.parse_args()
    if a.seconds <= 0: raise ValueError('duration must be positive')
    rclpy.init();node=Collector(Path(a.output));start=time.monotonic()
    try:
        while time.monotonic()-start<a.seconds:rclpy.spin_once(node,timeout_sec=.1)
        print(json.dumps({'duration_wall_s':time.monotonic()-start,'counts':node.counts}),flush=True)
    finally:
        node.out.close();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
