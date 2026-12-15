#!/usr/bin/env python3
"""Use the original bridge's conversions with a simulation-aware DDS clock."""
import copy
import time
import rclpy
from lio_px4_bridge.lio_px4_bridge import LioPx4Bridge
from m05_time import dds_sample_us

class SimBridge(LioPx4Bridge):
    def timesync_callback(self, msg):
        # DDS already translates companion-clock timestamps to PX4 time.
        self.sim_sync_us = self.get_clock().now().nanoseconds // 1000
        self.monotonic_sync_us = time.monotonic_ns() // 1000
        self.dds_offset_us = int(msg.estimated_offset)
        self.timesync_offset = 0

    def odom_callback(self, msg):
        if self.timesync_offset is None:
            return
        stamp = msg.header.stamp.sec * 1_000_000 + msg.header.stamp.nanosec // 1000
        try:
            converted = dds_sample_us(stamp, self.get_clock().now().nanoseconds // 1000, time.monotonic_ns() // 1000,
                                      self.dds_offset_us, self.sim_sync_us, self.monotonic_sync_us)
        except ValueError:
            return
        msg = copy.deepcopy(msg)
        msg.header.stamp.sec = converted // 1_000_000
        msg.header.stamp.nanosec = converted % 1_000_000 * 1000
        super().odom_callback(msg)

def main():
    rclpy.init()
    node = SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == '__main__':
    main()
