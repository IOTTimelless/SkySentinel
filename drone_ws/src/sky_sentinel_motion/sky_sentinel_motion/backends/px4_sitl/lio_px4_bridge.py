"""Simulation-aware LIO-to-PX4 visual odometry bridge reusing Underlay LioPx4Bridge."""
import copy
import time

import rclpy
from lio_px4_bridge.lio_px4_bridge import LioPx4Bridge

from sky_sentinel_motion.core.dds_time import epoch_sample_us


class _Px4ReceiptTimePublisher:
    """Wrap a publisher so PX4 fills monotonic hrt_absolute_time() on receipt.

    In PX4 SITL v1.14.3, ucdr_deserialize_vehicle_odometry() applies
    ``math::min(ts - time_offset, hrt_absolute_time())`` whenever ts != 0.
    Under Gazebo lockstep RTF < 1.0, periodic uxrce_dds timesync updates make
    ``time_offset`` jump by 200-600 ms every ~1 s, causing backward EV jumps
    and spurious vision_data_stopped / local_position resets. Sending ts == 0
    (after strict freshness & monotonicity checks on the ROS side) invokes
    PX4's documented receipt-time branch (vehicle_odometry.h:116,122).
    """

    def __init__(self, inner):
        self._inner = inner

    def publish(self, msg):
        msg.timestamp = 0
        msg.timestamp_sample = 0
        return self._inner.publish(msg)

    def __getattr__(self, name):
        return getattr(self._inner, name)


class SimBridge(LioPx4Bridge):
    """Subclass of Underlay LioPx4Bridge with simulation-time DDS clock adaptation."""

    def __init__(self):
        super().__init__()
        self._last_sim_stamp_us = None
        self.visual_odom_pub = _Px4ReceiptTimePublisher(self.visual_odom_pub)

    def timesync_callback(self, msg):
        del msg
        self.timesync_offset = 0

    def odom_callback(self, msg):
        if self.timesync_offset is None:
            return
        stamp = msg.header.stamp.sec * 1_000_000 + msg.header.stamp.nanosec // 1000
        if self._last_sim_stamp_us is not None and stamp <= self._last_sim_stamp_us:
            return
        sim_now_us = self.get_clock().now().nanoseconds // 1000
        wall_now_us = time.time_ns() // 1000
        try:
            # Retain strict freshness validation (0 <= sim_age <= 1.0 s) before publishing.
            converted = epoch_sample_us(stamp, sim_now_us, wall_now_us)
        except ValueError:
            return
        self._last_sim_stamp_us = stamp
        msg = copy.deepcopy(msg)
        msg.header.stamp.sec = converted // 1_000_000
        msg.header.stamp.nanosec = converted % 1_000_000 * 1000
        super().odom_callback(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
