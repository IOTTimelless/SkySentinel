"""Pass valid native Mid-360 rays to OctoMap without changing their origin."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


def filter_sensor_rays(cloud):
    xyz = point_cloud2.read_points(cloud, field_names=("x", "y", "z"))
    points = np.column_stack((xyz["x"], xyz["y"], xyz["z"]))
    points = points[np.isfinite(points).all(axis=1)]
    kept = points[np.einsum("ij,ij->i", points, points) >= 0.5 ** 2]
    return point_cloud2.create_cloud_xyz32(cloud.header, kept)


class SensorRayFilter(Node):
    def __init__(self):
        super().__init__("sky_sentinel_sensor_ray_filter")
        self.publisher = self.create_publisher(PointCloud2, "rays_out", 5)
        self.create_subscription(PointCloud2, "cloud_in", self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, cloud):
        if cloud.header.frame_id != "mid360_s1_sensor":
            return
        rays = filter_sensor_rays(cloud)
        if rays.width:
            self.publisher.publish(rays)


def main():
    rclpy.init()
    node = SensorRayFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
