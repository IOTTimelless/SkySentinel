"""Preserve measured sensor rays while rejecting invalid returns."""
import numpy as np
import pytest

pytest.importorskip("sensor_msgs_py.point_cloud2")
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from sky_sentinel_mapping.ros_interface.sensor_ray_filter import filter_sensor_rays


def test_filter_preserves_source_stamp_frame_and_far_rays():
    header = Header(frame_id="mid360_s1_sensor")
    header.stamp.sec = 13
    fields = [
        PointField(name=axis, offset=4 * i, count=1, datatype=PointField.FLOAT32)
        for i, axis in enumerate(("x", "y", "z"))
    ]
    fields.append(PointField(name="line", offset=12, count=1, datatype=PointField.UINT8))
    cloud = point_cloud2.create_cloud(
        header, fields, [(0.0, 0.0, 0.0, 0), (0.49, 0.0, 0.0, 1), (0.0, -0.5, 0.0, 2),
                         (8.0, 0.0, 0.0, 3), (float("inf"), 0.0, 0.0, 4)]
    )
    result = filter_sensor_rays(cloud)
    assert result.header == header
    points = point_cloud2.read_points_numpy(result)
    np.testing.assert_array_equal(points, [(0.0, -0.5, 0.0), (8.0, 0.0, 0.0)])
