"""Local APF obstacle avoidance adapter reusing Underlay my_mission.local_cost_volume_apf."""
from __future__ import annotations

import math

import numpy as np
from geometry_msgs.msg import PoseStamped
from my_mission.local_cost_volume_apf import LocalCostVolumeAPF
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

from sky_sentinel_navigation.adapters.global_planner import Output


def _make_odom(point) -> Odometry:
    msg = Odometry()
    msg.header.frame_id = "camera_init"
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, point)
    return msg


def run_local_apf_trial(vol, old_route: dict, points=None, *, measured_cloud=None, max_steps: int = 120):
    """Evaluate local APF trajectory rollout against measured cloud and Volume clearance.

    Note: This is a bounded synchronous rollout against a measured point cloud frame,
    not an asynchronous closed-loop velocity servo.
    """
    apf = LocalCostVolumeAPF()
    apf.vel_pub = Output()
    apf.valid_pub = Output()
    apf.replan_pub = Output()

    path = RosPath()
    path.header.frame_id = "camera_init"
    for point in old_route["path"]:
        p = PoseStamped()
        p.pose = _make_odom(point).pose.pose
        path.poses.append(p)
    apf.path_cb(path)

    cloud = (
        measured_cloud
        if measured_cloud is not None
        else create_cloud_xyz32(Header(frame_id="camera_init"), points)
    )
    trajectory = [old_route["start"]]
    try:
        for _ in range(max_steps):
            p = trajectory[-1]
            apf.odom_cb(_make_odom(p))
            apf.cloud_cb(cloud)
            apf.update()
            vel = apf.vel_pub.msg.twist.linear
            q = (np.array(p) + 0.1 * np.array([vel.x, vel.y, vel.z])).tolist()
            if not apf.valid_pub.msg.data or vol.segment(p, q) <= 0:
                return trajectory, "BLOCKED_STEP"
            trajectory.append(q)
            if math.dist(q, old_route["goal"]) < 0.10:
                return trajectory, "ARRIVED"
        return trajectory, "NO_ARRIVAL"
    finally:
        apf.destroy_node()


local_trial = run_local_apf_trial
