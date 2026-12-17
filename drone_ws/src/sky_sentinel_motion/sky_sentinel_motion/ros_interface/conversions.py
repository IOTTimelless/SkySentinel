"""Shared ROS 2 topic constants and geometry/status conversions for Motion nodes."""
from __future__ import annotations

import math
from typing import Tuple

from ..core.ports import MotionFeedback

TOPIC_OFFBOARD_CONTROL_MODE = '/fmu/in/offboard_control_mode'
TOPIC_TRAJECTORY_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_VEHICLE_COMMAND = '/fmu/in/vehicle_command'

CONTROL_TOPICS_MONITORED: Tuple[str, ...] = (
    TOPIC_OFFBOARD_CONTROL_MODE,
    TOPIC_TRAJECTORY_SETPOINT,
    TOPIC_VEHICLE_COMMAND,
)


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract yaw angle (rad) from an ENU/FLU quaternion (x, y, z, w)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw angle (rad) into quaternion (x, y, z, w)."""
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def feedback_to_motion_status_msg(feedback: MotionFeedback, stamp):
    """Convert a core MotionFeedback snapshot into a sky_sentinel_msgs/msg/MotionStatus."""
    from sky_sentinel_msgs.msg import MotionStatus

    msg = MotionStatus()
    msg.header.stamp = stamp
    msg.header.frame_id = 'world'
    msg.backend_mode = str(feedback.backend)
    msg.motion_state = str(feedback.state)
    msg.abort_phase = str(feedback.abort_phase)
    msg.armed = bool(feedback.armed)
    msg.offboard_active = bool(feedback.offboard_active)
    msg.landed = bool(feedback.landed)
    msg.failsafe = bool(feedback.failsafe)
    msg.ekf_ev_active = bool(feedback.ekf_ev_active)
    msg.health_ok = bool(feedback.health_ok)

    px, py, pz = feedback.position_world_enu
    msg.world_pose.position.x = float(px)
    msg.world_pose.position.y = float(py)
    msg.world_pose.position.z = float(pz)
    qx, qy, qz, qw = yaw_to_quat(feedback.yaw_rad)
    msg.world_pose.orientation.x = qx
    msg.world_pose.orientation.y = qy
    msg.world_pose.orientation.z = qz
    msg.world_pose.orientation.w = qw

    vx, vy, vz = feedback.velocity_world_enu
    msg.velocity_world.x = float(vx)
    msg.velocity_world.y = float(vy)
    msg.velocity_world.z = float(vz)

    msg.active_goal_id = str(feedback.active_goal_id)
    msg.active_path_revision = int(feedback.active_path_version)
    msg.active_waypoint_index = int(feedback.active_waypoint_index)
    msg.total_waypoints = int(feedback.total_waypoints)
    msg.goal_status = str(feedback.goal_status)
    msg.distance_to_goal_m = float(feedback.distance_to_goal_m)
    msg.yaw_error_rad = float(feedback.yaw_error_rad)
    msg.detail = str(feedback.message)
    return msg
