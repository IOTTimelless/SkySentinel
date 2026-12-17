"""Shared ROS 2 topic constants and geometry conversion helpers for Motion nodes."""
from __future__ import annotations

import math
from typing import Tuple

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
