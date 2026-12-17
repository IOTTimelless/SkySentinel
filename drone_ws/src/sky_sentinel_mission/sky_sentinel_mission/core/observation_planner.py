"""Observation pose planning, FOV/distance validation, and bounded retry adjustments."""
import math
from typing import List, Tuple

from sky_sentinel_mission.core.inspection_models import InspectionTargetSpec


def wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


class ObservationPlanner:
    """Computes aligned observation poses and bounded re-capture adjustments."""

    def __init__(
        self,
        min_distance_m: float = 1.0,
        max_distance_m: float = 5.5,
        horizontal_fov_rad: float = 1.2,
    ) -> None:
        self.min_distance_m = min_distance_m
        self.max_distance_m = max_distance_m
        self.horizontal_fov_rad = horizontal_fov_rad

    def compute_facing_yaw(
        self,
        obs_xy: Tuple[float, float],
        device_xy: Tuple[float, float],
    ) -> float:
        return math.atan2(device_xy[1] - obs_xy[1], device_xy[0] - obs_xy[0])

    def validate_observation_geometry(
        self,
        pose: Tuple[float, float, float, float],
        device_xyz: Tuple[float, float, float],
    ) -> Tuple[bool, str]:
        dx = device_xyz[0] - pose[0]
        dy = device_xyz[1] - pose[1]
        horiz_dist = math.hypot(dx, dy)
        if horiz_dist < self.min_distance_m:
            return False, f'too_close({horiz_dist:.2f}m<{self.min_distance_m:.2f}m)'
        if horiz_dist > self.max_distance_m:
            return False, f'too_far({horiz_dist:.2f}m>{self.max_distance_m:.2f}m)'
        desired_yaw = math.atan2(dy, dx)
        yaw_err = abs(wrap_angle(desired_yaw - pose[3]))
        if yaw_err > self.horizontal_fov_rad * 0.42:
            return False, f'yaw_outside_fov(err={yaw_err:.2f}rad)'
        return True, 'ok'

    def nominal_aligned_pose(self, target: InspectionTargetSpec) -> Tuple[float, float, float, float]:
        ox, oy, oz, oyaw = target.observation_pose
        # Ensure yaw faces target device center
        desired_yaw = self.compute_facing_yaw((ox, oy), (target.world_position[0], target.world_position[1]))
        if abs(wrap_angle(desired_yaw - oyaw)) > 0.25:
            oyaw = desired_yaw
        return (ox, oy, oz, oyaw)

    def retry_adjustments(
        self,
        target: InspectionTargetSpec,
        max_retries: int,
    ) -> List[Tuple[float, float, float, float]]:
        """Generate bounded, collision-conservative observation pose adjustments for retries."""
        ox, oy, oz, oyaw = self.nominal_aligned_pose(target)
        # Attempt 1: exact nominal re-alignment; Attempt 2: slight closer approach (+0.18m along line of sight);
        # Attempt 3: slight lateral yaw recentering & -0.15m pullback.
        candidates = [
            (ox, oy, oz, oyaw),
            (ox + 0.18 * math.cos(oyaw), oy + 0.18 * math.sin(oyaw), oz, oyaw),
            (ox - 0.15 * math.cos(oyaw), oy - 0.15 * math.sin(oyaw), oz, oyaw),
        ]
        return candidates[: max(0, max_retries)]
