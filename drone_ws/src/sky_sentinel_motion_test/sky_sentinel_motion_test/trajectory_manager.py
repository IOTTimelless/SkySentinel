"""Controlled test trajectory manager for SkySentinel M0.6.2.

Manages fixed, finite-envelope test trajectories (NOT autonomous planning):
- Explicitly distinguishes world_enu coordinates from px4_local_enu control coordinates.
- Refuses to silently fall back to an identity transform when world->PX4 origin is uncalibrated.
- Checks spatial bounds, continuity, speed/acceleration/altitude limits, and reuses the
  M0.6.1-R1 SDF collision-envelope geometry audit.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Optional
import xml.etree.ElementTree as ET

import numpy as np

from .common import SetpointCommandENU, audit_sdf_geometry


@dataclass
class TrajectoryBounds:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def contains(self, point_world_enu: tuple[float, float, float]) -> bool:
        x, y, z = point_world_enu
        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
            and self.z_min <= z <= self.z_max
        )


@dataclass
class TrajectorySegment:
    phase: str
    start_world_enu: tuple[float, float, float]
    end_world_enu: tuple[float, float, float]
    max_speed_mps: float
    yaw_enu: float = 0.0
    hold_s: float = 0.0

    @property
    def length_m(self) -> float:
        a = np.asarray(self.start_world_enu, dtype=float)
        b = np.asarray(self.end_world_enu, dtype=float)
        return float(np.linalg.norm(b - a))

    @property
    def nominal_duration_s(self) -> float:
        if self.hold_s > 0.0 and self.length_m < 1e-6:
            return float(self.hold_s)
        if self.max_speed_mps <= 0.0:
            raise ValueError('max_speed_mps must be positive')
        return self.length_m / self.max_speed_mps


@dataclass
class TrajectoryValidationReport:
    valid: bool
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    unapproved_thresholds: list[str] = field(default_factory=list)
    geometry_audit: Optional[dict] = None


class CoordinateOriginNotCalibratedError(RuntimeError):
    """Raised when attempting to convert World ENU to PX4 local ENU without a validated origin."""


class TrajectoryManager:
    """Loads, validates, and samples the finite controlled motion test trajectory."""

    def __init__(self, config: dict):
        self.config = config
        self.config_version = str(config.get('config_version', 'unknown'))
        self.approval_status = str(config.get('approval_status', 'CANDIDATE_UNAPPROVED'))
        self.frame = str(config.get('frame', ''))
        if self.frame != 'world_enu':
            raise ValueError(f'Trajectory config frame must be world_enu, got {self.frame!r}')

        b = config['bounds_world_enu']
        self.bounds = TrajectoryBounds(
            x_min=float(b['x_min']),
            x_max=float(b['x_max']),
            y_min=float(b['y_min']),
            y_max=float(b['y_max']),
            z_min=float(b['z_min']),
            z_max=float(b['z_max']),
        )

        lim = config['kinematic_limits']
        self.max_speed_mps = float(lim['max_speed_mps'])
        self.max_accel_mps2 = float(lim['max_accel_mps2'])
        self.min_altitude_world_m = float(lim['min_altitude_world_m'])
        self.max_altitude_world_m = float(lim['max_altitude_world_m'])
        self.unapproved_thresholds_cfg: dict = dict(config.get('unapproved_safety_thresholds', {}))
        self.offline_defaults: dict = dict(config.get('offline_simulation_defaults', {}))

        self.waypoints: list[dict] = list(config.get('waypoints', []))
        self.segments: list[TrajectorySegment] = self._build_segments(self.waypoints)

        # World ENU position of the PX4 local origin (0,0,0) in ENU.
        # Must be explicitly calibrated; NEVER silently defaults to (0,0,0).
        self._px4_origin_in_world_enu: Optional[np.ndarray] = None
        self._origin_yaw_offset_rad: float = 0.0

    @classmethod
    def from_file(cls, path: str | Path) -> 'TrajectoryManager':
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        return cls(data)

    def _build_segments(self, waypoints: list[dict]) -> list[TrajectorySegment]:
        if len(waypoints) < 2:
            return []
        segs: list[TrajectorySegment] = []
        for idx in range(1, len(waypoints)):
            prev_wp = waypoints[idx - 1]
            curr_wp = waypoints[idx]
            p0 = tuple(float(v) for v in prev_wp['world_enu'])
            p1 = tuple(float(v) for v in curr_wp['world_enu'])
            segs.append(
                TrajectorySegment(
                    phase=str(curr_wp['phase']),
                    start_world_enu=p0,
                    end_world_enu=p1,
                    max_speed_mps=self.max_speed_mps,
                    yaw_enu=float(curr_wp.get('yaw_enu', 0.0)),
                    hold_s=float(curr_wp.get('hold_s', 0.0)),
                )
            )
        return segs

    def set_validated_px4_origin_world_enu(
        self,
        origin_world_enu: tuple[float, float, float],
        yaw_offset_rad: float = 0.0,
    ) -> None:
        arr = np.asarray(origin_world_enu, dtype=float)
        if arr.shape != (3,) or not np.all(np.isfinite(arr)) or not math.isfinite(float(yaw_offset_rad)):
            raise ValueError('invalid PX4 local origin in world_enu')
        self._px4_origin_in_world_enu = arr.copy()
        self._origin_yaw_offset_rad = float(yaw_offset_rad)

    @property
    def has_validated_origin(self) -> bool:
        return self._px4_origin_in_world_enu is not None

    def world_enu_to_px4_local_enu(self, point_world_enu: tuple[float, float, float]) -> tuple[float, float, float]:
        """Convert World ENU coordinates to PX4-local ENU. Never falls back to identity."""
        if self._px4_origin_in_world_enu is None:
            raise CoordinateOriginNotCalibratedError(
                'PX4 local origin in world_enu is not calibrated; refusing to fall back to identity transform'
            )
        p = np.asarray(point_world_enu, dtype=float)
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            raise ValueError(f'invalid world_enu point: {point_world_enu}')
        delta = p - self._px4_origin_in_world_enu
        c = math.cos(-self._origin_yaw_offset_rad)
        s = math.sin(-self._origin_yaw_offset_rad)
        x_loc = c * delta[0] - s * delta[1]
        y_loc = s * delta[0] + c * delta[1]
        z_loc = delta[2]
        return (float(x_loc), float(y_loc), float(z_loc))

    def px4_local_enu_to_world_enu(self, point_local_enu: tuple[float, float, float]) -> tuple[float, float, float]:
        """Convert PX4-local ENU coordinates back to World ENU."""
        if self._px4_origin_in_world_enu is None:
            raise CoordinateOriginNotCalibratedError('PX4 local origin in world_enu is not calibrated')
        p = np.asarray(point_local_enu, dtype=float)
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            raise ValueError(f'invalid px4_local_enu point: {point_local_enu}')
        c = math.cos(self._origin_yaw_offset_rad)
        s = math.sin(self._origin_yaw_offset_rad)
        dx = c * p[0] - s * p[1]
        dy = s * p[0] + c * p[1]
        dz = p[2]
        w = self._px4_origin_in_world_enu + np.array([dx, dy, dz], dtype=float)
        return (float(w[0]), float(w[1]), float(w[2]))

    def build_px4_setpoint(
        self,
        target_world_enu: tuple[float, float, float],
        velocity_world_enu: Optional[tuple[float, float, float]] = None,
        yaw_world_enu: float = 0.0,
    ) -> SetpointCommandENU:
        """Validate target bounds and explicitly transform World ENU -> px4_local_enu."""
        if not self.bounds.contains(target_world_enu):
            raise ValueError(f'target world_enu {target_world_enu} is outside allowed Zone-A bounds')
        local_pos = self.world_enu_to_px4_local_enu(target_world_enu)
        local_vel = None
        if velocity_world_enu is not None:
            v = np.asarray(velocity_world_enu, dtype=float)
            speed = float(np.linalg.norm(v))
            if speed > self.max_speed_mps + 1e-6:
                raise ValueError(f'velocity {speed:.3f} m/s exceeds max_speed_mps={self.max_speed_mps:.3f}')
            c = math.cos(-self._origin_yaw_offset_rad)
            s = math.sin(-self._origin_yaw_offset_rad)
            local_vel = (float(c * v[0] - s * v[1]), float(s * v[0] + c * v[1]), float(v[2]))
        return SetpointCommandENU(
            position_enu=local_pos,
            velocity_enu=local_vel,
            yaw_enu=float(yaw_world_enu - self._origin_yaw_offset_rad),
            yawspeed_enu=0.0,
            position_control=True,
            velocity_control=False,
            acceleration_control=False,
            frame_id='px4_local_enu',
        )

    def get_phase_target_world_enu(self, phase: str) -> tuple[float, float, float]:
        for wp in self.waypoints:
            if wp['phase'] == phase:
                p = wp['world_enu']
                return (float(p[0]), float(p[1]), float(p[2]))
        raise KeyError(f'phase {phase!r} not found in trajectory waypoints')

    def sample_segment_world_enu(
        self,
        phase: str,
        elapsed_s: float,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        """Rate-limited linear interpolation along a trajectory segment in world_enu."""
        seg = next((s for s in self.segments if s.phase == phase), None)
        if seg is None:
            raise KeyError(f'segment {phase!r} not found')
        p0 = np.asarray(seg.start_world_enu, dtype=float)
        p1 = np.asarray(seg.end_world_enu, dtype=float)
        diff = p1 - p0
        dist = float(np.linalg.norm(diff))
        if dist < 1e-6:
            return seg.end_world_enu, (0.0, 0.0, 0.0)
        duration = dist / seg.max_speed_mps
        t = max(0.0, min(float(elapsed_s), duration))
        alpha = t / duration
        pos = p0 + alpha * diff
        vel = (diff / dist) * seg.max_speed_mps if t < duration else np.zeros(3)
        return (float(pos[0]), float(pos[1]), float(pos[2])), (float(vel[0]), float(vel[1]), float(vel[2]))

    def dense_world_path(self, step_m: float = 0.05) -> list[tuple[float, float, float]]:
        """Generate dense world_enu polyline for RViz2 visualization and offline checks."""
        pts: list[tuple[float, float, float]] = []
        for seg in self.segments:
            p0 = np.asarray(seg.start_world_enu, dtype=float)
            p1 = np.asarray(seg.end_world_enu, dtype=float)
            dist = float(np.linalg.norm(p1 - p0))
            n = max(1, int(math.ceil(dist / max(step_m, 1e-3))))
            for i in range(n + 1):
                if pts and i == 0:
                    continue
                p = p0 + (i / n) * (p1 - p0)
                pts.append((float(p[0]), float(p[1]), float(p[2])))
        return pts

    def validate(
        self,
        *,
        world_sdf_path: Optional[Path] = None,
        model_sdf_path: Optional[Path] = None,
        continuity_tol_m: float = 1e-3,
    ) -> TrajectoryValidationReport:
        """Validate trajectory bounds, continuity, kinematics, and optional SDF collision sweep."""
        errors: list[str] = []
        warnings: list[str] = []
        unapproved: list[str] = []

        if self.max_speed_mps <= 0.0 or not math.isfinite(self.max_speed_mps):
            errors.append(f'invalid max_speed_mps={self.max_speed_mps}')
        if self.max_accel_mps2 <= 0.0 or not math.isfinite(self.max_accel_mps2):
            errors.append(f'invalid max_accel_mps2={self.max_accel_mps2}')
        if len(self.segments) == 0:
            errors.append('trajectory must contain at least 2 waypoints (1 segment)')

        for idx, seg in enumerate(self.segments):
            for label, pt in (('start', seg.start_world_enu), ('end', seg.end_world_enu)):
                if not all(math.isfinite(v) for v in pt):
                    errors.append(f'segment {seg.phase} {label} contains non-finite value: {pt}')
                    continue
                if not self.bounds.contains(pt):
                    errors.append(f'segment {seg.phase} {label} {pt} exceeds Zone-A bounds')
                if not (self.min_altitude_world_m <= pt[2] <= self.max_altitude_world_m):
                    errors.append(
                        f'segment {seg.phase} {label} altitude {pt[2]:.3f}m outside '
                        f'[{self.min_altitude_world_m}, {self.max_altitude_world_m}]'
                    )
            if idx > 0:
                prev_end = np.asarray(self.segments[idx - 1].end_world_enu, dtype=float)
                curr_start = np.asarray(seg.start_world_enu, dtype=float)
                gap_m = float(np.linalg.norm(curr_start - prev_end))
                if gap_m > continuity_tol_m:
                    errors.append(
                        f'trajectory discontinuity between {self.segments[idx - 1].phase} and {seg.phase}: '
                        f'gap={gap_m:.4f}m > {continuity_tol_m:.4f}m'
                    )

        for k, v in self.unapproved_thresholds_cfg.items():
            if v is None:
                unapproved.append(k)

        if unapproved:
            warnings.append(f'unapproved safety thresholds remain null: {", ".join(unapproved)}')

        geom_res = None
        if world_sdf_path is not None and model_sdf_path is not None:
            if not world_sdf_path.is_file() or not model_sdf_path.is_file():
                errors.append('SDF files required for geometry sweep audit do not exist')
            else:
                w = ET.parse(world_sdf_path).getroot().find('world')
                m = ET.parse(model_sdf_path).getroot().find('model')
                geom_res = audit_sdf_geometry(w, m)
                for seg_name, info in geom_res.get('segments', {}).items():
                    if float(info.get('collision_sphere_clearance_lower_bound_m', 0.0)) <= 0.0:
                        errors.append(f'SDF collision envelope violated on segment {seg_name}')

        return TrajectoryValidationReport(
            valid=len(errors) == 0,
            errors=errors,
            warnings=warnings,
            unapproved_thresholds=unapproved,
            geometry_audit=geom_res,
        )
