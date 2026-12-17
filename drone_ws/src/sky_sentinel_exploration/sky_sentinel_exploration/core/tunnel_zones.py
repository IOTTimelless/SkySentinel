"""SkySentinel utility tunnel zone mapping, frame transforms, and coverage metrics."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple


@dataclass(frozen=True)
class ZoneBounds:
    """Axis-aligned 2D bounds of an industrial tunnel functional zone in world ENU."""

    code: str
    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    @property
    def area_m2(self) -> float:
        return max(0.0, self.x_max - self.x_min) * max(0.0, self.y_max - self.y_min)

    def contains(self, x_world: float, y_world: float) -> bool:
        return self.x_min <= x_world <= self.x_max and self.y_min <= y_world <= self.y_max


# Matches AGENTS.md Section 5 (sky_sentinel_utility_tunnel_world, 40m x 28m x 4.5m).
TUNNEL_ZONES: Tuple[ZoneBounds, ...] = (
    ZoneBounds("A", "takeoff_landing", 1.0, 7.0, 10.0, 18.0),
    ZoneBounds("H", "dynamic_obstacle_zone", 28.0, 32.0, 12.0, 16.0),
    ZoneBounds("B", "main_corridor", 7.0, 33.0, 12.0, 16.0),
    ZoneBounds("C", "valve_zone", 10.0, 18.0, 18.0, 26.0),
    ZoneBounds("D", "instrument_zone", 8.0, 17.0, 3.0, 10.0),
    ZoneBounds("E", "electrical_zone", 23.0, 35.0, 3.0, 10.0),
    ZoneBounds("F", "junction_zone", 17.0, 23.0, 9.0, 19.0),
    ZoneBounds("G", "unknown_branch_zone", 23.0, 39.0, 18.0, 26.0),
)


@dataclass(frozen=True)
class WorldAnchor:
    """Fixed one-shot world <- camera_init transform (ENU translation + yaw)."""

    origin_x: float = 4.0
    origin_y: float = 14.0
    origin_z: float = 0.055
    yaw_rad: float = 0.0

    def camera_init_to_world(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        c = math.cos(self.yaw_rad)
        s = math.sin(self.yaw_rad)
        wx = self.origin_x + c * x - s * y
        wy = self.origin_y + s * x + c * y
        wz = self.origin_z + z
        return (wx, wy, wz)

    def world_to_camera_init(self, wx: float, wy: float, wz: float) -> Tuple[float, float, float]:
        dx = wx - self.origin_x
        dy = wy - self.origin_y
        dz = wz - self.origin_z
        c = math.cos(self.yaw_rad)
        s = math.sin(self.yaw_rad)
        x = c * dx + s * dy
        y = -s * dx + c * dy
        return (x, y, dz)


def classify_tunnel_zones(x_world: float, y_world: float) -> List[str]:
    """Return all tunnel zone codes containing (x_world, y_world), most specific first."""
    return [z.code for z in TUNNEL_ZONES if z.contains(x_world, y_world)]


def primary_tunnel_zone(x_world: float, y_world: float) -> str:
    """Return primary tunnel zone code for (x_world, y_world), or 'OUTSIDE'."""
    matches = classify_tunnel_zones(x_world, y_world)
    return matches[0] if matches else "OUTSIDE"


class ExplorationCoverageTracker:
    """Tracks 2D floor coverage, 3D occupied/explored voxels, and zone coverage."""

    def __init__(
        self,
        cell_size_m: float = 0.5,
        voxel_size_m: float = 0.25,
        box_min_world: Tuple[float, float, float] = (1.0, 3.0, 0.2),
        box_max_world: Tuple[float, float, float] = (39.0, 26.0, 3.8),
        sensor_footprint_radius_m: float = 3.5,
    ) -> None:
        if cell_size_m <= 0.0 or voxel_size_m <= 0.0:
            raise ValueError("cell_size_m and voxel_size_m must be positive")
        self.cell_size_m = float(cell_size_m)
        self.voxel_size_m = float(voxel_size_m)
        self.box_min_world = tuple(float(v) for v in box_min_world)
        self.box_max_world = tuple(float(v) for v in box_max_world)
        self.sensor_footprint_radius_m = float(sensor_footprint_radius_m)

        self._observed_2d_cells: Set[Tuple[int, int]] = set()
        self._occupied_3d_voxels: Set[Tuple[int, int, int]] = set()
        self._visited_zones: Dict[str, int] = {}
        self._last_pose_world: Optional[Tuple[float, float, float]] = None
        self.path_length_m: float = 0.0

        self._box_cells_2d: Set[Tuple[int, int]] = self._compute_box_cells_2d()
        self._zone_cells_2d: Dict[str, Set[Tuple[int, int]]] = self._compute_zone_cells_2d()

    def _cell_key(self, wx: float, wy: float) -> Tuple[int, int]:
        return (
            int(math.floor(wx / self.cell_size_m)),
            int(math.floor(wy / self.cell_size_m)),
        )

    def _voxel_key(self, wx: float, wy: float, wz: float) -> Tuple[int, int, int]:
        return (
            int(math.floor(wx / self.voxel_size_m)),
            int(math.floor(wy / self.voxel_size_m)),
            int(math.floor(wz / self.voxel_size_m)),
        )

    def _in_box_2d(self, wx: float, wy: float) -> bool:
        return (
            self.box_min_world[0] <= wx <= self.box_max_world[0]
            and self.box_min_world[1] <= wy <= self.box_max_world[1]
        )

    def _in_box_3d(self, wx: float, wy: float, wz: float) -> bool:
        return self._in_box_2d(wx, wy) and (self.box_min_world[2] <= wz <= self.box_max_world[2])

    def _compute_box_cells_2d(self) -> Set[Tuple[int, int]]:
        cells: Set[Tuple[int, int]] = set()
        ix0 = int(math.floor(self.box_min_world[0] / self.cell_size_m))
        ix1 = int(math.floor(self.box_max_world[0] / self.cell_size_m))
        iy0 = int(math.floor(self.box_min_world[1] / self.cell_size_m))
        iy1 = int(math.floor(self.box_max_world[1] / self.cell_size_m))
        for ix in range(ix0, ix1 + 1):
            cx = (ix + 0.5) * self.cell_size_m
            for iy in range(iy0, iy1 + 1):
                cy = (iy + 0.5) * self.cell_size_m
                if self._in_box_2d(cx, cy):
                    cells.add((ix, iy))
        return cells

    def _compute_zone_cells_2d(self) -> Dict[str, Set[Tuple[int, int]]]:
        zone_map: Dict[str, Set[Tuple[int, int]]] = {z.code: set() for z in TUNNEL_ZONES}
        for ix, iy in self._box_cells_2d:
            cx = (ix + 0.5) * self.cell_size_m
            cy = (iy + 0.5) * self.cell_size_m
            for z in TUNNEL_ZONES:
                if z.contains(cx, cy):
                    zone_map[z.code].add((ix, iy))
        return zone_map

    def update_robot_pose(self, wx: float, wy: float, wz: float) -> str:
        """Update robot trajectory length, visited zone, and local free-space footprint."""
        if not all(math.isfinite(v) for v in (wx, wy, wz)):
            return "INVALID"
        if self._last_pose_world is not None:
            dx = wx - self._last_pose_world[0]
            dy = wy - self._last_pose_world[1]
            dz = wz - self._last_pose_world[2]
            step = math.sqrt(dx * dx + dy * dy + dz * dz)
            if step <= 5.0:  # Guard against reset jumps
                self.path_length_m += step
        self._last_pose_world = (wx, wy, wz)

        zone = primary_tunnel_zone(wx, wy)
        for z_code in classify_tunnel_zones(wx, wy):
            self._visited_zones[z_code] = self._visited_zones.get(z_code, 0) + 1

        # Mark cells within the immediate line-of-sight free footprint around the robot.
        rad = min(self.sensor_footprint_radius_m, 1.5)
        steps = int(math.ceil(rad / self.cell_size_m))
        base_ix, base_iy = self._cell_key(wx, wy)
        for dix in range(-steps, steps + 1):
            for diy in range(-steps, steps + 1):
                cell = (base_ix + dix, base_iy + diy)
                if cell not in self._box_cells_2d:
                    continue
                cx = (cell[0] + 0.5) * self.cell_size_m
                cy = (cell[1] + 0.5) * self.cell_size_m
                if math.hypot(cx - wx, cy - wy) <= rad:
                    self._observed_2d_cells.add(cell)
        return zone

    def update_observed_points(
        self,
        points_world: Iterable[Sequence[float]],
        robot_world: Optional[Tuple[float, float, float]] = None,
        max_ray_m: float = 5.0,
    ) -> int:
        """Ingest observed world-frame points (from registered cloud or SDFMap) and trace 2D rays."""
        added = 0
        rx, ry = (robot_world[0], robot_world[1]) if robot_world is not None else (None, None)
        for pt in points_world:
            if len(pt) < 3:
                continue
            wx, wy, wz = float(pt[0]), float(pt[1]), float(pt[2])
            if not (math.isfinite(wx) and math.isfinite(wy) and math.isfinite(wz)):
                continue
            if self._in_box_3d(wx, wy, wz):
                vkey = self._voxel_key(wx, wy, wz)
                if vkey not in self._occupied_3d_voxels:
                    self._occupied_3d_voxels.add(vkey)
                    added += 1
            if self._in_box_2d(wx, wy):
                cell = self._cell_key(wx, wy)
                if cell in self._box_cells_2d:
                    self._observed_2d_cells.add(cell)
            if rx is not None and ry is not None:
                dist = math.hypot(wx - rx, wy - ry)
                if 0.2 <= dist <= max_ray_m:
                    n_steps = max(1, int(dist / self.cell_size_m))
                    for i in range(1, n_steps):
                        alpha = i / float(n_steps)
                        sx = rx + alpha * (wx - rx)
                        sy = ry + alpha * (wy - ry)
                        scell = self._cell_key(sx, sy)
                        if scell in self._box_cells_2d:
                            self._observed_2d_cells.add(scell)
        return added

    def summary(self, elapsed_s: float) -> Dict[str, object]:
        cell_area = self.cell_size_m * self.cell_size_m
        voxel_vol = self.voxel_size_m ** 3
        total_cells = len(self._box_cells_2d)
        covered_cells = len(self._observed_2d_cells)
        covered_area_m2 = covered_cells * cell_area
        total_box_area_m2 = total_cells * cell_area
        coverage_ratio = (covered_cells / total_cells) if total_cells > 0 else 0.0

        zone_coverage: Dict[str, Dict[str, object]] = {}
        for z in TUNNEL_ZONES:
            z_cells = self._zone_cells_2d.get(z.code, set())
            if not z_cells:
                continue
            hit = len(z_cells.intersection(self._observed_2d_cells))
            zone_coverage[z.code] = {
                "name": z.name,
                "covered_area_m2": round(hit * cell_area, 2),
                "box_zone_area_m2": round(len(z_cells) * cell_area, 2),
                "coverage_ratio": round(hit / len(z_cells), 4),
                "robot_samples": self._visited_zones.get(z.code, 0),
            }

        area_per_sec = covered_area_m2 / elapsed_s if elapsed_s > 1e-6 else 0.0
        area_per_meter = covered_area_m2 / self.path_length_m if self.path_length_m > 1e-6 else 0.0

        return {
            "covered_2d_cells": covered_cells,
            "total_box_2d_cells": total_cells,
            "covered_area_m2": round(covered_area_m2, 3),
            "total_box_area_m2": round(total_box_area_m2, 3),
            "coverage_ratio": round(coverage_ratio, 4),
            "occupied_3d_voxels": len(self._occupied_3d_voxels),
            "occupied_volume_m3": round(len(self._occupied_3d_voxels) * voxel_vol, 3),
            "path_length_m": round(self.path_length_m, 3),
            "elapsed_s": round(elapsed_s, 3),
            "efficiency_m2_per_s": round(area_per_sec, 4),
            "efficiency_m2_per_m": round(area_per_meter, 4),
            "visited_zones": sorted(self._visited_zones.keys()),
            "zone_coverage": zone_coverage,
        }
