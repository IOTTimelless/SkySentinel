"""SkySentinel Native Frontier-Based Autonomous Exploration Engine.

Deterministic, loop-free 2.5D frontier exploration built on a world-frame
tri-state occupancy grid (UNKNOWN / FREE / OCCUPIED) with:
  1. Exact multi-source BFS clearance field for collision-free A* planning
  2. Centerline-biased A* + line-of-sight path simplification
  3. 4-layer anti-loop protection:
     - Visited / unresolvable viewpoint spatial blacklist
     - Utility scoring (information gain / distance + heading continuity)
     - Anti-stall / circling watchdog with forced escape to distant frontiers
     - Support for arbitrary custom polygon exploration boundaries
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import heapq
import math
from typing import Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

UNKNOWN: int = -1
FREE: int = 0
OCCUPIED: int = 1


@dataclass(frozen=True)
class ExplorerConfig:
    """Configuration for the native frontier explorer."""

    box_min_world: Tuple[float, float, float] = (1.0, 3.0, 0.2)
    box_max_world: Tuple[float, float, float] = (38.0, 25.0, 3.5)
    resolution_m: float = 0.25
    cruise_z_m: float = 1.85
    obstacle_z_min_m: float = 0.35
    obstacle_z_max_m: float = 2.50
    max_ray_range_m: float = 6.0
    robot_clear_radius_m: float = 0.70
    safe_clearance_m: float = 0.65
    soft_clearance_m: float = 1.25
    min_cluster_cells: int = 6
    viewpoint_min_dist_m: float = 0.60
    viewpoint_max_dist_m: float = 2.00
    blacklist_radius_m: float = 1.80
    blacklist_ttl_s: float = 0.0  # 0.0 = permanent for the exploration run
    goal_reach_tolerance_m: float = 0.85
    goal_timeout_s: float = 45.0
    stall_window_s: float = 30.0
    stall_radius_m: float = 1.20
    stall_min_coverage_gain: float = 0.003
    coverage_target_ratio: float = 0.85
    waypoint_max_spacing_m: float = 3.00
    max_astar_expansions: int = 40000


@dataclass
class FrontierCluster:
    """A connected cluster of FREE cells adjacent to UNKNOWN cells."""

    cluster_id: int
    cells: List[Tuple[int, int]]
    centroid_world: Tuple[float, float]
    size: int


@dataclass
class BlacklistEntry:
    """A world-frame location excluded from future viewpoint selection."""

    x: float
    y: float
    radius_m: float
    timestamp_s: float
    reason: str


@dataclass
class ExplorationPlan:
    """Planned path to the next frontier viewpoint."""

    cluster_id: int
    target_world: Tuple[float, float, float]
    target_yaw_rad: float
    waypoints_world: List[Tuple[float, float, float, float]]
    cluster_size: int
    path_length_m: float
    score: float


def _point_in_polygon(x: float, y: float, polygon: Sequence[Tuple[float, float]]) -> bool:
    """Ray-casting point-in-polygon check."""
    inside = False
    n = len(polygon)
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


class NativeFrontierExplorer:
    """Self-contained tri-state occupancy mapper, frontier finder, and safe A* planner."""

    def __init__(self, config: Optional[ExplorerConfig] = None) -> None:
        self.cfg = config or ExplorerConfig()
        res = float(self.cfg.resolution_m)
        self.res = res
        self.x_min = float(self.cfg.box_min_world[0])
        self.y_min = float(self.cfg.box_min_world[1])
        self.x_max = float(self.cfg.box_max_world[0])
        self.y_max = float(self.cfg.box_max_world[1])

        self.width = max(1, int(math.ceil((self.x_max - self.x_min) / res)))
        self.height = max(1, int(math.ceil((self.y_max - self.y_min) / res)))

        # grid[iy, ix] in {UNKNOWN=-1, FREE=0, OCCUPIED=1}
        self.grid = np.full((self.height, self.width), UNKNOWN, dtype=np.int8)
        self.occ_hits = np.zeros((self.height, self.width), dtype=np.int16)
        self.free_hits = np.zeros((self.height, self.width), dtype=np.int16)
        self.clearance_m = np.full((self.height, self.width), 99.0, dtype=np.float32)
        self._clearance_dirty = True

        # Optional polygon mask restricting valid exploration area
        self.polygon_world: Optional[List[Tuple[float, float]]] = None
        self.in_bounds_mask = np.ones((self.height, self.width), dtype=bool)
        self.total_valid_cells = int(self.width * self.height)

        # Anti-loop state
        self.blacklist: List[BlacklistEntry] = []
        self._pose_history: Deque[Tuple[float, float, float, float]] = deque(maxlen=400)
        self.last_heading_rad: Optional[float] = None
        self.last_frontiers: List[FrontierCluster] = []

    def set_polygon_bounds(self, polygon: Optional[Sequence[Tuple[float, float]]]) -> None:
        """Restrict frontier detection to an arbitrary world-frame polygon (>= 3 vertices)."""
        if not polygon or len(polygon) < 3:
            self.polygon_world = None
            self.in_bounds_mask = np.ones((self.height, self.width), dtype=bool)
            self.total_valid_cells = int(self.width * self.height)
            return

        pts = [(float(p[0]), float(p[1])) for p in polygon]
        self.polygon_world = pts
        mask = np.zeros((self.height, self.width), dtype=bool)
        for iy in range(self.height):
            wy = self.y_min + (iy + 0.5) * self.res
            for ix in range(self.width):
                wx = self.x_min + (ix + 0.5) * self.res
                if _point_in_polygon(wx, wy, pts):
                    mask[iy, ix] = True
        if int(mask.sum()) >= 4:
            self.in_bounds_mask = mask
            self.total_valid_cells = int(mask.sum())
        else:
            self.polygon_world = None
            self.in_bounds_mask = np.ones((self.height, self.width), dtype=bool)
            self.total_valid_cells = int(self.width * self.height)

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        ix = int(math.floor((wx - self.x_min) / self.res))
        iy = int(math.floor((wy - self.y_min) / self.res))
        return ix, iy

    def grid_to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        return (
            self.x_min + (ix + 0.5) * self.res,
            self.y_min + (iy + 0.5) * self.res,
        )

    def in_grid(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.width and 0 <= iy < self.height

    def mark_robot_free(self, wx: float, wy: float) -> None:
        """Ensure cells immediately around the airborne vehicle are marked FREE."""
        cx, cy = self.world_to_grid(wx, wy)
        r_cells = max(1, int(math.ceil(self.cfg.robot_clear_radius_m / self.res)))
        r2 = (self.cfg.robot_clear_radius_m / self.res) ** 2
        for dy in range(-r_cells, r_cells + 1):
            iy = cy + dy
            if not (0 <= iy < self.height):
                continue
            for dx in range(-r_cells, r_cells + 1):
                ix = cx + dx
                if not (0 <= ix < self.width):
                    continue
                if dx * dx + dy * dy <= r2:
                    if self.grid[iy, ix] != OCCUPIED or self.occ_hits[iy, ix] < 3:
                        self.grid[iy, ix] = FREE
                        self.free_hits[iy, ix] = min(100, self.free_hits[iy, ix] + 1)

    def update_scan(
        self,
        robot_world_xyz: Tuple[float, float, float],
        points_world_xyz: Sequence[Tuple[float, float, float]],
    ) -> None:
        """Integrate a world-frame LiDAR scan into the tri-state 2.5D occupancy grid."""
        rx, ry, _rz = robot_world_xyz
        self.mark_robot_free(rx, ry)

        if not points_world_xyz:
            return

        pts = np.asarray(points_world_xyz, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] < 3 or pts.shape[0] == 0:
            return

        # Filter finite points within max_ray_range_m
        dx = pts[:, 0] - rx
        dy = pts[:, 1] - ry
        dist_xy = np.hypot(dx, dy)
        valid = np.isfinite(pts[:, 0]) & np.isfinite(pts[:, 1]) & np.isfinite(pts[:, 2]) & (dist_xy > 0.25)
        if not np.any(valid):
            return

        pts = pts[valid]
        dx = dx[valid]
        dy = dy[valid]
        dist_xy = dist_xy[valid]
        pz = pts[:, 2]

        # Downsample dense scans evenly to keep real-time CPU load tiny (< 5 ms)
        if pts.shape[0] > 900:
            stride = max(1, pts.shape[0] // 900)
            pts = pts[::stride]
            dx = dx[::stride]
            dy = dy[::stride]
            dist_xy = dist_xy[::stride]
            pz = pz[::stride]

        # 1. Mark obstacle band endpoints as OCCUPIED
        max_r = float(self.cfg.max_ray_range_m)
        is_obs = (pz >= self.cfg.obstacle_z_min_m) & (pz <= self.cfg.obstacle_z_max_m) & (dist_xy <= max_r)
        obs_pts = pts[is_obs]
        occ_changed = False
        if obs_pts.shape[0] > 0:
            ox = np.floor((obs_pts[:, 0] - self.x_min) / self.res).astype(np.int32)
            oy = np.floor((obs_pts[:, 1] - self.y_min) / self.res).astype(np.int32)
            in_b = (ox >= 0) & (ox < self.width) & (oy >= 0) & (oy < self.height)
            ox = ox[in_b]
            oy = oy[in_b]
            if ox.size > 0:
                np.add.at(self.occ_hits, (oy, ox), 1)
                newly_occ = self.occ_hits[oy, ox] >= 2
                if np.any(newly_occ):
                    self.grid[oy[newly_occ], ox[newly_occ]] = OCCUPIED
                    occ_changed = True

        # 2. Vectorized ray-clearing from robot to each endpoint (stop 1 cell before obstacle)
        # Group by quantized ray angle (2 deg bins = 180 rays) for blazing fast & clean clearing
        angles = np.arctan2(dy, dx)
        bins = np.floor((angles + math.pi) / (2.0 * math.pi) * 180.0).astype(np.int32) % 180

        # For each angular bin: shortest obstacle distance limits free-space clearing
        bin_obs_min = np.full(180, max_r, dtype=np.float32)
        bin_any_max = np.zeros(180, dtype=np.float32)

        np.maximum.at(bin_any_max, bins, np.minimum(dist_xy, max_r))
        if np.any(is_obs):
            np.minimum.at(bin_obs_min, bins[is_obs], dist_xy[is_obs])

        step_m = self.res * 0.75
        for b in range(180):
            clear_dist = min(float(bin_any_max[b]), float(bin_obs_min[b]) - self.res * 1.1)
            if clear_dist <= 0.35:
                continue
            ang = (b + 0.5) * (2.0 * math.pi / 180.0) - math.pi
            ca = math.cos(ang)
            sa = math.sin(ang)
            n_steps = int(clear_dist / step_m)
            for s in range(1, n_steps + 1):
                d = s * step_m
                ix = int(math.floor((rx + ca * d - self.x_min) / self.res))
                iy = int(math.floor((ry + sa * d - self.y_min) / self.res))
                if not (0 <= ix < self.width and 0 <= iy < self.height):
                    break
                if self.grid[iy, ix] == OCCUPIED:
                    break
                if self.grid[iy, ix] == UNKNOWN:
                    self.grid[iy, ix] = FREE
                self.free_hits[iy, ix] = min(100, self.free_hits[iy, ix] + 1)

        if occ_changed:
            self._clearance_dirty = True

    def _update_clearance(self) -> None:
        """Compute exact Euclidean-approximated obstacle clearance via multi-source BFS."""
        if not self._clearance_dirty:
            return
        occ_y, occ_x = np.where(self.grid == OCCUPIED)
        if occ_x.size == 0:
            self.clearance_m.fill(99.0)
            self._clearance_dirty = False
            return

        dist = np.full((self.height, self.width), np.inf, dtype=np.float32)
        q: Deque[Tuple[int, int]] = deque()
        for oy, ox in zip(occ_y.tolist(), occ_x.tolist()):
            dist[oy, ox] = 0.0
            q.append((ox, oy))

        # Limit BFS propagation to soft_clearance_m + 1.0 m for speed
        max_dist = self.cfg.soft_clearance_m + 1.0
        res = self.res
        diag = res * 1.41421356
        neighbors = (
            (-1, 0, res), (1, 0, res), (0, -1, res), (0, 1, res),
            (-1, -1, diag), (1, -1, diag), (-1, 1, diag), (1, 1, diag),
        )
        while q:
            cx, cy = q.popleft()
            cd = float(dist[cy, cx])
            if cd >= max_dist:
                continue
            for dx, dy, step in neighbors:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    nd = cd + step
                    if nd < dist[ny, nx]:
                        dist[ny, nx] = nd
                        q.append((nx, ny))

        dist[np.isinf(dist)] = max_dist + 1.0
        self.clearance_m = dist
        self._clearance_dirty = False

    def add_blacklist(self, wx: float, wy: float, timestamp_s: float, reason: str, radius_m: Optional[float] = None) -> None:
        """Blacklist a world-frame position so the explorer never loops on it."""
        r = float(radius_m if radius_m is not None else self.cfg.blacklist_radius_m)
        for entry in self.blacklist:
            if math.hypot(entry.x - wx, entry.y - wy) < 0.5 and entry.radius_m >= r:
                entry.timestamp_s = timestamp_s
                entry.reason = reason
                return
        self.blacklist.append(BlacklistEntry(x=float(wx), y=float(wy), radius_m=r, timestamp_s=float(timestamp_s), reason=reason))

    def is_blacklisted(self, wx: float, wy: float, now_s: float) -> bool:
        ttl = self.cfg.blacklist_ttl_s
        for entry in self.blacklist:
            if ttl > 0.0 and (now_s - entry.timestamp_s) > ttl:
                continue
            if math.hypot(wx - entry.x, wy - entry.y) <= entry.radius_m:
                return True
        return False

    def record_progress(self, timestamp_s: float, robot_world_xyz: Tuple[float, float, float]) -> bool:
        """Record pose & coverage; return True if anti-loop stall watchdog triggers."""
        cov = self.coverage_ratio()
        self._pose_history.append((timestamp_s, robot_world_xyz[0], robot_world_xyz[1], cov))
        if len(self._pose_history) < 10:
            return False

        # Find earliest sample inside stall_window_s
        window = self.cfg.stall_window_s
        oldest = None
        for sample in self._pose_history:
            if timestamp_s - sample[0] <= window:
                oldest = sample
                break
        if oldest is None or (timestamp_s - oldest[0]) < window * 0.85:
            return False

        xs = [s[1] for s in self._pose_history if s[0] >= oldest[0]]
        ys = [s[2] for s in self._pose_history if s[0] >= oldest[0]]
        cx = sum(xs) / len(xs)
        cy = sum(ys) / len(ys)
        max_r = max(math.hypot(x - cx, y - cy) for x, y in zip(xs, ys))
        net_disp = math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
        cov_gain = cov - oldest[3]

        if (
            max_r <= self.cfg.stall_radius_m
            and net_disp <= self.cfg.stall_radius_m * 0.85
            and cov_gain < self.cfg.stall_min_coverage_gain
        ):
            # Trigger anti-loop escape: blacklist area around current circling center
            self.add_blacklist(cx, cy, timestamp_s, reason="anti_loop_stall_escape", radius_m=2.5)
            self._pose_history.clear()
            return True
        return False

    def is_area_explored(self, wx: float, wy: float, radius_m: float = 1.5) -> bool:
        """Return True if the neighborhood around (wx, wy) no longer has meaningful UNKNOWN cells."""
        cx, cy = self.world_to_grid(wx, wy)
        r_cells = max(1, int(math.ceil(radius_m / self.res)))
        unk = 0
        for dy in range(-r_cells, r_cells + 1):
            iy = cy + dy
            if not (0 <= iy < self.height):
                continue
            for dx in range(-r_cells, r_cells + 1):
                ix = cx + dx
                if not (0 <= ix < self.width):
                    continue
                if dx * dx + dy * dy <= r_cells * r_cells and self.in_bounds_mask[iy, ix]:
                    if self.grid[iy, ix] == UNKNOWN:
                        unk += 1
                        if unk >= self.cfg.min_cluster_cells:
                            return False
        return True

    def coverage_ratio(self) -> float:
        known = int(np.sum((self.grid != UNKNOWN) & self.in_bounds_mask))
        return float(known) / float(max(1, self.total_valid_cells))

    def coverage_stats(self) -> Dict[str, float]:
        known = int(np.sum((self.grid != UNKNOWN) & self.in_bounds_mask))
        free = int(np.sum((self.grid == FREE) & self.in_bounds_mask))
        occ = int(np.sum((self.grid == OCCUPIED) & self.in_bounds_mask))
        unknown = max(0, self.total_valid_cells - known)
        cell_area = self.res * self.res
        return {
            "coverage_ratio": round(float(known) / float(max(1, self.total_valid_cells)), 4),
            "covered_area_m2": round(known * cell_area, 2),
            "total_area_m2": round(self.total_valid_cells * cell_area, 2),
            "free_cells": free,
            "occupied_cells": occ,
            "unknown_cells": unknown,
        }

    def find_frontiers(self) -> List[FrontierCluster]:
        """Detect FREE cells bordering UNKNOWN cells within bounds and cluster them."""
        g = self.grid
        is_free = (g == FREE) & self.in_bounds_mask
        is_unk = g == UNKNOWN

        # 4-connected adjacency to UNKNOWN
        adj_unk = np.zeros_like(is_free)
        adj_unk[1:, :] |= is_unk[:-1, :]
        adj_unk[:-1, :] |= is_unk[1:, :]
        adj_unk[:, 1:] |= is_unk[:, :-1]
        adj_unk[:, :-1] |= is_unk[:, 1:]

        frontier_mask = is_free & adj_unk
        fy, fx = np.where(frontier_mask)
        if fx.size == 0:
            self.last_frontiers = []
            return []

        visited = np.zeros_like(frontier_mask)
        clusters: List[FrontierCluster] = []
        cid = 0
        for sy, sx in zip(fy.tolist(), fx.tolist()):
            if visited[sy, sx]:
                continue
            q: Deque[Tuple[int, int]] = deque([(sx, sy)])
            visited[sy, sx] = True
            cells: List[Tuple[int, int]] = []
            while q:
                cx, cy = q.popleft()
                cells.append((cx, cy))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        if dx == 0 and dy == 0:
                            continue
                        nx, ny = cx + dx, cy + dy
                        if 0 <= nx < self.width and 0 <= ny < self.height and frontier_mask[ny, nx] and not visited[ny, nx]:
                            visited[ny, nx] = True
                            q.append((nx, ny))
            if len(cells) >= self.cfg.min_cluster_cells:
                mx = sum(c[0] for c in cells) / len(cells)
                my = sum(c[1] for c in cells) / len(cells)
                wx = self.x_min + (mx + 0.5) * self.res
                wy = self.y_min + (my + 0.5) * self.res
                clusters.append(FrontierCluster(cluster_id=cid, cells=cells, centroid_world=(wx, wy), size=len(cells)))
                cid += 1

        clusters.sort(key=lambda c: c.size, reverse=True)
        self.last_frontiers = clusters
        return clusters

    def _find_safe_viewpoint(
        self,
        cluster: FrontierCluster,
        now_s: float,
        min_clearance: float,
    ) -> Optional[Tuple[int, int]]:
        """Select the safest non-blacklisted FREE viewpoint observing the frontier cluster."""
        cx_w, cy_w = cluster.centroid_world
        cx, cy = self.world_to_grid(cx_w, cy_w)
        r_max = int(math.ceil(self.cfg.viewpoint_max_dist_m / self.res))
        r_min = int(math.floor(self.cfg.viewpoint_min_dist_m / self.res))

        best_cell: Optional[Tuple[int, int]] = None
        best_score = -1e9

        # Search around cluster centroid + sampled frontier cells for best safe viewpoint
        anchors = [(cx, cy)]
        if len(cluster.cells) > 8:
            anchors.append(cluster.cells[0])
            anchors.append(cluster.cells[len(cluster.cells) // 2])
            anchors.append(cluster.cells[-1])

        checked = set()
        for ax, ay in anchors:
            for dy in range(-r_max, r_max + 1, 2):
                iy = ay + dy
                if not (0 <= iy < self.height):
                    continue
                for dx in range(-r_max, r_max + 1, 2):
                    ix = ax + dx
                    if not (0 <= ix < self.width) or (ix, iy) in checked:
                        continue
                    checked.add((ix, iy))
                    if self.grid[iy, ix] != FREE or not self.in_bounds_mask[iy, ix]:
                        continue
                    clr = float(self.clearance_m[iy, ix])
                    if clr < min_clearance:
                        continue
                    d_cells = math.hypot(ix - ax, iy - ay)
                    if d_cells < r_min or d_cells > r_max:
                        continue
                    wx, wy = self.grid_to_world(ix, iy)
                    if self.is_blacklisted(wx, wy, now_s):
                        continue
                    # Prefer high clearance and ~1.2m standoff from frontier
                    ideal_dist = 1.2 / self.res
                    score = min(clr, 1.5) * 2.0 - abs(d_cells - ideal_dist) * 0.25
                    if score > best_score:
                        best_score = score
                        best_cell = (ix, iy)
        return best_cell

    def _nearest_safe_cell(self, sx: int, sy: int, min_clearance: float) -> Optional[Tuple[int, int]]:
        """If robot is currently slightly inside inflation zone, snap start to nearest safe FREE cell."""
        if self.in_grid(sx, sy) and self.grid[sy, sx] == FREE and self.clearance_m[sy, sx] >= min_clearance:
            return (sx, sy)
        best: Optional[Tuple[int, int]] = None
        best_d = 1e9
        for r in range(1, 8):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    nx, ny = sx + dx, sy + dy
                    if self.in_grid(nx, ny) and self.grid[ny, nx] == FREE and self.clearance_m[ny, nx] >= min_clearance:
                        d = math.hypot(dx, dy)
                        if d < best_d:
                            best_d = d
                            best = (nx, ny)
            if best is not None:
                return best
        return None

    def _astar(
        self,
        start: Tuple[int, int],
        goal: Tuple[int, int],
        min_clearance: float,
    ) -> Optional[List[Tuple[int, int]]]:
        """Centerline-biased 8-connected A* on safe FREE cells."""
        if start == goal:
            return [start]

        g_score: Dict[Tuple[int, int], float] = {start: 0.0}
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        pq: List[Tuple[float, int, Tuple[int, int]]] = []
        counter = 0
        h0 = math.hypot(goal[0] - start[0], goal[1] - start[1]) * self.res
        heapq.heappush(pq, (h0, counter, start))

        res = self.res
        diag = res * 1.41421356
        soft_c = self.cfg.soft_clearance_m
        neighbors = (
            (-1, 0, res), (1, 0, res), (0, -1, res), (0, 1, res),
            (-1, -1, diag), (1, -1, diag), (-1, 1, diag), (1, 1, diag),
        )
        closed = set()
        expansions = 0

        while pq and expansions < self.cfg.max_astar_expansions:
            _, _, cur = heapq.heappop(pq)
            if cur in closed:
                continue
            closed.add(cur)
            expansions += 1

            if cur == goal:
                path = [cur]
                while cur in came_from:
                    cur = came_from[cur]
                    path.append(cur)
                path.reverse()
                return path

            cx, cy = cur
            cg = g_score[cur]
            for dx, dy, step in neighbors:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < self.width and 0 <= ny < self.height):
                    continue
                if (nx, ny) in closed:
                    continue
                if self.grid[ny, nx] != FREE:
                    continue
                clr = float(self.clearance_m[ny, nx])
                if clr < min_clearance:
                    continue
                # Prevent diagonal corner cutting across tight obstacles
                if dx != 0 and dy != 0:
                    if self.grid[cy, nx] != FREE or self.grid[ny, cx] != FREE:
                        continue
                # Soft repulsion from walls to hug corridor centerlines
                wall_penalty = 0.0
                if clr < soft_c:
                    wall_penalty = 0.65 * ((soft_c - clr) / max(soft_c - min_clearance, 0.10)) ** 2 * step
                ng = cg + step + wall_penalty
                nxt = (nx, ny)
                if ng < g_score.get(nxt, 1e18):
                    g_score[nxt] = ng
                    came_from[nxt] = cur
                    h = math.hypot(goal[0] - nx, goal[1] - ny) * res
                    counter += 1
                    heapq.heappush(pq, (ng + h, counter, nxt))
        return None

    def _line_is_safe(self, a: Tuple[int, int], b: Tuple[int, int], min_clearance: float) -> bool:
        """Check whether straight grid segment between a and b stays strictly inside safe FREE space."""
        x0, y0 = a
        x1, y1 = b
        steps = max(abs(x1 - x0), abs(y1 - y0)) * 2
        if steps == 0:
            return True
        for i in range(1, steps + 1):
            t = i / float(steps)
            ix = int(round(x0 + (x1 - x0) * t))
            iy = int(round(y0 + (y1 - y0) * t))
            if not self.in_grid(ix, iy) or self.grid[iy, ix] != FREE or self.clearance_m[iy, ix] < min_clearance:
                return False
        return True

    def _simplify_path(
        self,
        grid_path: List[Tuple[int, int]],
        min_clearance: float,
        target_look_world: Tuple[float, float],
    ) -> Tuple[List[Tuple[float, float, float, float]], float]:
        """Line-of-sight pruning + max-spacing resampling + smooth yaw alignment."""
        if not grid_path:
            return [], 0.0

        # Greedy LOS pruning
        pruned: List[Tuple[int, int]] = [grid_path[0]]
        i = 0
        n = len(grid_path)
        while i < n - 1:
            j = n - 1
            while j > i + 1 and not self._line_is_safe(grid_path[i], grid_path[j], min_clearance):
                j -= 1
            pruned.append(grid_path[j])
            i = j

        # Convert to world and resample long segments to waypoint_max_spacing_m
        world_xy: List[Tuple[float, float]] = [self.grid_to_world(ix, iy) for ix, iy in pruned]
        dense_xy: List[Tuple[float, float]] = [world_xy[0]]
        max_sp = max(0.5, self.cfg.waypoint_max_spacing_m)
        total_len = 0.0
        for k in range(1, len(world_xy)):
            x0, y0 = world_xy[k - 1]
            x1, y1 = world_xy[k]
            seg = math.hypot(x1 - x0, y1 - y0)
            total_len += seg
            if seg > max_sp:
                subs = int(math.ceil(seg / max_sp))
                for s in range(1, subs + 1):
                    t = s / float(subs)
                    dense_xy.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
            elif seg > 0.15 or k == len(world_xy) - 1:
                dense_xy.append((x1, y1))

        # Drop the very first waypoint if it's essentially the robot's current cell and there are more points
        if len(dense_xy) > 1:
            dense_xy = dense_xy[1:]

        z = float(self.cfg.cruise_z_m)
        waypoints: List[Tuple[float, float, float, float]] = []
        for idx, (wx, wy) in enumerate(dense_xy):
            if idx < len(dense_xy) - 1:
                nx, ny = dense_xy[idx + 1]
                yaw = math.atan2(ny - wy, nx - wx)
            else:
                yaw = math.atan2(target_look_world[1] - wy, target_look_world[0] - wx)
            waypoints.append((float(wx), float(wy), z, float(yaw)))
        return waypoints, float(total_len)

    def select_next_goal(
        self,
        robot_world_xyz: Tuple[float, float, float],
        now_s: float,
    ) -> Optional[ExplorationPlan]:
        """Find all frontiers, score reachable safe viewpoints, and return the best A* plan."""
        self._update_clearance()
        clusters = self.find_frontiers()
        if not clusters:
            return None

        rx, ry, _ = robot_world_xyz
        sx, sy = self.world_to_grid(rx, ry)

        # Try strict clearance first; fallback slightly if robot is in a tight doorway
        min_clr = self.cfg.safe_clearance_m
        start_cell = self._nearest_safe_cell(sx, sy, min_clr)
        if start_cell is None:
            min_clr = max(0.45, self.cfg.safe_clearance_m - 0.15)
            start_cell = self._nearest_safe_cell(sx, sy, min_clr)
        if start_cell is None:
            return None

        # Pre-filter candidate clusters by blacklist & rough Euclidean priority (evaluate top 12)
        candidates: List[Tuple[float, FrontierCluster, Tuple[int, int]]] = []
        for c in clusters:
            if self.is_blacklisted(c.centroid_world[0], c.centroid_world[1], now_s):
                continue
            vp = self._find_safe_viewpoint(c, now_s, min_clr)
            if vp is None:
                continue
            vx, vy = self.grid_to_world(vp[0], vp[1])
            euclid = math.hypot(vx - rx, vy - ry)
            if euclid < 0.35:
                # Already standing right on top of this viewpoint; skip to prevent micro-loops
                continue
            approx_score = (c.size ** 0.8) / (euclid + 2.0)
            candidates.append((approx_score, c, vp))

        if not candidates:
            return None

        candidates.sort(key=lambda item: item[0], reverse=True)
        best_plan: Optional[ExplorationPlan] = None
        for _approx, cluster, vp in candidates[:10]:
            grid_path = self._astar(start_cell, vp, min_clr)
            if not grid_path:
                continue
            waypoints, path_len = self._simplify_path(grid_path, min_clr, cluster.centroid_world)
            if not waypoints or path_len < 0.25:
                continue

            # Utility score: reward large unknown frontiers, penalize long detours, reward heading continuity
            vx, vy = waypoints[-1][0], waypoints[-1][1]
            heading = math.atan2(vy - ry, vx - rx)
            heading_bonus = 1.0
            if self.last_heading_rad is not None:
                d_ang = abs(math.atan2(math.sin(heading - self.last_heading_rad), math.cos(heading - self.last_heading_rad)))
                heading_bonus = 1.15 - 0.25 * (d_ang / math.pi)
            score = ((cluster.size ** 0.85) / (path_len + 2.0)) * heading_bonus

            if best_plan is None or score > best_plan.score:
                best_plan = ExplorationPlan(
                    cluster_id=cluster.cluster_id,
                    target_world=(vx, vy, float(self.cfg.cruise_z_m)),
                    target_yaw_rad=waypoints[-1][3],
                    waypoints_world=waypoints,
                    cluster_size=cluster.size,
                    path_length_m=path_len,
                    score=score,
                )

        if best_plan is not None:
            self.last_heading_rad = math.atan2(best_plan.target_world[1] - ry, best_plan.target_world[0] - rx)
        return best_plan

    def path_remains_safe(self, waypoints_world: Sequence[Tuple[float, float, float, float]]) -> bool:
        """Verify an in-flight path has not become blocked by newly observed obstacles."""
        self._update_clearance()
        min_clr = max(0.45, self.cfg.safe_clearance_m - 0.15)
        for wx, wy, _, _ in waypoints_world:
            ix, iy = self.world_to_grid(wx, wy)
            if not self.in_grid(ix, iy):
                return False
            if self.grid[iy, ix] == OCCUPIED or self.clearance_m[iy, ix] < min_clr:
                return False
        return True
