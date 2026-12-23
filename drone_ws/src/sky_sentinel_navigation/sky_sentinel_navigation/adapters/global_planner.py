"""3D layered global planner adapter reusing Underlay my_mission.layered_global_planner.

Public poses are expressed in camera_init frame; yaw is in radians.
All candidate paths are certified against sky_sentinel_mapping.Volume swept-sphere clearance
before becoming active.
"""
from __future__ import annotations

import math
import time

from geometry_msgs.msg import PoseStamped
from my_mission.layered_global_planner import LayeredGlobalPlanner
from nav_msgs.msg import Odometry

from sky_sentinel_mapping.core.volume import HEIGHTS, STEP, Volume
from sky_sentinel_mapping.ros_interface.occupancy_grid_adapter import layers_to_occupancy_grids


class Output:
    """Private capture sink for synchronous adapter invocation of Underlay planners."""

    def __init__(self):
        self.msg = None

    def publish(self, msg):
        self.msg = msg


class LayeredPlannerAdapter:
    """Adapter around Underlay LayeredGlobalPlanner with Volume swept-sphere certification."""

    def __init__(self, volume: Volume):
        self.volume = volume
        self.node = LayeredGlobalPlanner()
        # Keep candidate paths private until certified against swept-sphere clearance.
        self.node.global_pub = self.node.layered_pub = Output()
        self.node.robot_radius = self.node.obstacle_margin = 0.0  # Already enforced by Volume EDT
        self._active = None

    def close(self) -> None:
        """Destroy the underlying ROS 2 planner node cleanly."""
        if getattr(self, 'node', None) is not None:
            try:
                self.node.destroy_node()
            except Exception:
                pass
            self.node = None

    @property
    def active(self):
        if self._active and self._active["map_version"] != self.volume.version_id:
            self._active = None
        return self._active

    @active.setter
    def active(self, result):
        self._active = result

    def diagnose_point(self, pt) -> dict:
        """Inspect a camera_init point against the active Volume without mutating state."""
        vol = self.volume
        z_min, z_max = float(HEIGHTS[0]), float(HEIGHTS[-1])
        x, y, z = float(pt[0]), float(pt[1]), float(pt[2])
        if not (z_min <= z <= z_max):
            return {
                "ok": False,
                "reason_code": "altitude_out_of_range",
                "clearance_m": float(vol.clearance(pt)),
                "cell_state": "out_of_range",
                "valid_z_range_cam": [z_min, z_max],
            }
        ijk = [int(math.floor((c - o) / vol.res)) for c, o in zip((x, y, z), vol.origin)]
        nz, ny, nx = vol.cells.shape
        if not (0 <= ijk[0] < nx and 0 <= ijk[1] < ny and 0 <= ijk[2] < nz):
            return {
                "ok": False,
                "reason_code": "out_of_bounds",
                "clearance_m": float(vol.clearance(pt)),
                "cell_state": "out_of_bounds",
                "valid_z_range_cam": [z_min, z_max],
            }
        raw_cell = int(vol.cells[ijk[2], ijk[1], ijk[0]])
        cell_name = {0: "unknown", 1: "free", 2: "occupied"}.get(raw_cell, "unknown")
        clr = float(vol.clearance(pt))
        if raw_cell == 0:
            return {
                "ok": False,
                "reason_code": "in_unknown",
                "clearance_m": clr,
                "cell_state": cell_name,
                "valid_z_range_cam": [z_min, z_max],
            }
        if raw_cell == 2:
            return {
                "ok": False,
                "reason_code": "in_occupied",
                "clearance_m": clr,
                "cell_state": cell_name,
                "valid_z_range_cam": [z_min, z_max],
            }
        if clr <= 0.0:
            return {
                "ok": False,
                "reason_code": "insufficient_clearance",
                "clearance_m": clr,
                "cell_state": cell_name,
                "valid_z_range_cam": [z_min, z_max],
            }
        return {
            "ok": True,
            "reason_code": "ok",
            "clearance_m": clr,
            "cell_state": cell_name,
            "valid_z_range_cam": [z_min, z_max],
        }

    def plan(self, start, goal, yaw: float, *, edge_margin: float = STEP / 2) -> dict:
        self.active = None
        started = time.monotonic()
        vol = self.volume
        result = dict(
            start=list(start),
            goal=list(goal),
            yaw_rad=float(yaw),
            map_version=vol.version_id,
            frame="camera_init",
            path=[],
            feasible=False,
        )
        if not all(math.isfinite(v) for v in (*start, *goal, yaw)):
            raise ValueError("non-finite pose")
        start_diag = self.diagnose_point(start)
        goal_diag = self.diagnose_point(goal)
        if not start_diag["ok"] or not goal_diag["ok"]:
            which, diag = ("goal", goal_diag) if not goal_diag["ok"] else ("start", start_diag)
            result["reason"] = "endpoint outside safe volume"
            result["reason_code"] = f"{which}_{diag['reason_code']}"
            result["detail"] = (
                f"{which}:{diag['reason_code']} clearance={diag['clearance_m']:.2f}m"
            )
            result["point_diagnostics"] = {"start": start_diag, "goal": goal_diag}
        else:
            for i, grid in enumerate(layers_to_occupancy_grids(vol, edge_margin)):
                self.node.map_callback(grid, i)
            odom, target = Odometry(), PoseStamped()
            odom.header.frame_id = target.header.frame_id = "camera_init"
            for p, xyz in ((odom.pose.pose.position, start), (target.pose.position, goal)):
                p.x, p.y, p.z = map(float, xyz)
            self.node.odom_callback(odom)
            self.node.goal_callback(target)
            route = [list(start)]
            if self.node.layered_pub.msg is not None:
                for stamped in self.node.layered_pub.msg.poses:
                    p = stamped.pose.position
                    route.append([p.x, p.y, p.z])
            if len(route) > 1:
                route.append(list(goal))
                gaps = [vol.segment(a, b) for a, b in zip(route, route[1:])]
                if min(gaps) > 0:
                    result.update(
                        path=route,
                        feasible=True,
                        min_clearance_bound_m=min(gaps),
                        length_m=sum(math.dist(a, b) for a, b in zip(route, route[1:])),
                        vertical_travel_m=sum(abs(b[2] - a[2]) for a, b in zip(route, route[1:])),
                    )
                    self.active = result
                else:
                    result["reason"] = "swept sphere intersects blocked volume"
            else:
                result["reason"] = "no layered route"
        result["elapsed_s"] = time.monotonic() - started
        return result


class WaypointQueue:
    """Sequential multi-goal planner state; advances only after explicit arrival confirmation."""

    def __init__(self, planner: LayeredPlannerAdapter, goals):
        self.planner = planner
        self.goals = list(goals)
        self.index = 0
        self.state = "READY"

    def next_path(self, position) -> dict:
        if self.state in ("CANCELLED", "COMPLETE", "UNREACHABLE"):
            raise ValueError(self.state)
        xyz, yaw = self.goals[self.index]
        result = self.planner.plan(position, xyz, yaw)
        self.state = "ACTIVE" if result["feasible"] else "UNREACHABLE"
        return result

    def arrived(self, position, yaw: float) -> bool:
        result = self.planner.active
        if self.state != "ACTIVE" or not result or result["map_version"] != self.planner.volume.version_id:
            return False
        if (
            math.dist(result["goal"], position) > 0.02
            or abs(math.remainder(yaw - result["yaw_rad"], 2 * math.pi)) > 0.02
        ):
            return False
        self.index += 1
        self.planner.active = None
        self.state = "COMPLETE" if self.index == len(self.goals) else "READY"
        return True

    def cancel(self) -> None:
        self.planner.active = None
        self.state = "CANCELLED"


# Backwards-compatible aliases
Planner = LayeredPlannerAdapter
Mission = WaypointQueue
