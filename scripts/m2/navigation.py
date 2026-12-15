"""Planning-only Mode B adapter. Public poses are in camera_init, yaw in radians."""
import hashlib
import json
import math
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from my_mission.layered_global_planner import LayeredGlobalPlanner

HEIGHTS = (1., 1.25, 1.5, 1.75, 2., 2.25)
RADIUS = 0.454  # Rounded up from M0.6.3 IMU-centred sphere.
STEP = 0.03


class Volume:
    def __init__(self, bt, reader=None):
        if reader is None:
            reader = Path(__file__).resolve().parents[2] / "drone_ws/build/m2_tools/read_tree"
            if not reader.is_file():
                raise FileNotFoundError("Run scripts/m2/build_reader.sh in skysentinel-dev")
        meta = json.loads(bt.with_suffix(".json").read_text())
        self.version = hashlib.sha256(bt.read_bytes()).hexdigest()
        if self.version != meta["version"] or meta["frame"] != "camera_init":
            raise ValueError("map integrity or frame mismatch")
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)/"voxels"
            grid = subprocess.check_output([reader, bt, raw], text=True).split()
            self.res = float(grid[6])
            if abs(self.res-meta["resolution"]) > 1e-7:
                raise ValueError("resolution mismatch")
            self.origin = np.array(grid[:3], dtype=int)*self.res
            self.cells = np.fromfile(raw, dtype=np.uint8).reshape(tuple(map(int,grid[3:6]))[::-1])
        self.refresh()

    def refresh(self):
        # A shell represents out-of-map space. EDT is between voxel centres.
        inside = np.pad(self.cells == 1, 1, constant_values=False)
        self.dist = distance_transform_edt(inside)[1:-1,1:-1,1:-1]*self.res
        self.version_id = self.version + ":" + hashlib.sha256(self.cells.tobytes()).hexdigest()[:16]

    def clearance(self, xyz):
        xyz = np.asarray(xyz)
        ijk = np.floor((xyz-self.origin)/self.res).astype(int)
        if np.any(ijk<0) or np.any(ijk>=self.cells.shape[::-1]):
            return -RADIUS
        shift = np.linalg.norm(xyz-(self.origin+(ijk+.5)*self.res))
        return self.dist[tuple(ijk[::-1])] - self.res*math.sqrt(3)/2 - shift - RADIUS

    def segment(self, a, b):
        n = max(1, math.ceil(math.dist(a,b)/STEP))
        # Distance to a closed obstacle is 1-Lipschitz between samples.
        return min(self.clearance(p) for p in np.linspace(a,b,n+1))-math.dist(a,b)/(2*n)

    def layers(self, edge_margin=STEP/2):
        for z in HEIGHTS:
            k = math.floor((z-self.origin[2])/self.res)
            grid = OccupancyGrid()
            grid.header.frame_id = "camera_init"
            grid.info.resolution = self.res
            grid.info.height,grid.info.width = self.cells.shape[1:]
            grid.info.origin.position.x,grid.info.origin.position.y = self.origin[:2]
            grid.info.origin.orientation.w = 1.
            values = np.full(self.cells.shape[1:],-1,dtype=np.int8)
            if 0 <= k < len(self.cells):
                shift = abs(z-self.origin[2]-(k+.5)*self.res)
                # Extra half-edge allowance protects transitions between cells.
                safe = self.dist[k] > RADIUS + self.res*math.sqrt(3)/2 + shift + edge_margin
                values[safe] = 0
                values[self.cells[k]==2] = 100
            grid.data.frombytes(values.tobytes())
            yield grid


class Output:
    def publish(self, msg):
        self.msg = msg


class Planner:
    def __init__(self, volume):
        self.volume = volume
        self.node = LayeredGlobalPlanner()
        # Standalone synchronous use. Candidate paths stay private until checked.
        self.node.global_pub = self.node.layered_pub = Output()
        self.node.robot_radius = self.node.obstacle_margin = 0.  # included by Volume
        self._active = None

    @property
    def active(self):
        if self._active and self._active["map_version"] != self.volume.version_id:
            self._active = None
        return self._active

    @active.setter
    def active(self, result):
        self._active = result

    def plan(self, start, goal, yaw, *, edge_margin=STEP/2):
        self.active = None
        started = time.monotonic()
        vol = self.volume
        result = dict(start=list(start),goal=list(goal),yaw_rad=yaw,map_version=vol.version_id,
                      frame="camera_init",path=[],feasible=False)
        if not all(math.isfinite(v) for v in (*start,*goal,yaw)):
            raise ValueError("non-finite pose")
        if any(not HEIGHTS[0]<=p[2]<=HEIGHTS[-1] or vol.clearance(p)<=0 for p in (start,goal)):
            result["reason"] = "endpoint outside safe volume"
        else:
            for i, grid in enumerate(vol.layers(edge_margin)):
                self.node.map_callback(grid,i)
            odom, target = Odometry(), PoseStamped()
            odom.header.frame_id = target.header.frame_id = "camera_init"
            for p,xyz in ((odom.pose.pose.position,start),(target.pose.position,goal)):
                p.x,p.y,p.z = map(float,xyz)
            self.node.odom_callback(odom)
            self.node.goal_callback(target)
            route = [list(start)]
            for stamped in self.node.layered_pub.msg.poses:
                p = stamped.pose.position
                route.append([p.x,p.y,p.z])
            if len(route)>1:
                route.append(list(goal))
                gaps = [vol.segment(a,b) for a,b in zip(route,route[1:])]
                if min(gaps)>0:
                    result.update(path=route,feasible=True,min_clearance_bound_m=min(gaps),
                                  length_m=sum(math.dist(a,b) for a,b in zip(route,route[1:])),
                                  vertical_travel_m=sum(abs(b[2]-a[2]) for a,b in zip(route,route[1:])))
                    self.active = result
                else:
                    result["reason"] = "swept sphere intersects blocked volume"
            else:
                result["reason"] = "no layered route"
        result["elapsed_s"] = time.monotonic()-started
        return result


class Mission:
    """One active planning result; advance only after explicit replay arrival."""
    def __init__(self, planner, goals):
        self.planner = planner
        self.goals = list(goals)
        self.index = 0
        self.state = "READY"

    def next_path(self, position):
        if self.state in ("CANCELLED","COMPLETE","UNREACHABLE"):
            raise ValueError(self.state)
        xyz,yaw = self.goals[self.index]
        result = self.planner.plan(position,xyz,yaw)
        self.state = "ACTIVE" if result["feasible"] else "UNREACHABLE"
        return result

    def arrived(self, position, yaw):
        result = self.planner.active
        if self.state != "ACTIVE" or not result or result["map_version"] != self.planner.volume.version_id:
            return False
        if math.dist(result["goal"],position)>.02 or abs(math.remainder(yaw-result["yaw_rad"],2*math.pi))>.02:
            return False
        self.index += 1
        self.planner.active = None
        self.state = "COMPLETE" if self.index==len(self.goals) else "READY"
        return True

    def cancel(self):
        self.planner.active = None
        self.state = "CANCELLED"
