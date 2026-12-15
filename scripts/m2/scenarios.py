"""Run Mode B scenarios on a captured industrial map, without an execution bridge."""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path as RosPath
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header, Bool
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from my_mission.local_cost_volume_apf import LocalCostVolumeAPF
from my_mission.global_replan_manager import GlobalReplanManager
from navigation import Volume, Planner, Mission, Output


def odometry(point):
    msg = Odometry()
    msg.header.frame_id = "camera_init"
    msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z = map(float,point)
    return msg


def local_trial(vol, old, points=None, *, measured_cloud=None):
    apf = LocalCostVolumeAPF()
    apf.vel_pub = Output()
    apf.valid_pub = Output()
    apf.replan_pub = Output()
    path = RosPath()
    path.header.frame_id = "camera_init"
    for point in old["path"]:
        p = PoseStamped()
        p.pose = odometry(point).pose.pose
        path.poses.append(p)
    apf.path_cb(path)
    # Offline fixtures supply points; Gazebo trials pass a real registered ROS frame.
    cloud = measured_cloud if measured_cloud is not None else create_cloud_xyz32(Header(frame_id="camera_init"),points)
    trajectory = [old["start"]]
    try:
        for _ in range(120):
            p = trajectory[-1]
            apf.odom_cb(odometry(p))
            apf.cloud_cb(cloud)
            apf.update()
            vel = apf.vel_pub.msg.twist.linear
            q = (np.array(p)+.1*np.array([vel.x,vel.y,vel.z])).tolist()
            if not apf.valid_pub.msg.data or vol.segment(p,q)<=0:
                return trajectory,"BLOCKED_STEP"
            trajectory.append(q)
            if math.dist(q,old["goal"])<.10:
                return trajectory,"ARRIVED"
        return trajectory,"NO_ARRIVAL"
    finally:
        apf.destroy_node()


def obstruction(planner, lateral=.10, half=.20):
    start,goal = (-1.5,0.,1.5),(1.5,0.,1.5)
    old = planner.plan(start,goal,0.)
    if not old["feasible"]:
        return {"status":"FAIL","original":old}
    vol = planner.volume
    k,j,i = np.indices(vol.cells.shape)
    x,y,z = [vol.origin[d]+(index+.5)*vol.res for d,index in enumerate((i,j,k))]
    column = (abs(x)<half)&(abs(y-lateral)<half)&(z<3.)
    vol.cells[column] = 2
    vol.refresh()
    planner.active = None
    invalid = any(vol.segment(a,b)<=0 for a,b in zip(old["path"],old["path"][1:]))
    begin = time.monotonic()
    trace,reason = local_trial(vol,old,np.array([x[column],y[column],z[column]]).T)
    obstacle = {"center_xy":[0,lateral],"half_xy":half,"top_z":3.}
    if reason == "ARRIVED":
        return dict(status="PASS" if invalid else "FAIL", old_invalid=invalid, original=old,
                    apf_trace=trace, apf_result=reason, obstacle=obstacle,
                    local_min_clearance_m=min(vol.segment(a,b) for a,b in zip(trace,trace[1:])))
    manager = GlobalReplanManager()
    try:
        # Exercise the original debounced, same-goal callback chain.
        goal_msg = PoseStamped()
        goal_msg.header.frame_id = "camera_init"
        goal_msg.pose = odometry(goal).pose.pose
        manager.goal_pub = Output()
        manager.goal_cb(goal_msg)
        manager.request_cb(Bool(data=True))
        time.sleep(manager.delay+.01)
        manager.tick()
        gp = manager.goal_pub.msg.pose.position
        replacement = planner.plan(trace[-1],(gp.x,gp.y,gp.z),0.)
    finally:
        manager.destroy_node()
    return dict(status="PASS" if invalid and replacement["feasible"] else "FAIL",
                old_invalid=invalid,original=old,apf_trace=trace,apf_result=reason,
                replan=replacement,invalidation_to_route_s=time.monotonic()-begin,
                obstacle=obstacle)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bt",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--reader",default="/tmp/m2_read_tree")
    args = parser.parse_args()
    rclpy.init()
    vol = Volume(args.bt,args.reader)
    planner = Planner(vol)
    try:
        cases = {}
        for name,start,goal in [
            ("simple",(0,0,1.5),(2,0,1.5)),
            ("branch",(10,2,1.5),(8,8,1.5)),
            ("low_endpoint",(0,0,1.),(1.5,0,2.25)),
            ("vertical",(-1,0,1.25),(1.5,0,2.25)),
            ("unreachable",(0,0,1.5),(35,11,1.5))]:
            route = planner.plan(start,goal,.5)
            good = route["feasible"] != (name in ("unreachable","low_endpoint"))
            if name=="branch":
                good = good and vol.segment(start,goal)<=0
            cases[name] = dict(status="PASS" if good else "FAIL",route=route)
        start = (0,0,1.5)
        mission = Mission(planner,[((1.,0,1.5),.5),((1.,1.,1.75),-1.2)])
        legs = []
        while mission.state=="READY":
            leg = mission.next_path(start)
            legs.append(leg)
            if not leg["feasible"]:
                break
            start = leg["path"][-1]
            if not mission.arrived(start,leg["yaw_rad"]):
                break
        cases["waypoints"] = dict(status="PASS" if mission.state=="COMPLETE" else "FAIL",legs=legs,
                                  state=mission.state,arrival_source="endpoint replay")
        cells = vol.cells.copy()
        cases["local_detour"] = obstruction(planner,lateral=.50,half=.12)
        vol.cells = cells
        vol.refresh()
        cases["obstruction"] = obstruction(planner)
        args.output.write_text(json.dumps(cases,indent=2)+"\n")
    finally:
        planner.node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
