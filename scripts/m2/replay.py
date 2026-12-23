"""RViz replay of captured OcTree and accepted/rejected M2 planning cases."""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
from navigation import Volume,HEIGHTS
from sky_sentinel_mapping.ros_interface.occupancy_grid_adapter import layers_to_occupancy_grids


def marker(ns,kind,color,scale):
    m=Marker()
    m.header.frame_id="camera_init"
    m.ns=ns
    m.type=kind
    m.pose.orientation.w=1.
    m.color.r,m.color.g,m.color.b,m.color.a=map(float,color)
    m.scale.x,m.scale.y,m.scale.z=map(float,scale)
    return m


def points(m, xyz):
    m.points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in xyz]
    return m


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("folder",type=Path)
    parser.add_argument("--reader",default=None)
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node("m2_rviz_replay")
    pub=node.create_publisher(MarkerArray,"/skysentinel/m2/replay",2)
    v=Volume(args.folder/"tunnel.bt",args.reader)
    cases=json.loads((args.folder/"results.json").read_text())
    base=[]
    for val,name,color,stride in [(2,"occupied",(.35,.7,.8,.65),4),(1,"free",(.2,.8,.6,.12),80),(0,"unknown",(.6,.4,.7,.09),130)]:
        inds=np.argwhere(v.cells==val)[::stride,::-1]
        base.append(points(marker(name,Marker.CUBE_LIST,color,(v.res,)*3),v.origin+(inds+.5)*v.res))
    for z,grid in zip(HEIGHTS,layers_to_occupancy_grids(v)):
        iy,ix=np.where(np.asarray(grid.data).reshape(grid.info.height,grid.info.width)==0)
        xyz=np.column_stack([v.origin[0]+(ix+.5)*v.res,v.origin[1]+(iy+.5)*v.res,np.full(len(ix),z)])
        base.append(points(marker(f"layer_{z}",Marker.POINTS,(.4,.7,1,.34),(.045,.045,.045)),xyz[::12]))
    try:
        for name,case in cases.items():
            markers=list(base)
            routes=case.get("legs",[])+[case[k] for k in ("route","original","replan") if k in case]
            for i,r in enumerate(routes):
                color=(1,.25,.12,1) if r is case.get("original") else (.15,1,.35,1)
                markers.append(points(marker(f"route{i}",Marker.LINE_STRIP,color,(.10,0,0)),r["path"]))
                markers.append(points(marker(f"start{i}",Marker.SPHERE_LIST,(1,.9,.1,1),(.23,)*3),[r["start"]]))
                arrow=marker(f"goal{i}",Marker.ARROW,(1,.65,.1,1),(.6,.16,.16))
                arrow.pose.position=points(arrow,[r["goal"]]).points.pop()
                arrow.points=[]
                arrow.pose.orientation.z=math.sin(r["yaw_rad"]/2)
                arrow.pose.orientation.w=math.cos(r["yaw_rad"]/2)
                markers.append(arrow)
            if "apf_trace" in case:
                markers.append(points(marker("APF trial",Marker.LINE_STRIP,(1,.3,.9,1),(.15,0,0)),case["apf_trace"]))
                column=marker("inserted column",Marker.CUBE,(1,.3,.1,.75),(case["obstacle"]["half_xy"]*2,)*2+(3,))
                column.pose.position.y=case["obstacle"]["center_xy"][1]
                column.pose.position.z=1.5
                markers.append(column)
            label=marker("status",Marker.TEXT_VIEW_FACING,(1,1,1,1),(0,0,.65))
            label.pose.position.z=4.
            label.text=name+"  "+case["status"]+"  "+case.get("apf_result","")
            markers.append(label)
            clear=Marker()
            clear.action=Marker.DELETEALL
            pub.publish(MarkerArray(markers=[clear]))
            for _ in range(6):
                pub.publish(MarkerArray(markers=markers))
                time.sleep(.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    main()
