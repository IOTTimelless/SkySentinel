"""Isolated Gazebo planning test. Worker and supervisor exchange versioned DDS messages."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped,TwistStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import String,Bool
from gazebo_msgs.srv import SpawnEntity
from rosgraph_msgs.msg import Clock

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'scripts/m2')]
from navigation import Volume,Planner
from m1_mode_a_start import render_kinematic_world,render_kinematic_iris_sdf,ProcessGroupSupervisor

TOPICS=['/fmu/in/'+t for t in ('offboard_control_mode','trajectory_setpoint','vehicle_command')]
BT=ROOT/'docs/validation/m2/tunnel.bt'
START=[0.,0.,1.5]
GOAL=[2.,0.,1.5]


def packet(value):
    return String(data=json.dumps(value))


def voxels(cloud):
    pts=read_points(cloud,field_names=('x','y','z'),skip_nans=True)
    return np.column_stack([pts[n] for n in ('x','y','z')])


def apply_snapshot(v, keys, shadow=False):
    if keys:
        i,j,k=np.array(keys,dtype=int).T
        if shadow:
            # New vertical surfaces can occlude the space below lidar beams.
            # Invalidate old FREE columns only in the working grid, never the .bt.
            for x,y in set(zip(i,j)):
                column=v.cells[:,y,x]
                column[column==1]=0
        v.cells[k,j,i]=2
    v.refresh()


class Worker(Node):
    def __init__(self,bt=BT):
        super().__init__('r1_planning_worker')
        self.shadow=bt!=BT
        self.vol=Volume(bt)
        self.baseline=self.vol.cells.copy()
        self.planner=Planner(self.vol)
        self.pub=self.create_publisher(String,'/r1/candidate',10)
        self.create_subscription(String,'/r1/request',self.solve,10)

    def solve(self,msg):
        req=json.loads(msg.data)
        self.vol.cells=self.baseline.copy()
        apply_snapshot(self.vol,req['keys'],self.shadow)
        start,goal=req.get('start',START),req.get('goal',GOAL)
        route=self.planner.plan(start,goal,0.)
        if route.get('reason')=='swept sphere intersects blocked volume':
            # Increase only candidate-node clearance; keep endpoint and edge certification fixed.
            for margin in np.linspace(.03,math.hypot(self.vol.res*2**.5,.25)/2,6):
                route=self.planner.plan(start,goal,0.,edge_margin=margin)
                if route['feasible'] or route.get('reason')=='no layered route':
                    break
        self.pub.publish(packet(dict(goal_id=req.get('goal_id',''),revision=req['revision'],route=route,generated=time.monotonic())))


def main(out):
    out.mkdir(parents=True,exist_ok=False)
    node=Node('r1_obstacle_trial')
    pub=node.create_publisher(String,'/r1/request',10)
    path_pub=node.create_publisher(RosPath,'/layered_path',10)
    notice=node.create_publisher(Bool,'/mode_b/replan_request',10)
    goal_pub=node.create_publisher(PoseStamped,'/mode_b/goal',10)
    vol=Volume(BT,None)
    baseline=vol.cells.copy()
    log=(out/'events.jsonl').open('w',buffering=1)
    state=dict(revision=0,active=None,requested=False,spawned=False)
    keys=set()
    samples={}
    def clock(msg):
        state['clock']=msg.clock.sec+msg.clock.nanosec/1e9
    node.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data)
    def fresh(name,msg):
        t=stamp(msg)
        if 'clock' not in state or t<=samples.get(name,-1):
            return False
        age=state['clock']-t
        if abs(age)>.60:
            event('clock_mismatch',source=name,stamp=t,age=age)
            return False
        samples[name]=t
        return True
    def raw(msg):
        if not fresh('raw',msg) or msg.header.frame_id!='mid360_s1_sensor':return
        pts=voxels(msg)
        # Sensor rig has zero yaw, fixed position; front of post is at x=0.84.
        hit=pts[(abs(pts[:,0]-.84)<.10)&(abs(pts[:,1])<.20)&(abs(pts[:,2])<.6)]
        if state['spawned'] and len(hit) and not state.get('raw'):
            state['raw']=True
            event('mid360_hit',stamp=stamp(msg),frame=msg.header.frame_id,count=len(hit))
    node.create_subscription(PointCloud2,'/livox/lidar/pointcloud',raw,qos_profile_sensor_data)
    def event(kind,**kwargs):
        log.write(json.dumps(dict(event=kind,monotonic=time.monotonic(),**kwargs))+'\n')
    def request():
        pub.publish(packet(dict(revision=state['revision'],keys=sorted(keys))))
        event('request',revision=state['revision'])
    def publish(route):
        msg=RosPath()
        msg.header.frame_id='camera_init'
        for xyz in route:
            p=PoseStamped()
            p.header.frame_id=msg.header.frame_id
            p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,xyz)
            msg.poses.append(p)
        path_pub.publish(msg)
    def candidate(msg):
        d=json.loads(msg.data); r=d['route']
        if d['revision']!=state['revision'] or r['map_version']!=vol.version_id:
            event('stale_rejected',revision=d['revision'])
            return
        if not r['feasible']:
            event('no_route',reason=r['reason'])
            return
        path=r['path']
        if (len(path)<2 or path[0]!=START or path[-1]!=GOAL or r['frame']!='camera_init'
                or not np.isfinite(path).all()
                or any(vol.segment(a,b)<=0 for a,b in zip(path,path[1:]))):
            event('invalid_candidate',revision=d['revision'])
            return
        state['active']=r
        publish(r['path'])
        (out/f'path_{d["revision"]}.json').write_text(json.dumps(r))
        event('accepted',revision=d['revision'])
    def stamp(msg):
        return msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
    def cloud(msg,local):
        name='cost' if local else 'registered'
        t=stamp(msg)
        if not fresh(name,msg):return
        if msg.header.frame_id!='camera_init':return
        pts=voxels(msg)
        # Test instrument: predeclared ROI around the inserted column. Use only returns,
        # never supply the obstacle pose or dimensions to the planner.
        hit=pts[(abs(pts[:,0]-1.)<.28)&(abs(pts[:,1])<.28)&(abs(pts[:,2]-1.5)<.65)]
        if not len(hit):return
        if not state['spawned']:
            state['background_'+name]=len(hit)
            return
        if not state.get(name):
            state[name]=t;event(name+'_hit',stamp=t,count=len(hit),age=state['clock']-t)
        if local and state.get('registered'):
            ijk=np.floor((hit-vol.origin)/vol.res).astype(int)
            delta={tuple(map(int,q)) for q in ijk if np.all(q>=0) and np.all(q<vol.cells.shape[::-1])}-keys
            if not delta:return
            keys.update(delta)
            vol.cells=baseline.copy()
            apply_snapshot(vol,sorted(keys))
            state['revision']+=1
            event('map_update',revision=state['revision'],keys=sorted(keys))
            if state['active']:
                old=state['active']
                blocked=any(vol.segment(a,b)<=0 for a,b in zip(old['path'],old['path'][1:]))
                state['active']=None;publish([])
                event('revoked',blocked=blocked,revision=state['revision'])
            if state['requested']:request()
    def velocity(msg):
        if not state.get('cost') or 'proposal' in state or stamp(msg)<state['cost']:
            return
        if msg.header.frame_id!='camera_init' or not fresh('velocity',msg):return
        v=msg.twist.linear
        step=np.array(START)+.2*np.array([v.x,v.y,v.z])
        if not np.isfinite(step).all():return
        state['proposal']=step.tolist()
        event('apf_suggestion',stamp=stamp(msg),vx=v.x,vy=v.y,vz=v.z)
    def on_goal(msg):
        if state['requested']: request()
    node.create_subscription(String,'/r1/candidate',candidate,10)
    node.create_subscription(PointCloud2,'/cloud_registered',lambda m:cloud(m,False),qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/mode_b/local_cost_points',lambda m:cloud(m,True),10)
    node.create_subscription(TwistStamped,'/mode_b/velocity',velocity,10)
    node.create_subscription(PoseStamped,'/mode_b/goal',on_goal,10)
    def spin(seconds,condition=lambda:False):
        end=time.monotonic()+seconds
        while time.monotonic()<end and not condition():rclpy.spin_once(node,timeout_sec=.08)
        return condition()
    sup=ProcessGroupSupervisor(out)
    def spawn(name,cmd):sup.spawn(name,cmd)
    def isolation():
        counts={t:node.count_publishers(t) for t in TOPICS}
        event('isolation',counts=counts)
        if any(counts.values()):raise RuntimeError('control publishers active')
    try:
        spin(1);isolation()
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            world=render_kinematic_world(folder/'scene.world')
            vehicle=render_kinematic_iris_sdf(folder/'iris.sdf')
            spawn('gz',['gzserver','-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so',str(world)])
            client=node.create_client(SpawnEntity,'/spawn_entity')
            if not client.wait_for_service(timeout_sec=35):raise RuntimeError('no Gazebo')
            def entity(name,xml,x,y,z):
                req=SpawnEntity.Request();req.name=name;req.xml=xml
                req.initial_pose.position.x=x;req.initial_pose.position.y=y;req.initial_pose.position.z=z
                req.initial_pose.orientation.w=1.
                f=client.call_async(req)
                if not spin(10,f.done) or not f.result().success:raise RuntimeError(name)
                event('spawn_ack',name=name)
            entity('iris_mid360',vehicle.read_text(),4.,14.,1.555)
            spawn('driver',['ros2','run','sky_sentinel_exploration','gazebo_kinematic_driver','--ros-args','-p','use_sim_time:=true','-p','initial_hover_z_cam:=1.5','-p','sensor_z_offset:=0.16'])
            spawn('apf',['ros2','run','my_mission','local_cost_volume_apf','--ros-args','-p','use_sim_time:=true'])
            spawn('manager',[sys.executable,'/workspace/mid360-uav-sim/drone_ws/src/my_mission/my_mission/global_replan_manager.py'])
            spawn('worker',[sys.executable,__file__,'--worker'])
            if not spin(15,lambda:pub.get_subscription_count()>0 and 'registered' in samples):raise RuntimeError('sensor/worker missing')
            request()
            if not spin(8,lambda:bool(state['active'])):raise RuntimeError('initial path missing')
            goal=PoseStamped();goal.header.frame_id='camera_init';goal.pose.position.x=2.;goal.pose.position.z=1.5
            goal_pub.publish(goal)
            spin(3)
            if state.get('background_registered') or state.get('background_cost'):raise RuntimeError('ROI already occupied')
            box='<geometry><box><size>0.32 0.32 2.8</size></box></geometry>'
            xml=f'<sdf version="1.6"><model name="r1_post"><static>true</static><link name="body"><collision name="col">{box}</collision><visual name="vis">{box}</visual></link></model></sdf>'
            event('spawn_request');entity('r1_post',xml,5.,14.,1.4);state['spawned']=True
            if not spin(8,lambda:state['revision']>0):raise RuntimeError('no new sensor-supported cells')
            pub.publish(packet(dict(revision=0,keys=[])))  # delayed old request; its real DDS reply must be rejected
            if not spin(2,lambda:'proposal' in state and state.get('raw')):
                raise RuntimeError('missing raw hit or post-update APF evidence')
            # The rig is stationary. A velocity alone cannot certify an entire bypass.
            step=state['proposal']
            bound=min(vol.segment(START,step),vol.segment(step,GOAL))
            if bound>0:
                event('local_candidate',path=[START,step,GOAL],bound=bound)
                raise RuntimeError('local route available, global failure case not exercised')
            event('local_abort',reason='APF step and straight continuation blocked',bound=bound)
            state['requested']=True;notice.publish(Bool(data=True))
            if not spin(10,lambda:bool(state['active'])):raise RuntimeError('replacement missing')
            spin(3)
            if not state['active']:
                raise RuntimeError('no current route after map updates')
            event('end',keys=sorted(keys),active=bool(state['active']),stamp_last=samples)
    finally:
        isolation()
        sup.stop_all()
        log.close()
        node.destroy_node()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--map',type=Path,default=BT)
    parser.add_argument('--worker',action='store_true')
    parser.add_argument('--out',type=Path)
    args=parser.parse_args()
    rclpy.init()
    try:
        if args.worker:rclpy.spin(Worker(args.map))
        else:main(args.out)
    finally:
        if rclpy.ok():rclpy.shutdown()
