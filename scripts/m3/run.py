"""One simulator, two mutually exclusive owners. Camera_init XYZ, yaw in radians."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'m2final'))
from trial import (Trial, ORIGIN, PositionCommand, PoseStamped, Point, PointCloud2,
                   String, Volume, ProcessGroupSupervisor, render_kinematic_world,
                   render_kinematic_iris_sdf, rclpy, np, create_cloud_xyz32, stamp)
from live import voxels
from octomap_msgs.srv import GetOctomap
from ament_index_python.packages import get_package_prefix
from visualization_msgs.msg import Marker

from sky_sentinel_mapping.ros_interface.octomap_adapter import save_octomap_msg
from sky_sentinel_mapping.core.volume import RADIUS
from sky_sentinel_mission.core.lifecycle import MissionLifecycle
from sky_sentinel_mission.ros_interface.visualizer import publish_mission_overlay as show
from sky_sentinel_navigation.core.corridor_monitor import detect_corridor_obstruction as obstruction
from m1_mode_a_start import find_conflicting_processes

SIM = ['--ros-args','-p','use_sim_time:=true']
CMD = '/planning/pos_cmd'


def validate(cfg):
    if cfg['mode']!='KINEMATIC_SIM' or cfg['frame']!='camera_init':
        raise ValueError('kinematic camera_init only')
    if not 0 < cfg['coverage_target_ratio'] <= 1:
        raise ValueError('coverage')
    for key in ('timeout_s','max_duration_s','planning_stall_s','no_frontier_idle_s'):
        if not math.isfinite(cfg[key]) or cfg[key]<=0:
            raise ValueError(key)
    for lo,hi,start in zip(cfg['min'],cfg['max'],[0,0,1.5],strict=True):
        if not math.isfinite(lo+hi) or not lo<start<hi:
            raise ValueError('invalid bounds')
    ids=set()
    for g in cfg['targets']:
        if not g['id'] or g['id'] in ids or not g['type'] or len(g['xyz'])!=3 or not np.isfinite([*g['xyz'],g['yaw']]).all():
            raise ValueError('invalid goal')
        ids.add(g['id'])
    if not ids:
        raise ValueError('no targets')


class Mission(Trial):
    def __init__(self,out,cfg):
        super().__init__(out,'mission',defer=True)
        self.overlay=self.create_publisher(Marker,'/m3/view',20)
        self.create_subscription(Marker,'/planning_vis/frontier',self.frontier,30)
        self.drawn=None
        self.server=None
        self.model_ready=False
        self.cfg=cfg
        self.follow_timeout=cfg['timeout_s']
        self.lifecycle=MissionLifecycle(targets=cfg['targets'],timeout_s=cfg['timeout_s'])
        self.deadline=time.monotonic()+cfg['timeout_s']
        self.explorer=ProcessGroupSupervisor(out)
        self.status=None
        self.cancelled=False
        self.last_rx={}
        self.stream_start={}
        self.tree=self.create_client(GetOctomap,'/octomap_binary')
        self.results=[dict(g,status='PENDING') for g in cfg['targets']]
        self.create_subscription(String,'/sky_sentinel/mode_a/status',self.progress,10)
        self.rays=self.create_publisher(PointCloud2,'/m3/rays',5)
        self.create_timer(.1,self.guard)
        (out/'mission.json').write_text(json.dumps(cfg,indent=2))

    def compute(self,fn,*args,**kwargs):
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending=pool.submit(fn,*args,**kwargs)
            self.spin(10,pending.done)
            return pending.result()

    def capture(self,path):
        for attempt in range(3):
            future=self.tree.call_async(GetOctomap.Request())
            deadline=time.monotonic()+3
            self.spin(4,lambda:future.done() or time.monotonic()>=deadline)
            if not future.done():
                self.tree.remove_pending_request(future)
            elif future.result() is not None:
                msg=future.result().map
                if abs(self.clock-stamp(msg))<=.6:
                    self.compute(save_octomap_msg,msg,path)
                    return
            self.event('snapshot_retry',attempt=attempt+1,name=path.name)
        raise RuntimeError('MAP_CAPTURE_FAILED')

    def poll(self):
        if self.model_ready:
            super().poll()

    def warm(self):
        now=time.monotonic()
        return (self.tree.service_is_ready() and self.rays.get_subscription_count()>0
                and self.p is not None and now-self.last_gt<.3
                and now-self.last_rx.get('odom',0)<.3
                and all(now-self.last_rx.get(k,0)<.3 and now-self.stream_start.get(k,now)>=2
                        for k in ('raw','registered')))

    def progress(self,msg):
        self.status=json.loads(msg.data)
        self.event('progress',coverage=self.status['coverage']['coverage_ratio'],
                   frontiers=self.status['active_frontier_clusters'],counts=self.status['counts'])

    def guard(self):
        if self.cancelled or (self.out/'CANCEL').exists():
            raise InterruptedError('CANCELLED')
        if self.server is not None and self.server.poll() is not None:
            raise RuntimeError(f'GAZEBO_EXIT:{self.server.returncode}')
        if time.monotonic()>self.deadline:
            raise TimeoutError('MISSION_TIMEOUT')
        if self.count_publishers(CMD)>1 or any(t.startswith('/fmu/in/') and self.count_publishers(t) for t,_ in self.get_topic_names_and_types()):
            raise RuntimeError('CONTROL_CONFLICT')
        if self.state not in ('WAIT','STARTING'):
            for k in ('raw','registered','odom'):
                if time.monotonic()-self.last_rx.get(k,0)>.8:
                    raise RuntimeError('STALE_'+k)
            if time.monotonic()-self.last_gt>.5:
                raise RuntimeError('STALE_GT')

    def odom(self,m):
        if m.header.frame_id=='camera_init' and abs(self.clock-stamp(m))<.6:
            self.last_rx['odom']=time.monotonic()
        super().odom(m)

    def cloud(self,n,m):
        old=self.samples.get(n)
        super().cloud(n,m)
        if old==self.samples.get(n):
            return
        now=time.monotonic()
        if n not in self.last_rx or now-self.last_rx[n]>.3:
            self.stream_start[n]=now
        self.last_rx[n]=now
        self.event('cloud',source=n,t=stamp(m),count=m.width)
        if n=='raw' and self.vol is None:
            pts=voxels(m)
            # Do not insert zero-range returns as occupied sensor origins.
            pts=pts[np.isfinite(pts).all(axis=1) & (np.linalg.norm(pts,axis=1)>=.5)]
            if len(pts):
                self.rays.publish(create_cloud_xyz32(m.header,pts))

    def observe(self,pts):
        if not self.active or self.watch is not None:
            return
        pivot=obstruction(pts,[self.p.tolist()]+self.active[self.index:],RADIUS)
        if pivot is not None:
            self.watch=[float(pivot[0]),float(pivot[1]),.56]
            self.hit_z=float(pivot[2])
            self.hits={}
            # Cancel the outstanding short target immediately, before waiting
            # for the registered and cost clouds. Keep the path for validation.
            self.send(self.p,hold=True)
            self.event('corridor_hit',xyz=pivot.tolist())

    def follow(self,until):
        while True:
            old=self.rev
            super().follow(lambda:self.watch is not None or until())
            if self.watch is None:
                if not self.active:
                    raise RuntimeError('PATH_UPDATE_FAILED')
                return
            self.recover_route(old)
            if not self.active:
                raise RuntimeError('PATH_UPDATE_FAILED')

    def frontier(self,msg):
        # FUEL drawCubes labels untransformed SDF coordinates as world.
        if msg.ns=='frontier' and msg.header.frame_id in ('world','camera_init'):
            msg.header.frame_id='camera_init'
            msg.header.stamp.sec=msg.header.stamp.nanosec=0
            msg.color.a=.42
            if msg.points and not getattr(self,'seen_frontier',False):
                self.event('frontier_marker',points=len(msg.points))
                self.seen_frontier=True
            self.overlay.publish(msg)

    def draw(self):
        super().draw()
        show(self)

    def map_view(self):
        if self.vol is not None:
            super().map_view()

    def stop_fuel(self):
        for _,proc,_ in self.explorer.procs:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
            try:
                os.killpg(proc.pid,signal.SIGKILL)
            except ProcessLookupError:
                pass
        self.explorer.stop_all()

    def explore(self,viz):
        spawn=self.sup.spawn
        world=render_kinematic_world(self.out/'scene.world')
        model=render_kinematic_iris_sdf(self.out/'iris.sdf')
        self.spin(.7)
        if (self.count_publishers(CMD) or self.get.service_is_ready() or self.tree.service_is_ready()
                or 'octomap_server' in self.get_node_names() or find_conflicting_processes()):
            raise RuntimeError('BUSY')
        self.server=spawn('gz',['gzserver','-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so',str(world.resolve())])
        self.spin(40,lambda:self.entity.service_is_ready() and self.get.service_is_ready()
                  and self.clock>=2.)
        self.event('world_ready')
        self.spawn('iris_mid360',model.read_text(),4.,14.,.855)
        self.model_ready=True
        spawn('driver',['ros2','run','sky_sentinel_motion','kinematic_driver_node',*SIM,'-p','initial_hover_z_cam:=0.8'])
        spawn('tf',['ros2','run','tf2_ros','static_transform_publisher','0','0','0.16','0','0','0','body','mid360_s1_sensor'])
        # Own the server PID: ros2 run can exit before a stuck child on SIGTERM.
        octo=Path(get_package_prefix('octomap_server'))/'lib/octomap_server/octomap_server_node'
        spawn('octo',[str(octo),*SIM,'-p','frame_id:=camera_init','-p','base_frame_id:=body','-p','resolution:=0.15','-p','sensor_model.max_range:=5.0','-r','cloud_in:=/m3/rays'])
        if viz:
            spawn('rviz',['rviz2','-d',str(HERE/'final.rviz'),*SIM])
        self.spin(30,self.warm)
        self.lifecycle.start_exploration(sim_time_s=self.clock)
        self.state='EXPLORING'
        args=[f'{k}:={float(self.cfg[k])}' for k in ('coverage_target_ratio','max_duration_s','no_frontier_idle_s','planning_stall_s')]
        for side in ('min','max'):
            for axis,v,offset in zip('xyz',self.cfg[side],ORIGIN):
                args.extend([f'box_{side}_{axis}:={float(v)}',f'box_{side}_world_{axis}:={v+offset}'])
        self.event('exploring',args=args)
        self.explorer.spawn('fuel',['ros2','launch','sky_sentinel_exploration','mode_a_exploration.launch.py','sensor_z_offset:=0.16',*args])
        self.spin(self.cfg['max_duration_s']+25,lambda:self.status and self.status['terminated'])
        (self.out/'exploration.json').write_text(json.dumps(self.status,indent=2))
        reason=self.status['termination_reason']
        self.event('exploration_end',reason=reason,p=self.p.tolist(),coverage=self.status['coverage']['coverage_ratio'])
        if reason not in ('COVERAGE_TARGET_REACHED','NO_FRONTIER_IDLE') or not self.status['isolation_audit']['ok'] or not self.status['counts']['sdf_map_local']:
            raise RuntimeError(reason)
        # FUEL may finish in a frontier cell below the lowest Mode B layer.
        # Keep Mode A as the sole owner until a measured handover pose is safe.
        limit=time.monotonic()+self.cfg['max_duration_s']-self.status['timestamp_wall_elapsed_s']
        attempt=0
        while True:
            if time.monotonic()>=limit:
                raise TimeoutError('NO_SAFE_HANDOVER')
            self.spin(.15)
            if not self.status['isolation_audit']['ok']:
                raise RuntimeError('CONTROL_CONFLICT')
            if self.status['counts']['bspline']<3 or not 1.05<=self.p[2]<=2.22:
                continue
            attempt+=1
            probe=self.out/f'probe{attempt}.bt'
            self.capture(probe)
            v=self.compute(Volume,probe)
            gap=v.clearance(self.p)
            self.event('handover_probe',gap=gap,p=self.p.tolist())
            if 1.02<=self.p[2]<=2.23 and gap>.12 and all(v.clearance(g['xyz'])>0 for g in self.results):
                break
            self.spin(.3)
        if not self.status['counts']['bspline'] or not self.status['counts']['pos_cmd']:
            raise RuntimeError('NO_EXPLORATION_TRAJECTORY')
        (self.out/'handover.json').write_text(json.dumps(self.status,indent=2))
        self.event('handover_start',counts=self.status['counts'],coverage=self.status['coverage']['coverage_ratio'])
        self.lifecycle.begin_map_handover(reason=reason,sim_time_s=self.clock)
        self.state='HANDOVER'
        with ThreadPoolExecutor(max_workers=1) as pool:
            stopping=pool.submit(self.stop_fuel)
            self.spin(10,stopping.done)
            stopping.result()
        self.spin(8,lambda:self.count_publishers(CMD)==0)
        self.spin(1.)
        if self.count_publishers(CMD) or 'exploration_node' in self.get_node_names():
            raise RuntimeError('CONTROL_CONFLICT')
        self.event('owner_released',sources=self.count_publishers(CMD))
        bt=self.out/'snapshot.bt'
        self.capture(bt)
        self.vol=self.compute(Volume,bt)
        counts=np.bincount(self.vol.cells.ravel()).tolist()
        self.event('snapshot_ready',digest=self.vol.version_id,counts=counts,p=self.p.tolist(),
                   gaps=[self.vol.clearance(q) for q in [self.p]+[g['xyz'] for g in self.results]])
        if len(counts)!=3 or min(counts)<=0:
            raise RuntimeError('INVALID_MAP')
        return bt

    def planner_ready(self):
        # RViz and the replan manager also subscribe to the volatile path.
        # Their presence cannot prove that APF will receive the first route.
        subscribers=self.get_subscriptions_info_by_topic('/layered_path')
        return (self.pub.get_subscription_count()>0 and self.count_publishers('/r1/candidate')>=1
                and self.cmd.get_subscription_count()>0
                and self.goal.get_subscription_count()>=2
                and any(s.node_name=='local_cost_volume_apf' for s in subscribers)
                and self.route.get_subscription_count()>=len(subscribers)
                and self.count_publishers('/mode_b/local_cost_points')==1)

    def navigate(self,bt,inject):
        self.cmd=self.create_publisher(PositionCommand,CMD,1)
        spawn=self.sup.spawn
        spawn('apf',['ros2','run','my_mission','local_cost_volume_apf',*SIM])
        spawn('manager',[sys.executable,str(Path(os.environ.get('SKY_SENTINEL_UNDERLAY_ROOT','').strip() or '/workspace/mid360-uav-sim')/'drone_ws/src/my_mission/my_mission/global_replan_manager.py')])
        spawn('worker',['ros2','run','sky_sentinel_navigation','planning_worker_node','--map',str(bt)])
        self.lifecycle.start_navigation(self.vol.version_id,sim_time_s=self.clock)
        self.spin(20,self.planner_ready)
        self.event('apf_ready',subscribers=self.route.get_subscription_count())
        self.event('owner_acquired',sources=self.count_publishers(CMD))
        for i,g in enumerate(self.results):
            self.safe()
            self.lifecycle.activate_target(i)
            g['status']='ACTIVE'
            self.target,self.goal_id,self.yaw=g['xyz'],g['id'],g['yaw']
            self.state='PLANNING '+self.goal_id
            self.event('target',target=g,digest=self.vol.version_id)
            msg=PoseStamped()
            msg.header.frame_id='camera_init'
            msg.pose.position=Point(**dict(zip('xyz',map(float,self.target))))
            msg.pose.orientation.z=math.sin(self.yaw/2)
            msg.pose.orientation.w=math.cos(self.yaw/2)
            self.goal.publish(msg)
            if not self.request():
                raise RuntimeError('UNREACHABLE')
            if inject and i==1:
                self.follow(lambda:self.p[0]>.19)
                self.insert(1.17,.03,.32)
                self.follow(lambda:abs(self.p[1])>.32)
                self.insert(1.18,float(np.sign(self.p[1])*1.05),.38)
            self.follow(lambda:False)
            self.send(self.target)
            self.spin(6,lambda:math.dist(self.p,self.target)<=.02 and abs(math.remainder(self.actual_yaw-self.yaw,math.tau))<=.02)
            self.safe()
            g.update(status='ARRIVED',actual=self.p.tolist(),actual_yaw=self.actual_yaw,version=self.version)
            self.lifecycle.mark_target_arrived(i, detail={'version': self.version})
            self.event('confirmed',target=g)
            self.active=None
            self.publish([])
        self.lifecycle.complete(sim_time_s=self.clock)
        self.event('lifecycle_summary', summary=self.lifecycle.summary())
        self.state='COMPLETE'
        self.spin(2)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    parser.add_argument('--config',type=Path,default=HERE/'mission.json')
    parser.add_argument('--viz',action='store_true')
    parser.add_argument('--inject',action='store_true')
    args=parser.parse_args()
    cfg=json.loads(args.config.read_text())
    validate(cfg)
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('GAZEBO_MASTER_URI')!='http://127.0.0.1:11503' or os.environ.get('ROS_DOMAIN_ID')!='103':
        raise RuntimeError('use scripts/m3/run.sh')
    lock=(HERE.parents[1]/'logs/m3.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    rclpy.init()
    node=Mission(args.out.resolve(),cfg)
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:setattr(node,'cancelled',True))
    error=None
    try:
        bt=node.explore(args.viz)
        node.navigate(bt,args.inject)
    except Exception as exc:
        error=repr(exc)
        node.state='CANCELLED' if isinstance(exc,InterruptedError) else 'ABORTED'
        for goal in node.results:
            if goal['status']=='ACTIVE':
                goal['status']=node.state
        node.event('abort',reason=error)
        raise
    finally:
        state=node.state
        node.stop_fuel()
        if node.cmd and node.p is not None and node.count_publishers(CMD)==1:
            node.revoke()
        node.event('end',state=state,error=error)
        (node.out/'result.json').write_text(json.dumps(dict(state=state,error=error,targets=node.results),indent=2))
        node.sup.stop_all()
        node.log.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
