"""Gazebo-only feedback experiment. No flight controller or actuator bridge."""
import os, sys, json, time, argparse, math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'m2r1'))
from live import (Node, rclpy, np, ROOT, Volume, BT, apply_snapshot, packet, voxels,
                  String, Bool, Clock, PointCloud2, PoseStamped, RosPath, SpawnEntity,
                  qos_profile_sensor_data, ProcessGroupSupervisor, render_kinematic_world,
                  render_kinematic_iris_sdf)
from gazebo_msgs.srv import GetEntityState
from quadrotor_msgs.msg import PositionCommand
from nav_msgs.msg import Odometry
from scenarios import local_trial
from sky_sentinel_navigation.core.bounded_recovery import recover
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

ORIGIN=np.array([4.,14.,.055])
GOAL=[2.1,0.,1.5]
HERE=Path(__file__).resolve().parent

def stamp(m):
    return m.header.stamp.sec+m.header.stamp.nanosec*1e-9

def xyz(p):
    return np.array([p.x,p.y,p.z])

class Trial(Node):
    def __init__(self,out,case,*,defer=False):
        super().__init__('final_feedback')
        self.out,self.case=out,case
        out.mkdir(parents=True,exist_ok=False)
        self.sup=ProcessGroupSupervisor(out)
        self.log=(out/'events.jsonl').open('w',buffering=1)
        self.vol=None if defer else Volume(BT)
        self.target=GOAL
        self.yaw=0.
        self.goal_id=""
        self.keys=set()
        self.rev=self.version=0
        self.clock=0.
        self.p=self.ref=self.active=None
        self.samples={}
        self.pending={}
        self.paths={}
        self.replies=[]
        self.points=[]
        self.boxes=[]
        self.state='WAIT'
        self.goal_rx=0
        self.cmd=None if defer else self.create_publisher(PositionCommand,'/planning/pos_cmd',1)
        self.pub=self.create_publisher(String,'/r1/request',10)
        self.route=self.create_publisher(RosPath,'/layered_path',10)
        self.goal=self.create_publisher(PoseStamped,'/mode_b/goal',10)
        self.notice=self.create_publisher(Bool,'/mode_b/replan_request',10)
        self.marker=self.create_publisher(Marker,'/final/view',30)
        self.map_pub=self.create_publisher(PointCloud2,'/final/map',1)
        self.entity=self.create_client(SpawnEntity,'/spawn_entity')
        self.get=self.create_client(GetEntityState,'/get_entity_state')
        self.create_subscription(Clock,'/clock',lambda m:setattr(self,'clock',m.clock.sec+m.clock.nanosec*1e-9),qos_profile_sensor_data)
        self.create_subscription(String,'/r1/candidate',self.receive,10)
        self.create_subscription(PoseStamped,'/mode_b/goal',self.echo,10)
        self.create_subscription(Odometry,'/Odometry',self.odom,10)
        for name,topic in [('raw','/livox/lidar/pointcloud'),('registered','/cloud_registered'),('cost','/mode_b/local_cost_points')]:
            self.create_subscription(PointCloud2,topic,lambda m,n=name:self.cloud(n,m),qos_profile_sensor_data)
        self.create_timer(.04,self.poll)
        self.create_timer(.2,self.draw)
        self.create_timer(1.,self.map_view)
        self.watch=None
        self.hits={}
        self.last_gt=0.



    def event(self,event,**data):
        self.log.write(json.dumps(dict(event=event,wall=time.monotonic(),sim=self.clock,
                                       revision=self.rev,version=self.version,**data))+'\n')
        if event not in ('gt','odom','link','command','cloud'):print(event,data.get('reason',''),flush=True)

    def spin(self,seconds,done=None):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if done and done():return
            rclpy.spin_once(self,timeout_sec=.02)
        if done and not done():raise TimeoutError(str(done))

    def poll(self):
        if not self.get.service_is_ready():return
        for key,name in [('gt','iris_mid360'),('link','iris_mid360::mid360_link')]:
            f=self.pending.get(key)
            if f:
                if not f.done():continue
                m=f.result()
                if m.success:
                    p=xyz(m.state.pose.position)-ORIGIN
                    self.event(key,t=stamp(m),p=p.tolist())
                    if key=='gt':
                        self.p=p
                        q=m.state.pose.orientation
                        self.actual_yaw=2*math.atan2(q.z,q.w)
                        self.last_gt=time.monotonic()
                        self.points.append(p.tolist())
            self.pending[key]=self.get.call_async(GetEntityState.Request(name=name,reference_frame='world'))

    def odom(self,m):
        if m.header.frame_id=='camera_init':
            self.event('odom',t=stamp(m),p=xyz(m.pose.pose.position).tolist())

    def observe(self,pts):
        pass

    def cloud(self,n,m):
        t=stamp(m)
        if m.header.frame_id!=('mid360_s1_sensor' if n=='raw' else 'camera_init'):return
        if t<=self.samples.get(n,0) or abs(self.clock-t)>.6 or self.p is None:return
        self.samples[n]=t
        pts=voxels(m)
        if self.case=='geometry' and n!='cost':
            np.save(self.out/f'{n}_{round(t*1e9)}.npy',pts)
        if n=='raw':
            yaw=getattr(self,'actual_yaw',0.)
            c,s=math.cos(yaw),math.sin(yaw)
            pts=pts[np.linalg.norm(pts,axis=1)>=.5]
            pts=pts@np.array([[c,s,0],[-s,c,0],[0,0,1]])+self.p+[0,0,.16]
            self.observe(pts)
        if self.watch is None:return
        x,y,w=self.watch
        hit=pts[(abs(pts[:,0]-x)<.32)&(abs(pts[:,1]-y)<w/2+.14)&(abs(pts[:,2]-getattr(self,"hit_z",1.5))<1.1)]
        if not len(hit):return
        if n=='registered':
            self.measured=m
        if n not in self.hits:
            self.event(n+'_hit',t=t,count=len(hit))
            self.hits[n]=t
            if n=='raw':
                self.state='HOLD / VERIFY'
                self.event('hold_pending_map')
        if n=='cost' and 'registered' in self.hits and 'raw' in self.hits:
            ijk=np.floor((hit-self.vol.origin)/self.vol.res).astype(int)
            new={tuple(map(int,q)) for q in ijk if np.all(q>=0) and np.all(q<self.vol.cells.shape[::-1])}-self.keys
            if new:
                self.keys.update(new)
                self.rev+=1
                apply_snapshot(self.vol,sorted(new),self.case=='mission')
                self.event('map_update',delta=sorted(new),t=t,digest=self.vol.version_id)
                if self.active:
                    path=[self.p.tolist()]+self.active[self.index:]
                    if any(self.vol.segment(a,b)<=0 for a,b in zip(path,path[1:])):
                        self.event('invalid')
                        self.revoke()
                    else:self.event('recertified')

    def receive(self,m):
        d=json.loads(m.data)
        r=d['route']
        if d.get('goal_id','')!=self.goal_id or d['revision']!=self.rev or r['map_version']!=self.vol.version_id:
            self.event('stale_rejected',old=d['revision'])
        elif self.active or self.replies:
            self.event('duplicate_rejected')
        else:
            self.event('generated',generated=d['generated'])
            self.replies.append(r)

    def echo(self,m):
        if m.header.frame_id=='camera_init' and math.dist(xyz(m.pose.position),self.target)<1e-6:
            self.goal_rx+=1

    def send(self,p,*,hold=False):
        m=PositionCommand()
        m.header.frame_id='camera_init'
        m.yaw=float(self.yaw)
        m.trajectory_id=self.version
        m.trajectory_flag=m.TRAJECTORY_STATUS_READY
        m.position.x,m.position.y,m.position.z=map(float,p)
        self.cmd.publish(m)
        self.ref=list(p)
        self.event('command',ref=self.ref,hold=hold or self.active is None)

    def publish(self,path):
        m=RosPath()
        m.header.frame_id='camera_init'
        for q in path:
            pt=PoseStamped()
            pt.header=m.header
            pt.pose.orientation.w=1.
            pt.pose.position.x,pt.pose.position.y,pt.pose.position.z=map(float,q)
            m.poses.append(pt)
        self.route.publish(m)

    def revoke(self):
        if self.active:self.paths[1]=self.active
        self.active=None
        self.state='STOP / REVOKED'
        self.publish([])
        if self.p is not None:self.send(self.p)
        self.event('revoked')

    def accept(self,path,kind):
        if len(path)<2 or not np.isfinite(path).all() or path[-1]!=self.target or math.dist(self.p,path[0])>.02:
            raise ValueError('invalid endpoints')
        path=[self.p.tolist()]+path[1:]
        gap=min(self.vol.segment(a,b) for a,b in zip(path,path[1:]))
        if gap<=0:raise ValueError('unsafe sweep')
        self.version+=1
        self.active=path
        self.index=1
        self.state=kind
        self.paths[0 if self.version==1 else 2]=path
        self.publish(path)
        self.event('accepted',kind=kind,path=path,gap=gap,digest=self.vol.version_id)

    def request(self):
        self.replies.clear()
        req=dict(goal_id=self.goal_id,revision=self.rev,keys=sorted(self.keys),start=self.p.tolist(),goal=self.target)
        self.pub.publish(packet(req))
        self.pub.publish(packet(req))
        self.event('request')
        self.spin(6,lambda:bool(self.replies) or self.rev!=req['revision'])
        if self.rev!=req['revision']:return False
        r=self.replies.pop()
        if not r['feasible']:
            self.event('unreachable',reason=r['reason'])
            return None
        if r['frame']!='camera_init':raise ValueError('frame')
        self.accept(r['path'],'GLOBAL')
        return True

    def map_view(self):
        if not self.map_pub.get_subscription_count():return
        pts=self.vol.origin+(np.argwhere(self.vol.cells==2)[:,::-1]+.5)*self.vol.res
        pts=pts[(pts[:,2]<2.8)&(abs(pts[:,1])<4)&(abs(pts[:,0]-1)<5)]
        self.map_pub.publish(create_cloud_xyz32(Header(frame_id='camera_init'),pts))

    def draw(self):
        if not self.marker.get_subscription_count():return
        for i,path in {**self.paths,3:self.points,4:[],5:[]}.items():
            if i==5 and self.p is None:continue
            m=Marker()
            m.header.frame_id='camera_init'
            m.id=i
            m.type=([m.LINE_STRIP]*4+[m.TEXT_VIEW_FACING,m.SPHERE])[i]
            m.pose.orientation.w=1.
            m.color.r,m.color.g,m.color.b=[(.3,.6,1.),(1.,.2,.18),(.1,1.,.65),(1.,.85,.1),(1.,1.,1.),(.2,.95,1.)][i]
            m.color.a=1.
            m.scale.x=.035 if i<3 else .055
            if i==4:
                m.scale.z=.16
                m.pose.position=Point(x=1.,y=1.75,z=2.2)
                m.text=f'MAP {self.rev}  /  PATH {self.version}  /  {self.state}'
            elif i==5:
                m.scale.x=m.scale.y=m.scale.z=.22
                m.pose.position=Point(x=float(self.p[0]),y=float(self.p[1]),z=float(self.p[2]))
            else:
                if len(path)<2:continue
                m.points=[Point(x=float(x),y=float(y),z=float(z+i*.025)) for x,y,z in path]
            self.marker.publish(m)

    def spawn(self,name,xml,x,y,z):
        req=SpawnEntity.Request(name=name,xml=xml)
        req.initial_pose.position=Point(x=float(x),y=float(y),z=float(z))
        req.initial_pose.orientation.w=1.
        f=self.entity.call_async(req)
        f.add_done_callback(lambda result:self.event('spawn_response',name=name,success=result.result().success))
        if name.startswith('post'):
            # Continue moving until detection, never wait for a scripted stop.
            deadline=time.monotonic()+2.
            while self.active and time.monotonic()<deadline:
                self.spin(.07)
                if not self.active:break
                self.safe()
                # Do not feed another waypoint while the cost map is catching up.
                # The driver has at most one short outstanding position target.
                if 'raw' not in self.hits:
                    self.advance()
        self.spin(10,f.done)
        if not f.result().success:raise RuntimeError(f.result().status_message)


    def insert(self,x,y,w):
        box=f'<geometry><box><size>0.32 {w} 2.8</size></box></geometry>'
        name='post'+str(len(self.boxes))
        xml=f'<sdf version="1.6"><model name="{name}"><static>true</static><link name="body"><collision name="col">{box}</collision><visual name="vis">{box}</visual></link></model></sdf>'
        self.boxes.append([x,y,w])
        self.event('spawn_request',box=self.boxes[-1],p=self.p.tolist())
        if self.case!='mission':
            self.watch=self.boxes[-1]
        self.hits={}
        old=self.rev
        self.spawn(name,xml,x+4,y+14,1.4)
        self.recover_route(old)

    def compute(self,fn,*args,**kwargs):
        return fn(*args,**kwargs)

    def recover_route(self,old):
        self.spin(4,lambda:self.rev>old and not self.active)
        self.pub.publish(packet(dict(goal_id=self.goal_id,revision=old,keys=[])))
        self.spin(.85)
        self.watch=None
        self.event('snapshot',count=len(self.keys))
        self.event("apf_input",stamp=stamp(self.measured),points=self.measured.width)
        start=self.p.tolist()
        route=dict(path=[start]+self.paths[1][self.index:],goal=self.target,start=start)
        trace,reason=self.compute(local_trial,self.vol,route,measured_cloud=self.measured)
        self.event('apf',reason=reason,trace=trace)
        if reason=='ARRIVED' and self.vol.segment(trace[-1],self.target)>0:
            self.accept(trace+[self.target],'APF')
            return
        # Preserve safe APF progress even when it cannot finish on its own.
        if self.case=='offset' and len(trace)>1:
            tail=recover(self.vol,trace[-1],self.target)
            if tail:
                self.accept(trace+tail[1:],'APF + LOCAL RECOVERY')
                return
        local=self.compute(recover,self.vol,start,self.target)
        if local and (self.rev==1 if self.case=="mission" else len(self.boxes)==1):
            self.accept(local,'LOCAL RECOVERY')
            return
        self.event('global_required',fallback_available=local is not None)
        self.state='REPLAN'
        before=self.goal_rx
        self.notice.publish(Bool(data=False))
        self.spin(.12)
        self.notice.publish(Bool(data=True))
        self.spin(5,lambda:self.goal_rx>before)
        self.request()

    def safe(self):
        if self.count_publishers('/planning/pos_cmd')!=1 or any(n.startswith('/fmu/in/') and self.count_publishers(n) for n,_ in self.get_topic_names_and_types()):
            raise RuntimeError('control conflict')
        if time.monotonic()-self.last_gt>.4 or any(abs(self.clock-self.samples.get(n,-100))>.6 for n in (('raw','registered','cost') if self.active else ('raw','registered'))):
            raise RuntimeError('feedback stale')

    def follow(self,until):
        # The APF node suppresses cost output on an empty path. Hold until it
        # has processed a cloud after the new path was published.
        after=self.samples.get('cost',0.)
        self.spin(3,lambda:self.samples.get('cost',0.)>after and time.monotonic()-self.last_gt<.2)
        initial=self.p.copy()
        moved=False
        end=time.monotonic()+getattr(self,"follow_timeout",65)
        while self.active and time.monotonic()<end:
            self.spin(.065)
            if not self.active:return
            self.safe()
            if not moved and math.dist(self.p,initial)>.005:
                moved=True
                self.event('motion',p=self.p.tolist())
            if until():return
            if self.advance():return
        raise TimeoutError('follow')

    def advance(self):
        target=self.active[self.index]
        d=math.dist(self.p,target)
        if d<.001:
            self.index+=1
            if self.index==len(self.active):
                self.state='ARRIVED'
                self.event('arrived',p=self.p.tolist())
                return True
            return False
        q=self.p+(target-self.p)*min(1.,.014/d)
        if self.vol.segment(self.p,q)<=0:raise RuntimeError('blocked step')
        self.send(q)


    def run(self,viz):
        spawn=self.sup.spawn
        world=render_kinematic_world(self.out/'scene.world')
        model=render_kinematic_iris_sdf(self.out/'iris.sdf')
        self.spin(.6)
        if self.count_publishers('/planning/pos_cmd')!=1 or self.get.service_is_ready():raise RuntimeError('busy')
        spawn('gz',['gzserver','-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so',str(world.resolve())])
        if not self.entity.wait_for_service(timeout_sec=35):raise RuntimeError('no Gazebo')
        self.spawn('iris_mid360',model.read_text(),4.,14.,1.555)
        sim=['--ros-args','-p','use_sim_time:=true']
        spawn('driver',['ros2','run','sky_sentinel_motion','kinematic_driver_node',*sim,'-p','initial_hover_z_cam:=1.5'])
        spawn('apf',['ros2','run','my_mission','local_cost_volume_apf',*sim])
        spawn('manager',[sys.executable,str(Path(os.environ.get('SKY_SENTINEL_UNDERLAY_ROOT','').strip() or '/workspace/mid360-uav-sim')/'drone_ws/src/my_mission/my_mission/global_replan_manager.py')])
        spawn('worker',[sys.executable,str(HERE.parent/'m2r1/live.py'),'--worker'])
        if viz:spawn('rviz',['rviz2','-d',str(HERE/'final.rviz'),*sim])
        if self.case=='geometry':
            spawn('tf',['ros2','run','tf2_ros','static_transform_publisher','0','0','0.16','0','0','0','body','mid360_s1_sensor'])
            spawn('octo',['ros2','run','octomap_server','octomap_server_node',*sim,'-p','frame_id:=camera_init','-p','base_frame_id:=body','-p','resolution:=0.15','-p','sensor_model.max_range:=5.0','-r','cloud_in:=/livox/lidar/pointcloud'])
        self.spin(20,lambda:len(self.samples)>=2 and self.pub.get_subscription_count() and self.cmd.get_subscription_count() and self.goal.get_subscription_count()>=2)
        self.safe()
        self.event('isolated',sources=self.count_publishers('/planning/pos_cmd'))
        g=PoseStamped()
        g.header.frame_id='camera_init'
        g.pose.position=Point(x=self.target[0],z=self.target[2])
        self.goal.publish(g)
        if not self.request():raise RuntimeError('initial route')
        self.spin(4 if viz else 1.)
        if self.case!='geometry':
            self.follow(lambda:self.p[0]>.19)
            if self.case=='sealed':self.insert(2.1,0.,3.)
            else:self.insert(1.35,.54,.24) if self.case=='offset' else self.insert(1.17,.03,.32)
            if self.case=='double':
                self.follow(lambda:abs(self.p[1])>.32)
                self.insert(1.18,float(np.sign(self.p[1])*1.05),.38)
        if self.active:self.follow(lambda:False)
        elif self.case=='sealed':self.event('stopped',p=self.p.tolist())
        else:raise RuntimeError('no replacement')
        self.spin(2)
        if self.case=='geometry':
            proc=spawn('capture',[sys.executable,str(HERE.parent/'m2/capture.py'),str(self.out/'scene.bt'),'--wait','1'])
            self.spin(15,lambda:proc.poll() is not None)
            if proc.returncode:raise RuntimeError('octomap')
        self.safe()
        self.event('end',p=self.p.tolist(),sources=self.count_publishers('/planning/pos_cmd'))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('case',choices=['geometry','offset','front','sealed','double'])
    parser.add_argument('out',type=Path)
    parser.add_argument('--viz',action='store_true')
    args=parser.parse_args()
    rclpy.init()
    trial=Trial(args.out,args.case)
    try:trial.run(args.viz)
    finally:
        try:trial.revoke()
        finally:
            trial.sup.stop_all()
            trial.log.close()
            trial.destroy_node()
            rclpy.shutdown()
