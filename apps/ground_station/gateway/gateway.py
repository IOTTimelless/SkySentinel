#!/usr/bin/env python3
import json, os, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
try:
 import rclpy
 from rclpy.node import Node
 from nav_msgs.msg import Odometry
 from sensor_msgs.msg import PointCloud2, Image, CameraInfo
 from rosgraph_msgs.msg import Clock
 from sky_sentinel_msgs.msg import MotionStatus, MissionSummary
 ROS=True
except Exception:
 ROS=False
BaseNode = Node if ROS else object
ROOT=Path(__file__).resolve().parents[1]; FRONTEND=ROOT/'frontend'; lock=threading.RLock(); clients=[]
state={'schema_version':'gcs.state.v1','gateway':{'mode':'OBSERVE_ONLY','source':'sky_sentinel_gcs_gateway','started_at':time.time()},'motion':None,'odom':None,'pointcloud':None,'camera':{'available':False},'mission':None,'health':{},'sources':{}}
def stamp(msg):
 h=getattr(msg,'header',None); s=getattr(h,'stamp',None)
 return float(s.sec)+float(s.nanosec)*1e-9 if s else None
def record(key,topic,msg,payload,typ):
 now=time.time(); ts=stamp(msg) or now
 with lock:
  state[key]=payload; state['sources'][key]={'topic':topic,'type':typ,'frame_id':getattr(getattr(msg,'header',None),'frame_id',''),'ros_time':ts,'received_at':now,'age_s':0.0,'online':True}; state['health'][key]=True; snap=json.loads(json.dumps(state)); listeners=list(clients)
 for q in listeners:
  try:q.append({'kind':'snapshot','data':snap})
  except Exception:pass
class GatewayNode(BaseNode):
 def __init__(self):
  if not ROS:
   raise RuntimeError('rclpy and SkySentinel ROS message packages are unavailable; run inside the verified ROS 2 environment')
  super().__init__('sky_sentinel_gcs_gateway')
  self.create_subscription(MotionStatus,'/sky_sentinel/motion/status',self.motion,10)
  self.create_subscription(Odometry,'/Odometry',self.odom,10)
  self.create_subscription(PointCloud2,'/cloud_registered',self.cloud,5)
  self.create_subscription(Image,'/drone/camera/image_raw',self.image,5)
  self.create_subscription(CameraInfo,'/drone/camera/camera_info',self.info,5)
  self.create_subscription(MissionSummary,'/sky_sentinel/mission/summary',self.mission,10)
  self.create_subscription(Clock,'/clock',self.clock,10)
  self.create_timer(1.0,self.health_tick)
 def motion(self,m):
  p={k:getattr(m,k) for k in ('backend_mode','motion_state','abort_phase','armed','offboard_active','landed','failsafe','ekf_ev_active','health_ok','active_goal_id','active_path_revision','active_waypoint_index','total_waypoints','goal_status','distance_to_goal_m','yaw_error_rad','detail')}; q=m.world_pose.position; p['world_pose']={'x':q.x,'y':q.y,'z':q.z}; v=m.velocity_world; p['velocity']={'x':v.x,'y':v.y,'z':v.z}; record('motion','/sky_sentinel/motion/status',m,p,'sky_sentinel_msgs/msg/MotionStatus')
 def odom(self,m):
  q=m.pose.pose.position; v=m.twist.twist.linear; record('odom','/Odometry',m,{'position':{'x':q.x,'y':q.y,'z':q.z},'speed':(v.x*v.x+v.y*v.y+v.z*v.z)**0.5,'frame_id':m.header.frame_id,'child_frame_id':m.child_frame_id},'nav_msgs/msg/Odometry')
 def cloud(self,m): record('pointcloud','/cloud_registered',m,{'count':int(m.width*m.height),'width':int(m.width),'height':int(m.height),'point_step':int(m.point_step),'frame_id':m.header.frame_id},'sensor_msgs/msg/PointCloud2')
 def image(self,m): record('camera','/drone/camera/image_raw',m,{'available':True,'width':int(m.width),'height':int(m.height),'encoding':m.encoding},'sensor_msgs/msg/Image')
 def info(self,m):
  with lock: state['camera'].update({'available':True,'width':int(m.width),'height':int(m.height),'fx':float(m.k[0]),'fy':float(m.k[4])})
 def mission(self,m): record('mission','/sky_sentinel/mission/summary',m,{'mission_id':m.mission_id,'mission_state':m.mission_state,'total_devices':m.total_devices,'completed_devices':m.completed_devices,'abnormal_devices':m.abnormal_devices,'failed_devices':m.failed_devices,'skipped_devices':m.skipped_devices,'report_markdown_path':m.report_markdown_path},'sky_sentinel_msgs/msg/MissionSummary')
 def clock(self,m):
  with lock: state['sources']['clock']={'topic':'/clock','type':'rosgraph_msgs/msg/Clock','ros_time':m.clock.sec+m.clock.nanosec*1e-9,'received_at':time.time(),'age_s':0.0,'online':True}
 def health_tick(self):
  now=time.time()
  with lock:
   for k,v in state['sources'].items(): v['age_s']=now-v.get('received_at',now); v['online']=v['age_s']<2.0; state['health'][k]=v['online']
def snapshot():
 with lock:return json.loads(json.dumps(state))
class Handler(BaseHTTPRequestHandler):
 def log_message(self,*a):pass
 def send_json(self,obj,code=200):
  b=json.dumps(obj,ensure_ascii=False).encode(); self.send_response(code); self.send_header('Content-Type','application/json'); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b)
 def do_GET(self):
  if self.path=='/api/state': return self.send_json(snapshot())
  if self.path=='/api/health': return self.send_json({'ok':True,'mode':'OBSERVE_ONLY','ros':ROS,'sources':snapshot()['sources']})
  if self.path=='/events':
   self.send_response(200); self.send_header('Content-Type','text/event-stream'); self.send_header('Cache-Control','no-cache'); self.send_header('Connection','keep-alive'); self.end_headers(); q=[]
   with lock: clients.append(q)
   try:
    self.wfile.write(('data: '+json.dumps({'kind':'snapshot','data':snapshot()},ensure_ascii=False)+'\n\n').encode()); self.wfile.flush()
    while True:
     if q: self.wfile.write(('data: '+json.dumps(q.pop(0),ensure_ascii=False)+'\n\n').encode()); self.wfile.flush()
     else: time.sleep(.25)
   except (BrokenPipeError,ConnectionError): pass
   finally:
    with lock:
     if q in clients: clients.remove(q)
   return
  if self.path in ('/','/index.html'):
   b=(FRONTEND/'index.html').read_bytes(); self.send_response(200); self.send_header('Content-Type','text/html'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b); return
  if self.path in ('/app.js','/style.css'):
   p=FRONTEND/self.path.lstrip('/'); b=p.read_bytes(); self.send_response(200); self.send_header('Content-Type','text/javascript' if p.suffix=='.js' else 'text/css'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b); return
  self.send_error(404)
 def do_POST(self): self.send_json({'accepted':False,'error':'GCS-1 is read-only; control endpoints are not enabled'},403)
def main():
 if not ROS:
  raise SystemExit('GCS gateway requires the verified ROS 2 environment (rclpy and sky_sentinel_msgs)')
 port=int(os.environ.get('GCS_PORT','8765')); rclpy.init(); node=GatewayNode(); server=ThreadingHTTPServer(('127.0.0.1',port),Handler); threading.Thread(target=server.serve_forever,daemon=True).start(); print('GCS gateway listening http://127.0.0.1:'+str(port)+' mode=OBSERVE_ONLY ros='+str(ROS),flush=True)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:server.shutdown(); node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
