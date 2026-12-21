#!/usr/bin/env python3
import base64, json, math, os, threading, time
import sys
try:
 import yaml
except Exception:
 yaml = None
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
try:
 import rclpy
 from rclpy.node import Node
 from geometry_msgs.msg import Pose
 from nav_msgs.msg import Odometry
 from sensor_msgs.msg import PointCloud2, Image, CameraInfo
 from rosgraph_msgs.msg import Clock
 from std_msgs.msg import String
 from sky_sentinel_msgs.msg import MotionStatus, MissionSummary
 from sky_sentinel_msgs.srv import ExecutePath, MotionCommand, TriggerMission, PlanRoute, ExplorationCommand
 sys.path.insert(0, str(Path(__file__).resolve().parent))
 from control_policy import ControlPolicy, ControlRejection
 ROS=True
except Exception:
 ROS=False
BaseNode = Node if ROS else object
MODE = os.environ.get('GCS_MODE', 'OBSERVE_ONLY').upper()
ROOT=Path(__file__).resolve().parents[1]; FRONTEND=ROOT/'frontend'; lock=threading.RLock(); clients=[]
state={'schema_version':'gcs.state.v1','gateway':{'mode':MODE,'source':'sky_sentinel_gcs_gateway','started_at':time.time()},'motion':None,'odom':None,'trajectory':[],'pointcloud':None,'camera':{'available':False},'mission':None,'mission_state':None,'exploration':None,'mission_targets':[],'health':{},'sources':{}}
bridge = None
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
  cfg=ROOT.parent/'..'/'drone_ws'/'src'/'sky_sentinel_mission'/'config'/'inspection_mission_default.yaml'
  cfg=cfg.resolve()
  if yaml and cfg.is_file():
   try:
    data=yaml.safe_load(cfg.read_text()) or {}
    state['mission_targets']=[{k:item.get(k) for k in ('device_id','device_type','world_position','observation_pose','priority')} for item in data.get('targets',[])]
   except Exception as exc: self.get_logger().warning(f'failed to load mission targets: {exc}')
  self.policy = ControlPolicy(MODE)
  self.command_client = self.create_client(MotionCommand, '/sky_sentinel/motion/command')
  self.path_client = self.create_client(ExecutePath, '/sky_sentinel/motion/execute_path')
  self.mission_client = self.create_client(TriggerMission, '/sky_sentinel/mission/trigger')
  self.plan_client = self.create_client(PlanRoute, '/sky_sentinel/navigation/plan_route')
  self.explore_client = self.create_client(ExplorationCommand, '/sky_sentinel/mode_a/command')
  self.create_subscription(MotionStatus,'/sky_sentinel/motion/status',self.motion,10)
  self.create_subscription(Odometry,'/Odometry',self.odom,10)
  self.create_subscription(PointCloud2,'/cloud_registered',self.cloud,5)
  self.create_subscription(Image,'/drone/camera/image_raw',self.image,5)
  self.create_subscription(CameraInfo,'/drone/camera/camera_info',self.info,5)
  self.create_subscription(MissionSummary,'/sky_sentinel/mission/summary',self.mission_msg,10)
  self.create_subscription(String,'/sky_sentinel/mission/state',self.mission_state,10)
  self.create_subscription(String,'/sky_sentinel/mode_a/status',self.exploration,10)
  self.create_subscription(Clock,'/clock',self.clock,10)
  self.create_timer(1.0,self.health_tick)
 def motion(self,m):
  p={k:getattr(m,k) for k in ('backend_mode','motion_state','abort_phase','armed','offboard_active','landed','failsafe','ekf_ev_active','health_ok','active_goal_id','active_path_revision','active_waypoint_index','total_waypoints','goal_status','distance_to_goal_m','yaw_error_rad','detail')}; q=m.world_pose.position; p['world_pose']={'x':q.x,'y':q.y,'z':q.z}; v=m.velocity_world; p['velocity']={'x':v.x,'y':v.y,'z':v.z}; record('motion','/sky_sentinel/motion/status',m,p,'sky_sentinel_msgs/msg/MotionStatus')
 def odom(self,m):
  q=m.pose.pose.position; v=m.twist.twist.linear; payload={'position':{'x':q.x,'y':q.y,'z':q.z},'speed':(v.x*v.x+v.y*v.y+v.z*v.z)**0.5,'frame_id':m.header.frame_id,'child_frame_id':m.child_frame_id}; record('odom','/Odometry',m,payload,'nav_msgs/msg/Odometry')
  with lock:
   state['trajectory'].append({'x':q.x,'y':q.y,'z':q.z,'ros_time':stamp(m) or time.time()}); state['trajectory']=state['trajectory'][-500:]
 def cloud(self,m): record('pointcloud','/cloud_registered',m,{'count':int(m.width*m.height),'width':int(m.width),'height':int(m.height),'point_step':int(m.point_step),'frame_id':m.header.frame_id},'sensor_msgs/msg/PointCloud2')
 def image(self,m):
  payload={'available':True,'width':int(m.width),'height':int(m.height),'encoding':m.encoding}
  if m.encoding.lower() in ('rgb8','bgr8') and m.step == m.width * 3:
   payload['data_b64']=base64.b64encode(bytes(m.data)).decode('ascii')
  record('camera','/drone/camera/image_raw',m,payload,'sensor_msgs/msg/Image')
 def info(self,m):
  with lock: state['camera'].update({'available':True,'width':int(m.width),'height':int(m.height),'fx':float(m.k[0]),'fy':float(m.k[4])})
 def mission_msg(self,m): record('mission','/sky_sentinel/mission/summary',m,{'mission_id':m.mission_id,'mission_state':m.mission_state,'total_devices':m.total_devices,'completed_devices':m.completed_devices,'abnormal_devices':m.abnormal_devices,'failed_devices':m.failed_devices,'skipped_devices':m.skipped_devices,'report_markdown_path':m.report_markdown_path},'sky_sentinel_msgs/msg/MissionSummary')
 def mission_state(self,m):
  try: payload=json.loads(m.data)
  except (TypeError,json.JSONDecodeError): payload={'raw':m.data}
  record('mission_state','/sky_sentinel/mission/state',m,payload,'std_msgs/msg/String')
 def exploration(self,m):
  try: payload=json.loads(m.data)
  except (TypeError,json.JSONDecodeError): payload={'raw':m.data}
  record('exploration','/sky_sentinel/mode_a/status',m,payload,'std_msgs/msg/String')
 def clock(self,m):
  with lock: state['sources']['clock']={'topic':'/clock','type':'rosgraph_msgs/msg/Clock','ros_time':m.clock.sec+m.clock.nanosec*1e-9,'received_at':time.time(),'age_s':0.0,'online':True}
 def health_tick(self):
  now=time.time()
  with lock:
   for k,v in state['sources'].items(): v['age_s']=now-v.get('received_at',now); v['online']=v['age_s']<2.0; state['health'][k]=v['online']
 def _wait(self, client, request, timeout=8.0):
  if not client.wait_for_service(timeout_sec=1.0):
   return {'accepted': False, 'message': 'service_unavailable'}
  future = client.call_async(request)
  deadline = time.monotonic() + timeout
  while not future.done() and time.monotonic() < deadline:
   time.sleep(0.02)
  if not future.done():
   return {'accepted': False, 'message': 'service_timeout'}
  response = future.result()
  return {k: getattr(response, k) for k in ('accepted','message','motion_state','current_state','state','active_revision') if hasattr(response,k)}
 def command(self, payload):
  status = snapshot()['sources'].get('motion')
  decision = self.policy.validate_command(payload.get('command'), status)
  req = MotionCommand.Request(); req.command = decision.command; req.target_z_world = float(payload.get('target_z_world', 1.5)); req.reason = str(payload.get('reason','GCS-2'))
  return self._wait(self.command_client, req)
 def path(self, payload):
  revision = self.policy.validate_path(payload)
  req = ExecutePath.Request(); req.goal_id = str(payload.get('goal_id', f'gcs_path_{revision}')); req.path_revision = revision; req.frame_id = str(payload.get('frame_id','world'))
  for point in payload['waypoints']:
   pose = Pose(); pose.position.x=float(point['x']); pose.position.y=float(point['y']); pose.position.z=float(point['z']); yaw=float(point.get('yaw',0.0)); pose.orientation.z=math.sin(yaw/2.0); pose.orientation.w=math.cos(yaw/2.0); req.waypoints.append(pose)
  req.max_speed_mps=float(payload.get('max_speed_mps',0.6)); req.yaw_rate_radps=float(payload.get('yaw_rate_radps',0.8)); req.position_tolerance_m=float(payload.get('position_tolerance_m',0.18)); req.yaw_tolerance_rad=float(payload.get('yaw_tolerance_rad',0.12)); req.settle_time_s=float(payload.get('settle_time_s',0.5)); req.timeout_s=float(payload.get('timeout_s',120.0))
  result = self._wait(self.path_client, req)
  if result.get('accepted'): self.policy.accept_revision(revision)
  return result
 def mission_control(self, payload):
  if MODE != 'KINEMATIC': raise ControlRejection('mission control requires KINEMATIC mode')
  if not snapshot()['sources'].get('motion',{}).get('online'): raise ControlRejection('motion status is missing or stale')
  req = TriggerMission.Request(); req.command=str(payload.get('command','')).upper(); req.mission_id=str(payload.get('mission_id','gcs2')); req.mission_config_path=str(payload.get('mission_config_path',''))
  if req.command == 'START':
   if not self.mission_client.wait_for_service(timeout_sec=2.0): return {'accepted':False,'message':'mission_service_unavailable'}
   def invoke():
    self._wait(self.mission_client, req, timeout=360.0)
   threading.Thread(target=invoke, daemon=True).start()
   return {'accepted':True,'message':'mission_start_requested','current_state':'STARTING'}
  return self._wait(self.mission_client, req)
 def plan_path(self, payload):
  if MODE != 'KINEMATIC': raise ControlRejection('planning control requires KINEMATIC mode')
  points=payload.get('waypoints') or []
  if len(points)<2: raise ValueError('at least two waypoints are required')
  def pose(point):
   p=Pose(); p.position.x=float(point['x']); p.position.y=float(point['y']); p.position.z=float(point['z']); yaw=float(point.get('yaw',0.0)); p.orientation.z=math.sin(yaw/2.0); p.orientation.w=math.cos(yaw/2.0); return p
  req=PlanRoute.Request(); req.goal_id=str(payload.get('goal_id','gcs_plan')); req.frame_id='world'; req.start=pose(points[0]); req.goal=pose(points[-1])
  if not self.plan_client.wait_for_service(timeout_sec=2.0): return {'feasible':False,'message':'planner_service_unavailable','planner':'sky_sentinel_navigation'}
  fut=self.plan_client.call_async(req); deadline=time.monotonic()+20.0
  while not fut.done() and time.monotonic()<deadline: time.sleep(0.02)
  if not fut.done(): return {'feasible':False,'message':'planner_service_timeout','planner':'sky_sentinel_navigation'}
  out=fut.result(); result={'feasible':bool(out.feasible),'path_revision':int(out.path_revision),'message':out.message,'map_version':out.map_version,'min_clearance_m':float(out.min_clearance_m),'length_m':float(out.length_m),'planner':'sky_sentinel_navigation','waypoints':[]}
  for p in out.waypoints:
   yaw=math.atan2(2.0*(p.orientation.w*p.orientation.z),1.0-2.0*p.orientation.z*p.orientation.z); result['waypoints'].append({'x':p.position.x,'y':p.position.y,'z':p.position.z,'yaw':yaw})
  return result
 def exploration_control(self, payload):
  if MODE != 'KINEMATIC': raise ControlRejection('exploration control requires KINEMATIC mode')
  if snapshot()['sources'].get('motion',{}).get('online') is not True: raise ControlRejection('motion status is missing or stale')
  req=ExplorationCommand.Request(); req.command=str(payload.get('command','')).upper()
  return self._wait(self.explore_client, req, timeout=10.0)
def snapshot():
 with lock:return json.loads(json.dumps(state))
class Handler(BaseHTTPRequestHandler):
 def log_message(self,*a):pass
 def send_json(self,obj,code=200):
  b=json.dumps(obj,ensure_ascii=False).encode(); self.send_response(code); self.send_header('Content-Type','application/json'); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b)
 def do_GET(self):
  if self.path=='/api/state': return self.send_json(snapshot())
  if self.path=='/api/mission/targets': return self.send_json({'targets':snapshot().get('mission_targets',[]),'source':'sky_sentinel_mission/config/inspection_mission_default.yaml'})
  if self.path=='/api/health': return self.send_json({'ok':True,'mode':MODE,'ros':ROS,'sources':snapshot()['sources']})
  if self.path=='/api/camera/frame':
   d=snapshot().get('camera') or {}; return self.send_json({'available':bool(d.get('data_b64')),'width':d.get('width'),'height':d.get('height'),'encoding':d.get('encoding'),'data_b64':d.get('data_b64')})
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
 def do_POST(self):
  if self.path not in ('/api/control/command','/api/control/path','/api/control/mission','/api/plan/path','/api/control/exploration'):
   return self.send_json({'accepted':False,'error':'unknown control endpoint'},404)
  try:
   size=int(self.headers.get('Content-Length','0')); payload=json.loads(self.rfile.read(size) or b'{}')
   if bridge is None: raise ControlRejection('gateway is not ready')
   result = bridge.command(payload) if self.path == '/api/control/command' else bridge.path(payload) if self.path == '/api/control/path' else bridge.mission_control(payload) if self.path == '/api/control/mission' else bridge.plan_path(payload) if self.path == '/api/plan/path' else bridge.exploration_control(payload)
   return self.send_json(result, 200 if result.get('accepted') else 503)
  except ControlRejection as exc:
   return self.send_json({'accepted':False,'error':str(exc)}, 409)
  except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
   return self.send_json({'accepted':False,'error':f'invalid request: {exc}'}, 400)
  except Exception as exc:
   return self.send_json({'accepted':False,'error':f'control failure: {exc}'}, 503)
def main():
 if not ROS:
  raise SystemExit('GCS gateway requires the verified ROS 2 environment (rclpy and sky_sentinel_msgs)')
 global bridge
 host=os.environ.get('GCS_BIND_HOST','127.0.0.1'); port=int(os.environ.get('GCS_PORT','8765')); rclpy.init(); node=GatewayNode(); bridge=node; server=ThreadingHTTPServer((host,port),Handler); threading.Thread(target=server.serve_forever,daemon=True).start(); print('GCS gateway listening http://'+host+':'+str(port)+' mode='+MODE+' ros='+str(ROS),flush=True)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:server.shutdown(); node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
