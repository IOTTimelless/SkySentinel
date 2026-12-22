#!/usr/bin/env python3
import json, math, os, sqlite3, threading, time, uuid
from copy import deepcopy
if __package__:
 from .control_policy import ControlPolicy, ControlRejection
else:
 from control_policy import ControlPolicy, ControlRejection
try:
 import yaml
except Exception:
 yaml = None
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
try:
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import qos_profile_sensor_data
 from rclpy.time import Time
 from sensor_msgs_py.point_cloud2 import read_points
 from tf2_ros import Buffer, TransformListener, TransformException
 from geometry_msgs.msg import Pose
 from nav_msgs.msg import Odometry
 from sensor_msgs.msg import PointCloud2, Image, CameraInfo, Imu
 from rosgraph_msgs.msg import Clock
 from std_msgs.msg import String
 from sky_sentinel_msgs.msg import MotionStatus, MissionSummary, NavigationMapSlice, PerceptionResult
 from sky_sentinel_msgs.srv import ExecutePath, MotionCommand, TriggerMission, PlanRoute, ExplorationCommand
 from sky_sentinel_msgs.srv import InspectDevice
 ROS=True
except Exception:
 ROS=False
try:
 import cv2
 import numpy as np
except Exception:
 cv2 = None
 np = None
try:
 from .archive_store import ArchiveStore
except ImportError:
 from archive_store import ArchiveStore
BaseNode = Node if ROS else object
MODE = os.environ.get('GCS_MODE', 'OBSERVE_ONLY').upper()
ROOT=Path(__file__).resolve().parents[1]; FRONTEND=ROOT/'frontend'; lock=threading.RLock()
HEALTH_REQUIRED_SOURCES = ('clock', 'motion', 'odom', 'camera', 'camera_info', 'pointcloud', 'tf')
HEALTH_SERVICE_KEYS = ('motion_command', 'execute_path', 'plan_route', 'mission_trigger', 'exploration_command', 'inspect_device')
camera_frame = None
state={'schema_version':'gcs.state.v1','gateway':{'mode':MODE,'source':'sky_sentinel_gcs_gateway','started_at':time.time()},'motion':None,'odom':None,'trajectory':[],'pointcloud':None,'camera':{'available':False},'mission':None,'mission_state':None,'exploration':None,'mission_targets':[],'health':{},'sources':{}}
bridge = None
archive = None
archive_error = None
sse_clients = 0
def stamp(msg):
 h=getattr(msg,'header',None); s=getattr(h,'stamp',None)
 return float(s.sec)+float(s.nanosec)*1e-9 if s else None
def record(key,topic,msg,payload,typ):
 with lock:
  prior = state['sources'].get(key, {})
  state[key] = payload
  state['sources'][key] = {
   'topic': topic, 'type': typ, 'frame_id': getattr(getattr(msg, 'header', None), 'frame_id', ''),
   'ros_time': stamp(msg), 'received_at': time.time(), 'received_monotonic': time.monotonic(),
   'sequence': prior.get('sequence', 0) + 1,
  }
class GatewayNode(BaseNode):
 def __init__(self):
  if not ROS:
   raise RuntimeError('rclpy and SkySentinel ROS message packages are unavailable; run inside the verified ROS 2 environment')
  super().__init__('sky_sentinel_gcs_gateway')
  default_cfg=ROOT.parent/'..'/'drone_ws'/'src'/'sky_sentinel_mission'/'config'/'inspection_mission_default.yaml'
  cfg=Path(os.getenv('GCS_MISSION_MANIFEST', str(default_cfg))).resolve()
  if yaml and cfg.is_file():
   try:
    data=yaml.safe_load(cfg.read_text()) or {}
    state['mission_target_source']=cfg.name
    state['mission_targets']=[{k:item.get(k) for k in ('device_id','device_type','world_position','observation_pose','priority')} for item in data.get('targets',[])]
   except Exception as exc: self.get_logger().warning(f'failed to load mission targets: {exc}')
  self.policy = ControlPolicy(MODE)
  self.command_client = self.create_client(MotionCommand, '/sky_sentinel/motion/command')
  self.path_client = self.create_client(ExecutePath, '/sky_sentinel/motion/execute_path')
  self.mission_client = self.create_client(TriggerMission, '/sky_sentinel/mission/trigger')
  self.plan_client = self.create_client(PlanRoute, '/sky_sentinel/navigation/plan_route')
  self.explore_client = self.create_client(ExplorationCommand, '/sky_sentinel/mode_a/command')
  self.inspect_client = self.create_client(InspectDevice, '/sky_sentinel/perception/inspect_device')
  self.create_subscription(MotionStatus,'/sky_sentinel/motion/status',self.motion,10)
  self.create_subscription(NavigationMapSlice, '/sky_sentinel/navigation/map_slice', self.map_slice, 1)
  self.create_subscription(Odometry,'/Odometry',self.odom,10)
  self.tf_buffer = Buffer()
  self.tf_listener = TransformListener(self.tf_buffer, self)
  self.tf_target_frame = os.getenv('GCS_TF_TARGET_FRAME', 'camera_init')
  self.last_cloud = 0.0
  self.create_subscription(PointCloud2, '/cloud_registered', self.cloud, qos_profile_sensor_data)
  self.create_subscription(Image,'/drone/camera/image_raw',self.image,qos_profile_sensor_data)
  self.create_subscription(CameraInfo,'/drone/camera/camera_info',self.info,qos_profile_sensor_data)
  self.create_subscription(Imu,'/drone/imu/data',self.imu,qos_profile_sensor_data)
  self.create_subscription(MissionSummary,'/sky_sentinel/mission/summary',self.mission_msg,10)
  self.create_subscription(String,'/sky_sentinel/mission/state',self.mission_state,10)
  self.create_subscription(String,'/sky_sentinel/mode_a/status',self.exploration,10)
  self.create_subscription(PerceptionResult, '/sky_sentinel/perception/result', self.perception_result, 10)
  self.create_subscription(String,'/sky_sentinel/navigation/map_handover',self.map_handover,10)
  self.create_subscription(Clock,'/clock',self.clock,qos_profile_sensor_data)
  self.control_lock = threading.Lock()
  self.pending_plan = None
  self.commands = {}
  self.kinematic_cfg = cfg
  self.mission_future = None
  self.recording = None
  self.home = None
  if configured_home := os.environ.get('GCS_HOME_WORLD'):
   coordinates = [float(value) for value in configured_home.split(',')]
   if len(coordinates) != 4 or not all(map(math.isfinite, coordinates)):
    raise ValueError('GCS_HOME_WORLD must contain finite x,y,z,yaw')
   self.home = dict(zip(('x', 'y', 'z', 'yaw'), coordinates))
  with lock:
   state['gateway']['vertical_pad'] = MODE == 'KINEMATIC' and os.getenv('GCS_VERTICAL_PAD') == '1'
   state['gateway']['return_home_available'] = MODE == 'KINEMATIC' and self.home is not None
  global archive, archive_error
  archive_root = os.getenv('GCS_ARCHIVE_DIR', str(ROOT.parent / 'logs' / 'gcs3_archive'))
  try:
   archive = ArchiveStore(archive_root)
   archive_error = None
  except (OSError, sqlite3.Error, ValueError) as exc:
   archive = None
   archive_error = f'{type(exc).__name__}: {exc}'
   self.get_logger().error(f'archive store unavailable at {archive_root}: {archive_error}')
 def map_slice(self, message):
  grid = message.grid
  width, height = grid.info.width, grid.info.height
  if grid.header.frame_id != 'world' or not 0 < width * height <= 100000 or len(grid.data) != width * height:
   return
  origin = grid.info.origin.position
  record('map_slice', '/sky_sentinel/navigation/map_slice', grid, {
   'map_version': message.map_version, 'resolution': grid.info.resolution,
   'width': width, 'height': height, 'origin': [origin.x, origin.y, origin.z],
   'occupied': [index for index, value in enumerate(grid.data) if value == 100],
  }, 'sky_sentinel_msgs/msg/NavigationMapSlice')
 def motion(self,m):
  p={k:getattr(m,k) for k in ('backend_mode','motion_state','abort_phase','armed','offboard_active','landed','failsafe','ekf_ev_active','health_ok','active_goal_id','active_path_revision','active_waypoint_index','total_waypoints','goal_status','distance_to_goal_m','yaw_error_rad','detail')}; q=m.world_pose.position; p['world_pose']={'x':q.x,'y':q.y,'z':q.z}; p['orientation']={k:getattr(m.world_pose.orientation,k) for k in ('x','y','z','w')}; v=m.velocity_world; p['velocity']={'x':v.x,'y':v.y,'z':v.z}; record('motion','/sky_sentinel/motion/status',m,p,'sky_sentinel_msgs/msg/MotionStatus')
  if m.header.frame_id == 'world':
   with lock:
    track = state.setdefault('world_trajectory', [])
    if not track or math.dist(tuple(track[-1][k] for k in ('x','y','z')), (q.x,q.y,q.z)) >= 0.02:
     track.append(p['world_pose'])
     del track[:-500]
 def odom(self,m):
  q=m.pose.pose.position; v=m.twist.twist.linear; payload={'position':{'x':q.x,'y':q.y,'z':q.z},'speed':(v.x*v.x+v.y*v.y+v.z*v.z)**0.5,'frame_id':m.header.frame_id,'child_frame_id':m.child_frame_id}; record('odom','/Odometry',m,payload,'nav_msgs/msg/Odometry')
  with lock:
   state['trajectory'].append({'x':q.x,'y':q.y,'z':q.z,'ros_time':stamp(m) or time.time()}); state['trajectory']=state['trajectory'][-500:]
 def cloud(self,m):
  now = time.monotonic()
  if now - self.last_cloud < 0.25:
   return
  self.last_cloud = now
  count = m.width * m.height
  payload = {'count': count, 'frame_id': m.header.frame_id, 'display_frame': None, 'points': []}
  try:
   if m.header.frame_id == 'world':
    offset, rotation = (0, 0, 0), (0, 0, 0, 1)
   else:
    transform = self.tf_buffer.lookup_transform('world', m.header.frame_id, Time.from_msg(m.header.stamp)).transform
    t, q = transform.translation, transform.rotation
    offset, rotation = (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)
   qx, qy, qz, qw = rotation
   for point in read_points(m, field_names=('x', 'y', 'z'))[::max(1, (count + 799) // 800)]:
    x, y, z = (float(point[k]) for k in ('x', 'y', 'z'))
    if not all(map(math.isfinite, (x, y, z))):
     continue
    a, b, c = 2 * (qy * z - qz * y), 2 * (qz * x - qx * z), 2 * (qx * y - qy * x)
    rotated = (x + qw*a + qy*c - qz*b, y + qw*b + qz*a - qx*c, z + qw*c + qx*b - qy*a)
    payload['points'].append([round(v + shift, 3) for v, shift in zip(rotated, offset)])
   payload['display_frame'] = 'world'
  except (TransformException, ValueError, AssertionError):
   pass
  record('pointcloud', '/cloud_registered', m, payload, 'sensor_msgs/msg/PointCloud2')
 def image(self,m):
  global camera_frame
  encoding = m.encoding.lower()
  valid = (encoding in ('rgb8', 'bgr8') and 0 < m.width <= 4096 and 0 < m.height <= 4096
           and m.step >= m.width * 3 and len(m.data) == m.step * m.height)
  with lock:
   camera_frame = bytes(m.data) if valid else None
   record('camera', '/drone/camera/image_raw', m, {
    'available': valid, 'width': m.width, 'height': m.height, 'step': m.step, 'encoding': encoding,
   }, 'sensor_msgs/msg/Image')
 def info(self,m):
  record('camera_info', '/drone/camera/camera_info', m, {'fx': float(m.k[0]), 'fy': float(m.k[4])},
         'sensor_msgs/msg/CameraInfo')
 def imu(self,m):
  linear = m.linear_acceleration
  angular = m.angular_velocity
  record('imu', '/drone/imu/data', m, {
   'linear_acceleration': {'x': linear.x, 'y': linear.y, 'z': linear.z},
   'angular_velocity': {'x': angular.x, 'y': angular.y, 'z': angular.z},
   'orientation': {'x': m.orientation.x, 'y': m.orientation.y, 'z': m.orientation.z, 'w': m.orientation.w},
  }, 'sensor_msgs/msg/Imu')
 def mission_msg(self,m):
  payload = {'mission_id':m.mission_id,'mission_state':m.mission_state,'total_devices':m.total_devices,'completed_devices':m.completed_devices,'abnormal_devices':m.abnormal_devices,'failed_devices':m.failed_devices,'skipped_devices':m.skipped_devices,'report_markdown_path':m.report_markdown_path}
  record('mission','/sky_sentinel/mission/summary',m,payload,'sky_sentinel_msgs/msg/MissionSummary')
  if archive is not None and m.mission_id:
   terminal = str(m.mission_state).upper()
   if terminal in ('COMPLETED', 'PARTIAL', 'FAILED', 'ABORTED', 'CANCELLED'):
    archive.finish_mission(m.mission_id, terminal, ros_time=snapshot().get('clock'))
 def mission_state(self,m):
  try: payload=json.loads(m.data)
  except (TypeError,json.JSONDecodeError): payload={'raw':m.data}
  record('mission_state','/sky_sentinel/mission/state',m,payload,'std_msgs/msg/String')
 def perception_result(self, m):
  """Persist typed perception feedback; the message remains the inference source."""
  payload = {
   'inspection_id': m.inspection_id, 'device_id': m.device_id, 'device_type': m.device_type,
   'detection_status': m.detection_status, 'device_state': m.device_state,
   'anomaly_type': m.anomaly_type, 'diagnostic_status': m.diagnostic_status,
   'confidence': float(m.confidence), 'diagnostic_message': m.diagnostic_message,
   'image_timestamp_sec': float(m.image_timestamp.sec) + float(m.image_timestamp.nanosec) * 1e-9,
  }
  record('perception_result', '/sky_sentinel/perception/result', m, payload, 'sky_sentinel_msgs/msg/PerceptionResult')
  if archive is None or not m.inspection_id:
   return
  mission = snapshot().get('mission') or {}
  mission_id = mission.get('mission_id') if isinstance(mission, dict) else None
  if not mission_id:
   mission_state = snapshot().get('mission_state') or {}
   mission_id = mission_state.get('mission_id') if isinstance(mission_state, dict) else None
  try:
   inspection_status = 'ANOMALY_DETECTED' if m.device_state == 'ABNORMAL' else 'COMPLETED' if m.detection_status == 'DETECTED' and m.diagnostic_status in ('NORMAL', 'ANOMALY_SUSPECTED') else 'FAILED'
   archive.upsert_inspection(m.inspection_id, mission_id=mission_id, device_id=m.device_id or 'UNASSIGNED', device_type=m.device_type or 'unknown', status=inspection_status, result=payload, diagnostic_status=m.diagnostic_status, confidence=m.confidence)
   asset_id = None
   image_path = Path(m.image_path) if m.image_path else None
   if image_path and image_path.is_file():
    asset = archive.add_media(image_path.read_bytes(), kind='raw_image', mission_id=mission_id, inspection_id=m.inspection_id, extension=image_path.suffix or '.jpg', mime_type='image/jpeg', ros_time=payload['image_timestamp_sec'], frame_id=m.header.frame_id)
    asset_id = asset['asset_id']
   annotated_path = Path(m.annotated_image_path) if getattr(m, 'annotated_image_path', '') else None
   if annotated_path and annotated_path.is_file():
    archive.add_media(annotated_path.read_bytes(), kind='annotated_image', mission_id=mission_id, inspection_id=m.inspection_id, extension=annotated_path.suffix or '.jpg', mime_type='image/jpeg', ros_time=payload['image_timestamp_sec'], frame_id=m.header.frame_id, metadata={'source': 'sky_sentinel_perception'})
   archive.add_detection(m.inspection_id, payload, asset_id)
  except (OSError, ValueError, TypeError, sqlite3.IntegrityError) as exc:
   self.get_logger().warning(f'failed to archive perception result {m.inspection_id}: {exc}')
 def map_handover(self,m):
  try: payload=json.loads(m.data)
  except json.JSONDecodeError: return
  record('map_handover','/sky_sentinel/navigation/map_handover',m,payload,'std_msgs/msg/String')
 def exploration(self,m):
  try: payload=json.loads(m.data)
  except (TypeError,json.JSONDecodeError): payload={'raw':m.data}
  record('exploration','/sky_sentinel/mode_a/status',m,payload,'std_msgs/msg/String')
  with lock:
   external = (state['motion'] or {}).get('motion_state') == 'EXTERNAL_TRAJ'
  if (MODE == 'KINEMATIC' and payload.get('terminated') and not payload.get('handover_pending')
      and external and self.command_client.service_is_ready()):
   hold = MotionCommand.Request()
   hold.command = 'DISABLE_EXTERNAL_TRAJ'
   self.command_client.call_async(hold)
 def clock(self,m):
  value = m.clock.sec + m.clock.nanosec * 1e-9
  record('clock', '/clock', m, value, 'rosgraph_msgs/msg/Clock')
  with lock:
   state['sources']['clock']['ros_time'] = value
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
 def motion_feedback(self, *, allow_mission=False, allow_exploration=False):
  data = snapshot()
  motion = data.get('motion')
  if not allow_mission and ((self.mission_future is not None and not self.mission_future.done())
                            or (data.get('mission_state') or {}).get('active')):
   raise ControlRejection('Motion ownership is reserved by the active mission')
  if MODE != 'KINEMATIC' or not motion or motion['backend_mode'] != 'KINEMATIC':
   raise ControlRejection('fresh KINEMATIC motion feedback is required')
  if not motion['health_ok'] or motion['failsafe'] or not data.get('health', {}).get('clock'):
   raise ControlRejection('motion or simulation clock is unhealthy')
  if self.count_publishers('/sky_sentinel/motion/status') != 1:
   raise ControlRejection('exactly one Motion status publisher is required')
  if not allow_exploration and self.count_publishers('/planning/pos_cmd'):
   raise ControlRejection('browser paths require exclusive Motion ownership')
  return motion

 def command(self, payload):
  with self.control_lock:
   status = self.motion_feedback()
   decision = self.policy.validate_command(payload.get('command'), snapshot()['sources'].get('motion'))
   request_id = payload.get('request_id')
   if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
    raise ValueError('request_id is required')
   if request_id in self.commands:
    raise ControlRejection('duplicate command request')
   if decision.command in ('TAKEOFF', 'LAND') and not snapshot()['gateway']['vertical_pad']:
    raise ControlRejection('vertical motion is only available in the A-zone pad profile')
   expected = {'TAKEOFF': {'LANDED'}, 'LAND': {'READY_HOVER'}, 'PAUSE': {'EXECUTING_PATH'}, 'RESUME': {'PAUSED'},
               'CANCEL_PATH': {'EXECUTING_PATH', 'PAUSED'}}
   current = status['motion_state']
   if current == 'EXTERNAL_TRAJ' or current not in expected.get(decision.command, {current}):
    raise ControlRejection(f'{decision.command} unavailable in {current}')
   if len(self.commands) >= 4096:
    raise ControlRejection('command history limit reached; restart Gateway for a new session')
   req = MotionCommand.Request()
   req.command = decision.command
   req.target_z_world = 1.0
   req.reason = 'GCS-2 ' + request_id
   self.commands[request_id] = decision.command
   self.pending_plan = None
   return {'request_id': request_id, **self._wait(self.command_client, req)}

 def path(self, payload):
  if set(payload) != {'plan_id'} or not isinstance(payload['plan_id'], str):
   raise ValueError('send the certified plan_id only')
  with self.control_lock:
   motion = self.motion_feedback()
   plan = self.pending_plan
   if not plan or plan['plan_id'] != payload.get('plan_id') or time.monotonic() >= plan['expires']:
    raise ControlRejection('plan is missing, expired or already submitted')
   if motion['motion_state'] != 'READY_HOVER' or motion['active_path_revision'] != plan['motion_revision']:
    raise ControlRejection('motion state or path revision changed after planning')
   start = motion['world_pose']
   if math.dist([start[k] for k in ('x', 'y', 'z')], [plan['start'][k] for k in ('x', 'y', 'z')]) > 0.05:
    raise ControlRejection('motion start changed after planning')
   # Recheck the current Navigation map before handing a certified path to Motion.
   check = self._plan_leg(plan['plan_id'], start, plan['targets'][0], plan['map_version'])
   if check is None or not check.feasible or check.map_version != plan['map_version']:
    raise ControlRejection('certified map is no longer available')
   motion = self.motion_feedback()
   if (motion['motion_state'] != 'READY_HOVER'
       or motion['active_path_revision'] != plan['motion_revision']
       or math.dist([motion['world_pose'][k] for k in ('x', 'y', 'z')], [start[k] for k in ('x', 'y', 'z')]) > 0.02):
    raise ControlRejection('motion changed during the final planner check')
   route = plan['result']
   revision = max(route['path_revision'], motion['active_path_revision'] + 1)
   req = ExecutePath.Request()
   req.goal_id = plan['plan_id']
   req.frame_id = 'world'
   req.path_revision = revision
   req.waypoints = [self._pose(point) for point in route['waypoints']]
   req.max_speed_mps = 0.4
   req.yaw_rate_radps = 0.8
   req.position_tolerance_m = 0.05
   req.yaw_tolerance_rad = 0.12
   req.settle_time_s = 0.5
   req.timeout_s = 120.0
   self.pending_plan = None
   return {'plan_id': req.goal_id, **self._wait(self.path_client, req)}

 def mission_control(self, payload):
  with self.control_lock:
   motion = self.motion_feedback(allow_mission=True)
   command = str(payload.get('command', '')).strip().upper()
   if command not in ('START', 'PAUSE', 'RESUME', 'CANCEL'):
    raise ValueError('unsupported mission command')
   if not self.mission_client.wait_for_service(timeout_sec=1.0):
    raise ControlRejection('mission service is unavailable')
   request_id = payload.get('request_id')
   if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
    raise ValueError('request_id is required')
   if request_id in self.commands or len(self.commands) >= 4096:
    raise ControlRejection('duplicate command or command history limit reached')
   req = TriggerMission.Request()
   req.command = command
   if command != 'START':
    self.commands[request_id] = command
    return {'request_id': request_id, **self._wait(self.mission_client, req)}
   if motion['motion_state'] != 'READY_HOVER':
    raise ControlRejection('mission cannot start unless Motion is in READY_HOVER')
   if self.mission_future is not None and not self.mission_future.done():
    raise ControlRejection('mission already submitted')
   wanted = payload.get('target_ids')
   if not isinstance(wanted, list) or not wanted or not all(isinstance(x, str) for x in wanted):
    raise ValueError('select one or more configured devices')
   if 'mission_config_path' in payload or not yaml or not self.kinematic_cfg.is_file():
    raise ControlRejection('authoritative target manifest is required')
   config = yaml.safe_load(self.kinematic_cfg.read_text())
   known = {row['device_id']: row for row in config['targets']}
   if len(set(wanted)) != len(wanted) or any(device not in known for device in wanted):
    raise ControlRejection('unknown or repeated target ID')
   req.mission_id = 'gcs2_' + uuid.uuid4().hex
   config['mission_id'] = req.mission_id
   config['cruise_speed_mps'] = 0.4
   config['targets'] = [{**known[device], 'waypoints_to_target': []} for device in wanted]
   config['return_waypoints'] = []
   run_dir = Path(os.getenv('GCS_RUN_DIR', str(ROOT.parent / 'logs' / 'gcs2_missions')))
   run_dir.mkdir(parents=True, exist_ok=True)
   manifest = run_dir / f'{req.mission_id}.yaml'
   with manifest.open('x', encoding='utf-8') as handle:
    yaml.safe_dump(config, handle, sort_keys=False)
   req.mission_config_path = str(manifest.resolve())
   if archive is not None:
    archive.upsert_mission(req.mission_id, status='RUNNING', source_mode=MODE, ros_time=snapshot().get('clock'), metadata={'target_ids': wanted, 'manifest': str(manifest)})
   self.commands[request_id] = command
   self.pending_plan = None
   with lock:
    state['mission_request'] = {'request_id': request_id, 'mission_id': req.mission_id,
                                'state': 'AWAITING_ROBOT_RESPONSE'}
   self.mission_future = self.mission_client.call_async(req)
   self.mission_future.add_done_callback(self._mission_done)
   return {'pending': True, 'request_id': request_id, 'mission_id': req.mission_id,
           'message': 'Mission request sent; waiting for robot response'}

 def _mission_done(self, future):
  with lock:
   try:
    response = future.result()
    state['mission_request'].update(
     state=response.current_state, accepted=response.accepted, message=response.message,
    )
   except Exception:
    state['mission_request']['state'] = 'RESULT_UNKNOWN'
 @staticmethod
 def _pose(point):
  if not isinstance(point, dict):
   raise ValueError('expected a waypoint object')
  x, y, z, yaw = (float(point[k]) for k in ('x', 'y', 'z', 'yaw'))
  if not all(map(math.isfinite, (x, y, z, yaw))):
   raise ValueError('waypoints must be finite')
  pose = Pose()
  pose.position.x, pose.position.y, pose.position.z = x, y, z
  pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
  return pose

 def _plan_leg(self, goal_id, start, goal, map_version):
  req = PlanRoute.Request()
  req.goal_id, req.frame_id, req.map_version = goal_id, 'world', map_version
  req.start = self._pose({**start, 'yaw': start.get('yaw', 0.0)})
  req.goal = self._pose({**goal, 'yaw': goal.get('yaw', 0.0)})
  if not self.plan_client.wait_for_service(timeout_sec=2.0):
   return None
  future = self.plan_client.call_async(req)
  deadline = time.monotonic() + 8.0
  while not future.done() and time.monotonic() < deadline:
   time.sleep(0.02)
  return future.result() if future.done() else None

 def plan_path(self, payload):
  with self.control_lock:
   self.pending_plan = None
   motion = self.motion_feedback()
   if motion['motion_state'] != 'READY_HOVER':
    raise ControlRejection('motion must be in READY_HOVER')
   if payload == {'return_home': True}:
    if self.home is None:
     raise ControlRejection('no launch pose is configured for return')
    points = [self.home]
   elif set(payload) == {'waypoints'}:
    points = payload['waypoints']
   else:
    raise ValueError('request a waypoint route or return to the configured launch pose')
   if not isinstance(points, list) or not 1 <= len(points) <= 12:
    raise ValueError('waypoints must contain 1..12 destinations')
   for point in points:
    self._pose(point)
   start = motion['world_pose']
   result = {'feasible': False, 'plan_id': uuid.uuid4().hex, 'map_version': '',
             'waypoints': [], 'planner': 'sky_sentinel_navigation', 'length_m': 0.0}
   previous = start
   clearance = math.inf
   for index, point in enumerate(points):
    out = self._plan_leg(result['plan_id'], previous, point, result['map_version'])
    if out is None or not out.feasible or not out.waypoints:
     return {'feasible': False, 'failed_waypoint': index + 1,
             'message': out.message if out is not None else 'planner_unavailable_or_timed_out'}
    if result['map_version'] and result['map_version'] != out.map_version:
     raise ControlRejection('map changed between planned legs')
    result['map_version'] = out.map_version
    result['path_revision'] = int(out.path_revision)
    result['length_m'] += float(out.length_m)
    clearance = min(clearance, float(out.min_clearance_m))
    for pose in out.waypoints:
     q = pose.orientation
     yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
     result['waypoints'].append({'x': pose.position.x, 'y': pose.position.y, 'z': pose.position.z, 'yaw': yaw})
    previous = result['waypoints'][-1]
   self.policy.validate_path(result)
   result.update(feasible=True, message='route_certified', min_clearance_m=clearance)
   self.pending_plan = {'plan_id': result['plan_id'], 'expires': time.monotonic() + 30,
                        'motion_revision': motion['active_path_revision'], 'start': start,
                        'map_version': result['map_version'], 'result': result, 'targets': points}
   return result
 def exploration_control(self, payload):
  with self.control_lock:
   motion = self.motion_feedback(allow_exploration=True)
   command = str(payload.get('command', '')).strip().upper()
   status = snapshot().get('exploration') or {}
   req = ExplorationCommand.Request()
   req.command = command
   if command == 'CANCEL':
    result = self._wait(self.explore_client, req, timeout=4.0)
    hold = MotionCommand.Request()
    hold.command = 'DISABLE_EXTERNAL_TRAJ'
    return {**result, 'motion_release': self._wait(self.command_client, hold)}
   if command != 'START':
    raise ValueError('unsupported exploration command')
   publishers = self.get_publishers_info_by_topic('/planning/pos_cmd')
   if (motion['motion_state'] != 'READY_HOVER' or len(publishers) != 1
       or publishers[0].node_name != 'traj_server' or status.get('triggered') or status.get('terminated')
       or not (status.get('isolation_audit') or {}).get('ok')
       or not self.explore_client.service_is_ready()):
    raise ControlRejection('Mode A graph, publisher, or exploration state not ready')
   self.pending_plan = None
   enable = MotionCommand.Request()
   enable.command = 'ENABLE_EXTERNAL_TRAJ'
   ack = self._wait(self.command_client, enable)
   if not ack.get('accepted'):
    return ack
   result = self._wait(self.explore_client, req, timeout=4.0)
   if not result.get('accepted'):
    disable = MotionCommand.Request()
    disable.command = 'DISABLE_EXTERNAL_TRAJ'
    self._wait(self.command_client, disable)
   return result
 def _camera_jpeg(self):
  with lock:
   source = state['sources'].get('camera')
   meta = dict(state['camera'])
   raw = camera_frame
  if not raw or not source or time.monotonic() - source['received_monotonic'] >= 2:
   raise ControlRejection('camera frame is missing or stale')
  if cv2 is None or np is None:
   raise ControlRejection('opencv is unavailable in Gateway runtime')
  try:
   channels = 3
   arr = np.frombuffer(raw, dtype=np.uint8).reshape((int(meta['height']), int(meta['step'])))[:, :int(meta['width']) * channels]
   bgr = arr.reshape((int(meta['height']), int(meta['width']), channels))
   if str(meta.get('encoding', '')).lower() == 'rgb8':
    bgr = cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
   ok, encoded = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
   if not ok:
    raise ValueError('jpeg_encode_failed')
   return bytes(encoded), meta, source
  except (ValueError, TypeError) as exc:
   raise ControlRejection(f'camera frame cannot be encoded: {exc}') from exc
 def payload_record_start(self, payload):
  if self.recording is not None:
   raise ControlRejection('recording is already active')
  if cv2 is None or np is None:
   raise ControlRejection('opencv is unavailable in Gateway runtime')
  with lock:
   meta = dict(state['camera']); source = dict(state['sources'].get('camera') or {})
  if not meta.get('available') or not source:
   raise ControlRejection('camera frame is missing')
  root = archive.root if archive else Path(os.getenv('GCS_ARCHIVE_DIR', str(ROOT.parent / 'logs' / 'gcs3_archive')))
  tmp = root / 'recording.tmp.mp4'; tmp.parent.mkdir(parents=True, exist_ok=True)
  writer = cv2.VideoWriter(str(tmp), cv2.VideoWriter_fourcc(*'mp4v'), float(payload.get('fps', 10.0)), (int(meta['width']), int(meta['height'])))
  if not writer.isOpened():
   raise ControlRejection('video_writer_unavailable')
  stop = threading.Event()
  def run():
   last_seq = -1
   while not stop.is_set():
    with lock:
     current = camera_frame; current_source = dict(state['sources'].get('camera') or {}); current_meta = dict(state['camera'])
    seq = current_source.get('sequence', -1)
    if current and seq != last_seq and current_meta.get('width') == meta.get('width') and current_meta.get('height') == meta.get('height'):
     try:
      arr = np.frombuffer(current, dtype=np.uint8).reshape((int(current_meta['height']), int(current_meta['step'])))[:, :int(current_meta['width'])*3]
      frame = arr.reshape((int(current_meta['height']), int(current_meta['width']), 3))
      if str(current_meta.get('encoding', '')).lower() == 'rgb8':
       frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
      writer.write(frame); last_seq = seq
     except (ValueError, TypeError):
      pass
    time.sleep(0.02)
   writer.release()
  thread = threading.Thread(target=run, daemon=True); self.recording = {'stop': stop, 'thread': thread, 'path': tmp, 'started': time.monotonic(), 'meta': meta}; thread.start()
  return {'recording': True, 'path': str(tmp), 'started_monotonic_ns': time.monotonic_ns()}
 def payload_record_stop(self, payload):
  if archive is None:
   raise ControlRejection('archive store is unavailable')
  if self.recording is None:
   raise ControlRejection('recording is not active')
  rec = self.recording; self.recording = None; rec['stop'].set(); rec['thread'].join(timeout=3.0)
  if not rec['path'].is_file() or rec['path'].stat().st_size == 0:
   raise ControlRejection('recording produced no media')
  data = rec['path'].read_bytes(); rec['path'].unlink(missing_ok=True)
  asset = archive.add_media(data, kind='video', mission_id=payload.get('mission_id'), extension='.mp4', mime_type='video/mp4', duration_sec=max(0.0, time.monotonic() - rec['started']), width=rec['meta'].get('width'), height=rec['meta'].get('height'), metadata={'source_topic': '/drone/camera/image_raw'})
  archive.add_event('recording_stopped', {'asset_id': asset['asset_id']}, mission_id=payload.get('mission_id'), monotonic_ns=time.monotonic_ns())
  return {'recording': False, 'asset': asset}
 def payload_capture(self, payload):
  if not isinstance(payload, dict):
   raise ValueError('expected an object')
  jpeg, meta, source = self._camera_jpeg()
  mission_id = str(payload.get('mission_id') or '') or None
  inspection_id = str(payload.get('inspection_id') or f"manual_{uuid.uuid4().hex}")
  device_id = str(payload.get('device_id') or 'UNASSIGNED')
  device_type = str(payload.get('device_type') or 'unknown')
  if archive is None:
   raise ControlRejection('archive store is unavailable')
  # Create the inspection row before attaching media so SQLite's foreign-key
  # constraint is satisfied for a first capture without a mission record.
  archive.upsert_inspection(inspection_id, mission_id=mission_id, device_id=device_id, device_type=device_type, status='CAPTURED', result={})
  asset = archive.add_media(jpeg, kind='raw_image', mission_id=mission_id, inspection_id=inspection_id, extension='.jpg', mime_type='image/jpeg', ros_time=source.get('ros_time'), monotonic_ns=int(source.get('received_monotonic', time.monotonic()) * 1e9), frame_id=source.get('frame_id',''), width=meta.get('width'), height=meta.get('height'), metadata={'source_topic': source.get('topic')})
  archive.upsert_inspection(inspection_id, mission_id=mission_id, device_id=device_id, device_type=device_type, status='CAPTURED', result={'asset_id': asset['asset_id']})
  archive.add_event('manual_capture', {'asset_id': asset['asset_id']}, mission_id=mission_id, inspection_id=inspection_id, ros_time=source.get('ros_time'), monotonic_ns=int(time.monotonic_ns()))
  response = {'inspection_id': inspection_id, 'asset': asset, 'source': {'topic': source.get('topic'), 'ros_time': source.get('ros_time'), 'frame_id': source.get('frame_id')}}
  if bool(payload.get('inspect')):
   if not ROS or not self.inspect_client.wait_for_service(timeout_sec=1.0):
    response['inspection'] = {'success': False, 'message': 'perception_service_unavailable'}
   else:
    request = InspectDevice.Request(); request.inspection_id = inspection_id; request.device_id = device_id; request.expected_device_type = device_type; request.save_artifacts = True; request.output_dir = str(archive.root / 'perception')
    future = self.inspect_client.call_async(request); deadline = time.monotonic() + 8.0
    while not future.done() and time.monotonic() < deadline: time.sleep(0.02)
    if not future.done():
     response['inspection'] = {'success': False, 'message': 'perception_timeout'}
    else:
     result = future.result(); msg = result.result
     result_data = {'inspection_id': msg.inspection_id, 'device_id': msg.device_id, 'device_type': msg.device_type, 'detection_status': msg.detection_status, 'device_state': msg.device_state, 'anomaly_type': msg.anomaly_type, 'diagnostic_status': msg.diagnostic_status, 'confidence': float(msg.confidence), 'diagnostic_message': msg.diagnostic_message, 'image_timestamp_sec': float(msg.image_timestamp.sec) + float(msg.image_timestamp.nanosec) * 1e-9}
     detected = msg.detection_status == 'DETECTED' and msg.diagnostic_status in ('NORMAL', 'ANOMALY_SUSPECTED')
     inspection_status = 'ANOMALY_DETECTED' if msg.device_state == 'ABNORMAL' and detected else 'COMPLETED' if detected else 'FAILED'
     archive.upsert_inspection(inspection_id, mission_id=mission_id, device_id=device_id, device_type=device_type, status=inspection_status, result=result_data, diagnostic_status=msg.diagnostic_status, confidence=msg.confidence)
     archive.add_detection(inspection_id, result_data, asset['asset_id'])
     annotated_path = Path(getattr(msg, 'annotated_image_path', '') or '')
     if annotated_path.is_file():
      annotated = archive.add_media(annotated_path.read_bytes(), kind='annotated_image', mission_id=mission_id, inspection_id=inspection_id, extension='.jpg', mime_type='image/jpeg', ros_time=result_data['image_timestamp_sec'], frame_id=source.get('frame_id', ''), metadata={'source': 'sky_sentinel_perception'})
      archive.add_event('annotated_image_archived', {'asset_id': annotated['asset_id']}, mission_id=mission_id, inspection_id=inspection_id, ros_time=result_data['image_timestamp_sec'], monotonic_ns=time.monotonic_ns())
      response['annotated_asset'] = annotated
     detected = msg.detection_status == 'DETECTED' and msg.diagnostic_status in ('NORMAL', 'ANOMALY_SUSPECTED')
     response['inspection'] = {'success': bool(result.success and detected), 'message': result.message, 'result': result_data}
  return response
def snapshot():
 with lock:
  data = deepcopy(state)
  active_bridge = globals().get('bridge')
  data['recording'] = bool(active_bridge is not None and active_bridge.recording is not None)
 if active_bridge is not None and ROS:
  tf_source = {'topic': '/tf', 'type': 'tf2_msgs/msg/TFMessage',
               'frame_id': active_bridge.tf_target_frame, 'ros_time': None,
               'received_at': time.time(), 'received_monotonic': time.monotonic(),
               'sequence': 1}
  try:
   active_bridge.tf_buffer.lookup_transform('world', active_bridge.tf_target_frame, Time())
   tf_source['online'] = True
  except (TransformException, RuntimeError):
   tf_source['online'] = False
   if not tf_source['online']:
    tf_source['received_monotonic'] -= 10.0
  data['sources']['tf'] = tf_source
 now = time.monotonic()
 for key, source in data['sources'].items():
  source['age_s'] = now - source.pop('received_monotonic')
  source['online'] = source['age_s'] < 2.0
  data['health'][key] = source['online']
  if not source['online']:
   data[key] = None
   if key == 'odom':
    data['trajectory'] = []
   if key == 'motion':
    data['world_trajectory'] = []
 return data
def gateway_health(data, ros_available=ROS):
 required_online = all((data.get('sources', {}).get(key) or {}).get('online') is True for key in HEALTH_REQUIRED_SOURCES)
 motion = data.get('motion') or {}
 return bool(ros_available and required_online and motion.get('health_ok') is True)
def system_state(data, services, ros_available=ROS):
 """Return the operator-facing lifecycle state for the current Gateway."""
 if not ros_available:
  return 'ERROR'
 sources = data.get('sources', {})
 required_online = all((sources.get(key) or {}).get('online') is True for key in HEALTH_REQUIRED_SOURCES)
 required_services = required_service_keys()
 services_online = all(services.get(key, False) for key in required_services)
 motion_healthy = (data.get('motion') or {}).get('health_ok') is True
 if required_online and services_online and motion_healthy:
  return 'READY'
 observed = any((sources.get(key) or {}).get('online') is True for key in HEALTH_REQUIRED_SOURCES)
 return 'DEGRADED' if observed else 'INITIALIZING'
def required_service_keys():
 configured = [item.strip() for item in os.getenv('GCS_REQUIRED_SERVICES', '').split(',') if item.strip()]
 return tuple(item for item in configured if item in HEALTH_SERVICE_KEYS) or HEALTH_SERVICE_KEYS
def module_health(data, services, ros_available=ROS):
 """Expose module-level health only from observed sources and services.

 A module is not marked healthy merely because its process exists.  Each
 status names the observed source or service so operators can distinguish an
 unavailable measurement from a stale one.
 """
 sources = data.get('sources', {})
 def source(name):
  item = sources.get(name) or {}
  return {'status': 'online' if item.get('online') else 'offline',
          'source': item.get('topic'), 'age_s': item.get('age_s')}
 def combined(names, service=None):
  items = [source(name) for name in names]
  online = all(item['status'] == 'online' for item in items)
  if service is not None:
   online = online and services.get(service, False)
  return {'status': 'online' if online else 'offline',
          'sources': items, 'service': service}
 def combined_any(names, service=None):
  items = [source(name) for name in names]
  online = any(item['status'] == 'online' for item in items)
  if service is not None:
   online = online and services.get(service, False)
  return {'status': 'online' if online else 'offline',
          'sources': items, 'service': service}
 modules = {
  'gazebo': source('clock'),
  'mid360': source('pointcloud'),
  'fast_lio': combined(('odom', 'tf')),
  'navigation': combined(('map_slice',), 'plan_route'),
  'mission': combined_any(('mission', 'mission_state'), 'mission_trigger'),
  'perception': combined(('camera', 'camera_info'), 'inspect_device'),
  'imu': source('imu') if sources.get('imu') else {
   'status': 'unavailable', 'reason': 'no independent IMU topic observed by gateway'
  },
  'sse': {'status': 'online' if sse_clients else 'idle', 'clients': sse_clients},
  'archive_store': {'status': 'offline', 'reason': archive_error or 'archive unavailable'},
 }
 if archive is not None:
  try:
   issues = archive.integrity_scan()
   modules['archive_store'] = {'status': 'online' if not issues else 'degraded', 'issues': issues}
  except (OSError, sqlite3.Error) as exc:
   modules['archive_store'] = {'status': 'offline', 'reason': str(exc)}
 return modules
class Handler(BaseHTTPRequestHandler):
 def log_message(self,*a):pass
 def loopback_host(self):
  try:
   host = urlsplit('//' + self.headers.get('Host', ''))
   return host.hostname in ('127.0.0.1', 'localhost') and not (
    host.username or host.password or host.path or host.query or host.fragment)
  except ValueError:
   return False
 def send_json(self,obj,code=200):
  b=json.dumps(obj,ensure_ascii=False).encode(); self.send_response(code); self.send_header('Content-Type','application/json'); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b)
 def result_status(self, result):
  """Map a successful business response to a successful HTTP status.

  Recording, capture, review, and report operations do not carry an
  ``accepted`` or ``feasible`` field. They must not be returned as HTTP 409
  after their archive mutation has completed.
  """
  if result.get('pending'):
   return 202
  if result.get('accepted') is True or result.get('feasible') is not None:
   return 200
  if any(key in result for key in ('recording', 'inspection_id', 'review_id', 'report_path', 'asset')):
   return 200
  return 409
 def do_GET(self):
  if not self.loopback_host(): return self.send_json({'error':'loopback Host required'}, 403)
  if self.path=='/api/state': return self.send_json(snapshot())
  if self.path=='/api/mission/targets':
   data = snapshot()
   return self.send_json({'targets':data['mission_targets'],'source':data.get('mission_target_source')})
  if self.path=='/api/health':
   data = snapshot()
   services = {}
   if bridge is not None:
    for name, client in (('motion_command', bridge.command_client), ('execute_path', bridge.path_client), ('plan_route', bridge.plan_client), ('mission_trigger', bridge.mission_client), ('exploration_command', bridge.explore_client), ('inspect_device', bridge.inspect_client)):
     services[name] = bool(client.service_is_ready())
   required_sources = {key: bool((data.get('sources', {}).get(key) or {}).get('online')) for key in HEALTH_REQUIRED_SOURCES}
   reasons = [f'source:{key}' for key, online in required_sources.items() if not online]
   required_services = required_service_keys()
   reasons.extend(f'service:{key}' for key, online in services.items() if key in required_services and not online)
   if not (data.get('motion') or {}).get('health_ok', False): reasons.append('motion:health_ok=false')
   return self.send_json({'ok':gateway_health(data) and not reasons,'system_state':system_state(data, services),'mode':MODE,'ros':ROS,'sources':data['sources'],'required_sources':required_sources,'services':services,'required_services':{key: services.get(key, False) for key in required_services},'modules':module_health(data, services),'reasons':reasons})
  if self.path=='/api/archive/missions': return self.send_json({'missions': archive.list_missions() if archive else []})
  if self.path.startswith('/api/archive/mission/'):
   mission_id = self.path.rsplit('/', 1)[-1]
   try: return self.send_json(archive.mission(mission_id))
   except KeyError: return self.send_json({'error':'mission_not_found'}, 404)
  if self.path=='/api/archive/integrity': return self.send_json({'issues': archive.integrity_scan() if archive else [{'issue':'archive_unavailable'}]})
  if self.path.startswith('/api/archive/media/'):
   try:
    path = archive.media_path(self.path.rsplit('/', 1)[-1])
    data = path.read_bytes(); self.send_response(200); self.send_header('Content-Type', 'application/octet-stream'); self.send_header('Content-Length', str(len(data))); self.end_headers(); self.wfile.write(data); return
   except (KeyError, OSError, ValueError):
    return self.send_json({'error':'media_not_found'}, 404)
  if self.path=='/api/camera/frame':
   with lock:
    source = state['sources'].get('camera')
    image = state['camera']
    frame = camera_frame if source and time.monotonic() - source['received_monotonic'] < 2 else None
   if frame is None:
    return self.send_json({'available': False}, 503)
   self.send_response(200)
   self.send_header('Content-Type', 'application/octet-stream')
   self.send_header('Cache-Control', 'no-store')
   self.send_header('Content-Length', str(len(frame)))
   for key in ('width', 'height', 'step', 'encoding'):
    self.send_header('X-Image-' + key, str(image[key]))
   self.end_headers()
   self.wfile.write(frame)
   return
  if self.path=='/events':
   global sse_clients
   with lock: sse_clients += 1
   self.send_response(200)
   self.send_header('Content-Type', 'text/event-stream')
   self.send_header('Cache-Control', 'no-cache')
   self.end_headers()
   self.connection.settimeout(5.0)
   try:
    while True:
     event = {'kind': 'snapshot', 'data': snapshot()}
     self.wfile.write(('data: ' + json.dumps(event, ensure_ascii=False) + '\n\n').encode())
     self.wfile.flush()
     time.sleep(0.25)
   except (OSError, TimeoutError):
    pass
   finally:
    with lock: sse_clients = max(0, sse_clients - 1)
   return
  if self.path.startswith('/api/archive/report/') and archive is not None:
   name = self.path.rsplit('/', 1)[-1]
   if name.endswith('.html') or name.endswith('.json'):
    report_path = archive.report_dir / name
    if report_path.is_file() and report_path.parent == archive.report_dir:
     body = report_path.read_bytes()
     self.send_response(200)
     self.send_header('Content-Type', 'text/html; charset=utf-8' if name.endswith('.html') else 'application/json; charset=utf-8')
     self.send_header('Content-Length', str(len(body)))
     self.end_headers(); self.wfile.write(body); return
   self.send_error(404); return
  if self.path in ('/','/index.html'):
   b=(FRONTEND/'index.html').read_bytes(); self.send_response(200); self.send_header('Content-Type','text/html'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b); return
  if self.path in ('/app.js','/style.css'):
   p=FRONTEND/self.path.lstrip('/'); b=p.read_bytes(); self.send_response(200); self.send_header('Content-Type','text/javascript' if p.suffix=='.js' else 'text/css'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b); return
  self.send_error(404)
 def do_POST(self):
  if not self.loopback_host(): return self.send_json({'error':'loopback Host required'}, 403)
  if self.path not in ('/api/control/command','/api/control/path','/api/control/mission','/api/plan/path','/api/control/exploration','/api/payload/capture','/api/payload/record/start','/api/payload/record/stop','/api/archive/review','/api/archive/report'):
   return self.send_json({'accepted':False,'error':'unknown control endpoint'},404)
  try:
   size = int(self.headers.get('Content-Length', '0'))
   origin = self.headers.get('Origin')
   if origin is not None and origin != 'http://' + self.headers.get('Host', ''):
    return self.send_json({'accepted': False, 'error': 'wrong request origin'}, 403)
   if not 0 < size <= 65536 or self.headers.get_content_type() != 'application/json':
    return self.send_json({'accepted': False, 'error': 'expected a bounded JSON request'}, 400)
   payload = json.loads(self.rfile.read(size))
   if not isinstance(payload, dict):
    raise ValueError('expected a JSON object')
   if bridge is None: raise ControlRejection('gateway is not ready')
   if self.path == '/api/payload/capture':
    result = bridge.payload_capture(payload)
   elif self.path == '/api/payload/record/start':
    result = bridge.payload_record_start(payload)
   elif self.path == '/api/payload/record/stop':
    result = bridge.payload_record_stop(payload)
   elif self.path == '/api/archive/review':
    if archive is None or not payload.get('inspection_id') or not payload.get('reviewer') or not payload.get('decision'):
     raise ValueError('inspection_id, reviewer and decision are required')
    result = {'review_id': archive.add_review(payload['inspection_id'], payload['reviewer'], payload['decision'], str(payload.get('comment','')))}
   elif self.path == '/api/archive/report':
    if archive is None or not payload.get('mission_id'):
     raise ValueError('mission_id is required')
    report_path = archive.write_report(payload['mission_id'])
    result = {'report_path': str(report_path), 'html_url': f"/api/archive/report/{payload['mission_id']}.html", 'json_url': f"/api/archive/report/{payload['mission_id']}.json"}
   else:
    result = bridge.command(payload) if self.path == '/api/control/command' else bridge.path(payload) if self.path == '/api/control/path' else bridge.mission_control(payload) if self.path == '/api/control/mission' else bridge.plan_path(payload) if self.path == '/api/plan/path' else bridge.exploration_control(payload)
   return self.send_json(result, self.result_status(result))
  except ControlRejection as exc:
   return self.send_json({'accepted':False,'error':str(exc)}, 409)
  except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
   return self.send_json({'accepted':False,'error':f'invalid request: {exc}'}, 400)
  except Exception as exc:
   return self.send_json({'accepted':False,'error':f'control failure: {exc}'}, 503)
def main():
 if not ROS:
  raise SystemExit('GCS gateway requires the verified ROS 2 environment (rclpy and sky_sentinel_msgs)')
 if MODE not in ('OBSERVE_ONLY', 'KINEMATIC'):
  raise SystemExit('GCS gateway supports OBSERVE_ONLY or KINEMATIC')
 global bridge
 host=os.environ.get('GCS_BIND_HOST','127.0.0.1')
 if host != '127.0.0.1':
  raise SystemExit('GCS gateway requires an IPv4 loopback bind')
 port=int(os.environ.get('GCS_PORT','8765')); rclpy.init(); node=GatewayNode(); bridge=node; server=ThreadingHTTPServer((host,port),Handler); threading.Thread(target=server.serve_forever,daemon=True).start(); print('GCS gateway listening http://'+host+':'+str(port)+' mode='+MODE+' ros='+str(ROS),flush=True)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:
  server.shutdown()
  server.server_close()
  node.destroy_node()
  if rclpy.ok():
   rclpy.shutdown()
if __name__=='__main__': main()
