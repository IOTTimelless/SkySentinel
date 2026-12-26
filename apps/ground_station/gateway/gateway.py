#!/usr/bin/env python3
import argparse, json, math, os, signal, sqlite3, sys, threading, time, urllib.error, urllib.request, uuid
from copy import deepcopy
if __package__:
 from .context import default_state, error_envelope
 from .control_policy import ControlPolicy, ControlRejection
 from .diagnostics_service import evaluate_watchdog
 from .health import (
  HEALTH_REQUIRED_SOURCES,
  HEALTH_SERVICE_KEYS,
  IntegrityScanCache,
  gateway_health as _gateway_health,
  module_health as _module_health,
  required_service_keys,
  system_state as _system_state,
 )
 from .media_service import (
  MediaRecorder,
  archive_inspection_bundle,
  encode_camera_jpeg,
 )
else:
 from context import default_state, error_envelope
 from control_policy import ControlPolicy, ControlRejection
 from diagnostics_service import evaluate_watchdog
 from health import (
  HEALTH_REQUIRED_SOURCES,
  HEALTH_SERVICE_KEYS,
  IntegrityScanCache,
  gateway_health as _gateway_health,
  module_health as _module_health,
  required_service_keys,
  system_state as _system_state,
 )
 from media_service import (
  MediaRecorder,
  archive_inspection_bundle,
  encode_camera_jpeg,
 )
try:
 import yaml
except Exception:
 yaml = None
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit
try:
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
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
 from .flightlog import FlightLogService
except ImportError:
 from archive_store import ArchiveStore
 from flightlog import FlightLogService
BaseNode = Node if ROS else object
MODE = 'SITL_CONTROL'
ROOT=Path(__file__).resolve().parents[1]; REPO_ROOT=ROOT.parents[1]; FRONTEND=ROOT/'frontend'; lock=threading.RLock()
camera_frame = None
SESSION_ID = os.environ.get('GCS_SESSION_ID', '')
ROLE = 'legacy'
state = default_state(MODE, SESSION_ID)
map_layers_cache = None
bridge = None
archive = None
flight_log_service = None
archive_error = None
runtime_manager = None
_runtime_exc_types = ()
_runtime_conflict_types = ()
_runtime_validation_types = ()
_sse_cond = threading.Condition()
_active_session_id = SESSION_ID
_last_bridge_session_id = None
integrity_cache = IntegrityScanCache(ttl_s=30.0)
sse_clients = 0

RUNTIME_ALLOWED_ACTIONS = ('START', 'STOP', 'SWITCH', 'RESTART')
DEFAULT_ALLOWED_PROFILES = (
 {'id': 'zone_c_inspection', 'label_zh': 'C区工业巡检', 'label_en': 'Zone C Inspection'},
 {'id': 'zone_a_exploration', 'label_zh': 'A区自主探索', 'label_en': 'Zone A Exploration'},
 {'id': 'aws_warehouse', 'label_zh': 'AWS 工业仓储', 'label_en': 'AWS Warehouse'},
 {'id': 'ltu_cave', 'label_zh': 'LTU 复杂洞穴', 'label_en': 'LTU Cave'},
)
DEFAULT_ALLOWED_MODES = (
 {'id': 'SITL_CONTROL', 'label_zh': 'PX4 SITL 仿真', 'label_en': 'PX4 SITL'},
)
PROXY_GET_PATHS = ('/api/state', '/api/health', '/api/mission/targets', '/api/camera/frame', '/api/map/layers')
PROXY_POST_PATHS = (
 '/api/control/command', '/api/control/path', '/api/control/mission',
 '/api/plan/path', '/api/control/exploration',
 '/api/payload/capture', '/api/payload/record/start', '/api/payload/record/stop',
)

def _notify_sse():
 with _sse_cond:
  _sse_cond.notify_all()

def init_archive(archive_root=None):
 global archive, archive_error
 root = archive_root or os.getenv('GCS_ARCHIVE_DIR', str(ROOT.parent / 'logs' / 'gcs3_archive'))
 try:
  archive = ArchiveStore(root)
  archive_error = None
  integrity_cache.invalidate()
 except (OSError, sqlite3.Error, ValueError) as exc:
  archive = None
  archive_error = f'{type(exc).__name__}: {exc}'
 return archive

def init_flight_log_service():
 global flight_log_service
 underlay = os.environ.get('SKY_SENTINEL_UNDERLAY_ROOT', '/workspace/mid360-uav-sim')
 explicit_root = os.environ.get('PX4_LOG_ROOT', '').strip()
 if explicit_root:
  log_root = explicit_root
  glob_pattern = '**/*.ulg'
 else:
  runtime_root = REPO_ROOT / 'logs' / 'runtime'
  if runtime_root.is_dir():
   log_root = str(runtime_root)
   glob_pattern = '*/px4_stack/px4/log/*/*.ulg'
  else:
   log_root = str(Path(underlay) / 'PX4-Autopilot/build/px4_sitl_default/log')
   glob_pattern = '**/*.ulg'
 archive_root = Path(os.environ.get('GCS_ARCHIVE_DIR', str(ROOT.parent / 'logs' / 'gcs3_archive')))
 db_path = os.environ.get('GCS_FLIGHT_LOG_DB', str(archive_root / 'flight_logs.sqlite3'))
 try:
  flight_log_service = FlightLogService(log_root, db_path, glob_pattern=glob_pattern)
 except (OSError, ValueError, sqlite3.Error) as exc:
  flight_log_service = None
  print(f'flight log service unavailable: {type(exc).__name__}: {exc}', flush=True)
 return flight_log_service

def reset_live_state(session_id=''):
 global camera_frame, _active_session_id, map_layers_cache
 with lock:
  _active_session_id = str(session_id or '')
  camera_frame = None
  map_layers_cache = None
  for key in (
   'motion', 'odom', 'pointcloud', 'map_slice', 'map_layers_meta', 'mission', 'mission_state',
   'mission_request', 'exploration', 'map_handover', 'perception_result', 'clock', 'imu',
  ):
   state[key] = None
  state['trajectory'] = []
  state['world_trajectory'] = []
  state['camera'] = {'available': False}
  state['sources'] = {}
  state['health'] = {}
  state['mission_targets'] = []
  state.pop('mission_target_source', None)
  state['gateway']['started_at'] = time.time()
  state['gateway']['session_id'] = _active_session_id
 _notify_sse()

def _runtime_allowed_profiles():
 rm = runtime_manager
 profiles = getattr(rm, 'ALLOWED_PROFILES', None) if rm is not None else None
 return list(profiles) if profiles else [dict(item) for item in DEFAULT_ALLOWED_PROFILES]

def _runtime_allowed_modes():
 rm = runtime_manager
 modes = getattr(rm, 'ALLOWED_MODES', None) if rm is not None else None
 return list(modes) if modes else [dict(item) for item in DEFAULT_ALLOWED_MODES]

def runtime_status():
 if runtime_manager is not None:
  data = dict(runtime_manager.status_dict())
  data.setdefault('allowed_profiles', _runtime_allowed_profiles())
  data.setdefault('allowed_modes', _runtime_allowed_modes())
  return data
 return {
  'runtime_state': 'IDLE',
  'session_id': _active_session_id,
  'active_profile': None,
  'active_mode': MODE,
  'operation_id': None,
  'step': '',
  'progress': 0,
  'error': None,
  'ros_domain_id': None,
  'allowed_profiles': _runtime_allowed_profiles(),
  'allowed_modes': _runtime_allowed_modes(),
  'has_active_task': False,
  'has_active_recording': False,
 }

def validate_runtime_control_payload(payload):
 if not isinstance(payload, dict):
  raise ValueError('expected a JSON object')
 allowed_keys = {'action', 'request_id', 'profile', 'mode'}
 extra_keys = sorted(set(payload.keys()) - allowed_keys)
 if extra_keys:
  raise ValueError(f'unsupported runtime control fields: {", ".join(extra_keys)}')
 action = str(payload.get('action') or '').strip().upper()
 if action not in RUNTIME_ALLOWED_ACTIONS:
  raise ValueError(f'action must be one of {", ".join(RUNTIME_ALLOWED_ACTIONS)}')
 request_id = payload.get('request_id')
 if not isinstance(request_id, str) or not 1 <= len(request_id.strip()) <= 128:
  raise ValueError('request_id is required')
 request_id = request_id.strip()
 allowed_profile_ids = {item['id'] for item in _runtime_allowed_profiles()}
 allowed_mode_ids = {item['id'] for item in _runtime_allowed_modes()}
 profile = payload.get('profile')
 if profile is not None:
  if not isinstance(profile, str) or profile not in allowed_profile_ids:
   raise ValueError(f'unknown profile: {profile!r}')
 mode = 'SITL_CONTROL'
 if action in ('START', 'SWITCH') and profile is None:
  raise ValueError(f'profile is required for {action}')
 return {'action': action, 'request_id': request_id, 'profile': profile, 'mode': mode}

def _validate_loopback_http_url(url):
 if not isinstance(url, str) or not url.strip():
  return None
 parsed = urlsplit(url.strip())
 if parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost'):
  return None
 return url.strip().rstrip('/')

def _gcs_core_url():
 return _validate_loopback_http_url(os.environ.get('GCS_CORE_URL', ''))

def _active_bridge_url():
 rm = runtime_manager
 if rm is None:
  return None
 return _validate_loopback_http_url(getattr(rm, 'bridge_url', None))

def _inflate_map_layers_payload(payload):
 """Ensure every layer with zlib+base64 data_b64 also carries raw_b64 for the browser."""
 if not isinstance(payload, dict):
  return payload
 import base64, zlib
 inflated = dict(payload)
 layers = inflated.get('layers')
 if isinstance(layers, list):
  out_layers = []
  for item in layers:
   if not isinstance(item, dict):
    out_layers.append(item)
    continue
   entry = dict(item)
   if entry.get('data_b64') and not entry.get('raw_b64'):
    try:
     raw = zlib.decompress(base64.b64decode(entry['data_b64']))
     entry['raw_b64'] = base64.b64encode(raw).decode('ascii')
    except Exception:
     pass
   out_layers.append(entry)
  inflated['layers'] = out_layers
 inflated['available'] = bool(inflated.get('available', True))
 return inflated

def _proxy_to(base, method, path, payload=None, timeout=10.0):
 if not base:
  return None, None, None
 headers = {'Host': urlsplit(base).netloc}
 data = None
 if payload is not None:
  data = json.dumps(payload, ensure_ascii=False).encode('utf-8')
  headers['Content-Type'] = 'application/json'
  headers['Content-Length'] = str(len(data))
 req = urllib.request.Request(base + path, data=data, headers=headers, method=method)
 try:
  with urllib.request.urlopen(req, timeout=timeout) as resp:
   return resp.status, resp.read(), dict(resp.headers.items())
 except urllib.error.HTTPError as exc:
  return exc.code, exc.read(), dict(exc.headers.items()) if exc.headers else {}
 except (OSError, urllib.error.URLError, TimeoutError):
  return None, None, None

def _proxy_request(method, path, payload=None, timeout=10.0):
 return _proxy_to(_active_bridge_url(), method, path, payload=payload, timeout=timeout)

def _raw_sources_snapshot():
 with lock:
  return {key: dict(val) for key, val in state.get('sources', {}).items() if isinstance(val, dict)}

def _bridge_probe():
 status, body, _ = _proxy_request('GET', '/api/bridge/status', timeout=0.5)
 if status != 200 or not body:
  return None
 try:
  data = json.loads(body)
  return data if isinstance(data, dict) else None
 except (json.JSONDecodeError, TypeError):
  return None

def has_active_task():
 info = _bridge_probe()
 return bool(info and info.get('active_task'))

def has_active_recording():
 info = _bridge_probe()
 return bool(info and info.get('recording'))

def _on_runtime_session_change(session_id, runtime_state):
 reset_live_state(session_id)
 if runtime_state in ('IDLE', 'STOPPING', 'SWITCHING', 'ERROR') and archive is not None:
  try:
   archive.interrupt_open_missions()
  except (OSError, sqlite3.Error):
   pass
 _notify_sse()

def _on_runtime_state_change(_status):
 _notify_sse()

def _load_runtime_manager(repo_root=None):
 global runtime_manager, _runtime_conflict_types, _runtime_validation_types
 root = Path(repo_root or REPO_ROOT)
 scripts_dir = str(root / 'scripts')
 if scripts_dir not in sys.path:
  sys.path.insert(0, scripts_dir)
 import skysentinel_runtime as rt_mod
 conflict_cls = getattr(rt_mod, 'RuntimeConflictError', None)
 validation_cls = getattr(rt_mod, 'RuntimeValidationError', None)
 _runtime_conflict_types = (conflict_cls,) if conflict_cls else ()
 _runtime_validation_types = (validation_cls,) if validation_cls else ()
 runtime_manager = rt_mod.RuntimeManager(
  root,
  has_active_task_cb=has_active_task,
  has_active_recording_cb=has_active_recording,
  on_session_change_cb=_on_runtime_session_change,
  on_state_change_cb=_on_runtime_state_change,
 )
 return runtime_manager

def _offline_health_response(data, rt=None):
 rt = rt if rt is not None else runtime_status()
 services = {key: False for key in HEALTH_SERVICE_KEYS}
 required_sources = {key: bool((data.get('sources', {}).get(key) or {}).get('online')) for key in HEALTH_REQUIRED_SOURCES}
 required_services = required_service_keys()
 reasons = [f'source:{key}' for key, online in required_sources.items() if not online]
 reasons.extend(f'service:{key}' for key in required_services)
 if not (data.get('motion') or {}).get('health_ok', False):
  reasons.append('motion:health_ok=false')
 return {
  'ok': False,
  'system_state': rt.get('runtime_state', 'IDLE') if rt.get('runtime_state') in ('IDLE', 'STARTING', 'SWITCHING', 'STOPPING') else system_state(data, services, ros_available=False),
  'runtime_state': rt.get('runtime_state', 'IDLE'),
  'runtime': rt,
  'mode': rt.get('active_mode') or MODE,
  'ros': False,
  'sources': data.get('sources', {}),
  'required_sources': required_sources,
  'services': services,
  'required_services': {key: False for key in required_services},
  'modules': module_health(data, services, ros_available=False),
  'watchdog': evaluate_watchdog(_raw_sources_snapshot()),
  'reasons': reasons,
 }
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
  cfg_env = os.getenv('GCS_MISSION_MANIFEST', '').strip()
  cfg = Path(cfg_env).resolve() if cfg_env else None
  if yaml and cfg is not None and cfg.is_file():
   try:
    data=yaml.safe_load(cfg.read_text()) or {}
    state['mission_target_source']=cfg.name
    state['mission_targets']=[{k:item.get(k) for k in ('device_id','device_type','world_position','observation_pose','priority')} for item in data.get('targets',[])]
   except Exception as exc: self.get_logger().warning(f'failed to load mission targets: {exc}')
  else:
   state['mission_target_source']=None
   state['mission_targets']=[]
  self.policy = ControlPolicy(MODE)
  self.command_client = self.create_client(MotionCommand, '/sky_sentinel/motion/command')
  self.path_client = self.create_client(ExecutePath, '/sky_sentinel/motion/execute_path')
  self.mission_client = self.create_client(TriggerMission, '/sky_sentinel/mission/trigger')
  self.plan_client = self.create_client(PlanRoute, '/sky_sentinel/navigation/plan_route')
  self.explore_client = self.create_client(ExplorationCommand, '/sky_sentinel/mode_a/command')
  self.inspect_client = self.create_client(InspectDevice, '/sky_sentinel/perception/inspect_device')
  self.create_subscription(MotionStatus,'/sky_sentinel/motion/status',self.motion,10)
  self.create_subscription(NavigationMapSlice, '/sky_sentinel/navigation/map_slice', self.map_slice, 1)
  layers_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.create_subscription(String, '/sky_sentinel/navigation/map_layers', self.map_layers, layers_qos)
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
  self.recorder = MediaRecorder()
  self.home = None
  if configured_home := os.environ.get('GCS_HOME_WORLD'):
   coordinates = [float(value) for value in configured_home.split(',')]
   if len(coordinates) != 4 or not all(map(math.isfinite, coordinates)):
    raise ValueError('GCS_HOME_WORLD must contain finite x,y,z,yaw')
   self.home = dict(zip(('x', 'y', 'z', 'yaw'), coordinates))
  with lock:
   state['gateway']['vertical_pad'] = MODE == 'SITL_CONTROL' and os.getenv('GCS_VERTICAL_PAD') == '1'
   state['gateway']['return_home_available'] = MODE == 'SITL_CONTROL' and self.home is not None
  if archive is None:
   init_archive()
   if archive is None and archive_error:
    self.get_logger().error(f'archive store unavailable: {archive_error}')
 def map_layers(self, message):
  global map_layers_cache
  try:
   payload = json.loads(message.data)
  except (json.JSONDecodeError, TypeError):
   return
  if not isinstance(payload, dict) or not payload.get('layers'):
   return
  with lock:
   map_layers_cache = payload
   state['map_layers_meta'] = {
    'map_version': payload.get('map_version'),
    'frame_id': payload.get('frame_id', 'world'),
    'resolution': payload.get('resolution'),
    'width': payload.get('width'),
    'height': payload.get('height'),
    'origin_world': payload.get('origin_world'),
    'bounds_world': payload.get('bounds_world'),
    'robot_radius_m': payload.get('robot_radius_m'),
    'default_z_world': payload.get('default_z_world'),
    'heights_world': [layer.get('z_world') for layer in payload.get('layers', [])],
   }
  _notify_sse()

 def map_slice(self, message):
  grid = message.grid
  width, height = grid.info.width, grid.info.height
  if grid.header.frame_id != 'world' or not 0 < width * height <= 100000 or len(grid.data) != width * height:
   return
  origin = grid.info.origin.position
  occupied = []
  free = []
  for index, value in enumerate(grid.data):
   if value == 100:
    occupied.append(index)
   elif value == 0:
    free.append(index)
  record('map_slice', '/sky_sentinel/navigation/map_slice', grid, {
   'map_version': message.map_version, 'resolution': grid.info.resolution,
   'width': width, 'height': height, 'origin': [origin.x, origin.y, origin.z],
   'occupied': occupied,
   'free_count': len(free),
   'occupied_count': len(occupied),
   'unknown_count': width * height - len(free) - len(occupied),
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
  explicit_mission_id = str(getattr(m, 'mission_id', '') or '').strip() or None
  existing_mission_id = archive.inspection_mission_id(m.inspection_id) if hasattr(archive, 'inspection_mission_id') else None
  unknown_mission_id = None
  if existing_mission_id:
   if explicit_mission_id and explicit_mission_id != existing_mission_id:
    self.get_logger().warning(
     f'perception result {m.inspection_id} carries mission_id={explicit_mission_id} '
     f'but inspection is already bound to {existing_mission_id}; keeping existing binding'
    )
   mission_id = existing_mission_id
  elif explicit_mission_id:
   if hasattr(archive, 'mission_exists') and not archive.mission_exists(explicit_mission_id):
    unknown_mission_id = explicit_mission_id
    mission_id = None
    self.get_logger().warning(
     f'perception result {m.inspection_id} references unknown mission_id={explicit_mission_id}; '
     'archiving uncorrelated (mission_id=None) with audit event'
    )
   else:
    mission_id = explicit_mission_id
  else:
   mission_id = None
   self.get_logger().warning(
    f'perception result {m.inspection_id} arrived without mission_id; archiving uncorrelated (mission_id=None)'
   )
  try:
   raw_path = Path(m.image_path) if m.image_path else None
   annotated_path = Path(m.annotated_image_path) if getattr(m, 'annotated_image_path', '') else None
   archive_inspection_bundle(
    archive,
    inspection_id=m.inspection_id,
    mission_id=mission_id,
    device_id=m.device_id or 'UNASSIGNED',
    device_type=m.device_type or 'unknown',
    payload=payload,
    frame_id=m.header.frame_id,
    raw_image_path=raw_path,
    annotated_image_path=annotated_path,
    on_write=integrity_cache.invalidate,
   )
   if unknown_mission_id is not None:
    archive.add_event(
     'perception_unknown_mission_id',
     {'requested_mission_id': unknown_mission_id, 'inspection_id': m.inspection_id},
     mission_id=None,
     inspection_id=m.inspection_id,
     ros_time=payload['image_timestamp_sec'],
     monotonic_ns=time.monotonic_ns(),
    )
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
  if (MODE == 'SITL_CONTROL' and payload.get('terminated') and not payload.get('handover_pending')
      and external and self.command_client.service_is_ready()):
   hold = MotionCommand.Request()
   hold.command = 'DISABLE_EXTERNAL_TRAJ'
   self.command_client.call_async(hold)
 def clock(self,m):
  value = m.clock.sec + m.clock.nanosec * 1e-9
  record('clock', '/clock', m, value, 'rosgraph_msgs/msg/Clock')
  with lock:
   state['sources']['clock']['ros_time'] = value
 def _call_service(self, client, request, timeout=8.0, wait_timeout=1.0):
  if not client.wait_for_service(timeout_sec=wait_timeout):
   return False, None, 'service_unavailable'
  future = client.call_async(request)
  deadline = time.monotonic() + timeout
  while not future.done() and time.monotonic() < deadline:
   time.sleep(0.02)
  if not future.done():
   return False, None, 'service_timeout'
  return True, future.result(), ''
 def _wait(self, client, request, timeout=8.0):
  ok, response, err = self._call_service(client, request, timeout=timeout, wait_timeout=1.0)
  if not ok:
   return {'accepted': False, 'message': err}
  return {k: getattr(response, k) for k in ('accepted','message','motion_state','current_state','state','active_revision') if hasattr(response,k)}
 def motion_feedback(self, *, allow_mission=False, allow_exploration=False):
  data = snapshot()
  motion = data.get('motion')
  if not allow_mission and ((self.mission_future is not None and not self.mission_future.done())
                            or (data.get('mission_state') or {}).get('active')):
   raise ControlRejection('Motion ownership is reserved by the active mission')
  if MODE != 'SITL_CONTROL' or not motion or motion['backend_mode'] != 'SITL_CONTROL':
   raise ControlRejection('fresh SITL_CONTROL motion feedback is required')
  if not motion['health_ok'] or motion['failsafe'] or not data.get('health', {}).get('clock'):
   raise ControlRejection('motion or simulation clock is unhealthy')
  if self.count_publishers('/sky_sentinel/motion/status') != 1:
   raise ControlRejection('exactly one Motion status publisher is required')
  if not allow_exploration and self.count_publishers('/planning/pos_cmd'):
   raise ControlRejection('browser paths require exclusive Motion ownership')
  return motion

 def command(self, payload):
  with self.control_lock:
   status = self.motion_feedback(allow_exploration=True)
   decision = self.policy.validate_command(payload.get('command'), snapshot()['sources'].get('motion'))
   request_id = payload.get('request_id')
   if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
    raise ValueError('request_id is required')
   if request_id in self.commands:
    raise ControlRejection('duplicate command request')
   if decision.command in ('TAKEOFF', 'LAND') and not snapshot()['gateway']['vertical_pad']:
    raise ControlRejection('vertical motion is only available in the A-zone pad profile')
   expected = {'TAKEOFF': {'IDLE', 'LANDED'}, 'LAND': {'READY_HOVER'}, 'PAUSE': {'EXECUTING_PATH'}, 'RESUME': {'PAUSED'},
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
   custom_targets = payload.get('custom_targets')
   if 'mission_config_path' in payload or not yaml:
    raise ControlRejection('authoritative target manifest is required')
   if custom_targets is not None:
    if not isinstance(custom_targets, list) or not 1 <= len(custom_targets) <= 64:
     raise ValueError('custom_targets must contain 1..64 points')
    handover = snapshot().get('map_handover') or {}
    if handover and handover.get('state') not in (None, 'READY'):
     raise ControlRejection('map handover is not READY yet')
    # Use Motion's world_pose as the authoritative home_pose in the world frame.
    wp = (motion.get('world_pose') or {}) if isinstance(motion, dict) else {}
    home_x = float(wp.get('x', self.home['x'] if self.home else 0.0))
    home_y = float(wp.get('y', self.home['y'] if self.home else 0.0))
    home_z = float(wp.get('z', self.home['z'] if self.home else 1.5))
    if not all(map(math.isfinite, (home_x, home_y, home_z))):
     raise ValueError('current drone pose is not finite')
    targets = []
    wanted_ids = []
    for idx, pt in enumerate(custom_targets, start=1):
     if not isinstance(pt, dict):
      raise ValueError('each custom target must be an object')
     tx, ty, tz = float(pt['x']), float(pt['y']), float(pt['z'])
     tyaw = float(pt.get('yaw', 0.0))
     if not all(map(math.isfinite, (tx, ty, tz, tyaw))):
      raise ValueError('custom target coordinates must be finite')
     dev_id = str(pt.get('device_id') or f'PT{idx}').strip()[:32] or f'PT{idx}'
     # Keep observation_pose and target world_position distinct so Mission's
     # observation geometry check (>= 1.0 m standoff) never confuses a hover
     # waypoint with a collocated physical asset.
     raw_wp = pt.get('world_position')
     if isinstance(raw_wp, (list, tuple)) and len(raw_wp) == 3:
      wx, wy, wz = float(raw_wp[0]), float(raw_wp[1]), float(raw_wp[2])
      if not all(map(math.isfinite, (wx, wy, wz))):
       raise ValueError('custom target world_position must be finite')
      if math.hypot(wx - tx, wy - ty) < 1.0:
       raise ValueError(f'custom target {dev_id} world_position must be >= 1.0m from observation_pose')
     else:
      standoff_m = 1.5
      wx = tx + standoff_m * math.cos(tyaw)
      wy = ty + standoff_m * math.sin(tyaw)
      wz = tz
     wanted_ids.append(dev_id)
     targets.append({
      'device_id': dev_id,
      'device_type': str(pt.get('device_type') or 'waypoint')[:32],
      'world_position': [wx, wy, wz],
      'observation_pose': [tx, ty, tz, tyaw],
      'priority': 1,
      'waypoints_to_target': [],
     })
    req.mission_id = 'gcs2_' + uuid.uuid4().hex
    config = {
     'mission_id': req.mission_id,
     'home_pose': [home_x, home_y, home_z, 0.0],
     'cruise_speed_mps': 0.4,
     'return_waypoints': [],
     'targets': targets,
    }
    wanted = wanted_ids
   else:
    if not isinstance(wanted, list) or not wanted or not all(isinstance(x, str) for x in wanted):
     raise ValueError('select one or more configured devices')
    if self.kinematic_cfg is None or not self.kinematic_cfg.is_file():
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
    # Do not mark RUNNING before the authoritative Mission service accepts.
    archive.upsert_mission(req.mission_id, status='REQUESTED', source_mode=MODE, ros_time=snapshot().get('clock'), metadata={'target_ids': wanted, 'manifest': str(manifest)})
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
   mission_id = (state.get('mission_request') or {}).get('mission_id')
   try:
    response = future.result()
    state['mission_request'].update(
     state=response.current_state, accepted=response.accepted, message=response.message,
    )
    if archive is not None and mission_id:
     if response.accepted:
      archive.promote_mission_running(mission_id)
     else:
      archive.finish_mission(mission_id, 'FAILED', ros_time=snapshot().get('clock'))
   except Exception:
    state['mission_request']['state'] = 'RESULT_UNKNOWN'
    if archive is not None and mission_id:
     archive.finish_mission(mission_id, 'RESULT_UNKNOWN', ros_time=snapshot().get('clock'))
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
  ok, response, _ = self._call_service(self.plan_client, req, timeout=8.0, wait_timeout=2.0)
  return response if ok else None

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
   is_native = status.get('backend') == 'native'
   req = ExplorationCommand.Request()
   req.command = command
   if command == 'CANCEL':
    result = self._wait(self.explore_client, req, timeout=4.0)
    hold = MotionCommand.Request()
    hold.command = 'CANCEL_PATH' if is_native else 'DISABLE_EXTERNAL_TRAJ'
    return {**result, 'motion_release': self._wait(self.command_client, hold)}
   if command != 'START':
    raise ValueError('unsupported exploration command')
   reasons = []
   if motion['motion_state'] != 'READY_HOVER':
    reasons.append(f"motion_state={motion['motion_state']}")
   if not is_native:
    publishers = self.get_publishers_info_by_topic('/planning/pos_cmd')
    if len(publishers) != 1 or publishers[0].node_name != 'traj_server':
     reasons.append('missing_traj_server')
    if status.get('terminated'):
     reasons.append('exploration_already_terminated')
   if status.get('triggered') and not status.get('terminated'):
    reasons.append('exploration_already_triggered')
   if not (status.get('isolation_audit') or {}).get('ok'):
    reasons.append('isolation_audit_not_ok')
   if not self.explore_client.service_is_ready():
    reasons.append('exploration_service_not_ready')
   if reasons:
    raise ControlRejection(f"Mode A graph, publisher, or exploration state not ready ({', '.join(reasons)})")
   self.pending_plan = None
   if is_native:
    polygon = payload.get('polygon')
    if isinstance(polygon, list) and len(polygon) >= 3:
     req.command = 'START:' + json.dumps({'polygon': polygon})
    return self._wait(self.explore_client, req, timeout=4.0)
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
 def _latest_camera(self):
  with lock:
   return camera_frame, dict(state['camera']), dict(state['sources'].get('camera') or {})
 def _camera_jpeg(self):
  raw, meta, source = self._latest_camera()
  encoded = encode_camera_jpeg(raw, meta, source, cv2, np)
  return encoded, meta, source
 def payload_record_start(self, payload):
  _, meta, source = self._latest_camera()
  root = archive.root if archive else Path(os.getenv('GCS_ARCHIVE_DIR', str(ROOT.parent / 'logs' / 'gcs3_archive')))
  return self.recorder.start(
   meta=meta,
   source=source,
   output_path=root / 'recording.tmp.mp4',
   get_frame=self._latest_camera,
   cv2_mod=cv2,
   np_mod=np,
   fps=float(payload.get('fps', 10.0)),
  )
 def payload_record_stop(self, payload):
  return self.recorder.stop(
   archive=archive,
   mission_id=payload.get('mission_id'),
   on_write=integrity_cache.invalidate,
  )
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
  integrity_cache.invalidate()
  archive.upsert_inspection(inspection_id, mission_id=mission_id, device_id=device_id, device_type=device_type, status='CAPTURED', result={'asset_id': asset['asset_id']})
  archive.add_event('manual_capture', {'asset_id': asset['asset_id']}, mission_id=mission_id, inspection_id=inspection_id, ros_time=source.get('ros_time'), monotonic_ns=int(time.monotonic_ns()))
  response = {'inspection_id': inspection_id, 'asset': asset, 'source': {'topic': source.get('topic'), 'ros_time': source.get('ros_time'), 'frame_id': source.get('frame_id')}}
  if bool(payload.get('inspect')):
   if not ROS:
    response['inspection'] = {'success': False, 'message': 'perception_service_unavailable'}
   else:
    request = InspectDevice.Request(); request.inspection_id = inspection_id; request.mission_id = mission_id or ''; request.device_id = device_id; request.expected_device_type = device_type; request.save_artifacts = True; request.output_dir = str(archive.root / 'perception')
    ok, result, err = self._call_service(self.inspect_client, request, timeout=8.0, wait_timeout=1.0)
    if not ok:
     response['inspection'] = {'success': False, 'message': 'perception_service_unavailable' if err == 'service_unavailable' else 'perception_timeout'}
    else:
     msg = result.result
     result_data = {'inspection_id': msg.inspection_id, 'device_id': msg.device_id, 'device_type': msg.device_type, 'detection_status': msg.detection_status, 'device_state': msg.device_state, 'anomaly_type': msg.anomaly_type, 'diagnostic_status': msg.diagnostic_status, 'confidence': float(msg.confidence), 'diagnostic_message': msg.diagnostic_message, 'image_timestamp_sec': float(msg.image_timestamp.sec) + float(msg.image_timestamp.nanosec) * 1e-9}
     annotated_path = Path(getattr(msg, 'annotated_image_path', '') or '')
     _, annotated = archive_inspection_bundle(
      archive,
      inspection_id=inspection_id,
      mission_id=mission_id,
      device_id=device_id,
      device_type=device_type,
      payload=result_data,
      frame_id=source.get('frame_id', ''),
      raw_asset_id=asset['asset_id'],
      annotated_image_path=annotated_path,
      on_write=integrity_cache.invalidate,
     )
     if annotated is not None:
      archive.add_event('annotated_image_archived', {'asset_id': annotated['asset_id']}, mission_id=mission_id, inspection_id=inspection_id, ros_time=result_data['image_timestamp_sec'], monotonic_ns=time.monotonic_ns())
      response['annotated_asset'] = annotated
     detected = msg.detection_status == 'DETECTED' and msg.diagnostic_status in ('NORMAL', 'ANOMALY_SUSPECTED')
     response['inspection'] = {'success': bool(result.success and detected), 'message': result.message, 'result': result_data}
  return response
def _merge_proxied_state(proxied, rt):
 bridged_session = str((proxied.get('gateway') or {}).get('session_id') or '')
 expected_session = str(rt.get('session_id') or '')
 if expected_session and bridged_session and bridged_session != expected_session:
  return None
 proxied['runtime'] = rt
 active_mode = (proxied.get('gateway') or {}).get('mode') or rt.get('active_mode') or MODE
 proxied['mode'] = active_mode
 if isinstance(proxied.get('gateway'), dict) and not proxied['gateway'].get('mode'):
  proxied['gateway']['mode'] = active_mode
 active_bridge = globals().get('bridge')
 if active_bridge is not None:
  proxied['recording'] = bool(active_bridge.recorder.is_active)
 else:
  proxied.setdefault('recording', False)
 return proxied

def snapshot():
 rt = runtime_status()
 if ROLE in ('resident', 'bridge'):
  core_url = _gcs_core_url()
  if core_url:
   status, body, _ = _proxy_to(core_url, 'GET', '/api/state', timeout=1.0)
   if status == 200 and body:
    try:
     proxied = json.loads(body)
     if isinstance(proxied, dict):
      merged = _merge_proxied_state(proxied, rt)
      if merged is not None:
       return merged
    except (json.JSONDecodeError, TypeError):
     pass
 if ROLE == 'resident':
  base = _active_bridge_url()
  if base:
   status, body, _ = _proxy_request('GET', '/api/state', timeout=1.0)
   if status == 200 and body:
    try:
     proxied = json.loads(body)
     if isinstance(proxied, dict):
      merged = _merge_proxied_state(proxied, rt)
      if merged is not None:
       return merged
    except (json.JSONDecodeError, TypeError):
     pass
 with lock:
  data = deepcopy(state)
  active_bridge = globals().get('bridge')
  data['recording'] = bool(active_bridge is not None and active_bridge.recorder.is_active)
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
 def _load_exploration_report():
  run_dir = os.getenv('GCS_RUN_DIR', '')
  if not run_dir:
   return None
  report_file = Path(run_dir) / 'exploration.json'
  if not report_file.is_file():
   return None
  try:
   payload = json.loads(report_file.read_text(encoding='utf-8'))
  except (OSError, ValueError, TypeError):
   return None
  return payload if isinstance(payload, dict) else None
 if data.get('exploration') is None:
  final_report = _load_exploration_report()
  if final_report is not None:
   data['exploration'] = final_report
 data['runtime'] = rt
 active_mode = (data.get('gateway') or {}).get('mode') or rt.get('active_mode') or MODE
 data['mode'] = active_mode
 if isinstance(data.get('gateway'), dict):
  data['gateway']['mode'] = active_mode
 return data
def gateway_health(data, ros_available=ROS):
 return _gateway_health(data, ros_available=ros_available)
def system_state(data, services, ros_available=ROS):
 return _system_state(data, services, ros_available=ros_available)
def module_health(data, services, ros_available=ROS):
 return _module_health(
  data,
  services,
  archive=archive,
  archive_error=archive_error,
  sse_clients=sse_clients,
  integrity_cache=integrity_cache,
 )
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
  if not self.loopback_host(): return self.send_json(error_envelope('LOOPBACK_REQUIRED', 'loopback Host required'), 403)
  if self.path=='/api/runtime/status':
   return self.send_json(runtime_status())
  if self.path=='/api/bridge/status':
   data = snapshot()
   active_bridge = globals().get('bridge')
   services = {}
   if active_bridge is not None:
    for name, client in (('motion_command', active_bridge.command_client), ('execute_path', active_bridge.path_client), ('plan_route', active_bridge.plan_client), ('mission_trigger', active_bridge.mission_client), ('exploration_command', active_bridge.explore_client), ('inspect_device', active_bridge.inspect_client)):
     services[name] = bool(client.service_is_ready())
   active_task = bool(
    active_bridge is not None and (
     (active_bridge.mission_future is not None and not active_bridge.mission_future.done())
     or (data.get('mission_state') or {}).get('active')
    )
   )
   recording = bool(active_bridge is not None and active_bridge.recorder.is_active)
   return self.send_json({
    'ok': bool(active_bridge is not None and ROS),
    'ros': bool(ROS),
    'session_id': SESSION_ID,
    'recording': recording,
    'active_task': active_task,
    'system_state': system_state(data, services, ros_available=ROS),
   })
  if self.path=='/api/state': return self.send_json(snapshot())
  if self.path=='/api/map/layers':
   if ROLE in ('resident', 'bridge'):
    core_url = _gcs_core_url()
    if core_url:
     status, body, _ = _proxy_to(core_url, 'GET', '/api/map/layers', timeout=2.0)
     if status == 200 and body:
      try:
       proxied = json.loads(body)
       if isinstance(proxied, dict):
        return self.send_json(_inflate_map_layers_payload(proxied))
      except (json.JSONDecodeError, TypeError):
       pass
      self.send_response(200); self.send_header('Content-Type','application/json'); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(body))); self.end_headers(); self.wfile.write(body); return
   if ROLE == 'resident':
    status, body, _ = _proxy_request('GET', '/api/map/layers', timeout=2.0)
    if status == 200 and body:
     try:
      proxied = json.loads(body)
      if isinstance(proxied, dict):
       return self.send_json(_inflate_map_layers_payload(proxied))
     except (json.JSONDecodeError, TypeError):
      pass
     self.send_response(200); self.send_header('Content-Type','application/json'); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(body))); self.end_headers(); self.wfile.write(body); return
    return self.send_json({'available': False, 'layers': []}, 503)
   with lock:
    cached = deepcopy(map_layers_cache)
   if not cached:
    return self.send_json({'available': False, 'layers': []}, 503)
   cached['available'] = True
   return self.send_json(_inflate_map_layers_payload(cached))
  if self.path=='/api/scenes':
   scenes = []
   cfg_dir = REPO_ROOT / 'config' / 'runtime'
   ext_manifest = {}
   manifest_file = REPO_ROOT / 'config' / 'external_worlds' / 'manifest.json'
   if manifest_file.is_file():
    try:
     for w in json.loads(manifest_file.read_text(encoding='utf-8')).get('worlds', []):
      if isinstance(w, dict) and w.get('id'):
       ext_manifest[w['id']] = w
    except (OSError, json.JSONDecodeError):
     pass
   ext_cache = Path(os.environ.get('SKY_SENTINEL_EXTERNAL_WORLDS_DIR', str(REPO_ROOT / '.cache' / 'external_worlds')))
   if cfg_dir.is_dir():
    for path in sorted(cfg_dir.glob('*.json')):
     try:
      meta = json.loads(path.read_text(encoding='utf-8'))
      if not isinstance(meta, dict) or not meta.get('profile'):
       continue
      pid = meta['profile']
      ext_entry = ext_manifest.get(pid)
      cached = False
      world_entry = ''
      models_dir = ''
      if ext_entry:
       world_entry = ext_entry.get('world_entry', '')
       models_dir = ext_entry.get('models_dir', '')
       cached = (ext_cache / pid / world_entry).is_file() if world_entry else (ext_cache / pid).is_dir()
      status = meta.get('status', 'ready')
      ext_ready = bool(meta.get('external_ready', True))
      if ext_entry:
       if cached and bool(meta.get('world_file')):
        status = 'ready'
        ext_ready = True
       elif cached:
        status = 'external_cached'
       else:
        status = 'external_cataloged'
        ext_ready = False
      scenes.append({
       'id': pid,
       'scene': meta.get('scene', ''),
       'scene_version': meta.get('scene_version', ''),
       'label_zh': meta.get('label_zh') or {'zone_c_inspection': 'C区工业巡检', 'zone_a_exploration': 'A区自主探索', 'aws_warehouse': 'AWS 工业仓储', 'ltu_cave': 'LTU 复杂洞穴'}.get(pid, pid),
       'description_zh': meta.get('description_zh') or meta.get('description', ''),
       'supports_exploration': bool(meta.get('exploration')),
       'supports_inspection': bool(meta.get('mission')),
       'supports_navigation': bool(meta.get('map') or meta.get('exploration')),
       'map_bound': bool(meta.get('map')),
       'spawn_world': meta.get('spawn_world', []),
       'status': status,
       'license': meta.get('license', 'Project Internal'),
       'source_url': meta.get('source_url', ''),
       'external_ready': ext_ready,
       'cached': cached,
       'world_entry': world_entry,
       'models_dir': models_dir,
      })
     except (OSError, json.JSONDecodeError):
      continue
   return self.send_json({'scenes': scenes})
  if self.path=='/api/mission/targets':
   if ROLE == 'resident':
    status, body, _ = _proxy_request('GET', '/api/mission/targets', timeout=1.0)
    if status == 200 and body:
     self.send_response(200); self.send_header('Content-Type','application/json'); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(body))); self.end_headers(); self.wfile.write(body); return
    return self.send_json({'targets':[],'source':None})
   data = snapshot()
   return self.send_json({'targets':data['mission_targets'],'source':data.get('mission_target_source')})
  if self.path=='/api/health':
   rt = runtime_status()
   if ROLE in ('resident', 'bridge'):
    core_url = _gcs_core_url()
    if core_url:
     status, body, _ = _proxy_to(core_url, 'GET', '/api/health', timeout=1.0)
     if status == 200 and body:
      try:
       proxied = json.loads(body)
       if isinstance(proxied, dict):
        proxied['runtime'] = rt
        proxied['runtime_state'] = rt.get('runtime_state', 'IDLE')
        if isinstance(proxied.get('modules'), dict):
         res_modules = module_health({'sources': {}}, {}, ros_available=False)
         proxied['modules']['archive_store'] = res_modules['archive_store']
         proxied['modules']['sse'] = res_modules['sse']
        proxied.setdefault('watchdog', evaluate_watchdog(_raw_sources_snapshot()))
        return self.send_json(proxied)
      except (json.JSONDecodeError, TypeError):
       pass
   if ROLE == 'resident':
    status, body, _ = _proxy_request('GET', '/api/health', timeout=1.0)
    if status == 200 and body:
     try:
      proxied = json.loads(body)
      if isinstance(proxied, dict):
       proxied['runtime'] = rt
       proxied['runtime_state'] = rt.get('runtime_state', 'IDLE')
       # Keep archive_store health sourced from the resident ArchiveStore.
       if isinstance(proxied.get('modules'), dict):
        res_modules = module_health({'sources': {}}, {}, ros_available=False)
        proxied['modules']['archive_store'] = res_modules['archive_store']
        proxied['modules']['sse'] = res_modules['sse']
       proxied.setdefault('watchdog', evaluate_watchdog(_raw_sources_snapshot()))
       return self.send_json(proxied)
     except (json.JSONDecodeError, TypeError):
      pass
    return self.send_json(_offline_health_response(snapshot(), rt=rt))
   data = snapshot()
   services = {key: False for key in HEALTH_SERVICE_KEYS}
   if bridge is not None:
    for name, client in (('motion_command', bridge.command_client), ('execute_path', bridge.path_client), ('plan_route', bridge.plan_client), ('mission_trigger', bridge.mission_client), ('exploration_command', bridge.explore_client), ('inspect_device', bridge.inspect_client)):
     services[name] = bool(client.service_is_ready())
   required_sources = {key: bool((data.get('sources', {}).get(key) or {}).get('online')) for key in HEALTH_REQUIRED_SOURCES}
   reasons = [f'source:{key}' for key, online in required_sources.items() if not online]
   required_services = required_service_keys()
   reasons.extend(f'service:{key}' for key in required_services if not services.get(key, False))
   if not (data.get('motion') or {}).get('health_ok', False): reasons.append('motion:health_ok=false')
   return self.send_json({'ok':gateway_health(data) and not reasons,'system_state':system_state(data, services),'runtime_state':rt.get('runtime_state','IDLE'),'runtime':rt,'mode':MODE,'ros':ROS,'sources':data['sources'],'required_sources':required_sources,'services':services,'required_services':{key: services.get(key, False) for key in required_services},'modules':module_health(data, services),'watchdog':evaluate_watchdog(_raw_sources_snapshot()),'reasons':reasons})
  if self.path=='/api/archive/missions': return self.send_json({'missions': archive.list_missions() if archive else []})
  if self.path.startswith('/api/archive/mission/'):
   if archive is None: return self.send_json({'error':'archive_unavailable'}, 503)
   mission_id = self.path.rsplit('/', 1)[-1]
   try: return self.send_json(archive.mission(mission_id))
   except KeyError: return self.send_json({'error':'mission_not_found'}, 404)
  if self.path=='/api/archive/integrity': return self.send_json({'issues': archive.integrity_scan() if archive else [{'issue':'archive_unavailable'}]})
  if self.path=='/api/flight-logs':
   if flight_log_service is None:
    return self.send_json({'source':'PX4_ULOG','logs':[],'error':'flight_log_service_unavailable'}, 503)
   live = snapshot()
   gateway = live.get('gateway') or {}
   return self.send_json({'source':'PX4_ULOG','logs':flight_log_service.list(
    session_id=str(gateway.get('session_id') or SESSION_ID),
    mission_id=(live.get('mission') or {}).get('mission_id'),
    plan_id=(live.get('mission') or {}).get('plan_id'),
    scene=(live.get('mission') or {}).get('scene'),
    mode=MODE,
   )})
  if self.path.startswith('/api/flight-logs/'):
   if flight_log_service is None:
    return self.send_json({'error':'flight_log_service_unavailable'}, 503)
   parsed = urlsplit(self.path)
   suffix = parsed.path[len('/api/flight-logs/'):]
   parts = suffix.split('/')
   is_series = len(parts) > 1 and parts[-1] == 'series'
   is_download = len(parts) > 1 and parts[-1] == 'download'
   relative_path = unquote('/'.join(parts[:-1] if (is_series or is_download) else parts))
   try:
    if is_series:
     query = parse_qs(parsed.query)
     field = query.get('field', [''])[0]
     if not field:
      return self.send_json({'error':'field_required'}, 400)
     start = query.get('start_us', [None])[0]
     end = query.get('end_us', [None])[0]
     limit = int(query.get('limit', ['5000'])[0])
     return self.send_json(flight_log_service.series(relative_path, field=field, start_us=int(start) if start else None, end_us=int(end) if end else None, limit=limit))
    if is_download:
     path = flight_log_service.file_path(relative_path)
     data = path.read_bytes()
     self.send_response(200)
     self.send_header('Content-Type', 'application/octet-stream')
     self.send_header('Content-Disposition', f'attachment; filename="{path.name}"')
     self.send_header('Content-Length', str(len(data)))
     self.end_headers()
     self.wfile.write(data)
     return
    return self.send_json(flight_log_service.record(relative_path))
   except KeyError:
    return self.send_json({'error':'flight_log_field_not_found'}, 404)
   except FileNotFoundError:
    return self.send_json({'error':'flight_log_not_found'}, 404)
   except (ValueError, TypeError) as exc:
    return self.send_json({'error':'flight_log_invalid_request','detail':str(exc)}, 400)
  if self.path.startswith('/api/archive/media/') or self.path.startswith('/api/media/'):
   if archive is None: return self.send_json({'error':'archive_unavailable'}, 503)
   try:
    path = archive.media_path(self.path.rsplit('/', 1)[-1])
    data = path.read_bytes(); self.send_response(200); self.send_header('Content-Type', 'application/octet-stream'); self.send_header('Content-Length', str(len(data))); self.end_headers(); self.wfile.write(data); return
   except (KeyError, OSError, ValueError):
    return self.send_json({'error':'media_not_found'}, 404)
  if self.path=='/api/camera/frame':
   if ROLE == 'resident':
    status, body, headers = _proxy_request('GET', '/api/camera/frame', timeout=1.5)
    if status == 200 and body is not None:
     self.send_response(200)
     self.send_header('Content-Type', 'application/octet-stream')
     self.send_header('Cache-Control', 'no-store')
     self.send_header('Content-Length', str(len(body)))
     for key in ('X-Image-width', 'X-Image-height', 'X-Image-step', 'X-Image-encoding'):
      value = headers.get(key) or headers.get(key.lower())
      if value is not None:
       self.send_header(key, str(value))
     self.end_headers()
     self.wfile.write(body)
     return
    return self.send_json({'available': False}, 503)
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
     with _sse_cond:
      _sse_cond.wait(timeout=0.25)
   except (OSError, TimeoutError):
    pass
   finally:
    with lock: sse_clients = max(0, sse_clients - 1)
   return
  if (self.path.startswith('/api/archive/report/') or self.path.startswith('/api/reports/')) and archive is not None:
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
   b=(FRONTEND/'index.html').read_bytes(); self.send_response(200); self.send_header('Content-Type','text/html; charset=utf-8'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b); return
  if self.path in ('/app.js','/style.css','/flight_log.css'):
   p=FRONTEND/self.path.lstrip('/'); b=p.read_bytes(); self.send_response(200); self.send_header('Content-Type','text/javascript; charset=utf-8' if p.suffix=='.js' else 'text/css; charset=utf-8'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b); return
  if self.path.startswith('/assets/') or self.path.startswith('/js/') or self.path.startswith('/css/'):
   rel = self.path.lstrip('/')
   target = (FRONTEND / rel).resolve()
   try:
    allowed_root = FRONTEND.resolve()
    target.relative_to(allowed_root)
   except ValueError:
    self.send_error(403); return
   mime_map = {'.js': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8', '.json': 'application/json; charset=utf-8', '.svg': 'image/svg+xml', '.png': 'image/png', '.txt': 'text/plain; charset=utf-8', '.stl': 'application/octet-stream'}
   if target.is_file() and target.suffix.lower() in mime_map:
    b = target.read_bytes()
    self.send_response(200)
    self.send_header('Content-Type', mime_map[target.suffix.lower()])
    self.send_header('Cache-Control', 'no-cache')
    self.send_header('Content-Length', str(len(b)))
    self.end_headers()
    self.wfile.write(b)
    return
   self.send_error(404); return
  self.send_error(404)
 def do_POST(self):
  if not self.loopback_host(): return self.send_json(error_envelope('LOOPBACK_REQUIRED', 'loopback Host required'), 403)
  allowed_posts = (
   '/api/runtime/control',
   '/api/control/command','/api/control/path','/api/control/mission','/api/plan/path',
   '/api/control/exploration','/api/payload/capture','/api/payload/record/start',
   '/api/payload/record/stop','/api/archive/review','/api/archive/report',
  )
  if self.path not in allowed_posts:
   return self.send_json(error_envelope('UNKNOWN_ENDPOINT', 'unknown control endpoint', accepted=False), 404)
  try:
   size = int(self.headers.get('Content-Length', '0'))
   origin = self.headers.get('Origin')
   if origin is not None and origin != 'http://' + self.headers.get('Host', ''):
    return self.send_json(error_envelope('INVALID_ORIGIN', 'wrong request origin', accepted=False), 403)
   if not 0 < size <= 65536 or self.headers.get_content_type() != 'application/json':
    return self.send_json(error_envelope('INVALID_REQUEST', 'expected a bounded JSON request', accepted=False), 400)
   payload = json.loads(self.rfile.read(size))
   if not isinstance(payload, dict):
    raise ValueError('expected a JSON object')
   if self.path == '/api/runtime/control':
    req = validate_runtime_control_payload(payload)
    if runtime_manager is None:
     raise ControlRejection('runtime manager is unavailable')
    try:
     result = runtime_manager.control(req['action'], req['request_id'], profile=req['profile'], mode=req['mode'])
    except _runtime_validation_types as exc:
     return self.send_json(error_envelope('RUNTIME_VALIDATION_ERROR', str(exc), accepted=False) | {'ok': False}, 400)
    except _runtime_conflict_types as exc:
     return self.send_json(error_envelope('RUNTIME_CONFLICT', str(exc), accepted=False) | {'ok': False}, 409)
    return self.send_json(result, 202 if result.get('pending') else 200)
   if self.path == '/api/archive/review':
    if archive is None:
     return self.send_json(error_envelope('ARCHIVE_UNAVAILABLE', archive_error or 'archive store is unavailable', accepted=False), 503)
    if not payload.get('inspection_id') or not payload.get('reviewer') or not payload.get('decision'):
     raise ValueError('inspection_id, reviewer and decision are required')
    result = {'review_id': archive.add_review(payload['inspection_id'], payload['reviewer'], payload['decision'], str(payload.get('comment','')))}
    return self.send_json(result, self.result_status(result))
   if self.path == '/api/archive/report':
    if archive is None:
     return self.send_json(error_envelope('ARCHIVE_UNAVAILABLE', archive_error or 'archive store is unavailable', accepted=False), 503)
    if not payload.get('mission_id'):
     raise ValueError('mission_id is required')
    report_path = archive.write_report(payload['mission_id'])
    result = {'report_path': str(report_path), 'html_url': f"/api/archive/report/{payload['mission_id']}.html", 'json_url': f"/api/archive/report/{payload['mission_id']}.json"}
    return self.send_json(result, self.result_status(result))
   # Mission START requests carrying custom_targets or target_ids require manifest
   # generation (with standoff observation geometry validation) and ArchiveStore
   # recording; route them to the Python bridge rather than gcs_core, which only
   # forwards raw mission_config_path strings.
   has_mission_targets = (
    self.path == '/api/control/mission'
    and ('custom_targets' in payload or 'target_ids' in payload)
   )
   if ROLE in ('resident', 'bridge') and not has_mission_targets and (self.path == '/api/plan/path' or self.path.startswith('/api/control/')):
    core_url = _gcs_core_url()
    if core_url:
     status, body, _ = _proxy_to(core_url, 'POST', self.path, payload=payload, timeout=20.0)
     if status is not None and body is not None:
      try:
       return self.send_json(json.loads(body), status)
      except (json.JSONDecodeError, TypeError):
       return self.send_json(error_envelope('INVALID_CORE_RESPONSE', 'invalid gcs_core response', accepted=False), 502)
   if ROLE == 'resident':
    if not _active_bridge_url():
     raise ControlRejection('simulation bridge is not running')
    status, body, _ = _proxy_request('POST', self.path, payload=payload, timeout=20.0)
    if status is None or body is None:
     return self.send_json(error_envelope('BRIDGE_UNAVAILABLE', 'simulation bridge unavailable', accepted=False), 503)
    try:
     return self.send_json(json.loads(body), status)
    except (json.JSONDecodeError, TypeError):
     return self.send_json(error_envelope('INVALID_BRIDGE_RESPONSE', 'invalid bridge response', accepted=False), 502)
   if bridge is None: raise ControlRejection('gateway is not ready')
   if self.path == '/api/payload/capture':
    result = bridge.payload_capture(payload)
   elif self.path == '/api/payload/record/start':
    result = bridge.payload_record_start(payload)
   elif self.path == '/api/payload/record/stop':
    result = bridge.payload_record_stop(payload)
   else:
    result = bridge.command(payload) if self.path == '/api/control/command' else bridge.path(payload) if self.path == '/api/control/path' else bridge.mission_control(payload) if self.path == '/api/control/mission' else bridge.plan_path(payload) if self.path == '/api/plan/path' else bridge.exploration_control(payload)
   return self.send_json(result, self.result_status(result))
  except ControlRejection as exc:
   return self.send_json(error_envelope('CONTROL_REJECTED', str(exc), accepted=False), 409)
  except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
   return self.send_json(error_envelope('INVALID_REQUEST', f'invalid request: {exc}', accepted=False), 400)
  except Exception as exc:
   return self.send_json(error_envelope('CONTROL_FAILURE', f'control failure: {exc}', accepted=False), 503)
def parse_args(argv=None):
 parser = argparse.ArgumentParser(description='SkySentinel Ground Station Gateway')
 parser.add_argument('--role', choices=('resident', 'bridge', 'legacy'), default=None)
 parser.add_argument('--resident', action='store_true', help='Alias for --role resident')
 parser.add_argument('--bridge-port', type=int, default=None, help='Loopback port for --role bridge')
 args = parser.parse_args(argv)
 if args.resident:
  args.role = 'resident'
 elif args.role is None:
  args.role = 'legacy'
 return args
def main(argv=None):
 global bridge, ROLE, SESSION_ID
 args = parse_args(argv)
 ROLE = args.role
 SESSION_ID = os.environ.get('GCS_SESSION_ID', '')
 host = os.environ.get('GCS_BIND_HOST', '127.0.0.1')
 if host != '127.0.0.1':
  raise SystemExit('GCS gateway requires an IPv4 loopback bind')
 if ROLE == 'resident':
  port = int(os.environ.get('GCS_PORT', '8769'))
  init_archive()
  init_flight_log_service()
  reset_live_state('')
  _load_runtime_manager(REPO_ROOT)
  server = ThreadingHTTPServer((host, port), Handler)
  stop_event = threading.Event()
  def _handle_stop(_signum, _frame):
   stop_event.set()
   threading.Thread(target=server.shutdown, daemon=True).start()
  signal.signal(signal.SIGINT, _handle_stop)
  signal.signal(signal.SIGTERM, _handle_stop)
  print(f'GCS resident gateway listening http://{host}:{port} ros_loaded={ROS}', flush=True)
  try:
   server.serve_forever()
  except KeyboardInterrupt:
   pass
  finally:
   if runtime_manager is not None:
    try:
     runtime_manager.shutdown()
    except Exception:
     pass
   server.server_close()
   if archive is not None:
    try:
     archive.close()
    except Exception:
     pass
  return
 if not ROS:
  raise SystemExit('GCS gateway requires the verified ROS 2 environment (rclpy and sky_sentinel_msgs)')
 if MODE != 'SITL_CONTROL':
  raise SystemExit('GCS gateway requires SITL_CONTROL')
 port = int(args.bridge_port or os.environ.get('GCS_BRIDGE_PORT') or os.environ.get('GCS_PORT', '8765'))
 init_archive()
 init_flight_log_service()
 rclpy.init(); node=GatewayNode(); bridge=node; server=ThreadingHTTPServer((host,port),Handler); threading.Thread(target=server.serve_forever,daemon=True).start()
 print(f'GCS {ROLE} gateway listening http://{host}:{port} mode={MODE} ros={ROS} session={SESSION_ID}', flush=True)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:
  node.recorder.shutdown()
  server.shutdown()
  server.server_close()
  node.destroy_node()
  if archive is not None:
   try:
    archive.close()
   except Exception:
    pass
  if rclpy.ok():
   rclpy.shutdown()
if __name__=='__main__': main()
