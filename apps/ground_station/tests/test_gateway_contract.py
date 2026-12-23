import json
import sqlite3
from pathlib import Path
import unittest
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
class GatewayContractTest(unittest.TestCase):
 def test_module_health_reports_observed_sources_and_unavailable_measurements(self):
  from apps.ground_station.gateway.gateway import module_health
  data = {
   'sources': {
    'clock': {'online': True, 'topic': '/clock', 'age_s': 0.1},
    'pointcloud': {'online': True, 'topic': '/cloud_registered', 'age_s': 0.2},
    'odom': {'online': True, 'topic': '/Odometry', 'age_s': 0.1},
    'tf': {'online': True, 'topic': 'tf2', 'age_s': 0.1},
    'map_slice': {'online': True, 'topic': '/sky_sentinel/navigation/map_slice', 'age_s': 0.3},
    'mission': {'online': True, 'topic': '/sky_sentinel/mission/summary', 'age_s': 0.2},
    'mission_state': {'online': True, 'topic': '/sky_sentinel/mission/state', 'age_s': 0.2},
    'camera': {'online': True, 'topic': '/drone/camera/image_raw', 'age_s': 0.1},
    'camera_info': {'online': True, 'topic': '/drone/camera/camera_info', 'age_s': 0.1},
   }
  }
  modules = module_health(data, {'plan_route': True, 'mission_trigger': True, 'inspect_device': True}, ros_available=True)
  self.assertEqual(modules['gazebo']['status'], 'online')
  self.assertEqual(modules['navigation']['status'], 'online')
  self.assertEqual(modules['perception']['status'], 'online')
  self.assertEqual(modules['imu']['status'], 'unavailable')
  self.assertEqual(modules['sse']['status'], 'idle')
  def test_module_health_reports_observed_imu_source(self):
   from apps.ground_station.gateway.gateway import module_health
   modules = module_health({'sources': {
    'imu': {'online': True, 'topic': '/drone/imu/data', 'age_s': 0.1},
   }}, {}, ros_available=True)
   self.assertEqual(modules['imu']['status'], 'online')
   self.assertEqual(modules['imu']['source'], '/drone/imu/data')
 def test_mission_health_accepts_state_source_before_first_summary(self):
  from apps.ground_station.gateway.gateway import module_health
  data = {'sources': {
   'mission_state': {'online': True, 'topic': '/sky_sentinel/mission/state', 'age_s': 0.2},
   'mission': {'online': False, 'topic': None, 'age_s': None},
  }}
  modules = module_health(data, {'mission_trigger': True}, ros_available=True)
  self.assertEqual(modules['mission']['status'], 'online')

 def test_health_requires_fresh_required_sources_and_healthy_motion(self):
  from apps.ground_station.gateway.gateway import gateway_health
  healthy = {
   'sources': {name: {'online': True} for name in ('clock', 'motion', 'odom', 'camera', 'camera_info', 'pointcloud', 'tf')},
   'motion': {'health_ok': True},
  }
  self.assertTrue(gateway_health(healthy, ros_available=True))
  stale = json.loads(json.dumps(healthy))
  stale['sources']['camera']['online'] = False
  self.assertFalse(gateway_health(stale, ros_available=True))
  unhealthy_motion = json.loads(json.dumps(healthy))
  unhealthy_motion['motion']['health_ok'] = False
  self.assertFalse(gateway_health(unhealthy_motion, ros_available=True))

 def test_system_state_distinguishes_initializing_ready_and_degraded(self):
  from apps.ground_station.gateway.gateway import system_state
  import os
  old = os.environ.get('GCS_REQUIRED_SERVICES')
  try:
   os.environ['GCS_REQUIRED_SERVICES'] = 'motion_command'
   sources = {name: {'online': True} for name in ('clock', 'motion', 'odom', 'camera', 'camera_info', 'pointcloud', 'tf')}
   ready = {'sources': sources, 'motion': {'health_ok': True}}
   self.assertEqual(system_state(ready, {'motion_command': True}, ros_available=True), 'READY')
   degraded = {'sources': {**sources, 'camera': {'online': False}}, 'motion': {'health_ok': True}}
   self.assertEqual(system_state(degraded, {'motion_command': True}, ros_available=True), 'DEGRADED')
   self.assertEqual(system_state({'sources': {}, 'motion': None}, {'motion_command': False}, ros_available=True), 'INITIALIZING')
  finally:
   if old is None: os.environ.pop('GCS_REQUIRED_SERVICES', None)
   else: os.environ['GCS_REQUIRED_SERVICES'] = old

 def test_profile_service_gate_can_omit_unstarted_exploration(self):
  from apps.ground_station.gateway.gateway import required_service_keys
  import os
  old = os.environ.get('GCS_REQUIRED_SERVICES')
  try:
   os.environ['GCS_REQUIRED_SERVICES'] = 'motion_command,execute_path,plan_route,mission_trigger,inspect_device'
   self.assertNotIn('exploration_command', required_service_keys())
  finally:
   if old is None: os.environ.pop('GCS_REQUIRED_SERVICES', None)
   else: os.environ['GCS_REQUIRED_SERVICES'] = old

 def test_module_health_reports_archive_storage_failure(self):
  from apps.ground_station.gateway.gateway import module_health
  class BrokenArchive:
   def integrity_scan(self):
    raise sqlite3.OperationalError('database is locked')
  with patch('apps.ground_station.gateway.gateway.archive', BrokenArchive()):
   modules = module_health({'sources': {}}, {}, ros_available=True)
  self.assertEqual(modules['archive_store']['status'], 'offline')
  self.assertIn('database is locked', modules['archive_store']['reason'])

 def test_module_health_reports_archive_initialization_failure(self):
  from apps.ground_station.gateway.gateway import module_health
  with patch('apps.ground_station.gateway.gateway.archive', None), patch(
   'apps.ground_station.gateway.gateway.archive_error', 'NotADirectoryError: archive root is a file'
  ):
   modules = module_health({'sources': {}}, {}, ros_available=True)
  self.assertEqual(modules['archive_store']['status'], 'offline')
  self.assertIn('NotADirectoryError', modules['archive_store']['reason'])

 def test_schema_is_versioned_and_read_only_surface_exists(self):
  schema=json.loads((ROOT/'contracts/gcs_state.schema.json').read_text())
  self.assertEqual(schema['properties']['schema_version']['const'],'gcs.state.v1')
  source=(ROOT/'gateway/gateway.py').read_text()
  self.assertIn("GCS_MODE",source)
  self.assertIn("OBSERVE_ONLY",source)
  self.assertNotIn('create_publisher',source)
  self.assertNotIn("'/fmu/in/",source)
  self.assertIn("/sky_sentinel/mode_a/status",source)
  self.assertIn("/sky_sentinel/mission/state",source)
  self.assertIn("'PARTIAL'",source)
  self.assertIn('sqlite3.IntegrityError',source)
  self.assertIn('GCS_TF_TARGET_FRAME',source)
  self.assertIn("'tf'",source)
 def test_frontend_has_six_workspaces_and_no_control_topic(self):
  source=(ROOT/'frontend/app.js').read_text()
  for name in ('飞行监控','任务规划','自主探索','自动巡检','巡检档案','系统管理'):
   self.assertIn(name,source)
  self.assertIn('health-table',source)
  self.assertNotIn('/fmu/in/',source)
  self.assertIn('tactical-map',source)
  self.assertIn('data-axis=',source)
 def test_archive_and_payload_success_responses_are_http_success(self):
  from apps.ground_station.gateway.gateway import Handler
  self.assertEqual(Handler.result_status(None, {'recording': True}), 200)
  self.assertEqual(Handler.result_status(None, {'inspection_id': 'i-1', 'asset': {}}), 200)
  self.assertEqual(Handler.result_status(None, {'report_path': '/tmp/report.html'}), 200)
  self.assertEqual(Handler.result_status(None, {'accepted': False}), 409)

 def test_runtime_control_allowlist_and_rejection(self):
  from apps.ground_station.gateway import gateway as gw
  ok_start = gw.validate_runtime_control_payload({
   'action': 'START', 'request_id': 'req-1', 'profile': 'zone_c_inspection', 'mode': 'KINEMATIC',
  })
  self.assertEqual(ok_start['action'], 'START')
  self.assertEqual(ok_start['profile'], 'zone_c_inspection')
  self.assertEqual(ok_start['mode'], 'KINEMATIC')
  ok_stop = gw.validate_runtime_control_payload({'action': 'STOP', 'request_id': 'req-2'})
  self.assertEqual(ok_stop['action'], 'STOP')
  for bad in (
   {'action': 'START', 'request_id': 'r1'},  # missing profile
   {'action': 'SWITCH', 'request_id': 'r2', 'profile': 'zone_a_exploration', 'command': 'rm -rf /'},
   {'action': 'START', 'request_id': 'r3', 'profile': 'zone_c_inspection', 'map': '/etc/passwd'},
   {'action': 'START', 'request_id': 'r4', 'profile': 'unknown_profile'},
   {'action': 'START', 'request_id': 'r5', 'profile': 'zone_c_inspection', 'mode': 'SITL_CONTROL'},
   {'action': 'EXEC', 'request_id': 'r6'},
   {'action': 'STOP', 'request_id': ''},
  ):
   with self.assertRaises(ValueError):
    gw.validate_runtime_control_payload(bad)

 def test_resident_http_runtime_offline_health_and_archive_while_idle(self):
  import tempfile
  import threading
  import urllib.error
  import urllib.request
  from http.server import ThreadingHTTPServer
  from apps.ground_station.gateway import gateway as gw
  from apps.ground_station.gateway.archive_store import ArchiveStore

  class ConflictErr(Exception):
   pass

  class FakeRuntimeManager:
   ALLOWED_PROFILES = list(gw.DEFAULT_ALLOWED_PROFILES)
   ALLOWED_MODES = list(gw.DEFAULT_ALLOWED_MODES)
   bridge_url = None
   def __init__(self):
    self.calls = []
   def status_dict(self):
    return {
     'runtime_state': 'IDLE',
     'session_id': 'sess-test-1',
     'active_profile': None,
     'active_mode': 'KINEMATIC',
     'operation_id': None,
     'step': '',
     'progress': 0,
     'error': None,
     'ros_domain_id': None,
     'allowed_profiles': self.ALLOWED_PROFILES,
     'allowed_modes': self.ALLOWED_MODES,
     'has_active_task': False,
     'has_active_recording': False,
    }
   def control(self, action, request_id, profile=None, mode=None):
    self.calls.append((action, request_id, profile, mode))
    if request_id == 'busy':
     raise ConflictErr('transition in progress')
    return {'ok': True, 'pending': True, 'operation_id': 'op-1', 'runtime_state': 'STARTING'}

  with tempfile.TemporaryDirectory() as tmp:
   store = ArchiveStore(tmp)
   store.upsert_mission('m_open', status='RUNNING', source_mode='KINEMATIC')
   store.upsert_inspection('i_1', mission_id='m_open', device_id='D-1', device_type='gauge', status='COMPLETED')
   rm = FakeRuntimeManager()
   server = ThreadingHTTPServer(('127.0.0.1', 0), gw.Handler)
   port = server.server_address[1]
   thread = threading.Thread(target=server.serve_forever, daemon=True)
   thread.start()

   def request(method, path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    headers = {'Host': f'127.0.0.1:{port}'}
    if data is not None:
     headers['Content-Type'] = 'application/json'
     headers['Content-Length'] = str(len(data))
    req = urllib.request.Request(f'http://127.0.0.1:{port}{path}', data=data, headers=headers, method=method)
    try:
     with urllib.request.urlopen(req, timeout=3) as resp:
      return resp.status, resp.read().decode()
    except urllib.error.HTTPError as exc:
     return exc.code, exc.read().decode()

   try:
    with patch.object(gw, 'ROLE', 'resident'), \
         patch.object(gw, 'bridge', None), \
         patch.object(gw, 'archive', store), \
         patch.object(gw, 'archive_error', None), \
         patch.object(gw, 'runtime_manager', rm), \
         patch.object(gw, '_runtime_conflict_types', (ConflictErr,)):
     # /api/runtime/status
     code, body = request('GET', '/api/runtime/status')
     self.assertEqual(code, 200)
     status = json.loads(body)
     for key in (
      'runtime_state', 'session_id', 'active_profile', 'active_mode',
      'operation_id', 'step', 'progress', 'error', 'ros_domain_id',
      'allowed_profiles', 'allowed_modes', 'has_active_task', 'has_active_recording',
     ):
      self.assertIn(key, status)
     self.assertEqual(status['runtime_state'], 'IDLE')

     # /api/runtime/control valid -> 202, busy -> 409, extra field -> 400
     code, body = request('POST', '/api/runtime/control', {'action': 'START', 'request_id': 'r-ok', 'profile': 'zone_c_inspection', 'mode': 'KINEMATIC'})
     self.assertEqual(code, 202)
     self.assertTrue(json.loads(body)['pending'])
     code, _ = request('POST', '/api/runtime/control', {'action': 'START', 'request_id': 'busy', 'profile': 'zone_c_inspection'})
     self.assertEqual(code, 409)
     code, _ = request('POST', '/api/runtime/control', {'action': 'START', 'request_id': 'bad', 'profile': 'zone_c_inspection', 'args': ['x']})
     self.assertEqual(code, 400)

     # Offline /api/health honesty
     code, body = request('GET', '/api/health')
     self.assertEqual(code, 200)
     health = json.loads(body)
     self.assertFalse(health['ok'])
     self.assertFalse(health['ros'])
     self.assertEqual(health['runtime_state'], 'IDLE')
     self.assertTrue(all(v is False for v in health['required_services'].values()))
     self.assertEqual(health['modules']['archive_store']['status'], 'online')
     self.assertTrue(any(r.startswith('service:') for r in health['reasons']))

     # Offline /api/state includes runtime, top-level mode, and camera unavailable
     code, body = request('GET', '/api/state')
     self.assertEqual(code, 200)
     snap = json.loads(body)
     self.assertEqual(snap['runtime']['runtime_state'], 'IDLE')
     self.assertEqual(snap['mode'], snap['gateway']['mode'])
     self.assertEqual(snap['camera'], {'available': False})

     # Live control while IDLE -> 409
     code, _ = request('POST', '/api/control/command', {'command': 'HOVER', 'request_id': 'cmd-1'})
     self.assertEqual(code, 409)

     # ArchiveStore remains reviewable & reportable while IDLE
     code, body = request('POST', '/api/archive/review', {'inspection_id': 'i_1', 'reviewer': 'op', 'decision': 'PASS'})
     self.assertEqual(code, 200)
     self.assertIn('review_id', json.loads(body))
     code, body = request('POST', '/api/archive/report', {'mission_id': 'm_open'})
     self.assertEqual(code, 200)
     report = json.loads(body)
     code, html_body = request('GET', report['html_url'])
     self.assertEqual(code, 200)
     self.assertIn('m_open', html_body)
     code, json_body = request('GET', '/api/reports/m_open.json')
     self.assertEqual(code, 200)
     self.assertEqual(json.loads(json_body)['mission_id'], 'm_open')

     # Session change resets live state and interrupts open missions
     with gw.lock:
      gw.state['motion'] = {'health_ok': True}
      gw.state['trajectory'] = [{'x': 1, 'y': 2, 'z': 3}]
      gw.state['sources']['clock'] = {'received_monotonic': 1.0}
      gw.camera_frame = b'abc'
     gw._on_runtime_session_change('sess-new', 'IDLE')
     self.assertIsNone(gw.state['motion'])
     self.assertEqual(gw.state['trajectory'], [])
     self.assertEqual(gw.state['sources'], {})
     self.assertIsNone(gw.camera_frame)
     self.assertEqual(gw.state['gateway']['session_id'], 'sess-new')
     self.assertEqual(store.mission('m_open')['status'], 'INTERRUPTED')
   finally:
    server.shutdown()
    server.server_close()
    store.close()
if __name__=='__main__': unittest.main()
