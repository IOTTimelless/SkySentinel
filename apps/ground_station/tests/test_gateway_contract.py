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
 def test_frontend_has_three_workspaces_and_no_control_topic(self):
  source=(ROOT/'frontend/app.js').read_text()
  for name in ('飞行台','任务规划','巡检档案'):
   self.assertIn(name,source)
  self.assertIn('health-modules',source)
  self.assertNotIn('/fmu/in/',source)
  self.assertIn('waypoint-map',source)
  self.assertIn('data-axis=',source)
 def test_archive_and_payload_success_responses_are_http_success(self):
  from apps.ground_station.gateway.gateway import Handler
  self.assertEqual(Handler.result_status(None, {'recording': True}), 200)
  self.assertEqual(Handler.result_status(None, {'inspection_id': 'i-1', 'asset': {}}), 200)
  self.assertEqual(Handler.result_status(None, {'report_path': '/tmp/report.html'}), 200)
  self.assertEqual(Handler.result_status(None, {'accepted': False}), 409)
if __name__=='__main__': unittest.main()
