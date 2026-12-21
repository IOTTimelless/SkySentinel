import json
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[1]
class GatewayContractTest(unittest.TestCase):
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
 def test_frontend_has_three_workspaces_and_no_control_topic(self):
  source=(ROOT/'frontend/app.js').read_text()
  for name in ('飞行台','任务规划','巡检档案'):
   self.assertIn(name,source)
  self.assertNotIn('/fmu/in/',source)
  self.assertIn('waypoint-map',source)
  self.assertIn('data-axis=',source)
if __name__=='__main__': unittest.main()
