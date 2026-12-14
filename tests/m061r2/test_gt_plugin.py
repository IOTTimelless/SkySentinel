import importlib.util
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'm061r2'))
from time_align import audit_timestamps

spec = importlib.util.spec_from_file_location('m05', ROOT / 'scripts/m0_5_start.py')
m05 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m05)


class GroundTruthPluginTests(unittest.TestCase):
    def test_render_world_injects_ground_truth_plugin(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp) / 'world.sdf'
            m05.render_world(ROOT, dest)
            world = ET.parse(dest).getroot().find('world')
            plugin = world.find("./plugin[@name='sky_sentinel_ground_truth']")
            self.assertIsNotNone(plugin)
            self.assertEqual(plugin.get('filename'), 'libsky_sentinel_ground_truth.so')
            self.assertEqual(plugin.findtext('model_name'), 'iris_mid360')
            self.assertEqual(plugin.findtext('imu_link_name'), 'ros_imu_link')
            self.assertEqual(plugin.findtext('lidar_link_name'), 'mid360_link')
            self.assertEqual(plugin.findtext('world_frame'), 'world')
            self.assertEqual(plugin.findtext('topic_prefix'), '/sky_sentinel/gt')
            self.assertEqual(float(plugin.findtext('publish_rate')), 50.0)

    def test_gt_timestamp_audit_detects_healthy_and_faulty_streams(self):
        # Healthy 50 Hz sim-time stream (20 ms step)
        healthy = [1_000_000_000 + i * 20_000_000 for i in range(100)]
        a = audit_timestamps(healthy)
        self.assertEqual(a.valid_count, 100)
        self.assertEqual(a.non_monotonic_count, 0)
        self.assertEqual(a.duplicate_count, 0)
        self.assertEqual(a.gap_count, 0)
        self.assertAlmostEqual(a.rate_hz, 50.0, places=3)

        # Faulty stream with zero stamp, duplicate, backward jump, and gap
        faulty = [
            0,
            1_000_000_000,
            1_020_000_000,
            1_040_000_000,
            1_040_000_000,
            1_030_000_000,
            1_060_000_000,
            1_080_000_000,
            1_300_000_000,
        ]
        af = audit_timestamps(faulty)
        self.assertEqual(af.invalid_stamp_count, 1)
        self.assertEqual(af.duplicate_count, 1)
        self.assertEqual(af.non_monotonic_count, 1)
        self.assertGreaterEqual(af.gap_count, 1)


if __name__ == '__main__':
    unittest.main()
