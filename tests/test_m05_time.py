import importlib.util
import unittest
from pathlib import Path
spec=importlib.util.spec_from_file_location('clock_adapter',Path(__file__).resolve().parents[1]/'scripts/m05_time.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class TestTime(unittest.TestCase):
 def test_uses_wall_epoch_with_simulated_sample_age(self):
  self.assertEqual(m.epoch_sample_us(100_000_000,100_200_000,1_700_000_000_000_000),1_699_999_999_800_000)
 def test_compensates_px4_dds_offset_when_simulation_slower_than_wall(self):
  value=m.dds_sample_us(105000000,105100000,2000000,-1699999900000000,105000000,1500000)
  self.assertEqual(value, 1700000005400000)
 def test_dds_rejects_stale_sync_future_sample_and_clock_reset(self):
  cases=[(100,110,4_000_001,-1000,100,1), (110,100,100,-1000,100,50), (100,90,40,-1000,100,50), (80,90,100,-1000,100,50)]
  for args in cases:
   with self.assertRaises(ValueError):m.dds_sample_us(*args)
 def test_rejects_future_and_stale_or_uninitialized_clock(self):
  for stamp,now in [(1,0),(11,10),(1,1_000_002)]:
   with self.assertRaises(ValueError):m.epoch_sample_us(stamp,now,100)
if __name__=='__main__':unittest.main()
