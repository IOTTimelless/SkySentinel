import sys, unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from m05_world_math import anchor_from_sample, stable_anchor
class AnchorTest(unittest.TestCase):
 def test_world_to_initial_frame_includes_imu_offset(self):
  p,q=anchor_from_sample([4,14,.055],[0,0,0,1],[.02,0,-.07],[0,0,0,1],.02)
  self.assertAlmostEqual(p[0],3.98);self.assertAlmostEqual(p[2],.145);self.assertAlmostEqual(abs(q[3]),1)
 def test_alignment_handles_rotated_body(self):
  from scipy.spatial.transform import Rotation
  q=Rotation.from_euler('z',90,degrees=True).as_quat()
  p,r=anchor_from_sample([4,14,0],q,[1,0,0],[0,0,0,1],.02)
  self.assertAlmostEqual(p[0],4);self.assertAlmostEqual(p[1],13);self.assertAlmostEqual(p[2],.02)
  self.assertAlmostEqual(Rotation.from_quat(r).as_euler('xyz',degrees=True)[2],90)
 def test_rejects_inconsistent_rotation(self):
  from scipy.spatial.transform import Rotation
  q=Rotation.from_euler('z',.2).as_quat()
  with self.assertRaises(ValueError):stable_anchor([([0,0,0],[0,0,0,1]),([0,0,0],q)],.03)
 def test_rejects_moving_or_inconsistent_samples(self):
  with self.assertRaises(ValueError):stable_anchor([([0,0,0],[0,0,0,1]),([.2,0,0],[0,0,0,1])],.03)
if __name__=='__main__':unittest.main()
