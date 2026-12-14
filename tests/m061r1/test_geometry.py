import pathlib,sys,unittest,xml.etree.ElementTree as ET
import numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[2]/'scripts'/'m061r1'))
from geometry import vehicle_radius,gap
class GeometryTests(unittest.TestCase):
 def test_vehicle_enclosing_radius_covers_rotated_box(self):
  m=ET.fromstring('<model><link><pose>1 0 0 0 0 0</pose><collision><geometry><box><size>2 2 2</size></box></geometry></collision></link></model>')
  r,parts=vehicle_radius(m);self.assertAlmostEqual(r,6**.5);self.assertEqual(len(parts),1)
 def test_distance(self):self.assertAlmostEqual(gap(np.array([0,0,0]),np.array([1,1,1]),np.array([4,0,0]),np.array([5,1,1])),3)
 def test_missing_geometry_fails(self):
  with self.assertRaises(ValueError):vehicle_radius(ET.fromstring('<model/>'))
if __name__=='__main__':unittest.main()
