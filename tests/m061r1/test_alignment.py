import pathlib,sys,unittest
import numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[2]/'scripts'/'m061r1'))
from analyze_static import interp
class AlignmentTests(unittest.TestCase):
 def test_timestamp_interpolation(self):self.assertAlmostEqual(interp(2,np.array([0,4]),np.array([0,8])),4)
 def test_no_extrapolation(self):self.assertIsNone(interp(5,np.array([0,4]),np.array([0,8])))
 def test_duplicate_timestamps_rejected(self):self.assertIsNone(interp(1,np.array([1,1]),np.array([0,2])))
if __name__=='__main__':unittest.main()
