import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/m2r1'))
from geometry import distance


class PrimitiveDistance(unittest.TestCase):
    def test_box_surface_inside_corner(self):
        np.testing.assert_allclose(distance(np.array([[1,0,0],[0,0,0],[2,2,2]]),'box',[2,2,2]),[0,-1,3**.5])

    def test_capped_cylinder(self):
        np.testing.assert_allclose(distance(np.array([[0,0,3],[2,0,0],[0,0,0]]),'cylinder',[1,4]),[1,1,-1])
