import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"scripts/m2"))
from navigation import Volume, Mission


class TestSafeVolume(unittest.TestCase):
    def test_known_unknown_occupied_boundary_and_sweep(self):
        v = Volume.__new__(Volume)
        v.res = .15
        v.origin = np.zeros(3)
        v.version = "test"
        v.cells = np.ones((25,25,25),dtype=np.uint8)
        v.cells[:,:,12] = 0
        v.cells[12,12,5] = 2
        v.refresh()
        for p in ((1.875,1.875,1.875),(.825,1.875,1.875),(-1,1,1),(.05,1,1)):
            self.assertLessEqual(v.clearance(p),0)
        self.assertGreater(v.clearance((2.85,1.5,1.5)),0)
        self.assertLessEqual(v.segment((.8,.8,1.5),(2.85,.8,1.5)),0)

    def test_cancel_and_stale_version(self):
        from types import SimpleNamespace
        p = SimpleNamespace(active=dict(goal=[0,0,1],yaw_rad=0,map_version="old"),
                            volume=SimpleNamespace(version_id="new"))
        m = Mission(p,[([0,0,1],0)])
        m.state="ACTIVE"
        self.assertFalse(m.arrived([0,0,1],0))
        m.cancel()
        with self.assertRaises(ValueError):
            m.next_path([0,0,1])
        self.assertIsNone(p.active)
