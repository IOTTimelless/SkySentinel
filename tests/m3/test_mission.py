import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/m3'))
from run import validate, Mission


class TestMission(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/'scripts/m3/mission.json').read_text())

    def test_configuration(self):
        validate(self.cfg)
        for key,value in [('mode','SITL_CONTROL'),('frame','world'),('timeout_s',-1),
                          ('coverage_target_ratio',1.1),('min',[1,2,3]),('targets',[])]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(dict(self.cfg,**{key:value}))

    def test_identifiers_and_yaw(self):
        g=self.cfg['targets'][0]
        for invalid in [g,dict(g,id='X',yaw=math.nan)]:
            with self.assertRaises(ValueError):
                validate(dict(self.cfg,targets=[g,invalid]))

    def test_stale_goal_and_map(self):
        events=[]
        node=SimpleNamespace(goal_id='second',rev=2,vol=SimpleNamespace(version_id='digest'),
                             active=None,replies=[],event=lambda e,**kw:events.append(e))
        for goal,rev,digest in [('first',2,'digest'),('second',1,'digest'),('second',2,'wrong'),
                                ('second',2,'digest'),('second',2,'digest')]:
            Mission.receive(node,SimpleNamespace(data=json.dumps(dict(goal_id=goal,revision=rev,
                generated=1,route=dict(map_version=digest)))))
        self.assertEqual(events,['stale_rejected']*3+['generated','duplicate_rejected'])
        self.assertEqual(len(node.replies),1)

    def test_cancel(self):
        with self.assertRaises(InterruptedError):
            Mission.guard(SimpleNamespace(cancelled=True))

    def test_shadow_is_unknown_not_measured_occupancy(self):
        import numpy as np
        from live import apply_snapshot
        v=SimpleNamespace(cells=np.ones((6,3,3),dtype=int),refresh=lambda:None)
        v.cells[0,1,1]=2
        apply_snapshot(v,[(1,1,4),(1,1,5)],shadow=True)
        self.assertEqual(v.cells[:,1,1].tolist(),[2,0,0,0,2,2])
        self.assertTrue((v.cells[:,0,0]==1).all())

    def test_corridor_is_sensor_driven(self):
        import numpy as np
        from monitor import obstruction
        path=[[0,0,2],[2,0,2]]
        cloud=np.array([[1,.01,2],[1,-.05,2.1],[1,.04,1.9]])
        self.assertIsNotNone(obstruction(cloud,path,.454))
        self.assertIsNone(obstruction(cloud+[0,1,0],path,.454))
        self.assertIsNone(obstruction(cloud[:1],path,.454))
