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
