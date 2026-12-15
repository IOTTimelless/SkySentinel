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

    def test_stream_warmup_requires_continuity(self):
        from unittest.mock import patch
        node=SimpleNamespace(tree=SimpleNamespace(service_is_ready=lambda:True),
            rays=SimpleNamespace(get_subscription_count=lambda:1),p=[0,0,.8],last_gt=9.95,
            last_rx=dict(raw=9.9,registered=9.9,odom=9.9),stream_start=dict(raw=9.5,registered=7))
        with patch('run.time.monotonic',return_value=10):
            self.assertFalse(Mission.warm(node))
            node.stream_start['raw']=7
            self.assertTrue(Mission.warm(node))
            node.last_rx['registered']=9
            self.assertFalse(Mission.warm(node))

    def test_map_timeout_has_bounded_retries(self):
        from unittest.mock import Mock
        tree=Mock()
        tree.call_async.return_value.done.return_value=False
        node=SimpleNamespace(tree=tree,spin=Mock(),event=Mock())
        with self.assertRaisesRegex(RuntimeError,'MAP_CAPTURE_FAILED'):
            Mission.capture(node,Path('unwritten.bt'))
        self.assertEqual(tree.remove_pending_request.call_count,3)
        self.assertEqual(node.event.call_count,3)

    def test_missing_first_recovery_cannot_borrow_second_motion(self):
        from audit import chain
        rows=[]
        for i in (0,1):
            for key in ('spawn_request','raw_hit','registered_hit','cost_hit','map_update',
                        'invalid','revoked','stale_rejected','apf_input','apf','accepted','motion'):
                rows.append(dict(event=key,wall=len(rows),revision=i+int(key=='map_update'),
                    version=i+int(key in ('accepted','motion')),old=i,delta=[[1,2,3]],
                    digest='base:version',kind='GLOBAL',reason='BLOCKED_STEP',path=[[0,0,0]],p=[.1,0,0]))
        self.assertTrue(chain(rows)[1])
        del rows[11]
        self.assertFalse(chain(rows)[1])

    def test_viewer_cannot_replace_apf_subscriber(self):
        from unittest.mock import Mock
        node=Mock()
        node.pub.get_subscription_count.return_value=1
        node.cmd.get_subscription_count.return_value=1
        node.goal.get_subscription_count.return_value=2
        node.count_publishers.return_value=1
        node.route.get_subscription_count.return_value=2
        subscribers=[SimpleNamespace(node_name=n) for n in ('rviz2','global_replan_manager')]
        node.get_subscriptions_info_by_topic.return_value=subscribers
        self.assertFalse(Mission.planner_ready(node))
        subscribers.append(SimpleNamespace(node_name='local_cost_volume_apf'))
        self.assertFalse(Mission.planner_ready(node))
        node.route.get_subscription_count.return_value=3
        self.assertTrue(Mission.planner_ready(node))

    def test_first_raw_hit_holds_before_cost_update(self):
        import numpy as np
        from unittest.mock import Mock
        node=SimpleNamespace(active=[[0,0,2],[2,0,2]],index=1,p=np.array([0.,0.,2.]),
                             watch=None,send=Mock(),event=Mock())
        cloud=np.array([[1,.01,2],[1,-.05,2.1],[1,.04,1.9]])
        Mission.observe(node,cloud)
        Mission.observe(node,cloud)
        node.send.assert_called_once_with(node.p,hold=True)
        self.assertIsNotNone(node.active)
