import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts'))
from m063_instance import Instance, fields
from m063_run import participant


class SessionTest(unittest.TestCase):
    def test_refuse_other_workdir(self):
        with self.assertRaises(RuntimeError):
            Instance('/tmp')

    def test_duplicate_and_mixed_receivers(self):
        owner = SimpleNamespace(node_name='controller',endpoint_gid=bytes(24))
        other = SimpleNamespace(node_name='controller',endpoint_gid=bytes([1]*24))
        node = SimpleNamespace(get_name=lambda:'controller',get_publishers_info_by_topic=lambda t:[owner],
                               get_subscriptions_info_by_topic=lambda t:[owner])
        self.assertEqual(participant(node,True),'00'*12)
        for endpoints in ([other],[owner,other],[]):
            node.get_subscriptions_info_by_topic=lambda t:endpoints
            with self.assertRaises(RuntimeError):
                participant(node,True)
        node.get_subscriptions_info_by_topic=lambda t:[owner]
        node.get_publishers_info_by_topic=lambda t:[owner,other]
        with self.assertRaises(RuntimeError):
            participant(node,True)

    def test_unpublished_is_not_ack(self):
        self.assertEqual(fields('never published'),{})
        self.assertEqual(fields('    result: 0\n    command: 400')['command'],'400')

    def test_feedback_loss(self):
        from m063_run import feedback_failures
        topics={'trajectory_setpoint':{'timestamp':'10000000'},'estimator_status_flags':{'cs_ev_pos':'True'}}
        inst=SimpleNamespace(read=topics.get)
        self.assertEqual(feedback_failures(inst,10.1),[])
        self.assertEqual(feedback_failures(inst,10.4),['stale_px4_target'])
        topics['estimator_status_flags']['cs_ev_pos']='False'
        self.assertEqual(feedback_failures(inst,10.1),['ev_inactive'])
