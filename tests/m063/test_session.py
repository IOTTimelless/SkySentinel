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

    def test_approach_requires_settled_feedback(self):
        from unittest.mock import Mock
        from sky_sentinel_motion_test.motion_state_machine import MotionStateMachine, MotionState, MotionFSMConfig
        adapter=Mock()
        adapter.mode.value='SITL_CONTROL'
        trajectory=Mock(max_speed_mps=.15)
        trajectory.get_phase_target_world_enu.return_value=(4,14,1)
        fsm=MotionStateMachine(adapter=adapter,trajectory=trajectory,config=MotionFSMConfig(sitl_land_handover_z=.25))
        fsm.state=MotionState.LAND
        fsm._publish_world_target=Mock()
        fsm._is_within_target_and_settled=Mock(return_value=False)
        vs=SimpleNamespace(is_offboard=True,is_armed=True,xy_valid=True,z_valid=True,landed=False)
        for t in (2,6):
            fsm._step_state(t,t,vs,True,True,())
        adapter.request_land.assert_not_called()
        fsm._publish_world_target.assert_called_with((4,14,.25),6)
        fsm._is_within_target_and_settled.return_value=True
        fsm._step_state(7,7,vs,True,True,())
        adapter.request_land.assert_called_once_with(7)
