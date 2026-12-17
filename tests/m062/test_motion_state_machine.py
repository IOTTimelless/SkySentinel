"""Automated tests for M0.6.2 formal MotionStateMachine (nominal + abnormal flows)."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

PKG_SRC = Path(__file__).resolve().parents[2] / 'drone_ws/src/sky_sentinel_motion'
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from sky_sentinel_motion.core.models import PX4Constants
from sky_sentinel_motion.core.state_machine import (
    AbortPhase,
    MotionFSMConfig,
    MotionState,
    MotionStateMachine,
)
from sky_sentinel_motion.backends.px4_sitl.px4_adapter import MockPX4Adapter
from sky_sentinel_motion.core.trajectory_manager import TrajectoryManager

TRAJ_CFG = PKG_SRC / 'config/candidate_trajectory.json'


def _make_fsm(auto_ack=True, auto_apply=True, cfg: MotionFSMConfig | None = None):
    traj = TrajectoryManager.from_file(TRAJ_CFG)
    traj.set_validated_px4_origin_world_enu(traj.get_phase_target_world_enu('START'))
    adapter = MockPX4Adapter(
        authorization_check=lambda _a: (True, 'ok'),
        auto_ack_commands=auto_ack,
        auto_apply_state=auto_apply,
    )
    adapter.set_mock_position_enu_local((0.0, 0.0, 0.0))
    fsm = MotionStateMachine(adapter, traj, cfg or MotionFSMConfig(prestream_duration_s=0.6, hover_duration_s=2.0, settle_duration_s=0.6))
    return fsm, adapter, traj


class TestMotionStateMachine(unittest.TestCase):
    def test_nominal_full_mission_flow(self):
        fsm, adapter, traj = _make_fsm()
        t = 0.0
        self.assertTrue(fsm.start_mission(t, t))
        self.assertEqual(fsm.state, MotionState.PRECHECK)
        fsm.grant_operator_authorization()

        visited = [fsm.state]
        for _ in range(250):
            t += 0.2
            if fsm.state in (MotionState.TAKEOFF, MotionState.HOVER, MotionState.TRANSLATE, MotionState.RETURN):
                tgt = fsm.current_target_world_enu or traj.get_phase_target_world_enu('START')
                adapter.set_mock_position_enu_local(traj.world_enu_to_px4_local_enu(tgt), vel_enu=(0.0, 0.0, 0.0))
                adapter.state.landed = False
                adapter.state.ground_contact = False
            elif fsm.state == MotionState.LAND:
                adapter.set_mock_position_enu_local((0.0, 0.0, 0.0))
                adapter.state.landed = True
                adapter.state.ground_contact = True
                adapter.state.at_rest = True

            st = fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
            if st != visited[-1]:
                visited.append(st)
            if st == MotionState.COMPLETE:
                break

        self.assertEqual(fsm.state, MotionState.COMPLETE)
        expected = [
            MotionState.PRECHECK, MotionState.WAIT_AUTHORIZATION, MotionState.OFFBOARD_PRESTREAM,
            MotionState.ARM, MotionState.TAKEOFF, MotionState.HOVER, MotionState.TRANSLATE,
            MotionState.RETURN, MotionState.LAND, MotionState.DISARM, MotionState.COMPLETE,
        ]
        self.assertEqual(visited, expected)

    def test_arrival_not_settled_blocks_transition(self):
        fsm, adapter, traj = _make_fsm()
        t = 0.0
        fsm.start_mission(t, t)
        fsm.grant_operator_authorization()
        for _ in range(15):
            t += 0.2
            fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
            if fsm.state == MotionState.TAKEOFF:
                break
        self.assertEqual(fsm.state, MotionState.TAKEOFF)

        # At target position, but still moving faster than settle_speed_mps -> must NOT enter HOVER
        tgt = traj.get_phase_target_world_enu('TAKEOFF')
        adapter.set_mock_position_enu_local(traj.world_enu_to_px4_local_enu(tgt), vel_enu=(0.0, 0.0, 0.20))
        for _ in range(10):
            t += 0.2
            fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
        self.assertEqual(fsm.state, MotionState.TAKEOFF)

    def test_takeoff_hover_return_land_timeouts(self):
        # Takeoff timeout
        fsm, adapter, _ = _make_fsm(cfg=MotionFSMConfig(
            prestream_duration_s=0.4, settle_duration_s=0.4,
            state_timeouts_s={s.value: 2.0 for s in MotionState},
        ))
        t = 0.0
        fsm.start_mission(t, t)
        fsm.grant_operator_authorization()
        for _ in range(40):
            t += 0.2
            fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
            if fsm.state == MotionState.ABORT:
                break
        self.assertEqual(fsm.state, MotionState.ABORT)
        self.assertIn('state_timeout:TAKEOFF', fsm.abort_reason)

        # Hover timeout
        fsm2, adapter2, traj2 = _make_fsm(cfg=MotionFSMConfig(
            prestream_duration_s=0.2, hover_duration_s=10.0, settle_duration_s=0.2,
            state_timeouts_s={**{s.value: 15.0 for s in MotionState}, MotionState.HOVER.value: 1.5},
        ))
        t = 0.0
        fsm2.start_mission(t, t)
        fsm2.grant_operator_authorization()
        for _ in range(80):
            t += 0.2
            if fsm2.state == MotionState.TAKEOFF:
                tgt = traj2.get_phase_target_world_enu('TAKEOFF')
                adapter2.set_mock_position_enu_local(traj2.world_enu_to_px4_local_enu(tgt))
            fsm2.tick(t, t, precheck_ok=True, guard_allowed=True)
            if fsm2.state == MotionState.ABORT:
                break
        self.assertEqual(fsm2.state, MotionState.ABORT)
        self.assertIn('state_timeout:HOVER', fsm2.abort_reason)

        # Return timeout
        fsm3, adapter3, traj3 = _make_fsm(cfg=MotionFSMConfig(
            prestream_duration_s=0.2, hover_duration_s=0.4, settle_duration_s=0.2,
            state_timeouts_s={**{s.value: 15.0 for s in MotionState}, MotionState.RETURN.value: 1.0},
        ))
        t = 0.0
        fsm3.start_mission(t, t)
        fsm3.grant_operator_authorization()
        for _ in range(120):
            t += 0.2
            if fsm3.state in (MotionState.TAKEOFF, MotionState.HOVER, MotionState.TRANSLATE):
                tgt = traj3.get_phase_target_world_enu(fsm3.state.value)
                adapter3.set_mock_position_enu_local(traj3.world_enu_to_px4_local_enu(tgt))
            fsm3.tick(t, t, precheck_ok=True, guard_allowed=True)
            if fsm3.state == MotionState.ABORT:
                break
        self.assertEqual(fsm3.state, MotionState.ABORT)
        self.assertIn('state_timeout:RETURN', fsm3.abort_reason)

        # Land timeout
        fsm4, adapter4, traj4 = _make_fsm(cfg=MotionFSMConfig(
            prestream_duration_s=0.2, hover_duration_s=0.4, settle_duration_s=0.2,
            state_timeouts_s={**{s.value: 15.0 for s in MotionState}, MotionState.LAND.value: 1.0},
        ))
        t = 0.0
        fsm4.start_mission(t, t)
        fsm4.grant_operator_authorization()
        for _ in range(150):
            t += 0.2
            if fsm4.state in (MotionState.TAKEOFF, MotionState.HOVER, MotionState.TRANSLATE, MotionState.RETURN):
                tgt = traj4.get_phase_target_world_enu(fsm4.state.value)
                adapter4.set_mock_position_enu_local(traj4.world_enu_to_px4_local_enu(tgt))
                adapter4.state.landed = False
            fsm4.tick(t, t, precheck_ok=True, guard_allowed=True)
            if fsm4.state == MotionState.ABORT:
                break
        self.assertEqual(fsm4.state, MotionState.ABORT)
        self.assertIn('state_timeout:LAND', fsm4.abort_reason)

    def test_mode_switch_rejected_aborts(self):
        fsm, adapter, _ = _make_fsm(auto_ack=True, auto_apply=False)
        adapter.forced_ack_results[PX4Constants.VEHICLE_CMD_DO_SET_MODE] = PX4Constants.VEHICLE_CMD_RESULT_DENIED
        t = 0.0
        fsm.start_mission(t, t)
        fsm.grant_operator_authorization()
        for _ in range(20):
            t += 0.2
            fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
            if fsm.state == MotionState.ABORT:
                break
        self.assertEqual(fsm.state, MotionState.ABORT)
        self.assertIn('REJECTED', fsm.abort_reason)

    def test_manual_abort_handover_lifecycle_and_terminal_lock(self):
        fsm, adapter, _ = _make_fsm()
        t = 0.0
        fsm.start_mission(t, t)
        fsm.grant_operator_authorization()
        for _ in range(15):
            t += 0.2
            fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
            if fsm.state == MotionState.TAKEOFF:
                break
        adapter.state.landed = False

        # Manual abort while airborne -> ABORT != SAFE_EXIT_COMPLETE yet
        fsm.request_manual_abort(t, t, 'operator_stop')
        self.assertEqual(fsm.state, MotionState.ABORT)
        self.assertEqual(fsm.abort_phase, AbortPhase.MISSION_ABORTED)

        # Next tick sends LAND handover
        t += 0.2
        fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
        self.assertEqual(fsm.abort_phase, AbortPhase.HANDOVER_REQUESTED)

        # PX4 confirms AUTO_LAND
        t += 0.2
        fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
        self.assertEqual(fsm.abort_phase, AbortPhase.AWAITING_PX4_CONFIRMATION)

        # PX4 confirms landed & disarmed -> SAFE_EXIT_COMPLETE
        adapter.state.landed = True
        adapter.state.arming_state = PX4Constants.ARMING_STATE_STANDBY
        t += 0.2
        fsm.tick(t, t, precheck_ok=True, guard_allowed=True)
        self.assertEqual(fsm.abort_phase, AbortPhase.SAFE_EXIT_COMPLETE)

        # Terminal ABORT cannot resume mission
        sent_before = len(adapter.sent_setpoints)
        self.assertFalse(fsm.start_mission(t + 1.0, t + 1.0))
        fsm.tick(t + 1.2, t + 1.2, precheck_ok=True, guard_allowed=True)
        self.assertEqual(fsm.state, MotionState.ABORT)
        self.assertEqual(len(adapter.sent_setpoints), sent_before)


if __name__ == '__main__':
    unittest.main()
