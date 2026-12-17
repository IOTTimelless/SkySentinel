"""Automated tests for M0.6.2 PX4 Control Adapter (transforms, encoding, ACK, timeouts, auth)."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

PKG_SRC = Path(__file__).resolve().parents[2] / 'drone_ws/src/sky_sentinel_motion'
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from sky_sentinel_motion.core.models import (
    AdapterMode,
    CommandLifecycleState,
    ControlAuthorizationError,
    PX4Constants,
    SetpointCommandENU,
    enu_yaw_to_ned_yaw,
    ned_yaw_to_enu_yaw,
)
from sky_sentinel_motion.backends.px4_sitl.px4_adapter import (
    MockPX4Adapter,
    SITLPX4Adapter,
    encode_body_velocity_flu_to_frd,
    encode_offboard_control_mode,
    encode_trajectory_setpoint,
    encode_vehicle_command,
)


class TestPX4Adapter(unittest.TestCase):
    def test_coordinate_transforms_and_message_encoding(self):
        cmd_enu = SetpointCommandENU(
            position_enu=(1.5, 2.5, 1.0),
            velocity_enu=(0.1, -0.2, 0.05),
            yaw_enu=0.0,
            yawspeed_enu=0.25,
            frame_id='px4_local_enu',
        )
        sp = encode_trajectory_setpoint(cmd_enu, 123456)
        self.assertEqual(sp.timestamp, 123456)
        # ENU (E=1.5, N=2.5, U=1.0) -> NED (N=2.5, E=1.5, D=-1.0)
        self.assertAlmostEqual(sp.position[0], 2.5, places=6)
        self.assertAlmostEqual(sp.position[1], 1.5, places=6)
        self.assertAlmostEqual(sp.position[2], -1.0, places=6)
        self.assertAlmostEqual(sp.velocity[0], -0.2, places=6)
        self.assertAlmostEqual(sp.velocity[1], 0.1, places=6)
        self.assertAlmostEqual(sp.velocity[2], -0.05, places=6)
        self.assertAlmostEqual(sp.yaw, math.pi / 2.0, places=6)
        self.assertAlmostEqual(sp.yawspeed, -0.25, places=6)
        self.assertAlmostEqual(ned_yaw_to_enu_yaw(enu_yaw_to_ned_yaw(0.4)), 0.4, places=6)

        frd = encode_body_velocity_flu_to_frd((1.0, 2.0, 3.0))
        self.assertEqual(frd, [1.0, -2.0, -3.0])

        mode = encode_offboard_control_mode(999, position=True)
        self.assertTrue(mode.position)
        self.assertFalse(mode.attitude)
        self.assertFalse(mode.actuator)

        vcmd = encode_vehicle_command(PX4Constants.VEHICLE_CMD_NAV_LAND, 888)
        self.assertEqual(vcmd.command, PX4Constants.VEHICLE_CMD_NAV_LAND)
        self.assertTrue(vcmd.from_external)

    def test_reject_world_enu_setpoint_without_local_conversion(self):
        bad_cmd = SetpointCommandENU(position_enu=(4.0, 14.0, 1.0), frame_id='world_enu')
        with self.assertRaises(ValueError):
            encode_trajectory_setpoint(bad_cmd, 100)

    def test_unauthorized_control_request_rejected(self):
        adapter = MockPX4Adapter(authorization_check=lambda _a: (False, 'blocked by test'))
        with self.assertRaises(ControlAuthorizationError):
            adapter.request_arm(1.0)
        with self.assertRaises(ControlAuthorizationError):
            adapter.publish_setpoint(SetpointCommandENU(position_enu=(0.0, 0.0, 1.0)), 1.0)
        self.assertEqual(len(adapter.sent_commands), 0)
        self.assertEqual(len(adapter.sent_setpoints), 0)

    def test_command_ack_and_state_effect_distinguished(self):
        adapter = MockPX4Adapter(authorization_check=lambda _a: (True, 'ok'), command_ack_timeout_s=2.0)
        cmd = adapter.request_arm(10.0)
        self.assertEqual(cmd.lifecycle, CommandLifecycleState.SENT)

        # ACK accepted, but arming_state not yet ARMED -> ACCEPTED (not EFFECTIVE yet)
        adapter.on_command_ack(PX4Constants.VEHICLE_CMD_COMPONENT_ARM_DISARM, PX4Constants.VEHICLE_CMD_RESULT_ACCEPTED, 10.2)
        self.assertEqual(cmd.lifecycle, CommandLifecycleState.ACCEPTED)

        # Now PX4 reports ARMED -> EFFECTIVE
        adapter.state.arming_state = PX4Constants.ARMING_STATE_ARMED
        adapter.poll_command_lifecycle(10.4)
        self.assertEqual(cmd.lifecycle, CommandLifecycleState.EFFECTIVE)
        self.assertIsNone(adapter.get_pending_command())

    def test_command_rejected_by_px4(self):
        adapter = MockPX4Adapter(authorization_check=lambda _a: (True, 'ok'))
        cmd = adapter.request_offboard_mode(5.0)
        adapter.on_command_ack(PX4Constants.VEHICLE_CMD_DO_SET_MODE, PX4Constants.VEHICLE_CMD_RESULT_DENIED, 5.1)
        self.assertEqual(cmd.lifecycle, CommandLifecycleState.REJECTED)
        self.assertIsNone(adapter.get_pending_command())

    def test_command_ack_timeout(self):
        adapter = MockPX4Adapter(authorization_check=lambda _a: (True, 'ok'), command_ack_timeout_s=1.0)
        cmd = adapter.request_arm(10.0)
        adapter.poll_command_lifecycle(11.2)
        self.assertEqual(cmd.lifecycle, CommandLifecycleState.TIMED_OUT)

    def test_command_state_mismatch_after_ack(self):
        adapter = MockPX4Adapter(authorization_check=lambda _a: (True, 'ok'), command_ack_timeout_s=1.0)
        cmd = adapter.request_offboard_mode(10.0)
        adapter.on_command_ack(PX4Constants.VEHICLE_CMD_DO_SET_MODE, PX4Constants.VEHICLE_CMD_RESULT_ACCEPTED, 10.1)
        # Never transitions nav_state to OFFBOARD -> STATE_MISMATCH
        adapter.poll_command_lifecycle(11.5)
        self.assertEqual(cmd.lifecycle, CommandLifecycleState.STATE_MISMATCH)

    def test_sitl_control_refuses_init_when_real_control_disabled(self):
        with self.assertRaises(ControlAuthorizationError):
            SITLPX4Adapter(node=None, mode=AdapterMode.SITL_CONTROL, enable_real_control=False)


if __name__ == '__main__':
    unittest.main()
