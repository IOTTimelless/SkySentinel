"""M0.6.3 SITL experiment and fault-injection wrapper.

Canonical SITL control execution lives in sky_sentinel_motion.backends.px4_sitl.executor.
This script only wires optional M0.6.3 fault-injection scenarios on top of it.
"""
import json
import os
import time

import rclpy

from sky_sentinel_motion.core.state_machine import MotionState
from sky_sentinel_motion.backends.px4_sitl.executor import (
    SITLMissionExecutor,
    evaluate_uorb_feedback_failures as feedback_failures,
    run_sitl_session,
    verify_single_dds_participant as participant,
)
from sky_sentinel_motion.backends.px4_sitl.instance import require

SUPPORTED_CASES = (
    'normal', 'FI1', 'FI2', 'FI3', 'FI4', 'FI5', 'SP', 'LINK', 'EV_GUARD', 'SP_GUARD',
)


def _make_fault_hook(case: str):
    require(case in SUPPORTED_CASES, 'unsupported case')
    if case == 'normal':
        return None

    state = {'injected': False}

    def hook(node, inst, out, sim_t):
        fsm = node.fsm
        if state['injected']:
            return None
        if fsm.state != MotionState.HOVER or sim_t - fsm.history[-1].sim_time_s < 2.0:
            return None
        from m063_fault import inject

        state['injected'] = True
        inject(case, node, inst, out)
        if case in ('LINK', 'FI4', 'FI1', 'FI2'):
            # Observe through local uORB even when the ROS participant disappears.
            deadline = time.monotonic() + 30.0
            with (out / 'recovery.jsonl').open('x') as stream:
                next_sample = 0.0
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if time.monotonic() < next_sample:
                        continue
                    next_sample = time.monotonic() + 0.15
                    status = inst.read('vehicle_status')
                    land = inst.read('vehicle_land_detected')
                    print(
                        json.dumps(dict(status=status, land=land, wall=time.monotonic())),
                        file=stream,
                        flush=True,
                    )
                    if status.get('arming_state') == '1' and land.get('landed') == 'True':
                        print('uORB confirmed landed and disarmed', flush=True)
                        return 1
                    if case == 'FI4' and node._latest_sim_s > sim_t + 0.2:
                        break
                else:
                    raise RuntimeError('recovery unconfirmed')
        return None

    return hook


def experiment(node, inst, out):
    case = os.getenv('M063_SCENARIO', 'normal')
    return SITLMissionExecutor(node, inst, out, fault_hook=_make_fault_hook(case)).execute()


def run(args):
    case = os.getenv('M063_SCENARIO', 'normal')
    return run_sitl_session(
        px4_workdir=args.px4_workdir,
        test_id=args.test_id,
        fault_hook=_make_fault_hook(case),
    )


__all__ = ['participant', 'feedback_failures', 'experiment', 'run']
