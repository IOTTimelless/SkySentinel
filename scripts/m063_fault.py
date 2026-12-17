"""Single-use experiments in a fresh, verified, supervised simulation."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from m063_instance import ROOT,require


def inject(case,n,inst,out):
    inst.check()
    t0=n._latest_sim_s
    start=time.monotonic()
    stream=(out/'fault.jsonl').open('x')
    def sample(event):
        row=dict(event=event,wall=time.monotonic()-start,sim=n._latest_sim_s,clock0=t0,
                 status=inst.read('vehicle_status'),flags=inst.read('failsafe_flags'),
                 land=inst.read('vehicle_land_detected'),local=inst.read('vehicle_local_position'),
                 ev=inst.read('estimator_aid_src_ev_pos'),sp=inst.read('trajectory_setpoint'))
        print(json.dumps(row),file=stream,flush=True)
    sample('before')
    if case=='FI5':
        cmd=[ROOT/'scripts/m062_start.sh','--mode','sitl_control','--test-id','second', '--px4-workdir',inst.cwd]
        result=subprocess.run(cmd,timeout=3,capture_output=True,text=True)
        require(result.returncode==4 and 'lease' in result.stdout,'mutual exclusion')
        sample(result.stdout.strip())
        stream.close()
        return
    def physics(service):
        from std_srvs.srv import Empty
        client=n.create_client(Empty,service)
        require(client.wait_for_service(timeout_sec=2),service)
        future=client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(n,future,timeout_sec=4)
        require(future.done() and future.result() is not None,service)
        n.destroy_client(client)
    paused=None
    if case in ('FI2','EV_GUARD'):
        children=(inst.parent/'task'/inst.parent.name/'children').read_text().split()
        matches=[pid for pid in children if b'/workspace/SkySentinel/scripts/m05_lio_bridge.py\0' in Path('/proc',pid,'cmdline').read_bytes()]
        require(len(matches)==1,'bridge identity')
        paused=int(matches[0])
    elif case=='LINK':
        paused=int(inst.agent.name)
    elif case=='FI4':
        physics('/pause_physics')
    elif case=='FI3':
        (inst.run/'ev_jump').touch(exist_ok=False)
    elif case not in ('FI1','SP','SP_GUARD'):
        raise ValueError(case)
    start=time.monotonic()
    t0=n._latest_sim_s
    if paused:
        os.kill(paused,signal.SIGSTOP)
    try:
        sample('injected')
        next_poll=0
        while time.monotonic()-start < 16:
            rclpy.spin_once(n,timeout_sec=.01)
            elapsed=time.monotonic()-start
            if elapsed<next_poll:
                continue
            next_poll=elapsed+.09
            if case=='FI4' and elapsed>=3:
                break
            if case in ('EV_GUARD','SP_GUARD'):
                from m063_run import feedback_failures
                failures=feedback_failures(inst,n._latest_sim_s)
                if failures:
                    sample('guard='+','.join(failures))
                    if case=='EV_GUARD':
                        # Keep EV absent through landing. Restore only in controller teardown.
                        inst.paused_bridge=(paused,Path('/proc',str(paused),'stat').read_text().split()[21])
                        paused=None
                    break
            if case in ('SP','SP_GUARD','EV_GUARD','FI2','FI3'):
                from m063_run import participant
                require(participant(n,True)==inst.evidence['gid'],'changed receiver during injection')
                inst.check()
                if case in ('SP','SP_GUARD'):
                    from sky_sentinel_motion.backends.px4_sitl.px4_adapter import encode_offboard_control_mode
                    n.adapter._require_control_authorized('heartbeat')
                    n.adapter._transmit_offboard_mode(encode_offboard_control_mode(0))
                elif n.adapter.state.is_offboard and n.adapter.state.xy_valid and n.adapter.state.z_valid:
                    n.adapter.publish_setpoint(n.trajectory.build_px4_setpoint(target_world_enu=(4,14,1)),n._latest_sim_s)
            sample('observe')
            if n._latest_sim_s-t0>= (2.5 if case in ('SP','FI3') else 5):
                break
    finally:
        if case=='FI4':
            sample('clock_failure='+str(n.health.evaluate(time.monotonic()).active_failures))
            physics('/unpause_physics')
        if paused:
            os.kill(paused,signal.SIGCONT)
        sample('end_injection')
        stream.close()
    n.fsm.request_manual_abort(n._latest_sim_s,time.monotonic(),'isolated fault '+case)
