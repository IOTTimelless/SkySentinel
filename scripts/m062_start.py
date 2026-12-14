#!/usr/bin/env python3
"""SkySentinel M0.6.2 dedicated launcher supporting MOCK, OBSERVE_ONLY, and gated SITL_CONTROL.

Safety rules:
- Never modifies or bypasses M0.5 startup safety mechanisms.
- Never uses unscoped pkill/killall; tracks and stops ONLY processes it owns via PID file.
- SITL_CONTROL is implemented end-to-end but hard-blocked while enable_real_control is false.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


REPO_ROOT = Path(__file__).resolve().parents[1]
PKG_SRC = REPO_ROOT / 'drone_ws/src/sky_sentinel_motion_test'
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

PID_FILE = REPO_ROOT / 'logs/m062_launcher.pids.json'
DEFAULT_TRAJ = PKG_SRC / 'config/candidate_trajectory.json'
DEFAULT_POLICY = REPO_ROOT / 'config/m061r2/px4_safety_policy.json'


def _is_pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def check_process_conflict() -> list[dict]:
    """Check whether a previous M0.6.2 managed process is still running."""
    if not PID_FILE.is_file():
        return []
    try:
        entries = json.loads(PID_FILE.read_text(encoding='utf-8'))
    except Exception:
        return []
    return [e for e in entries if _is_pid_alive(int(e['pid']))]


def stop_managed_processes() -> int:
    """Safely stop ONLY processes tracked in PID_FILE."""
    if not PID_FILE.is_file():
        print('[m062_start] No managed PID file found; nothing to stop.')
        return 0
    entries = json.loads(PID_FILE.read_text(encoding='utf-8'))
    stopped = 0
    for entry in entries:
        pid = int(entry['pid'])
        name = entry.get('name', 'unknown')
        if not _is_pid_alive(pid):
            continue
        print(f'[m062_start] Sending SIGINT to managed process {name} (pid={pid})')
        try:
            os.killpg(pid, signal.SIGINT)
        except OSError:
            try:
                os.kill(pid, signal.SIGINT)
            except OSError:
                continue
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and _is_pid_alive(pid):
            time.sleep(0.1)
        if _is_pid_alive(pid):
            print(f'[m062_start] Escalating to SIGTERM for {name} (pid={pid})')
            try:
                os.killpg(pid, signal.SIGTERM)
            except OSError:
                try:
                    os.kill(pid, signal.SIGTERM)
                except OSError:
                    pass
        stopped += 1
    PID_FILE.unlink(missing_ok=True)
    print(f'[m062_start] Stopped {stopped} managed process(es).')
    return 0


def run_offline_mock(output_dir: Path, test_id: str) -> int:
    """Run a complete offline MOCK mission through Adapter + FSM + Health + SafetyGuard + Telemetry."""
    from sky_sentinel_motion_test.common import AdapterMode
    from sky_sentinel_motion_test.health_monitor import HealthMonitor
    from sky_sentinel_motion_test.motion_state_machine import MotionFSMConfig, MotionState, MotionStateMachine
    from sky_sentinel_motion_test.px4_adapter import MockPX4Adapter
    from sky_sentinel_motion_test.safety_guard import SafetyGuard
    from sky_sentinel_motion_test.telemetry_recorder import TelemetryRecorder
    from sky_sentinel_motion_test.trajectory_manager import TrajectoryManager

    traj = TrajectoryManager.from_file(DEFAULT_TRAJ)
    traj_report = traj.validate()
    if not traj_report.valid:
        print(f'[m062_start][MOCK] Trajectory validation failed: {traj_report.errors}', file=sys.stderr)
        return 2

    start_world = traj.get_phase_target_world_enu('START')
    traj.set_validated_px4_origin_world_enu(start_world)

    guard = SafetyGuard(owner_node='m062_offline_mock', mode=AdapterMode.MOCK, enable_real_control=False)
    adapter = MockPX4Adapter(
        authorization_check=guard.authorize_action,
        auto_ack_commands=True,
        auto_apply_state=True,
    )
    adapter.set_mock_position_enu_local((0.0, 0.0, 0.0))

    fsm_cfg = MotionFSMConfig(
        prestream_duration_s=1.0,
        hover_duration_s=10.0,
        settle_duration_s=1.0,
    )
    fsm = MotionStateMachine(adapter, traj, fsm_cfg)
    health = HealthMonitor()
    recorder = TelemetryRecorder(
        test_id=test_id,
        mode=AdapterMode.MOCK.value,
        config_version=traj.config_version,
        output_dir=output_dir,
    )

    sim_t = 1.0
    wall_t = 100.0
    dt = 0.2
    pos_world = list(start_world)

    fsm.start_mission(sim_t, wall_t)
    fsm.grant_operator_authorization()

    for _ in range(400):
        sim_t += dt
        wall_t += dt
        health.update_clock(sim_t, wall_t)
        health.update_lidar(sim_t, wall_t, 2000)
        health.update_imu(sim_t, wall_t, (0.0, 0.0, 0.0), (0.0, 0.0, 9.81))
        health.update_lio(sim_t, wall_t, tuple(pos_world), (0.0, 0.0, 0.0, 1.0))
        health.update_tf_status(True, wall_t)
        health.update_px4_status(
            sim_t, wall_t,
            nav_state=adapter.state.nav_state,
            failsafe=False,
            gcs_connection_lost=False,
        )
        health.update_px4_local_position(
            sim_t, wall_t,
            xy_valid=True, z_valid=True,
            position_ned=adapter.state.position_ned,
            dead_reckoning=False,
            xy_reset_counter=0, z_reset_counter=0, heading_reset_counter=0,
        )
        health.update_control_publishers({}, wall_t)
        hs = health.evaluate(wall_t)

        verdict = guard.evaluate(
            preflight=None,
            health=hs,
            trajectory_report=traj_report,
            operator_authorized=True,
            coordinate_origin_calibrated=traj.has_validated_origin,
            current_pos_world_enu=tuple(pos_world),
            bounds=traj.bounds,
            allow_offline_mock=True,
        )

        # Simulate kinematic tracking of published setpoints in offline MOCK
        if adapter.sent_setpoints and fsm.state in (
            MotionState.TAKEOFF, MotionState.HOVER, MotionState.TRANSLATE, MotionState.RETURN
        ):
            tgt_w = fsm.current_target_world_enu or tuple(pos_world)
            pos_world = [float(tgt_w[0]), float(tgt_w[1]), float(tgt_w[2])]
            loc = traj.world_enu_to_px4_local_enu(tuple(pos_world))
            adapter.set_mock_position_enu_local(loc, vel_enu=(0.0, 0.0, 0.0))
            adapter.state.landed = False
            adapter.state.ground_contact = False
            adapter.state.at_rest = False
        elif fsm.state == MotionState.LAND:
            # Smoothly descend at <= 0.15 m/s so HealthMonitor does not see an artificial LIO jump
            step_z = 0.15 * dt
            if pos_world[2] > start_world[2] + step_z:
                pos_world[2] -= step_z
                loc = traj.world_enu_to_px4_local_enu(tuple(pos_world))
                adapter.set_mock_position_enu_local(loc, vel_enu=(0.0, 0.0, -0.15))
            else:
                pos_world = list(start_world)
                adapter.set_mock_position_enu_local((0.0, 0.0, 0.0), vel_enu=(0.0, 0.0, 0.0))
                adapter.state.landed = True
                adapter.state.ground_contact = True
                adapter.state.at_rest = True

        st = fsm.tick(
            sim_t,
            wall_t,
            precheck_ok=True,
            guard_allowed=verdict.allow_control,
            guard_reasons=tuple(verdict.blocking_reasons),
            health_failures=tuple(hs.active_failures),
        )
        stamp_ns = int(round(sim_t * 1e9))
        recorder.record_gt_pose(stamp_ns, wall_t, tuple(pos_world))
        recorder.record_lio_world(stamp_ns, wall_t, tuple(pos_world))
        recorder.record_px4_local(stamp_ns, wall_t, adapter.state.position_ned, tuple(pos_world))
        if fsm.current_target_world_enu is not None:
            recorder.record_target_and_setpoint(stamp_ns, wall_t, fsm.current_target_world_enu)
        recorder.record_fsm_state(stamp_ns, wall_t, st.value, fsm.abort_phase.value)

        if st in (MotionState.COMPLETE, MotionState.ABORT):
            break

    summary = recorder.evaluate()
    summary_path = output_dir / f'{test_id}_summary.json'
    summary_path.write_text(json.dumps(summary, indent=2), encoding='utf-8')
    recorder.close()

    print(
        f'[m062_start][MOCK] Finished state={fsm.state.value} transitions={len(fsm.history)} '
        f'setpoints={len(adapter.sent_setpoints)} summary={summary_path}'
    )
    return 0 if fsm.state == MotionState.COMPLETE else 1


def run_observe_only(duration_s: float, px4_workdir: str, output_dir: Path, test_id: str) -> int:
    """Launch SkySentinel motion_test_node in OBSERVE_ONLY mode (zero control publishers)."""
    conflicts = check_process_conflict()
    if conflicts:
        print(f'[m062_start] Refusing to start: managed process already running: {conflicts}', file=sys.stderr)
        return 3

    output_dir.mkdir(parents=True, exist_ok=True)
    log_path = output_dir / f'{test_id}_node.log'

    env_script = REPO_ROOT / 'scripts/env.sh'
    cmd = (
        f'source {env_script} && '
        f'exec ros2 run sky_sentinel_motion_test motion_test_node --ros-args '
        f'-p use_sim_time:=true '
        f'-p mode:=OBSERVE_ONLY '
        f'-p enable_real_control:=false '
        f'-p auto_write_px4_parameters:=false '
        f'-p px4_workdir:="{px4_workdir}" '
        f'-p telemetry_dir:="{output_dir}" '
        f'-p test_id:="{test_id}"'
    )

    log_fp = log_path.open('w', encoding='utf-8')
    proc = subprocess.Popen(['bash', '-lc', cmd], stdout=log_fp, stderr=subprocess.STDOUT, start_new_session=True)
    PID_FILE.parent.mkdir(parents=True, exist_ok=True)
    PID_FILE.write_text(json.dumps([{'name': 'motion_test_node', 'pid': proc.pid}], indent=2), encoding='utf-8')
    print(f'[m062_start][OBSERVE_ONLY] Started motion_test_node pid={proc.pid}, log={log_path}')

    try:
        if duration_s > 0.0:
            time.sleep(duration_s)
            stop_managed_processes()
        else:
            proc.wait()
    finally:
        log_fp.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description='SkySentinel M0.6.2 motion test launcher')
    parser.add_argument('--mode', choices=('mock', 'observe_only', 'sitl_control'), default='mock')
    parser.add_argument('--stop', action='store_true', help='Stop only managed M0.6.2 processes')
    parser.add_argument('--duration-s', type=float, default=0.0, help='Optional duration for OBSERVE_ONLY run')
    parser.add_argument('--px4-workdir', default='', help='Running PX4 SITL instance directory for read-only preflight')
    parser.add_argument('--output-dir', default=str(REPO_ROOT / 'logs/m062_runs'))
    parser.add_argument('--test-id', default=f'm062_{int(time.time())}')
    args = parser.parse_args()

    if args.stop:
        return stop_managed_processes()

    if args.mode == 'sitl_control' and args.px4_workdir:
        from m063_run import run
        return run(args)
    if args.mode == 'sitl_control':
        policy = json.loads(DEFAULT_POLICY.read_text(encoding='utf-8'))
        print(
            '[m062_start][SITL_CONTROL] BLOCKED: enable_real_control='
            f"{policy.get('enable_real_control')} in {DEFAULT_POLICY}. "
            'Real PX4 motion control is forbidden in M0.6.2 (deferred to M0.6.3 after failsafe verification).',
            file=sys.stderr,
        )
        return 4

    out_dir = Path(args.output_dir)
    if args.mode == 'mock':
        return run_offline_mock(out_dir, args.test_id)
    return run_observe_only(args.duration_s, args.px4_workdir, out_dir, args.test_id)


if __name__ == '__main__':
    raise SystemExit(main())
