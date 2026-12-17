#!/usr/bin/env python3
"""Phase 2 real PX4 SITL verification harness for UnifiedSITLMotionNode.

Runs inside skysentinel-dev on an isolated M0.5 simulation stack (Gazebo + PX4 SITL
+ MicroXRCEAgent + FAST-LIO2 + lio_px4_bridge + world_anchor) and exercises
/sky_sentinel/motion/* services against real PX4 physics and FAST-LIO2 localization.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
from typing import Any, List, Optional, Tuple

from geometry_msgs.msg import Pose
import rclpy
from rclpy.node import Node
from sky_sentinel_msgs.msg import MotionStatus
from sky_sentinel_msgs.srv import ExecutePath, MotionCommand


ROOT = Path('/workspace/SkySentinel')
M05_BASE = Path(tempfile.gettempdir()) / f'skysentinel-m05-{os.getuid()}'


def _pose(x: float, y: float, z: float, yaw: float) -> Pose:
    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    p.position.z = float(z)
    half = 0.5 * float(yaw)
    p.orientation.z = math.sin(half)
    p.orientation.w = math.cos(half)
    return p


class MotionTestClient(Node):
    def __init__(self) -> None:
        super().__init__('phase2_sitl_verifier')
        self.latest_status: Optional[MotionStatus] = None
        self.status_history: list[dict[str, Any]] = []
        self._last_record_wall = 0.0
        self.create_subscription(MotionStatus, '/sky_sentinel/motion/status', self._on_status, 20)
        self.cmd_cli = self.create_client(MotionCommand, '/sky_sentinel/motion/command')
        self.path_cli = self.create_client(ExecutePath, '/sky_sentinel/motion/execute_path')

    def _on_status(self, msg: MotionStatus) -> None:
        self.latest_status = msg
        now = time.monotonic()
        if now - self._last_record_wall >= 0.25:
            self._last_record_wall = now
            p = msg.world_pose.position
            q = msg.world_pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.status_history.append({
                'wall_s': round(now, 3),
                'state': msg.motion_state,
                'abort_phase': msg.abort_phase,
                'armed': bool(msg.armed),
                'offboard': bool(msg.offboard_active),
                'landed': bool(msg.landed),
                'failsafe': bool(msg.failsafe),
                'ev': bool(msg.ekf_ev_active),
                'health': bool(msg.health_ok),
                'pose': [round(p.x, 3), round(p.y, 3), round(p.z, 3), round(yaw, 3)],
                'rev': int(msg.active_path_revision),
                'goal_status': msg.goal_status,
                'dist_m': round(float(msg.distance_to_goal_m), 3),
                'detail': msg.detail,
            })

    def spin_until(self, pred, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if pred():
                return True
        return False

    def call_cmd(self, command: str, target_z: float = 0.0, reason: str = '') -> MotionCommand.Response:
        assert self.cmd_cli.wait_for_service(timeout_sec=10.0), 'MotionCommand service unavailable'
        req = MotionCommand.Request()
        req.command = command
        req.target_z_world = float(target_z)
        req.reason = reason
        fut = self.cmd_cli.call_async(req)
        self.spin_until(lambda: fut.done(), 15.0)
        assert fut.done(), f'MotionCommand({command}) timed out'
        return fut.result()

    def call_path(
        self,
        goal_id: str,
        revision: int,
        waypoints: List[Tuple[float, float, float, float]],
        speed: float = 0.45,
        timeout_s: float = 45.0,
    ) -> ExecutePath.Response:
        assert self.path_cli.wait_for_service(timeout_sec=10.0), 'ExecutePath service unavailable'
        req = ExecutePath.Request()
        req.goal_id = goal_id
        req.path_revision = int(revision)
        req.frame_id = 'world'
        req.waypoints = [_pose(*wp) for wp in waypoints]
        req.max_speed_mps = float(speed)
        req.yaw_rate_radps = 0.60
        req.position_tolerance_m = 0.18
        req.yaw_tolerance_rad = 0.12
        req.settle_time_s = 0.6
        req.timeout_s = float(timeout_s)
        fut = self.path_cli.call_async(req)
        self.spin_until(lambda: fut.done(), 10.0)
        assert fut.done(), f'ExecutePath({goal_id}) timed out'
        return fut.result()


def _find_proc_pid(match_substr: str) -> Optional[int]:
    for p in Path('/proc').glob('[0-9]*'):
        try:
            cmd = (p / 'cmdline').read_bytes().decode('utf-8', errors='ignore')
            if match_substr in cmd:
                return int(p.name)
        except Exception:
            continue
    return None


def run_scenario(scenario: str, output_dir: Path, domain_id: int) -> int:
    output_dir.mkdir(parents=True, exist_ok=True)
    sim_log = (output_dir / 'm05_sim.log').open('w')
    motion_log = (output_dir / 'sitl_motion.log').open('w')

    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['ROS_LOCALHOST_ONLY'] = '0'
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    os.environ['ROS_LOCALHOST_ONLY'] = '0'

    sim_proc = subprocess.Popen(
        [str(ROOT / 'scripts/m0_5_start.sh')],
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        env=env,
    )
    motion_proc = None
    rogue_proc = None
    bridge_pid: Optional[int] = None
    run_dir: Optional[Path] = None
    report: dict[str, Any] = {'scenario': scenario, 'domain_id': domain_id, 'passed': False, 'steps': []}

    try:
        # 1. Wait for M0.5 stack ready
        deadline = time.monotonic() + 120.0
        while time.monotonic() < deadline:
            text = (output_dir / 'm05_sim.log').read_text()
            if sim_proc.poll() is not None:
                raise RuntimeError(f'm0_5_start exited early: {text[-600:]}')
            if 'Processes, initial sensors' in text:
                m = re.search(r'log=(.*)/agent\.log', text)
                if m:
                    run_dir = Path(m.group(1))
                    break
            time.sleep(0.5)
        if run_dir is None:
            raise RuntimeError('m0_5_start ready timeout')
        px4_workdir = run_dir / 'px4'
        report['px4_workdir'] = str(px4_workdir)

        # Wait for PX4 preflight & EV fusion
        from sky_sentinel_motion.backends.px4_sitl.instance import BIN, fields

        ev_deadline = time.monotonic() + 70.0
        while time.monotonic() < ev_deadline:
            try:
                vs = fields(subprocess.check_output([BIN / 'px4-listener', 'vehicle_status'], cwd=px4_workdir, text=True, timeout=1.0))
                ev = fields(subprocess.check_output([BIN / 'px4-listener', 'estimator_aid_src_ev_pos'], cwd=px4_workdir, text=True, timeout=1.0))
                if vs.get('pre_flight_checks_pass') == 'True' and ev.get('fused') == 'True':
                    break
            except Exception:
                pass
            time.sleep(0.5)
        else:
            raise RuntimeError('PX4 preflight or EV fusion did not become ready')

        # 2. Launch UnifiedSITLMotionNode
        motion_proc = subprocess.Popen(
            [
                'ros2', 'run', 'sky_sentinel_motion', 'sitl_motion_node',
                '--ros-args',
                '-p', 'use_sim_time:=true',
                '-p', 'mode:=SITL_CONTROL',
                '-p', 'enable_real_control:=false',
                '-p', 'enable_sitl_control:=true',
                '-p', f'px4_workdir:={px4_workdir}',
                '-p', f'telemetry_dir:={output_dir / "telemetry"}',
                '-p', f'test_id:={scenario}',
            ],
            stdout=motion_log,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )

        rclpy.init()
        client = MotionTestClient()
        try:
            assert client.spin_until(lambda: client.latest_status is not None, 20.0), 'No MotionStatus received'
            # Let TF, PX4 status/local_pos, and HealthMonitor settle
            client.spin_until(
                lambda: client.latest_status is not None
                and client.latest_status.world_pose.position.x > 1.0
                and client.latest_status.health_ok,
                20.0,
            )
            client.spin_until(lambda: False, 3.0)

            # 3. TAKEOFF to world Z = 1.50 m
            r_to = client.call_cmd('TAKEOFF', target_z=1.50, reason='phase2_verify')
            report['steps'].append({'cmd': 'TAKEOFF', 'accepted': r_to.accepted, 'msg': r_to.message})
            assert r_to.accepted, f'TAKEOFF rejected: {r_to.message}'
            assert client.spin_until(
                lambda: client.latest_status.motion_state in ('READY_HOVER', 'ABORTED'),
                75.0,
            ), 'TAKEOFF wait timed out'
            assert client.latest_status.motion_state == 'READY_HOVER', f'TAKEOFF failed: {client.latest_status.detail}'
            report['steps'].append({
                'event': 'TAKEOFF_READY_HOVER',
                'pose': client.status_history[-1]['pose'] if client.status_history else None,
            })

            if scenario == 'single_target':
                # Multi-waypoint translate + yaw
                r_p1 = client.call_path(
                    'goal_translate_yaw',
                    revision=1,
                    waypoints=[(4.8, 14.0, 1.5, 0.0), (5.2, 14.4, 1.5, 1.57)],
                    speed=0.45,
                )
                assert r_p1.accepted, f'Path 1 rejected: {r_p1.message}'
                report['steps'].append({'cmd': 'ExecutePath_rev1', 'accepted': r_p1.accepted})

                # Test stale revision rejection while flying
                r_stale = client.call_path(
                    'goal_stale',
                    revision=1,
                    waypoints=[(4.5, 14.0, 1.5, 0.0)],
                )
                assert not r_stale.accepted and 'stale_path_revision' in r_stale.message, f'Stale rev not rejected: {r_stale}'
                report['steps'].append({'cmd': 'StaleRevCheck', 'rejected': not r_stale.accepted, 'msg': r_stale.message})

                assert client.spin_until(
                    lambda: client.latest_status.motion_state in ('READY_HOVER', 'ABORTED')
                    and client.latest_status.goal_status in ('SUCCEEDED', 'ABORTED'),
                    55.0,
                ), 'Path 1 completion timeout'
                assert client.latest_status.goal_status == 'SUCCEEDED', f'Path 1 failed: {client.latest_status.detail}'
                report['steps'].append({
                    'event': 'PATH1_SUCCEEDED',
                    'pose': client.status_history[-1]['pose'],
                    'dist_m': round(float(client.latest_status.distance_to_goal_m), 3),
                })

                # Start return path (rev=2), test PAUSE & RESUME mid-flight, then finish return
                r_p2 = client.call_path(
                    'goal_return_home',
                    revision=2,
                    waypoints=[(4.0, 14.0, 1.5, 0.0)],
                    speed=0.45,
                )
                assert r_p2.accepted
                client.spin_until(lambda: False, 1.5)
                r_pause = client.call_cmd('PAUSE', reason='verify_pause')
                assert r_pause.accepted and r_pause.motion_state == 'PAUSED', f'PAUSE failed: {r_pause}'
                assert client.spin_until(lambda: client.latest_status.motion_state == 'PAUSED', 5.0), 'PAUSED status not observed'
                client.spin_until(lambda: False, 1.2)
                r_resume = client.call_cmd('RESUME', reason='verify_resume')
                assert r_resume.accepted and r_resume.motion_state == 'EXECUTING_PATH', f'RESUME failed: {r_resume}'
                report['steps'].append({'event': 'PAUSE_RESUME_OK'})

                assert client.spin_until(
                    lambda: client.latest_status.motion_state in ('READY_HOVER', 'ABORTED')
                    and client.latest_status.goal_status in ('SUCCEEDED', 'ABORTED'),
                    45.0,
                ), 'Return path timeout'
                assert client.latest_status.goal_status == 'SUCCEEDED', f'Return failed: {client.latest_status.detail}'

                # LAND and verify landed + disarmed
                r_land = client.call_cmd('LAND', reason='verify_complete')
                assert r_land.accepted
                assert client.spin_until(
                    lambda: client.latest_status.motion_state in ('LANDED', 'ABORTED'),
                    45.0,
                ), 'LAND timeout'
                assert client.latest_status.motion_state == 'LANDED', f'LAND failed: {client.latest_status.detail}'
                assert client.latest_status.landed and not client.latest_status.armed
                report['steps'].append({'event': 'LANDED_DISARMED_OK', 'pose': client.status_history[-1]['pose']})
                report['passed'] = True

            elif scenario == 'moving_ev_loss':
                # Start moving east, then SIGSTOP lio_px4_bridge mid-flight!
                r_p1 = client.call_path(
                    'goal_move_for_ev_loss',
                    revision=1,
                    waypoints=[(6.0, 14.0, 1.5, 0.0)],
                    speed=0.45,
                )
                assert r_p1.accepted
                client.spin_until(lambda: client.latest_status.world_pose.position.x > 4.35, 15.0)
                bridge_pid = _find_proc_pid('m05_lio_bridge.py')
                assert bridge_pid is not None, 'lio_px4_bridge process not found'
                os.kill(bridge_pid, signal.SIGSTOP)
                t_inject = time.monotonic()
                report['steps'].append({'event': 'INJECT_MOVING_EV_LOSS', 'bridge_pid': bridge_pid, 'pose': client.status_history[-1]['pose']})

                assert client.spin_until(
                    lambda: client.latest_status.motion_state == 'ABORTED'
                    and client.latest_status.abort_phase == 'SAFE_EXIT_COMPLETE',
                    45.0,
                ), f'Moving EV loss did not reach SAFE_EXIT_COMPLETE: {client.latest_status.motion_state}/{client.latest_status.abort_phase}'
                report['steps'].append({
                    'event': 'MOVING_EV_LOSS_SAFE_EXIT',
                    'elapsed_s': round(time.monotonic() - t_inject, 2),
                    'detail': client.latest_status.detail,
                    'landed': bool(client.latest_status.landed),
                    'armed': bool(client.latest_status.armed),
                    'pose': client.status_history[-1]['pose'],
                })
                report['passed'] = True

            elif scenario == 'duplicate_source':
                r_p1 = client.call_path(
                    'goal_move_for_dup',
                    revision=1,
                    waypoints=[(5.5, 14.0, 1.5, 0.0)],
                    speed=0.40,
                )
                assert r_p1.accepted
                client.spin_until(lambda: client.latest_status.world_pose.position.x > 4.25, 12.0)
                # Spawn a rogue publisher on /fmu/in/trajectory_setpoint (publishes nothing, just creates publisher)
                rogue_code = (
                    "import rclpy, time; from px4_msgs.msg import TrajectorySetpoint; "
                    "rclpy.init(); n=rclpy.create_node('rogue_ctrl'); "
                    "p=n.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 1); "
                    "time.sleep(15)"
                )
                rogue_proc = subprocess.Popen(['python3', '-c', rogue_code], env=env)
                report['steps'].append({'event': 'INJECT_DUPLICATE_PUBLISHER', 'pose': client.status_history[-1]['pose']})
                assert client.spin_until(
                    lambda: client.latest_status.motion_state == 'ABORTED',
                    15.0,
                ), 'Duplicate control source was not detected!'
                # Stop rogue immediately so abort handover LAND can verify single participant cleanly
                rogue_proc.kill()
                rogue_proc.wait(timeout=5)
                rogue_proc = None
                assert client.spin_until(
                    lambda: client.latest_status.abort_phase == 'SAFE_EXIT_COMPLETE',
                    40.0,
                ), 'Duplicate source abort did not reach SAFE_EXIT_COMPLETE'
                report['steps'].append({
                    'event': 'DUPLICATE_SOURCE_SAFE_EXIT',
                    'detail': client.latest_status.detail,
                    'landed': bool(client.latest_status.landed),
                    'armed': bool(client.latest_status.armed),
                })
                report['passed'] = True

            elif scenario == 'moving_cancel':
                r_p1 = client.call_path(
                    'goal_move_for_cancel',
                    revision=1,
                    waypoints=[(6.0, 14.0, 1.5, 0.0)],
                    speed=0.45,
                )
                assert r_p1.accepted
                client.spin_until(lambda: client.latest_status.world_pose.position.x > 4.45, 15.0)
                pose_at_cancel = client.status_history[-1]['pose']
                r_cancel = client.call_cmd('CANCEL_PATH', reason='mid_flight_cancel')
                assert r_cancel.accepted
                client.spin_until(lambda: False, 2.0)
                pose_after_hold = client.status_history[-1]['pose']
                drift = math.dist(pose_at_cancel[:3], pose_after_hold[:3])
                report['steps'].append({
                    'event': 'MID_FLIGHT_CANCEL_HOLD',
                    'pose_at_cancel': pose_at_cancel,
                    'pose_after_hold': pose_after_hold,
                    'hold_drift_m': round(drift, 3),
                })
                r_land = client.call_cmd('LAND', reason='post_cancel_land')
                assert r_land.accepted
                assert client.spin_until(lambda: client.latest_status.motion_state == 'LANDED', 45.0)
                report['steps'].append({'event': 'POST_CANCEL_LANDED_OK'})
                report['passed'] = True

            report['status_samples'] = len(client.status_history)
            (output_dir / f'{scenario}_trace.json').write_text(
                json.dumps(client.status_history, indent=2), encoding='utf-8'
            )
        finally:
            client.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    except Exception as exc:
        report['error'] = str(exc)
        print(f'[FAIL] {scenario}: {exc}', flush=True)
    finally:
        if bridge_pid is not None:
            try:
                os.kill(bridge_pid, signal.SIGCONT)
            except Exception:
                pass
        if rogue_proc and rogue_proc.poll() is None:
            rogue_proc.kill()
            rogue_proc.wait(timeout=5)
        if motion_proc and motion_proc.poll() is None:
            try:
                os.killpg(os.getpgid(motion_proc.pid), signal.SIGTERM)
            except Exception:
                motion_proc.terminate()
            try:
                motion_proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(motion_proc.pid), signal.SIGKILL)
                except Exception:
                    motion_proc.kill()
        if sim_proc.poll() is None:
            sim_proc.terminate()
            try:
                sim_proc.wait(timeout=25)
            except subprocess.TimeoutExpired:
                sim_proc.kill()
        sim_log.close()
        motion_log.close()
        (output_dir / f'{scenario}_report.json').write_text(
            json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8'
        )

    print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
    return 0 if report['passed'] else 1


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', choices=['single_target', 'moving_ev_loss', 'duplicate_source', 'moving_cancel'], default='single_target')
    parser.add_argument('--output-dir', default='/workspace/SkySentinel/logs/phase2_sitl_verify')
    parser.add_argument('--domain-id', type=int, default=42)
    args = parser.parse_args()
    return run_scenario(args.scenario, Path(args.output_dir) / args.scenario, args.domain_id)


if __name__ == '__main__':
    raise SystemExit(main())
