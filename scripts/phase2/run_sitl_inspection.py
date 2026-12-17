#!/usr/bin/env python3
"""Unified Phase 2 PX4 SITL full-system industrial inspection launcher.

Thin process-orchestration entry point only:
1. Starts isolated M0.5 simulation stack (Gazebo + PX4 SITL + MicroXRCEAgent + FAST-LIO2 + LIO/PX4 bridge + world_anchor).
2. Waits for PX4 preflight checks and FAST-LIO2 external-vision fusion.
3. Launches formal ROS 2 stack via `skysentinel_full_system.launch.py motion_backend:=sitl_control`.
4. Triggers `/sky_sentinel/mission/trigger` (START) and monitors completion.
5. Cleanly terminates all spawned process groups and archives logs & reports.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from sky_sentinel_msgs.msg import MotionStatus
from sky_sentinel_msgs.srv import TriggerMission


ROOT = Path('/workspace/SkySentinel')
DEFAULT_CFG = ROOT / 'drone_ws/src/sky_sentinel_mission/config/sitl_inspection_mission.yaml'


class _TriggerClient(Node):
    def __init__(self) -> None:
        super().__init__('phase2_sitl_mission_trigger')
        self.latest_motion: Optional[MotionStatus] = None
        self.create_subscription(MotionStatus, '/sky_sentinel/motion/status', self._on_motion, 20)
        self.cli = self.create_client(TriggerMission, '/sky_sentinel/mission/trigger')

    def _on_motion(self, msg: MotionStatus) -> None:
        self.latest_motion = msg


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--mission-config', default=str(DEFAULT_CFG))
    parser.add_argument('--output-dir', default=str(ROOT / 'logs/phase2_sitl_inspection'))
    parser.add_argument('--map-bt', default='')
    parser.add_argument('--domain-id', type=int, default=42)
    parser.add_argument('--timeout-s', type=float, default=480.0)
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    sim_log = (out_dir / 'm05_sim.log').open('w')
    ros_log = (out_dir / 'full_system_launch.log').open('w')

    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(args.domain_id)
    env['ROS_LOCALHOST_ONLY'] = '0'
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_LOCALHOST_ONLY'] = '0'

    sim_proc = subprocess.Popen(
        [str(ROOT / 'scripts/m0_5_start.sh')],
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )
    launch_proc = None
    run_dir: Optional[Path] = None
    rc = 1

    try:
        # 1. Wait for M0.5 stack ready
        deadline = time.monotonic() + 120.0
        while time.monotonic() < deadline:
            text = (out_dir / 'm05_sim.log').read_text()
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
        print(f'[Phase2] M0.5 SITL stack ready: px4_workdir={px4_workdir}', flush=True)

        # 2. Wait for PX4 preflight & EV fusion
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
        print('[Phase2] PX4 preflight & FAST-LIO2 EV fusion verified.', flush=True)

        # 3. Launch unified full system with motion_backend:=sitl_control
        launch_cmd = [
            'ros2', 'launch', 'sky_sentinel_mission', 'skysentinel_full_system.launch.py',
            'use_sim_time:=true',
            'motion_backend:=sitl_control',
            f'px4_workdir:={px4_workdir}',
            f'mission_config:={args.mission_config}',
            f'output_dir:={out_dir}',
            'sitl_max_speed_mps:=0.65',
        ]
        if args.map_bt:
            launch_cmd.append(f'map_bt_path:={args.map_bt}')
        launch_proc = subprocess.Popen(
            launch_cmd,
            stdout=ros_log,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )

        # 4. Wait for unified motion & mission trigger readiness, then start mission
        rclpy.init()
        node = _TriggerClient()
        try:
            ready_deadline = time.monotonic() + 45.0
            while time.monotonic() < ready_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if (
                    node.cli.service_is_ready()
                    and node.latest_motion is not None
                    and node.latest_motion.world_pose.position.x > 1.0
                    and node.latest_motion.health_ok
                ):
                    break
            else:
                raise RuntimeError('Unified SITL motion or mission trigger service not ready')

            # Let PX4 local origin & health settle 2s
            t_settle = time.monotonic() + 2.0
            while time.monotonic() < t_settle:
                rclpy.spin_once(node, timeout_sec=0.05)

            req = TriggerMission.Request()
            req.command = 'START'
            req.mission_config_path = str(args.mission_config)
            print(f'[Phase2] Triggering PX4 SITL inspection mission: {args.mission_config}', flush=True)
            t0 = time.monotonic()
            fut = node.cli.call_async(req)
            deadline_m = time.monotonic() + float(args.timeout_s)
            while not fut.done() and time.monotonic() < deadline_m:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not fut.done():
                raise RuntimeError(f'Mission timed out after {args.timeout_s}s')
            resp = fut.result()
            elapsed = time.monotonic() - t0
            print(
                f'[Phase2] Mission finished in {elapsed:.2f}s: accepted={resp.accepted} '
                f'state={resp.current_state} message={resp.message}',
                flush=True,
            )
            rc = 0 if (resp.accepted and resp.current_state == 'COMPLETED') else 1
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    except Exception as exc:
        print(f'[Phase2] ERROR: {exc}', flush=True)
        rc = 1
    finally:
        for proc in (launch_proc, sim_proc):
            if proc and proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                except Exception:
                    proc.terminate()
                try:
                    proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    except Exception:
                        proc.kill()
        sim_log.close()
        ros_log.close()

    return rc


if __name__ == '__main__':
    raise SystemExit(main())
