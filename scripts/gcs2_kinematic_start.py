#!/usr/bin/env python3
"""Start the isolated GCS-2 KINEMATIC runtime.

Start Gazebo, sensor TF and the single kinematic Motion backend. Exploration
and inspection are optional; PX4 is outside this runtime.
"""
import argparse
import os
import signal
import subprocess
import sys
import tempfile
import shutil
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from m1_mode_a_start import (  # noqa: E402
    ProcessGroupSupervisor, render_kinematic_iris_sdf, render_kinematic_world,
)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--log-dir', default='')
    ap.add_argument('--no-gateway', action='store_true')
    ap.add_argument('--mission', action='store_true', help='start formal perception and inspection mission nodes')
    ap.add_argument('--exploration', action='store_true', help='start formal Mode A exploration stack')
    ap.add_argument('--map', default='', help='optional OctoMap snapshot for Navigation route planning')
    ap.add_argument('--spawn-world', type=float, nargs=3, default=(4.0, 14.0, 1.505),
                    metavar=('X', 'Y', 'Z'))
    args = ap.parse_args()
    if args.mission and not args.map:
        ap.error('--mission requires --map')
    if args.exploration and (args.mission or args.map):
        ap.error('--exploration uses an isolated Mode A graph; omit --map and --mission')
    if not os.environ.get('ROS_DOMAIN_ID') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        ap.error('set an isolated ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')
    if not os.environ.get('GAZEBO_MASTER_URI', '').startswith('http://127.0.0.1:'):
        ap.error('set GAZEBO_MASTER_URI to a dedicated loopback port')
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    x, y, z = args.spawn_world
    stamp = time.strftime('%Y%m%d_%H%M%S')
    log_dir = Path(args.log_dir) if args.log_dir else ROOT / 'logs' / f'gcs2_kinematic_{stamp}'
    log_dir.mkdir(parents=True, exist_ok=True)
    sup = ProcessGroupSupervisor(log_dir)
    temp = Path(tempfile.mkdtemp(prefix='skysentinel-gcs2-'))
    try:
        world = render_kinematic_world(temp / 'world.world')
        sdf = render_kinematic_iris_sdf(temp / 'iris_mid360.sdf')
        sup.spawn('gzserver', ['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so', str(world)])
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            if subprocess.run(['ros2', 'service', 'list'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
                break
            time.sleep(1)
        spawn = subprocess.run(['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', 'iris_mid360', '-file', str(sdf), '-x', str(x), '-y', str(y), '-z', str(z)], text=True, capture_output=True)
        if spawn.returncode:
            raise RuntimeError(spawn.stderr or spawn.stdout)
        sup.spawn('static_tf_lidar', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '0', '0', '0.16', '0', '0', '0', 'body', 'mid360_s1_sensor'])
        sup.spawn('static_tf_world', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '4.0', '14.0', '0.055', '0', '0', '0', 'world', 'camera_init'])
        sup.spawn('kinematic_driver', [
            'ros2', 'run', 'sky_sentinel_motion', 'kinematic_driver_node', '--ros-args',
            '-p', 'use_sim_time:=true', '-p', 'external_trajectory_enabled:=false',
            '-p', 'enforce_external_ownership:=true',
            '-p', f'initial_x_cam:={x - 4.0}', '-p', f'initial_y_cam:={y - 14.0}',
            '-p', f'initial_hover_z_cam:={z - 0.055}',
        ])
        if args.map:
            sup.spawn('route_planner', ['ros2', 'run', 'sky_sentinel_navigation', 'route_planner_node', '--ros-args', '-p', f'map_bt_path:={args.map}'])
        if args.exploration:
            sup.spawn('mode_a_exploration', ['ros2', 'launch', 'sky_sentinel_exploration', 'mode_a_exploration.launch.py', 'use_sim_time:=true', 'auto_trigger:=false', 'max_duration_s:=60.0', 'shutdown_on_terminate:=false'])
        if args.mission:
            sup.spawn('perception', ['ros2', 'launch', 'sky_sentinel_perception', 'perception.launch.py', 'use_sim_time:=true'])
            mission_cmd = ['ros2', 'launch', 'sky_sentinel_mission', 'inspection_mission.launch.py', 'use_sim_time:=true', 'auto_start:=false', 'auto_takeoff:=false', 'auto_land:=true', 'require_navigation:=true', f'output_dir:={log_dir.resolve() / "mission"}']
            if args.map:
                mission_cmd.append(f'map_bt_path:={args.map}')
            sup.spawn('inspection_mission', mission_cmd)
        if not args.no_gateway:
            env = os.environ.copy()
            env.setdefault('GCS_MODE', 'OBSERVE_ONLY')
            env['GCS_RUN_DIR'] = str(log_dir.resolve())
            sup.spawn('gateway', [str(ROOT / 'apps/ground_station/run_gateway.sh')], env=env)
        print(f'GCS-2 KINEMATIC runtime ready; logs: {log_dir}')
        print('Control authority: sky_sentinel_motion/kinematic_driver_node only; PX4 not started.')
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        return 0
    finally:
        sup.stop_all()
        shutil.rmtree(temp)


if __name__ == '__main__':
    raise SystemExit(main())
