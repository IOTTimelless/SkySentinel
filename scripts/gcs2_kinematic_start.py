#!/usr/bin/env python3
"""Start the isolated GCS-2 KINEMATIC runtime.

Start Gazebo, sensor TF and the single kinematic Motion backend. Exploration
and inspection are optional; PX4 is outside this runtime.
"""
import argparse
from datetime import datetime
import json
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
    ap.add_argument('--gui', action='store_true', default=os.environ.get('SKY_SENTINEL_GUI') == '1',
                    help='open the Gazebo client and RViz2 for the same simulation instance')
    ap.add_argument('--mission', action='store_true', help='start formal perception and inspection mission nodes')
    ap.add_argument('--mission-config', metavar='MANIFEST', help='mission manifest for the formal inspection mode')
    ap.add_argument('--mission-navigation-only', metavar='MANIFEST',
                    help='visit and return from configured devices without running perception')
    ap.add_argument('--inspection-state', action='append', default=[], metavar='DEVICE=STATE',
                    help='override an inspection model state in the Overlay world, for example T2=anomaly')
    ap.add_argument('--exploration', action='store_true', help='explore the M3 A-zone profile and hand off its map to Navigation')
    ap.add_argument('--vertical-pad', action='store_true', help='start on the A-zone kinematic ascent/descent pad')
    ap.add_argument('--map', default='', help='optional OctoMap snapshot for Navigation route planning')
    ap.add_argument('--world-file', default='', help='optional static Gazebo .world file path')
    ap.add_argument('--gz-cwd', default='', help='optional working directory for gzserver (resolves relative file://models/ URIs)')
    ap.add_argument('--world-anchor', type=float, nargs=3, default=(4.0, 14.0, 0.055),
                    metavar=('AX', 'AY', 'AZ'), help='world->camera_init origin offset')
    ap.add_argument('--explore-bounds', type=float, nargs=6, default=(-2.0, -2.5, 0.65, 7.0, 2.5, 2.2),
                    metavar=('MIN_X', 'MIN_Y', 'MIN_Z', 'MAX_X', 'MAX_Y', 'MAX_Z'),
                    help='Mode A exploration bounding box in camera_init frame')
    ap.add_argument('--keep-alive-after-explore', action='store_true',
                    help='disable exploration duration timeout and keep sim/mapping/planner alive after exploration ends')
    ap.add_argument('--spawn-world', type=float, nargs=3, default=(4.0, 14.0, 1.505),
                    metavar=('X', 'Y', 'Z'))
    args = ap.parse_args()
    if args.mission and args.mission_navigation_only:
        ap.error('choose inspection or navigation-only mission')
    if args.mission_config and not Path(args.mission_config).is_file():
        ap.error('mission config must be an existing file')
    if args.mission_config and not args.mission:
        ap.error('--mission-config requires --mission')
    device_states = {}
    for item in args.inspection_state:
        if '=' not in item:
            ap.error('--inspection-state must use DEVICE=STATE')
        device_id, state = (part.strip() for part in item.split('=', 1))
        if not device_id or state not in ('normal', 'anomaly'):
            ap.error('--inspection-state requires a device ID and state normal|anomaly')
        device_states[device_id] = state
    mission_enabled = args.mission or bool(args.mission_navigation_only)
    if args.mission_navigation_only and not Path(args.mission_navigation_only).is_file():
        ap.error('mission manifest must be an existing file')
    if args.vertical_pad and (mission_enabled or args.exploration or args.map):
        ap.error('--vertical-pad is a dedicated A-zone profile')
    if mission_enabled and not args.map:
        ap.error('--mission requires --map')
    if args.map and not Path(args.map).is_file():
        ap.error(f'--map must be an existing file: {args.map}')
    if args.world_file and not Path(args.world_file).is_file():
        ap.error(f'--world-file must be an existing file: {args.world_file}')
    if args.exploration and (mission_enabled or args.map):
        ap.error('--exploration uses an isolated Mode A graph; omit --map and --mission')
    if not os.environ.get('ROS_DOMAIN_ID') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        ap.error('set an isolated ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')
    if not os.environ.get('GAZEBO_MASTER_URI', '').startswith('http://127.0.0.1:'):
        ap.error('set GAZEBO_MASTER_URI to a dedicated loopback port')
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    ax, ay, az = args.world_anchor
    x, y, z = (4.0, 14.0, 0.055) if args.vertical_pad else args.spawn_world
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    log_dir = Path(args.log_dir) if args.log_dir else ROOT / 'logs' / f'gcs2_kinematic_{stamp}'
    log_dir.mkdir(parents=True, exist_ok=True)
    sup = ProcessGroupSupervisor(log_dir)
    temp = Path(tempfile.mkdtemp(prefix='skysentinel-gcs2-'))
    try:
        world = render_kinematic_world(
            temp / 'world.world',
            inspection_assets=mission_enabled,
            device_states=device_states,
            world_src=Path(args.world_file) if args.world_file else None,
        )
        sdf = render_kinematic_iris_sdf(temp / 'iris_mid360.sdf')
        sup.spawn('gzserver', ['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so', str(world)], cwd=args.gz_cwd or None)
        spawn = subprocess.run(
            ['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', 'iris_mid360',
             '-file', str(sdf), '-x', str(x), '-y', str(y), '-z', str(z), '-timeout', '60.0'],
            text=True, capture_output=True, timeout=75,
        )
        if spawn.returncode:
            out_txt = (spawn.stderr or '') + (spawn.stdout or '')
            if 'pushed to spawn queue' not in out_txt:
                raise RuntimeError(out_txt)
            # Large external worlds (e.g. 150m cave meshes) can exceed gazebo_ros_factory's
            # internal 10s post-push wait even though the entity finishes loading right after.
            model_ok = False
            for _ in range(15):
                chk = subprocess.run(
                    ['ros2', 'service', 'call', '/get_model_list', 'gazebo_msgs/srv/GetModelList', '{}'],
                    text=True, capture_output=True, timeout=5,
                )
                if 'iris_mid360' in (chk.stdout or ''):
                    model_ok = True
                    break
                time.sleep(1.0)
            if not model_ok:
                raise RuntimeError(out_txt)
        sup.spawn('static_tf_lidar', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '0', '0', '0.16', '0', '0', '0', 'body', 'mid360_s1_sensor'])
        sup.spawn('static_tf_world', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', str(ax), str(ay), str(az), '0', '0', '0', 'world', 'camera_init'])
        kinematic_cmd = [
            'ros2', 'run', 'sky_sentinel_motion', 'kinematic_driver_node', '--ros-args',
            '-p', 'use_sim_time:=true', '-p', 'external_trajectory_enabled:=false',
            '-p', 'enforce_external_ownership:=true',
            '-p', 'vertical_policy:=' + ('a_zone_pad' if args.vertical_pad else 'disabled'),
            '-p', f'origin_x:={ax}', '-p', f'origin_y:={ay}', '-p', f'origin_z:={az}',
            '-p', f'initial_x_cam:={x - ax}', '-p', f'initial_y_cam:={y - ay}',
            '-p', f'initial_hover_z_cam:={z - az}',
        ]
        if args.exploration:
            eb = args.explore_bounds
            env_min_z = min(0.20, eb[2] + az)
            env_max_z = max(3.40, eb[5] + az)
            env_bounds = [eb[0] + ax, eb[1] + ay, env_min_z, eb[3] + ax, eb[4] + ay, env_max_z]
            kinematic_cmd.extend(['-p', f'envelope_bounds:={env_bounds}'])
        sup.spawn('kinematic_driver', kinematic_cmd)
        if args.map:
            sup.spawn('route_planner', ['ros2', 'run', 'sky_sentinel_navigation', 'route_planner_node', '--ros-args', '-p', 'use_sim_time:=true', '-p', f'map_bt_path:={args.map}'])
        if args.exploration:
            sup.spawn('mapping', [
                'ros2', 'launch', 'sky_sentinel_mapping', 'mapping.launch.py',
                'enable_world_anchor:=false', 'enable_live_octomap:=true',
                f'world_from_map_xyz:={ax},{ay},{az}',
                f'snapshot_dir:={log_dir.resolve() / "snapshots"}',
            ])
            sup.spawn('route_planner', [
                'ros2', 'run', 'sky_sentinel_navigation', 'route_planner_node',
                '--ros-args', '-p', 'use_sim_time:=true', '-p', 'use_exploration_snapshot:=true',
                '-p', f'expected_origin_xyz:=[{ax}, {ay}, {az}]',
            ])
            # Mode A exploration envelope in camera_init and its corresponding world bounds.
            explorer = [
                'ros2', 'launch', 'sky_sentinel_exploration', 'mode_a_exploration.launch.py',
                'use_sim_time:=true', 'sensor_z_offset:=0.16', 'auto_trigger:=false',
                f'max_duration_s:={"0.0" if args.keep_alive_after_explore else "60.0"}',
                'coverage_target_ratio:=0.90',
                'shutdown_on_terminate:=true', 'stop_stack_on_supervisor_exit:=true',
                'wait_for_map_handover:=true',
                f'origin_x:={ax}', f'origin_y:={ay}', f'origin_z:={az}',
                f'report_path:={log_dir.resolve() / "exploration.json"}',
            ]
            eb = args.explore_bounds
            for side, bounds in (('min', eb[:3]), ('max', eb[3:6])):
                for axis, value, offset in zip('xyz', bounds, (ax, ay, az)):
                    explorer.extend((f'box_{side}_{axis}:={value}', f'box_{side}_world_{axis}:={value + offset}'))
            sup.spawn('mode_a_exploration', explorer)
        if args.mission:
            sup.spawn('perception', ['ros2', 'launch', 'sky_sentinel_perception', 'perception.launch.py', 'use_sim_time:=true'])
        if mission_enabled:
            mission_cmd = ['ros2', 'launch', 'sky_sentinel_mission', 'inspection_mission.launch.py', 'use_sim_time:=true', 'auto_start:=false', 'auto_takeoff:=false', 'auto_land:=false', 'require_navigation:=true', f'output_dir:={log_dir.resolve() / "mission"}']
            mission_cmd.append(f'map_bt_path:={args.map}')
            if args.mission_config:
                mission_cmd.append(f'mission_config:={Path(args.mission_config).resolve()}')
            if args.mission_navigation_only:
                mission_cmd.extend(('navigation_only:=true',
                                    f'mission_config:={Path(args.mission_navigation_only).resolve()}'))
            sup.spawn('inspection_mission', mission_cmd)
        elif args.exploration and args.keep_alive_after_explore:
            # Start mission node in standby so this scene can run inspection right after map handover.
            sup.spawn('inspection_mission', [
                'ros2', 'launch', 'sky_sentinel_mission', 'inspection_mission.launch.py',
                'use_sim_time:=true', 'auto_start:=false', 'auto_takeoff:=false', 'auto_land:=false',
                'require_navigation:=true', 'navigation_only:=true', 'use_exploration_snapshot:=true',
                f'origin_x:={ax}', f'origin_y:={ay}', f'origin_z:={az}',
                f'output_dir:={log_dir.resolve() / "mission"}',
            ])
        if not args.no_gateway:
            env = os.environ.copy()
            env.setdefault('GCS_MODE', 'OBSERVE_ONLY')
            env['GCS_RUN_DIR'] = str(log_dir.resolve())
            if args.mission_navigation_only:
                env['GCS_MISSION_MANIFEST'] = str(Path(args.mission_navigation_only).resolve())
            elif args.mission_config:
                env['GCS_MISSION_MANIFEST'] = str(Path(args.mission_config).resolve())
            env['GCS_VERTICAL_PAD'] = '1' if args.vertical_pad else '0'
            env['GCS_HOME_WORLD'] = f'{x},{y},{z},0'
            sup.spawn('gateway', [str(ROOT / 'apps/ground_station/run_gateway.sh')], env=env)
        if args.gui:
            sup.spawn('gzclient', ['gzclient'])
            sup.spawn('rviz2', [
                'rviz2', '-d', str(ROOT / 'config/runtime/kinematic.rviz'),
                '--ros-args', '-p', 'use_sim_time:=true',
            ])
        print(f'GCS-2 KINEMATIC runtime ready; logs: {log_dir}')
        print('Control authority: sky_sentinel_motion/kinematic_driver_node only; PX4 not started.')
        while True:
            time.sleep(1)
            exited = sup.exited_process()
            if exited is None:
                continue
            name, returncode = exited
            if name in ('gzclient', 'rviz2'):
                print(f'{name} exited (exit={returncode}); see {log_dir / (name + ".log")}.', flush=True)
                for child_name, _proc, log_file in sup.procs:
                    if child_name == name:
                        log_file.close()
                sup.procs = [item for item in sup.procs if item[0] != name]
                continue
            if name == 'mode_a_exploration' and args.exploration:
                report_path = log_dir / 'exploration.json'
                try:
                    report = json.loads(report_path.read_text(encoding='utf-8'))
                except (OSError, ValueError):
                    report = {}
                if report.get('terminated'):
                    if args.keep_alive_after_explore:
                        print(
                            'Mode A exploration completed; keeping simulation, mapping, '
                            f'and route_planner alive for waypoint planning (exit={returncode}).'
                        )
                        sup.procs = [item for item in sup.procs if item[0] != 'mode_a_exploration']
                        continue
                    print(
                        'Mode A launch completed after terminal report; '
                        f'stopping owned stack (exit={returncode}).'
                    )
                    return 0
            raise RuntimeError(
                f'owned child process exited unexpectedly: {name} (exit={returncode})'
            )
    except (KeyboardInterrupt, SystemExit):
        return 0
    finally:
        sup.stop_all()
        shutil.rmtree(temp, ignore_errors=True)


if __name__ == '__main__':
    raise SystemExit(main())
