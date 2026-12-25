#!/usr/bin/env python3
"""M0.5 foreground supervisor. Never kills processes it did not start."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

PROJECT = Path(os.environ.get('SKY_SENTINEL_PROJECT_ROOT', '').strip() or '/workspace/SkySentinel')
OLD = Path(os.environ.get('SKY_SENTINEL_UNDERLAY_ROOT', '').strip() or '/workspace/mid360-uav-sim')
RUN = Path(tempfile.gettempdir()) / f'skysentinel-m05-{os.getuid()}'
MARKER = RUN / 'supervisor.json'
BLOCKED = {'gzserver', 'gazebo', 'px4', 'MicroXRCEAgent', 'fastlio_mapping', 'lio_px4_bridge'}


def validate_spawn(p, world_file=None):
    if set(p) != {'x', 'y', 'z', 'roll', 'pitch', 'yaw'} or any(type(v) not in (int, float) or not math.isfinite(v) for v in p.values()):
        raise ValueError('spawn must contain six finite numeric values')
    if abs(p['roll']) >= 1e-9 or abs(p['pitch']) >= 1e-9:
        raise ValueError('spawn must be upright inside the supported SITL envelope')
    if world_file:
        # Custom external worlds (e.g. AWS warehouse, LTU cave) define their own origin.
        if not (-100 <= p['x'] <= 100 and -100 <= p['y'] <= 100 and .05 <= p['z'] <= 20):
            raise ValueError('spawn must be upright inside the supported SITL envelope')
        return
    # Default utility tunnel world bounds (covers Zone A and Zone C starts while
    # keeping out-of-envelope spawns rejected).
    if not (2 <= p['x'] <= 25 and 10 <= p['y'] <= 25 and .20 <= p['z'] <= .5):
        raise ValueError('spawn must be upright within the utility tunnel starting envelope')


def ensure_imu_noise_entries(tree):
    sensor = tree.getroot().find("./model/link[@name='ros_imu_link']/sensor[@name='ros_imu_sensor']")
    if sensor is None or sensor.get('type') != 'imu':
        raise ValueError('expected ROS IMU sensor missing')
    lidar = tree.getroot().find("./model/link[@name='mid360_link']/sensor[@name='mid360_s1_sensor']")
    if lidar is not None and lidar.find('compute_intensity') is None:
        # Gazebo forces this to false for sample_sensor in any case.
        ET.SubElement(lidar, 'compute_intensity').text = 'false'
    imu = sensor.find('imu')
    if imu is None:
        imu = ET.SubElement(sensor, 'imu')
    for channel in ('angular_velocity', 'linear_acceleration'):
        group = imu.find(channel)
        if group is None:
            group = ET.SubElement(imu, channel)
        for axis in ('x', 'y', 'z'):
            item = group.find(axis)
            if item is None:
                item = ET.SubElement(group, axis)
            if item.find('noise') is None:
                ET.SubElement(item, 'noise', {'type': 'none'})


def configure_gazebo_visual_odometry(tree):
    """Apply an explicit experiment override to Gazebo's MAVLink ODOMETRY output."""
    raw = os.environ.get('M05_SEND_ODOMETRY', '').strip()
    if not raw:
        return
    if raw not in {'0', '1'}:
        raise ValueError('M05_SEND_ODOMETRY must be 0 or 1')
    element = tree.getroot().find("./model/plugin[@name='mavlink_interface']/send_odometry")
    if element is None:
        raise ValueError('expected mavlink_interface/send_odometry missing')
    element.text = raw


def lidar_imu_offset(model):
    poses = []
    for name in ('ros_imu_link', 'mid360_link'):
        link = model.find("link[@name='%s']" % name)
        if link is None:
            raise ValueError('missing sensor link ' + name)
        pose = [float(x) for x in (link.findtext('pose') or '').split()]
        if len(pose) != 6 or any(abs(x) > 1e-9 for x in (pose[0], pose[1], *pose[3:])):
            raise ValueError('unsupported sensor pose for ' + name)
        poses.append(pose[2])
    return poses[1] - poses[0]


def active_processes():
    result = []
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():
            continue
        try:
            name = (directory / 'comm').read_text().strip()
            if name in BLOCKED:
                # Container PID 1 may leave a killed Gazebo child as a zombie.
                # It no longer owns sockets or simulation resources and must not
                # block a fresh, isolated SITL session.
                stat = (directory / 'stat').read_text().rsplit(')', 1)[-1].split()
                if stat and stat[0] in {'Z', 'X'}:
                    continue
                result.append(f'{directory.name} {name}')
        except (OSError, PermissionError):
            continue
    return result


def check_processes():
    found = active_processes()
    if found:
        raise RuntimeError('Existing simulation processes: ' + ', '.join(found))


def check_port(port, kind):
    with socket.socket(socket.AF_INET, kind) as sock:
        # Gazebo Classic's TCP acceptor enables reuse_address; TIME_WAIT is
        # therefore not a listening-port conflict for an immediate restart.
        if kind == socket.SOCK_STREAM:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(('0.0.0.0', port))
        except OSError as exc:
            raise RuntimeError(f'port {port} unavailable: {exc}') from exc


def proc_start(pid):
    try:
        # comm may contain spaces or parentheses; fields after the last ')' start at field 3.
        return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]
    except (OSError, IndexError):
        return None


def supervisor_marker_is_active(marker=MARKER):
    """Return true only when the recorded supervisor is a live matching process."""
    try:
        info = json.loads(marker.read_text())
        pid = info['pid']
        if not isinstance(pid, int) or proc_start(pid) != info.get('start_time'):
            return False
        stat = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        if not stat or stat[0] in {'Z', 'X'}:
            return False
        cmd = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
        return any(Path(os.fsdecode(arg)).name == 'm0_5_start.py' for arg in cmd if arg)
    except (OSError, ValueError, KeyError, json.JSONDecodeError):
        return False


def stop(marker=MARKER):
    info = json.loads(marker.read_text())
    pid = info['pid']
    if not isinstance(pid, int) or proc_start(pid) != info['start_time']:
        raise RuntimeError('supervisor identity does not match; no signal sent')
    cmd = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
    if not any(Path(os.fsdecode(arg)).name == 'm0_5_start.py' for arg in cmd if arg):
        raise RuntimeError('supervisor identity does not match command; no signal sent')
    os.kill(pid, signal.SIGTERM)
    print(f'Stopping supervisor {pid}; its own processes will be cleaned up.')


def render_world(project, dest, world_file=None):
    package = project / 'drone_ws/src/sky_sentinel_world'
    if world_file:
        world_path = Path(world_file)
        if not world_path.is_absolute():
            world_path = (project / world_path).resolve()
        if not world_path.is_file():
            raise RuntimeError(f'Missing world file: {world_path}')
        tree = ET.parse(world_path)
        world = tree.getroot().find('world')
        if world is None:
            raise RuntimeError(f'Invalid SDF world (missing <world>): {world_path}')
    else:
        sys.path.insert(0, str(package / 'scripts'))
        from device_state import build_model, read_configuration
        targets, truth = read_configuration(package/'config/inspection_targets.yaml', package/'config/anomaly_ground_truth.yaml')
        tree = ET.parse(package/'worlds/sky_sentinel_utility_tunnel_world.world')
        world = tree.getroot().find('world')
        for target in targets:
            world.append(build_model(target, truth[target['device_id']]['current_state']).find('model'))
    if world.find("./plugin[@name='sky_sentinel_ground_truth']") is None:
        plugin = ET.SubElement(world, 'plugin', {'name': 'sky_sentinel_ground_truth', 'filename': 'libsky_sentinel_ground_truth.so'})
        ET.SubElement(plugin, 'model_name').text = 'iris_mid360'
        ET.SubElement(plugin, 'imu_link_name').text = 'ros_imu_link'
        ET.SubElement(plugin, 'lidar_link_name').text = 'mid360_link'
        ET.SubElement(plugin, 'world_frame').text = 'world'
        ET.SubElement(plugin, 'topic_prefix').text = '/sky_sentinel/gt'
        ET.SubElement(plugin, 'publish_rate').text = '50.0'
    tree.write(dest, encoding='utf-8', xml_declaration=True)


def command(args, timeout=10):
    try:
        return subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout, check=True).stdout
    except (subprocess.SubprocessError, OSError) as exc:
        output = getattr(exc, 'stdout', None) or ''
        raise RuntimeError(f'command failed: {args}: {exc}\n{output}') from exc


def resolve_px4_topic(topic):
    """Resolve PX4 DDS topics across installations with or without rt/ prefix."""
    deadline = time.monotonic() + 30
    candidates = (topic, '/rt' + topic)
    while time.monotonic() < deadline:
        try:
            topics = command(['ros2', 'topic', 'list', '--no-daemon'], timeout=5).splitlines()
        except RuntimeError:
            topics = []
        for candidate in candidates:
            if candidate in topics:
                return candidate
        time.sleep(1)
    return topic


def check_ros_graph():
    blocked = ('/gazebo', '/laser_mapping', '/lio_px4_bridge', '/mode_a', '/mode_b', 'offboard')
    deadline = time.monotonic() + 20.0
    matches = []
    while True:
        nodes = command(['ros2', 'node', 'list', '--no-daemon'])
        matches = [line for line in nodes.splitlines() if any(k in line.lower() for k in blocked)]
        if not matches or time.monotonic() >= deadline:
            break
        time.sleep(0.5)
    if matches:
        raise RuntimeError('Existing ROS nodes: ' + ', '.join(matches))
    topics = command(['ros2', 'topic', 'list', '--no-daemon']).splitlines()
    for topic in ('/clock', '/livox/lidar', '/drone/imu/data', '/Odometry', '/cloud_registered', '/sky_sentinel/gt/model_pose', '/sky_sentinel/gt/imu_pose', '/sky_sentinel/gt/lidar_pose', '/fmu/in/vehicle_visual_odometry', '/fmu/in/offboard_control_mode', '/fmu/in/trajectory_setpoint', '/fmu/in/vehicle_command'):
        if topic not in topics:
            continue
        text = command(['ros2', 'topic', 'info', '--no-daemon', topic])
        import re
        match = re.search(r'Publisher count:\s*(\d+)', text)
        if not match or int(match.group(1)):
            raise RuntimeError(f'Existing or indeterminate publisher on {topic}: {text}')


def wait_for_model_settled(ground_height=.055, attempts=30):
    """Wait for ground contact and stable initial pose before LIO calibration."""
    recent = []
    for _ in range(attempts):
        pose = [float(x) for x in command(['gz', 'model', '-m', 'iris_mid360', '-p']).split()]
        if len(pose) != 6 or not all(math.isfinite(x) for x in pose):
            raise RuntimeError('invalid model pose')
        if abs(pose[2] - ground_height) <= .02 and abs(pose[3]) < .05 and abs(pose[4]) < .05:
            recent.append(pose)
            if len(recent) >= 3 and all(math.dist(pose[:3], p[:3]) < .003 for p in recent[-3:]):
                return
        else:
            recent = []
        time.sleep(1)
    raise RuntimeError('model did not settle on the ground before LIO initialization')


def validate_vehicle_status(text):
    import re
    arm = re.search(r'^arming_state:\s*(\d+)\s*$', text, re.MULTILINE)
    nav = re.search(r'^nav_state:\s*(\d+)\s*$', text, re.MULTILINE)
    if not arm or not nav or int(arm.group(1)) not in (0, 1, 3) or int(nav.group(1)) == 14:
        raise RuntimeError('PX4 status unknown, armed, or in Offboard; stop startup')


def preflight():
    check_processes()
    for port, kind in ((11345, socket.SOCK_STREAM), (4560, socket.SOCK_STREAM), (8888, socket.SOCK_DGRAM), (14560, socket.SOCK_DGRAM), (14580, socket.SOCK_DGRAM), (14280, socket.SOCK_DGRAM), (13030, socket.SOCK_DGRAM), (18570, socket.SOCK_DGRAM)):
        check_port(port, kind)
    scan_mode_csv = Path(os.environ.get(
        'SKY_SENTINEL_MID360_SCAN_MODE_CSV',
        str(OLD / 'mid360_gazebo11_ws/install/livox_laser_simulation/share/livox_laser_simulation/scan_mode/mid360.csv'),
    ))
    paths = [OLD/'PX4-Autopilot/build/px4_sitl_default/bin/px4', OLD/'PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/rcS', OLD/'PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_mid360/iris_mid360.sdf', OLD/'mid360_gazebo11_ws/install/livox_laser_simulation/lib/liblivox_laser_gpu_simulation.so', scan_mode_csv, PROJECT/'drone_ws/install/sky_sentinel_gt_plugin/lib/libsky_sentinel_ground_truth.so']
    missing = [str(p) for p in paths if not p.is_file()]
    if missing:
        raise RuntimeError('Missing resources: ' + ', '.join(missing))
    if os.environ.get('ROS_DISTRO') != 'humble':
        raise RuntimeError('ROS Humble environment not loaded')
    for package, expected in (('fast_lio', str(OLD)), ('livox_ros_driver2', str(OLD)), ('livox_laser_simulation', str(OLD)), ('lio_px4_bridge', str(OLD)), ('sky_sentinel_world', str(PROJECT))):
        actual = command(['ros2', 'pkg', 'prefix', package]).strip()
        if not actual.startswith(expected + '/'):
            raise RuntimeError(f'Unexpected package prefix for {package}: {actual}')
    check_ros_graph()


class Supervisor:
    def __init__(self, run):
        self.run = run
        self.children = []

    def launch(self, name, args, **kwargs):
        log = (self.run / f'{name}.log').open('w')
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, **kwargs)
        log.close()
        self.children.append((name, proc))
        print(f'{name}: pid={proc.pid}; log={self.run/name}.log', flush=True)
        return proc

    def check_children(self):
        for name, proc in self.children:
            if proc.poll() is not None:
                raise RuntimeError(f'{name} exited with {proc.returncode}; see {self.run/name}.log')

    def wait_ros(self, args, label, timeout=60):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check_children()
            try:
                cmd = list(args)
                if len(cmd) >= 3 and cmd[0] == 'ros2' and cmd[1] == 'topic' and cmd[2] == 'echo' and '--no-daemon' not in cmd:
                    cmd = cmd[:3] + ['--no-daemon'] + cmd[3:]
                result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10, text=True)
                if result.returncode == 0:
                    return result.stdout
            except subprocess.TimeoutExpired:
                pass
        raise RuntimeError(f'timeout waiting for {label}')

    @staticmethod
    def _group_has_owned_session(pgid):
        # A launched session may outlive its leader (e.g. a ROS launch child).
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                pid = int(entry.name)
                if entry.stat().st_uid == os.getuid() and os.getsid(pid) == pgid and os.getpgid(pid) == pgid:
                    stat = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
                    if stat and stat[0] in {'Z', 'X'}:
                        continue
                    return True
            except (OSError, ProcessLookupError, IndexError):
                continue
        return False

    def close(self):
        # Only sessions created by this supervisor are signalled, even if the
        # group leader exited before a child. Unrelated sessions are untouched.
        for name, proc in reversed(self.children):
            if self._group_has_owned_session(proc.pid):
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            live = []
            for name, proc in self.children:
                proc.poll()
                if self._group_has_owned_session(proc.pid):
                    live.append(proc.pid)
            if not live:
                break
            time.sleep(.1)
        for name, proc in reversed(self.children):
            if self._group_has_owned_session(proc.pid):
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            try:
                proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                pass
        # Wait briefly for SIGKILLed descendants to finish exiting before returning,
        # preventing false "Existing simulation processes" errors on rapid scene switches.
        kill_deadline = time.monotonic() + 2
        while time.monotonic() < kill_deadline:
            if not any(self._group_has_owned_session(proc.pid) for _name, proc in self.children):
                break
            time.sleep(.05)


def run(fast_lio_config=None, spawn_config=None, log_dir=None, world_file=None, models_dir=None):
    spawn_path = Path(spawn_config or os.environ.get('M05_SPAWN_CONFIG', '') or PROJECT/'config/m0_5_spawn.json')
    spawn = json.loads(spawn_path.read_text())
    effective_world = world_file or os.environ.get('M05_WORLD_FILE', '').strip() or None
    effective_models = models_dir or os.environ.get('M05_MODELS_DIR', '').strip() or None
    validate_spawn(spawn, world_file=effective_world)
    preflight()
    lio_config = Path(fast_lio_config) if fast_lio_config else (PROJECT / 'config/m061r2/fast_lio_mid360.yaml')
    if not lio_config.is_file():
        raise RuntimeError(f'Missing FAST-LIO config: {lio_config}')
    RUN.mkdir(mode=0o700, parents=True, exist_ok=True)
    if MARKER.exists() or MARKER.is_symlink():
        if supervisor_marker_is_active():
            raise RuntimeError(f'Existing supervisor marker {MARKER}; inspect it before proceeding')
        MARKER.unlink(missing_ok=True)
    # Exclusive creation makes simultaneous starts fail closed.
    fd = os.open(MARKER, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, 'w') as marker:
        json.dump({'pid': os.getpid(), 'start_time': proc_start(os.getpid())}, marker)
    logdir = Path(log_dir) if log_dir else Path(tempfile.mkdtemp(prefix='run-', dir=RUN))
    logdir.mkdir(mode=0o700, parents=True, exist_ok=True)
    manager = Supervisor(logdir)
    def interrupted(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    try:
        world = logdir/'world.sdf'
        render_world(PROJECT, world, world_file=effective_world)
        env = os.environ.copy()
        env['GAZEBO_MODEL_DATABASE_URI'] = ''
        gz_cwd = None
        if effective_models:
            models_path = Path(effective_models)
            if not models_path.is_absolute():
                models_path = (PROJECT / models_path).resolve()
            if models_path.is_dir():
                existing_gmp = env.get('GAZEBO_MODEL_PATH', '')
                gmp_parts = [p for p in existing_gmp.split(':') if p]
                if str(models_path) not in gmp_parts:
                    env['GAZEBO_MODEL_PATH'] = f'{models_path}:{existing_gmp}' if existing_gmp else str(models_path)
                existing_grp = env.get('GAZEBO_RESOURCE_PATH', '')
                grp_parts = [p for p in existing_grp.split(':') if p]
                if str(models_path.parent) not in grp_parts:
                    env['GAZEBO_RESOURCE_PATH'] = f'{models_path.parent}:{existing_grp}' if existing_grp else str(models_path.parent)
                if models_path.parent.is_dir():
                    gz_cwd = str(models_path.parent)
        # Honour explicit driver selection; this existing NVIDIA-enabled
        # container otherwise selects an unavailable host Intel DRI device.
        if env.get('NVIDIA_VISIBLE_DEVICES') not in (None, '', 'void', 'none'):
            env.setdefault('__NV_PRIME_RENDER_OFFLOAD', '1')
            env.setdefault('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')
        build = OLD/'PX4-Autopilot/build/px4_sitl_default'
        model = OLD/'PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_mid360/iris_mid360.sdf'
        model_tree = ET.parse(model)
        ensure_imu_noise_entries(model_tree)
        configure_gazebo_visual_odometry(model_tree)
        adapted_model = logdir/'iris_mid360_runtime.sdf'
        model_tree.write(adapted_model, encoding='utf-8', xml_declaration=False)
        manager.launch('agent', ['MicroXRCEAgent', 'udp4', '-p', '8888'], env=env)
        manager.launch('gazebo', ['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so', str(world)], env=env, cwd=gz_cwd)
        manager.wait_ros(['python3', str(PROJECT/'scripts/m05_service_ready.py')], '/spawn_entity')
        px4dir = logdir/'px4'
        px4dir.mkdir()
        px4env = dict(env, PX4_SYS_AUTOSTART='10020')
        manager.launch('px4', [str(build/'bin/px4'), '-d', '-w', str(px4dir), '-s', 'etc/init.d-posix/rcS', str(build/'etc')], env=px4env)
        command(['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', 'iris_mid360', '-file', str(adapted_model), '-x', str(spawn['x']), '-y', str(spawn['y']), '-z', str(spawn['z']), '-R', str(spawn['roll']), '-P', str(spawn['pitch']), '-Y', str(spawn['yaw'])], timeout=60)
        status_topic = resolve_px4_topic('/fmu/out/vehicle_status')
        status = manager.wait_ros(['ros2', 'topic', 'echo', '--once', status_topic, 'px4_msgs/msg/VehicleStatus'], status_topic, timeout=90)
        validate_vehicle_status(status)
        for topic, msg in (('/livox/lidar', 'livox_ros_driver2/msg/CustomMsg'), ('/drone/imu/data', 'sensor_msgs/msg/Imu'), ('/sky_sentinel/gt/model_pose', 'nav_msgs/msg/Odometry'), ('/sky_sentinel/gt/imu_pose', 'nav_msgs/msg/Odometry'), ('/sky_sentinel/gt/lidar_pose', 'nav_msgs/msg/Odometry')):
            manager.wait_ros(['ros2', 'topic', 'echo', '--once', topic, msg], topic, timeout=90)
        base_size = ET.parse(model).getroot().findtext("./model/link[@name='base_link']/collision[@name='base_link_inertia_collision']/geometry/box/size")
        if base_size is None:
            raise RuntimeError('missing model base collision geometry')
        wait_for_model_settled(ground_height=float(base_size.split()[2]) / 2)
        manager.launch('fast_lio', ['ros2', 'launch', 'fast_lio', 'mapping.launch.py', f'config_path:={lio_config.parent}', f'config_file:={lio_config.name}', 'use_sim_time:=true', 'rviz:=false'], env=env, cwd=str(logdir))
        manager.wait_ros(['ros2', 'topic', 'echo', '--once', '/Odometry', 'nav_msgs/msg/Odometry'], '/Odometry', timeout=90)
        manager.wait_ros(['ros2', 'topic', 'echo', '--once', '--field', 'header', '/cloud_registered', 'sensor_msgs/msg/PointCloud2'], '/cloud_registered', timeout=90)
        z_offset = lidar_imu_offset(ET.parse(model).getroot().find('model'))
        # FAST-LIO body is its IMU frame; model and configured 0.14 m extrinsic
        # must agree. Never publish an assumed world-to-camera_init transform.
        import yaml
        mapping = yaml.safe_load(lio_config.read_text())['/**']['ros__parameters']['mapping']
        expected = mapping['extrinsic_T']
        rotation = mapping['extrinsic_R']
        if len(expected) != 3 or any(abs(a-b) > 1e-6 for a, b in zip(expected, [0, 0, z_offset])) or rotation != [1.,0.,0.,0.,1.,0.,0.,0.,1.]:
            raise RuntimeError('model sensor offset differs from FAST-LIO configuration')
        manager.launch('tf_lidar', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
            '--x', '0', '--y', '0', '--z', str(z_offset), '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'body', '--child-frame-id', 'mid360_s1_sensor'], env=env)
        manager.launch('tf_imu', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
            '--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'body', '--child-frame-id', 'ros_imu_link'], env=env)
        imu_link = ET.parse(model).getroot().find("./model/link[@name='ros_imu_link']")
        imu_pose = [float(v) for v in imu_link.findtext('pose').split()]
        camera = ET.parse(model).getroot().find("./model/link[@name='camera_link']")
        camera_pose = [float(v) for v in camera.findtext('pose').split()]
        if len(camera_pose) != 6:
            raise RuntimeError('invalid camera pose')
        manager.launch('tf_camera', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
            '--x', str(camera_pose[0]), '--y', str(camera_pose[1]), '--z', str(camera_pose[2] - imu_pose[2]),
            '--roll', str(camera_pose[3]), '--pitch', str(camera_pose[4]), '--yaw', str(camera_pose[5]),
            '--frame-id', 'body', '--child-frame-id', 'camera_link'], env=env)
        manager.launch('tf_camera_optical', ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
            '--x', '0', '--y', '0', '--z', '0', '--roll', str(-math.pi/2), '--pitch', '0', '--yaw', str(-math.pi/2),
            '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'], env=env)
        anchor_env = dict(env, M05_IMU_Z=str(imu_pose[2]))
        manager.launch('tf_world', ['python3', str(PROJECT/'scripts/m05_world_anchor.py'),
            '--ros-args', '-p', 'use_sim_time:=true'], env=anchor_env)
        manager.wait_ros(['python3', str(PROJECT/'scripts/m05_tf_ready.py')], 'world/sensor TF', timeout=60)
        bridge = PROJECT/'scripts/m05_lio_bridge.py'
        if env.get('M063_SCENARIO') == 'FI3':
            bridge = PROJECT/'scripts/m063_ev_jump.py'
            env['M063_FI3_DIR'] = str(logdir)
        if env.get('M05_ENABLE_LIO_BRIDGE', '1').strip() not in {'0', '1'}:
            raise ValueError('M05_ENABLE_LIO_BRIDGE must be 0 or 1')
        if env.get('M05_ENABLE_LIO_BRIDGE', '1').strip() == '1':
            manager.launch('lio_px4_bridge', ['python3', str(bridge), '--ros-args', '-p', 'use_sim_time:=true'], env=env)
        visual_odom_topic = resolve_px4_topic('/fmu/in/vehicle_visual_odometry')
        manager.wait_ros(['ros2', 'topic', 'echo', '--once', visual_odom_topic, 'px4_msgs/msg/VehicleOdometry'], visual_odom_topic, timeout=90)
        (logdir / 'sitl_ready.json').write_text(json.dumps({
            'px4_workdir': str(px4dir),
            'px4_log_root': str(px4dir / 'log'),
            'log_dir': str(logdir),
        }, indent=2) + '\n', encoding='utf-8')
        print('Processes, initial sensors, simulation TF and Odometry observed; sustained PX4 fusion still requires verification.', flush=True)
        while True:
            manager.check_children()
            time.sleep(1)
    finally:
        manager.close()
        MARKER.unlink(missing_ok=True)
        print(f'Owned processes stopped; logs retained: {logdir}', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stop', action='store_true')
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--fast-lio-config', default=None, help='Override FAST-LIO YAML config path')
    parser.add_argument('--spawn-config', default=None, help='Scene-specific upright spawn JSON')
    parser.add_argument('--log-dir', default=None, help='Owned output directory for this SITL session')
    parser.add_argument('--world-file', default=None, help='Optional SDF world file overriding default utility tunnel world')
    parser.add_argument('--models-dir', default=None, help='Optional external Gazebo models directory')
    args = parser.parse_args()
    try:
        if args.stop:
            stop()
        elif args.check:
            validate_spawn(json.loads((PROJECT/'config/m0_5_spawn.json').read_text()))
            preflight()
            print('Preflight passed; runtime validation has not run.')
        else:
            run(fast_lio_config=args.fast_lio_config, spawn_config=args.spawn_config, log_dir=args.log_dir, world_file=args.world_file, models_dir=args.models_dir)
    except (RuntimeError, OSError, ValueError, json.JSONDecodeError) as exc:
        print(f'M0.5 stopped: {exc}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 0
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
