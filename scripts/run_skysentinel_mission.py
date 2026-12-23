#!/usr/bin/env python3
"""Unified SkySentinel M5/M6 system launcher and end-to-end industrial inspection runner.

Starts headless Gazebo Classic 11 (tunnel world + T1..T6 devices + GT plugin + state plugin)
and launches the formal ROS 2 full system (`skysentinel_full_system.launch.py`):
  - sky_sentinel_description (URDF + TF)
  - sky_sentinel_motion (kinematic_driver_node, single motion backend)
  - sky_sentinel_perception (real Gazebo camera + CV anomaly diagnosis)
  - sky_sentinel_mission (inspection_mission_node)
Then triggers the multi-device inspection mission via `/sky_sentinel/mission/trigger`,
collects reports & image evidence, and cleanly shuts down only its own managed processes.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from sky_sentinel_msgs.srv import InspectDevice, TriggerMission
import yaml

ROOT = Path('/workspace/SkySentinel')
OLD = Path(os.environ.get('SKY_SENTINEL_UNDERLAY_ROOT', '').strip() or '/workspace/mid360-uav-sim')
WORLD_PKG = ROOT / 'drone_ws/src/sky_sentinel_world'
MODEL_SDF = OLD / 'PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_mid360/iris_mid360.sdf'
DEFAULT_MISSION = ROOT / 'drone_ws/src/sky_sentinel_mission/config/inspection_mission_default.yaml'


def build_runtime_world(dest: Path) -> Path:
    sys.path.insert(0, str(WORLD_PKG / 'scripts'))
    from device_state import build_model, read_configuration  # noqa: E402

    targets, truth = read_configuration(
        WORLD_PKG / 'config/inspection_targets.yaml',
        WORLD_PKG / 'config/anomaly_ground_truth.yaml',
    )
    tree = ET.parse(WORLD_PKG / 'worlds/sky_sentinel_utility_tunnel_world.world')
    world = tree.getroot().find('world')
    for target in targets:
        world.append(build_model(target, truth[target['device_id']]['current_state']).find('model'))
    if world.find("./plugin[@name='gazebo_ros_state']") is None:
        ET.SubElement(world, 'plugin', {'name': 'gazebo_ros_state', 'filename': 'libgazebo_ros_state.so'})
    if world.find("./plugin[@name='sky_sentinel_ground_truth']") is None:
        gt = ET.SubElement(
            world,
            'plugin',
            {'name': 'sky_sentinel_ground_truth', 'filename': 'libsky_sentinel_ground_truth.so'},
        )
        ET.SubElement(gt, 'model_name').text = 'iris_mid360'
        ET.SubElement(gt, 'imu_link_name').text = 'ros_imu_link'
        ET.SubElement(gt, 'lidar_link_name').text = 'mid360_link'
        ET.SubElement(gt, 'world_frame').text = 'world'
        ET.SubElement(gt, 'topic_prefix').text = '/sky_sentinel/gt'
        ET.SubElement(gt, 'publish_rate').text = '50.0'
    dest.parent.mkdir(parents=True, exist_ok=True)
    tree.write(dest, encoding='utf-8', xml_declaration=True)
    return dest


def build_sensor_iris_sdf(dest: Path) -> Path:
    tree = ET.parse(MODEL_SDF)
    model = tree.getroot().find('./model')
    assert model is not None
    for plugin in list(model.findall('plugin')):
        model.remove(plugin)
    static_el = model.find('static')
    if static_el is None:
        static_el = ET.SubElement(model, 'static')
    static_el.text = 'true'
    for link in list(model.findall('link')):
        if link.attrib.get('name') == 'mid360_link':
            for sensor in list(link.findall('sensor')):
                link.remove(sensor)
    dest.parent.mkdir(parents=True, exist_ok=True)
    tree.write(dest, encoding='utf-8', xml_declaration=False)
    return dest


class ManagedProcs:
    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.items = []

    def spawn(self, name: str, cmd: list, env: dict) -> subprocess.Popen:
        lf = (self.log_dir / f'{name}.log').open('w', encoding='utf-8')
        p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True, env=env)
        self.items.append((name, p, lf))
        return p

    def stop_all(self) -> None:
        for _name, p, _lf in reversed(self.items):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 6.0
        for _name, p, _lf in reversed(self.items):
            if p.poll() is None:
                try:
                    p.wait(timeout=max(0.1, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(p.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        for _name, _p, lf in self.items:
            try:
                lf.close()
            except OSError:
                pass
        self.items.clear()


class MissionLauncherClient(Node):
    def __init__(self) -> None:
        super().__init__('skysentinel_system_launcher_client')
        self.trigger = self.create_client(TriggerMission, '/sky_sentinel/mission/trigger')
        self.inspect = self.create_client(InspectDevice, '/sky_sentinel/perception/inspect_device')
        self.imgs = 0
        self.sub = self.create_subscription(Image, '/drone/camera/image_raw', self._on_img, 10)

    def _on_img(self, _msg: Image) -> None:
        self.imgs += 1

    def wait_system_ready(self, timeout: float = 40.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.trigger.service_is_ready() and self.inspect.service_is_ready() and self.imgs >= 2:
                return
        raise RuntimeError(
            f'System readiness check failed: trigger={self.trigger.service_is_ready()}, '
            f'inspect={self.inspect.service_is_ready()}, camera_frames={self.imgs}'
        )

    def start_mission(self, mission_cfg: Path, timeout: float = 360.0) -> TriggerMission.Response:
        req = TriggerMission.Request()
        req.command = 'START'
        req.mission_config_path = str(mission_cfg)
        fut = self.trigger.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if fut.result() is None:
            raise RuntimeError('Mission execution service timed out')
        return fut.result()


def main() -> int:
    parser = argparse.ArgumentParser(description='Run full SkySentinel autonomous industrial inspection mission.')
    parser.add_argument('--mission-config', type=Path, default=DEFAULT_MISSION)
    parser.add_argument('--output-dir', type=Path, default=ROOT / 'logs/m5_m6_full_mission')
    parser.add_argument('--domain-id', type=int, default=68)
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    env = os.environ.copy()
    env['GAZEBO_MODEL_DATABASE_URI'] = ''
    env['GAZEBO_MASTER_URI'] = f'http://127.0.0.1:{11500 + (args.domain_id % 100)}'

    sup = ManagedProcs(args.output_dir / 'process_logs')
    with tempfile.TemporaryDirectory(prefix='skysentinel_sys_') as tmp:
        tmp_path = Path(tmp)
        world_file = build_runtime_world(tmp_path / 'scene.world')
        iris_file = build_sensor_iris_sdf(tmp_path / 'iris_cam.sdf')
        try:
            print('[1/4] Starting headless Gazebo Classic 11 industrial tunnel world...')
            sup.spawn(
                'gzserver',
                ['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so', str(world_file)],
                env,
            )
            time.sleep(3.0)
            subprocess.run(
                [
                    'ros2', 'run', 'gazebo_ros', 'spawn_entity.py',
                    '-entity', 'iris_mid360',
                    '-file', str(iris_file),
                    '-x', '4.0', '-y', '14.0', '-z', '1.5',
                ],
                env=env,
                check=True,
                timeout=30,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )

            print('[2/4] Launching formal ROS 2 stack (description + motion + perception + mission)...')
            sup.spawn(
                'ros2_system',
                [
                    'ros2', 'launch', 'sky_sentinel_mission', 'skysentinel_full_system.launch.py',
                    'use_sim_time:=true',
                    f'mission_config:={args.mission_config}',
                    f'output_dir:={args.output_dir}',
                    'max_speed_mps:=2.8',
                ],
                env,
            )

            rclpy.init()
            client = MissionLauncherClient()
            try:
                print('[3/4] Verifying camera stream, perception service, and mission service readiness...')
                client.wait_system_ready(timeout=40.0)
                print('[4/4] Triggering continuous multi-device autonomous inspection mission...')
                resp = client.start_mission(args.mission_config, timeout=360.0)
                print(f'Mission response: accepted={resp.accepted}, state={resp.current_state}, msg={resp.message}')
            finally:
                client.destroy_node()
                rclpy.shutdown()
        finally:
            sup.stop_all()

    report_jsons = sorted(args.output_dir.glob('*_inspection_report.json'))
    if not report_jsons:
        raise RuntimeError(f'No inspection report JSON generated in {args.output_dir}')
    data = json.loads(report_jsons[-1].read_text(encoding='utf-8'))
    print(json.dumps({k: v for k, v in data.items() if k != 'events'}, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
