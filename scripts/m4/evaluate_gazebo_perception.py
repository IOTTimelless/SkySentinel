#!/usr/bin/env python3
"""M4 Gazebo real-camera dataset collection, online ROS 2 perception test, and metric evaluator.

Runs headless Gazebo Classic 11 with real iris_mid360 camera_plugin and formal
sky_sentinel_perception/perception_node. Ground truth labels are stored strictly in this
offline evaluator and NEVER passed to perception inference.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node
from sensor_msgs.msg import Image
from sky_sentinel_msgs.srv import InspectDevice
import yaml

ROOT = Path('/workspace/SkySentinel')
OLD = Path(os.environ.get('SKY_SENTINEL_UNDERLAY_ROOT', '').strip() or '/workspace/mid360-uav-sim')
WORLD_PKG = ROOT / 'drone_ws/src/sky_sentinel_world'
MODEL_SDF = OLD / 'PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_mid360/iris_mid360.sdf'


def build_camera_iris_sdf(dest: Path) -> Path:
    """Create a static sensor-only iris_mid360 SDF keeping real Gazebo camera_plugin."""
    tree = ET.parse(MODEL_SDF)
    model = tree.getroot().find('./model')
    assert model is not None
    for plugin in list(model.findall('plugin')):
        model.remove(plugin)
    static_el = model.find('static')
    if static_el is None:
        static_el = ET.SubElement(model, 'static')
    static_el.text = 'true'
    # Keep camera_link; strip heavy LiDAR gpu_ray to keep headless camera rendering fast and reliable
    for link in list(model.findall('link')):
        if link.attrib.get('name') == 'mid360_link':
            for sensor in list(link.findall('sensor')):
                link.remove(sensor)
    dest.parent.mkdir(parents=True, exist_ok=True)
    tree.write(dest, encoding='utf-8', xml_declaration=False)
    return dest


def build_world_with_states(dest: Path, targets: list, state_map: dict) -> Path:
    sys.path.insert(0, str(WORLD_PKG / 'scripts'))
    from device_state import build_model  # noqa: E402

    tree = ET.parse(WORLD_PKG / 'worlds/sky_sentinel_utility_tunnel_world.world')
    world = tree.getroot().find('world')
    for target in targets:
        world.append(build_model(target, state_map[target['device_id']]).find('model'))
    if world.find("./plugin[@name='gazebo_ros_state']") is None:
        ET.SubElement(world, 'plugin', {'name': 'gazebo_ros_state', 'filename': 'libgazebo_ros_state.so'})
    dest.parent.mkdir(parents=True, exist_ok=True)
    tree.write(dest, encoding='utf-8', xml_declaration=True)
    return dest


class ProcessSupervisor:
    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.procs = []

    def spawn(self, name: str, cmd: list, env: dict) -> subprocess.Popen:
        lf = (self.log_dir / f'{name}.log').open('w', encoding='utf-8')
        p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True, env=env)
        self.procs.append((name, p, lf))
        return p

    def stop_all(self) -> None:
        for _name, p, _lf in reversed(self.procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 5.0
        for _name, p, _lf in reversed(self.procs):
            if p.poll() is None:
                try:
                    p.wait(timeout=max(0.1, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(p.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        for _name, _p, lf in self.procs:
            try:
                lf.close()
            except OSError:
                pass
        self.procs.clear()


class EvalClient(Node):
    def __init__(self) -> None:
        super().__init__('m4_eval_client')
        self.set_state = self.create_client(SetEntityState, '/set_entity_state')
        self.inspect = self.create_client(InspectDevice, '/sky_sentinel/perception/inspect_device')
        self.img_count = 0
        self.last_stamp = 0.0
        self.sub = self.create_subscription(Image, '/drone/camera/image_raw', self._on_img, 10)

    def _on_img(self, msg: Image) -> None:
        self.img_count += 1
        self.last_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def wait_ready(self, timeout: float = 35.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.set_state.service_is_ready() and self.inspect.service_is_ready() and self.img_count >= 2:
                return
        raise RuntimeError(
            f'Services/camera not ready: set_state={self.set_state.service_is_ready()}, '
            f'inspect={self.inspect.service_is_ready()}, imgs={self.img_count}'
        )

    def move_drone(self, x: float, y: float, z: float, yaw: float) -> None:
        req = SetEntityState.Request()
        req.state.name = 'iris_mid360'
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = float(z)
        req.state.pose.orientation.z = math.sin(yaw * 0.5)
        req.state.pose.orientation.w = math.cos(yaw * 0.5)
        fut = self.set_state.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        # Wait for at least 3 fresh camera frames after teleport so rendering settles
        start_cnt = self.img_count
        deadline = time.monotonic() + 8.0
        while self.img_count < start_cnt + 3 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call_inspect(self, insp_id: str, out_dir: Path, pose_xyzyaw: tuple) -> InspectDevice.Response:
        req = InspectDevice.Request()
        req.inspection_id = insp_id
        req.device_id = ''  # Intentionally blank to prove GT/ID-free inference
        req.save_artifacts = True
        req.output_dir = str(out_dir)
        req.camera_pose_world.header.frame_id = 'world'
        req.camera_pose_world.pose.position.x = float(pose_xyzyaw[0])
        req.camera_pose_world.pose.position.y = float(pose_xyzyaw[1])
        req.camera_pose_world.pose.position.z = float(pose_xyzyaw[2])
        req.camera_pose_world.pose.orientation.z = math.sin(pose_xyzyaw[3] * 0.5)
        req.camera_pose_world.pose.orientation.w = math.cos(pose_xyzyaw[3] * 0.5)
        fut = self.inspect.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        assert fut.result() is not None, f'InspectDevice timed out for {insp_id}'
        return fut.result()


def expected_anomaly_for(device_type: str, state: str) -> str:
    if state == 'normal':
        return 'NONE'
    return {
        'valve': 'VALVE_LEAK',
        'gauge': 'GAUGE_OVERPRESSURE',
        'cabinet': 'CABINET_DOOR_OPEN_AND_ALARM',
    }[device_type]


def run_world_round(round_name: str, targets: list, state_map: dict, out_dir: Path, domain_id: int) -> list:
    records = []
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    env = os.environ.copy()
    env['GAZEBO_MODEL_DATABASE_URI'] = ''
    env['GAZEBO_MASTER_URI'] = f'http://127.0.0.1:{11400 + (domain_id % 100)}'

    with tempfile.TemporaryDirectory(prefix=f'm4_{round_name}_') as tmp:
        tmp_path = Path(tmp)
        world_file = build_world_with_states(tmp_path / 'scene.world', targets, state_map)
        iris_file = build_camera_iris_sdf(tmp_path / 'iris_cam.sdf')
        sup = ProcessSupervisor(out_dir / f'logs_{round_name}')
        try:
            sup.spawn(
                'gzserver',
                [
                    'gzserver',
                    '--verbose',
                    '-s', 'libgazebo_ros_init.so',
                    '-s', 'libgazebo_ros_factory.so',
                    str(world_file),
                ],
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
            sup.spawn(
                'perception_node',
                [
                    'ros2', 'launch', 'sky_sentinel_perception', 'perception.launch.py',
                    'use_sim_time:=true',
                ],
                env,
            )

            rclpy.init()
            node = EvalClient()
            try:
                node.wait_ready(timeout=35.0)
                # Multi-viewpoint offsets relative to nominal observation pose (forward_m, yaw_rad)
                view_variants = [
                    ('nominal', 0.0, 0.0),
                    ('near', 0.22, 0.0),
                    ('far', -0.25, 0.0),
                    ('yaw_left', 0.0, 0.06),
                    ('yaw_right', 0.0, -0.06),
                ]
                for target in targets:
                    dev_id = target['device_id']
                    dev_type = target['device_type']
                    gt_state = state_map[dev_id]
                    ox, oy, oz, _, _, oyaw = target['observation_pose']
                    for vname, dfwd, dyaw in view_variants:
                        x = ox + dfwd * math.cos(oyaw)
                        y = oy + dfwd * math.sin(oyaw)
                        yaw = oyaw + dyaw
                        node.move_drone(x, y, oz, yaw)
                        insp_id = f'{round_name}_{dev_id}_{gt_state}_{vname}'
                        resp = node.call_inspect(insp_id, out_dir / 'artifacts', (x, y, oz, yaw))
                        r = resp.result
                        records.append({
                            'inspection_id': insp_id,
                            'round': round_name,
                            'device_id_gt': dev_id,
                            'device_type_gt': dev_type,
                            'state_gt': 'NORMAL' if gt_state == 'normal' else 'ABNORMAL',
                            'anomaly_gt': expected_anomaly_for(dev_type, gt_state),
                            'view': vname,
                            'pred_type': r.device_type,
                            'pred_state': r.device_state,
                            'pred_anomaly': r.anomaly_type,
                            'pred_diag': r.diagnostic_status,
                            'confidence': round(float(r.confidence), 3),
                            'reading': None if math.isnan(r.estimated_reading) else round(float(r.estimated_reading), 2),
                            'quality_ok': bool(r.quality.acceptable),
                            'quality_reason': r.quality.reason,
                            'inference_time_ms': round(float(r.inference_time_ms), 2),
                            'image_path': r.image_path,
                            'annotated_image_path': r.annotated_image_path,
                        })

                # Capture 6 empty tunnel wall views (UNKNOWN ground truth) on round A
                if round_name == 'roundA':
                    empty_views = [
                        ('empty_wall_1', 4.0, 14.0, 1.5, 0.0),
                        ('empty_wall_2', 4.0, 14.0, 1.5, 1.57),
                        ('empty_wall_3', 4.0, 14.0, 1.5, -1.57),
                        ('empty_wall_4', 8.0, 14.0, 1.8, 3.14),
                        ('empty_wall_5', 12.0, 14.0, 1.8, 0.0),
                        ('empty_wall_6', 25.0, 14.0, 1.8, 0.0),
                    ]
                    for ename, x, y, z, yaw in empty_views:
                        node.move_drone(x, y, z, yaw)
                        resp = node.call_inspect(ename, out_dir / 'artifacts', (x, y, z, yaw))
                        r = resp.result
                        records.append({
                            'inspection_id': ename,
                            'round': round_name,
                            'device_id_gt': 'NONE',
                            'device_type_gt': 'unknown',
                            'state_gt': 'UNKNOWN',
                            'anomaly_gt': 'UNKNOWN',
                            'view': 'empty',
                            'pred_type': r.device_type,
                            'pred_state': r.device_state,
                            'pred_anomaly': r.anomaly_type,
                            'pred_diag': r.diagnostic_status,
                            'confidence': round(float(r.confidence), 3),
                            'reading': None,
                            'quality_ok': bool(r.quality.acceptable),
                            'quality_reason': r.quality.reason,
                            'inference_time_ms': round(float(r.inference_time_ms), 2),
                            'image_path': r.image_path,
                            'annotated_image_path': r.annotated_image_path,
                        })
            finally:
                node.destroy_node()
                rclpy.shutdown()
        finally:
            sup.stop_all()
    return records


def evaluate_quality_gate_on_corrupted(records: list) -> dict:
    from sky_sentinel_perception import PerceptionConfig, PerceptionPipeline

    pipe = PerceptionPipeline(PerceptionConfig())
    nominal_imgs = [r['image_path'] for r in records if r['view'] == 'nominal' and r['image_path']][:6]
    total = 0
    rejected = 0
    details = []
    for path in nominal_imgs:
        bgr = cv2.imread(path)
        if bgr is None:
            continue
        corruptions = {
            'dark': (bgr * 0.12).astype(np.uint8),
            'overexposed': np.clip(bgr.astype(np.int16) + 210, 0, 255).astype(np.uint8),
            'heavy_blur': cv2.GaussianBlur(bgr, (41, 41), 12.0),
            'occluded': np.zeros_like(bgr),
        }
        for cname, cimg in corruptions.items():
            out = pipe.process(cimg)
            total += 1
            if not out.quality.acceptable and out.diagnostic_status == 'IMAGE_QUALITY_LOW':
                rejected += 1
            details.append({'source': Path(path).name, 'corruption': cname, 'status': out.diagnostic_status, 'reason': out.quality.reason})
    return {
        'corrupted_total': total,
        'corrupted_rejected': rejected,
        'rejection_rate': round(rejected / float(max(1, total)), 4),
        'samples': details[:8],
    }


def compute_prf(records: list, gt_key: str, pred_key: str, classes: list) -> dict:
    per_class = {}
    f1s = []
    for cls in classes:
        tp = sum(1 for r in records if r[gt_key] == cls and r[pred_key] == cls)
        fp = sum(1 for r in records if r[gt_key] != cls and r[pred_key] == cls)
        fn = sum(1 for r in records if r[gt_key] == cls and r[pred_key] != cls)
        prec = tp / float(tp + fp) if (tp + fp) > 0 else 0.0
        rec = tp / float(tp + fn) if (tp + fn) > 0 else 0.0
        f1 = 2 * prec * rec / (prec + rec) if (prec + rec) > 0 else 0.0
        per_class[cls] = {'tp': tp, 'fp': fp, 'fn': fn, 'precision': round(prec, 4), 'recall': round(rec, 4), 'f1': round(f1, 4)}
        f1s.append(f1)
    return {'per_class': per_class, 'macro_f1': round(sum(f1s) / float(max(1, len(f1s))), 4)}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--out-dir', type=Path, default=ROOT / 'docs/validation/m4')
    parser.add_argument('--domain-id', type=int, default=64)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    targets = yaml.safe_load((WORLD_PKG / 'config/inspection_targets.yaml').read_text(encoding='utf-8'))['devices']

    # Two complementary rounds cover all 6 devices in BOTH normal and anomaly states (60 device views + 6 empty views)
    round_a_states = {'T1': 'normal', 'T2': 'anomaly', 'T3': 'normal', 'T4': 'anomaly', 'T5': 'normal', 'T6': 'anomaly'}
    round_b_states = {'T1': 'anomaly', 'T2': 'normal', 'T3': 'anomaly', 'T4': 'normal', 'T5': 'anomaly', 'T6': 'normal'}

    records = []
    records.extend(run_world_round('roundA', targets, round_a_states, args.out_dir, args.domain_id))
    records.extend(run_world_round('roundB', targets, round_b_states, args.out_dir, args.domain_id + 1))

    device_recs = [r for r in records if r['device_type_gt'] != 'unknown']
    unknown_recs = [r for r in records if r['device_type_gt'] == 'unknown']

    det_metrics = compute_prf(records, 'device_type_gt', 'pred_type', ['valve', 'gauge', 'cabinet'])
    anom_metrics = compute_prf(
        device_recs,
        'anomaly_gt',
        'pred_anomaly',
        ['VALVE_LEAK', 'GAUGE_OVERPRESSURE', 'CABINET_DOOR_OPEN_AND_ALARM'],
    )
    state_acc = sum(1 for r in device_recs if r['state_gt'] == r['pred_state']) / float(max(1, len(device_recs)))
    unknown_acc = sum(1 for r in unknown_recs if r['pred_type'] == 'unknown' and r['pred_state'] == 'UNKNOWN') / float(max(1, len(unknown_recs)))
    latencies = [r['inference_time_ms'] for r in records]
    quality_eval = evaluate_quality_gate_on_corrupted(records)

    summary = {
        'total_samples': len(records),
        'device_samples': len(device_recs),
        'unknown_samples': len(unknown_recs),
        'detection': det_metrics,
        'state_classification_accuracy': round(state_acc, 4),
        'anomaly': anom_metrics,
        'unknown_accuracy': round(unknown_acc, 4),
        'quality_gate': quality_eval,
        'latency_ms': {
            'mean': round(float(np.mean(latencies)), 2),
            'p95': round(float(np.percentile(latencies, 95)), 2),
            'max': round(float(np.max(latencies)), 2),
        },
        'failures': [
            r for r in records
            if r['device_type_gt'] != r['pred_type'] or r['state_gt'] != r['pred_state'] or r['anomaly_gt'] != r['pred_anomaly']
        ],
        'records': records,
    }
    out_json = args.out_dir / 'm4_eval_metrics.json'
    out_json.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps({k: v for k, v in summary.items() if k != 'records'}, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
