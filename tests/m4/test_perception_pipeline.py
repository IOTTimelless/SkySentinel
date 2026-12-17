"""Unit and GT-isolation tests for sky_sentinel_perception."""
import math
from pathlib import Path
import re

import cv2
import numpy as np

from sky_sentinel_perception import PerceptionConfig, PerceptionPipeline

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / 'drone_ws/src/sky_sentinel_perception/sky_sentinel_perception'
DEV_IMAGES = ROOT / 'docs/development/images'


def test_gt_strict_isolation_in_perception_source():
    """Verify no perception runtime module reads Ground Truth topics or YAML files."""
    forbidden = [
        '/sky_sentinel/gt',
        'anomaly_ground_truth',
        'inspection_targets.yaml',
        'sys.path.insert',
    ]
    for py_file in PKG.glob('*.py'):
        text = py_file.read_text(encoding='utf-8')
        for token in forbidden:
            assert token not in text, f'Forbidden GT/path reference {token!r} found in {py_file.name}'


def test_image_quality_rejects_blur_dark_overexposed_small_and_occluded():
    pipe = PerceptionPipeline(PerceptionConfig())
    # Too small
    res_small = pipe.process(np.full((100, 100, 3), 80, dtype=np.uint8))
    assert res_small.detection_status == 'IMAGE_QUALITY_LOW'
    assert res_small.diagnostic_status == 'IMAGE_QUALITY_LOW'
    assert not res_small.quality.acceptable

    # Too dark / occluded
    res_dark = pipe.process(np.full((720, 1280, 3), 5, dtype=np.uint8))
    assert res_dark.detection_status == 'IMAGE_QUALITY_LOW'
    assert 'too_dark' in res_dark.quality.reason

    # Overexposed
    res_bright = pipe.process(np.full((720, 1280, 3), 250, dtype=np.uint8))
    assert res_bright.detection_status == 'IMAGE_QUALITY_LOW'
    assert 'too_bright' in res_bright.quality.reason or 'overexposed' in res_bright.quality.reason

    # Blurry (heavy Gaussian blur on synthetic textured scene)
    rng = np.random.default_rng(7)
    noisy = rng.integers(40, 120, size=(720, 1280, 3), dtype=np.uint8)
    blurry = cv2.GaussianBlur(noisy, (51, 51), 15.0)
    res_blur = pipe.process(blurry)
    assert res_blur.detection_status == 'IMAGE_QUALITY_LOW'
    assert 'blurry' in res_blur.quality.reason


def test_unknown_scene_returns_unknown_never_normal():
    """A sharp industrial wall without any supported device must return UNKNOWN, never NORMAL."""
    rng = np.random.default_rng(42)
    wall = np.full((720, 1280, 3), 55, dtype=np.uint8)
    # Add realistic metallic grid texture so quality gate passes
    for x in range(0, 1280, 40):
        cv2.line(wall, (x, 0), (x, 720), (85, 92, 96), 2)
    for y in range(0, 720, 40):
        cv2.line(wall, (0, y), (1280, y), (75, 82, 86), 2)
    wall = np.clip(wall.astype(np.int16) + rng.integers(-6, 7, size=wall.shape), 0, 255).astype(np.uint8)

    pipe = PerceptionPipeline(PerceptionConfig())
    out = pipe.process(wall, device_id='T1')  # Even with misleading device_id='T1'
    assert out.quality.acceptable
    assert out.detection_status == 'NOT_DETECTED'
    assert out.device_type == 'unknown'
    assert out.device_state == 'UNKNOWN'
    assert out.diagnostic_status == 'UNKNOWN'


def test_device_id_never_influences_inference():
    """Passing different device_id tags on the exact same image must yield identical inference."""
    sample = DEV_IMAGES / 'm03-T3-anomaly.jpg'
    assert sample.is_file()
    img = cv2.imread(str(sample))
    pipe = PerceptionPipeline(PerceptionConfig())
    out_a = pipe.process(img, device_id='T1')
    out_b = pipe.process(img, device_id='T6')
    out_c = pipe.process(img, device_id='')
    assert out_a.device_type == out_b.device_type == out_c.device_type == 'gauge'
    assert out_a.device_state == out_b.device_state == out_c.device_state == 'ABNORMAL'
    assert out_a.anomaly_type == out_b.anomaly_type == out_c.anomaly_type == 'GAUGE_OVERPRESSURE'
    assert abs(out_a.estimated_reading - out_b.estimated_reading) < 1e-6


def test_reference_gazebo_renders_t1_to_t6():
    """Sanity check against the 12 historical M0.3 Gazebo renders (normal & anomaly)."""
    pipe = PerceptionPipeline(PerceptionConfig())
    expected = {
        'm03-T1-normal.jpg': ('valve', 'NORMAL', 'NONE'),
        'm03-T1-anomaly.jpg': ('valve', 'ABNORMAL', 'VALVE_LEAK'),
        'm03-T2-normal.jpg': ('valve', 'NORMAL', 'NONE'),
        'm03-T2-anomaly.jpg': ('valve', 'ABNORMAL', 'VALVE_LEAK'),
        'm03-T3-normal.jpg': ('gauge', 'NORMAL', 'NONE'),
        'm03-T3-anomaly.jpg': ('gauge', 'ABNORMAL', 'GAUGE_OVERPRESSURE'),
        'm03-T4-normal.jpg': ('gauge', 'NORMAL', 'NONE'),
        'm03-T4-anomaly.jpg': ('gauge', 'ABNORMAL', 'GAUGE_OVERPRESSURE'),
        'm03-T5-normal.jpg': ('cabinet', 'NORMAL', 'NONE'),
        'm03-T5-anomaly.jpg': ('cabinet', 'ABNORMAL', 'CABINET_DOOR_OPEN_AND_ALARM'),
        'm03-T6-normal.jpg': ('cabinet', 'NORMAL', 'NONE'),
        'm03-T6-anomaly.jpg': ('cabinet', 'ABNORMAL', 'CABINET_DOOR_OPEN_AND_ALARM'),
    }
    for fname, (exp_type, exp_state, exp_anom) in expected.items():
        img = cv2.imread(str(DEV_IMAGES / fname))
        out = pipe.process(img)
        assert out.quality.acceptable, f'{fname}: quality rejected ({out.quality.reason})'
        assert out.device_type == exp_type, f'{fname}: got type {out.device_type}, expected {exp_type}'
        assert out.device_state == exp_state, f'{fname}: got state {out.device_state}, expected {exp_state} ({out.diagnostic_message})'
        assert out.anomaly_type == exp_anom, f'{fname}: got anom {out.anomaly_type}, expected {exp_anom}'
        if exp_type == 'gauge':
            assert not math.isnan(out.estimated_reading)
