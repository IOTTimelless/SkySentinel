"""Architecture boundary & unified backend contract tests for SkySentinel."""
from __future__ import annotations

import ast
from pathlib import Path

from sky_sentinel_motion.backends.base import (
    MotionBackendMode as BaseBackendMode,
    MotionBackendProtocol as BaseBackendProtocol,
)
from sky_sentinel_motion.core.models import AdapterMode, IsolatedSITLRuntime
from sky_sentinel_motion.core.ports import (
    MotionBackendMode,
    MotionBackendProtocol,
    MotionCommandResult,
    MotionFeedback,
)
from sky_sentinel_motion.core.safety_guard import SafetyGuard

REPO_ROOT = Path(__file__).resolve().parents[2]
SRC_ROOT = REPO_ROOT / 'drone_ws' / 'src'


def test_core_layers_have_zero_ros2_or_platform_imports():
    """All core/ subpackages must remain independent of rclpy, px4_msgs, and gazebo_msgs."""
    forbidden = {'rclpy', 'px4_msgs', 'gazebo_msgs'}
    core_dirs = sorted(SRC_ROOT.glob('sky_sentinel_*/sky_sentinel_*/core'))
    assert len(core_dirs) == 6

    for core_dir in core_dirs:
        for py_file in sorted(core_dir.rglob('*.py')):
            if '__pycache__' in py_file.parts:
                continue
            tree = ast.parse(py_file.read_text(encoding='utf-8'))
            imported = set()
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        imported.add(alias.name.split('.')[0])
                elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
                    imported.add(node.module.split('.')[0])
            overlap = imported & forbidden
            assert not overlap, f'{py_file} imports forbidden platform modules: {overlap}'


def test_perception_never_references_ground_truth():
    """Perception package must never import or reference Ground Truth topics."""
    perc_dir = SRC_ROOT / 'sky_sentinel_perception' / 'sky_sentinel_perception'
    for py_file in sorted(perc_dir.rglob('*.py')):
        if '__pycache__' in py_file.parts:
            continue
        text = py_file.read_text(encoding='utf-8')
        assert '/sky_sentinel/gt/' not in text
        assert 'sky_sentinel_gt_plugin' not in text


def test_unified_motion_backend_protocol_and_dataclasses():
    """MotionBackendProtocol and normalized feedback/result models are well-formed."""

    class _DummyBackend:
        @property
        def backend_mode(self) -> MotionBackendMode:
            return MotionBackendMode.MOCK

        def get_feedback(self) -> MotionFeedback:
            return MotionFeedback(
                backend='MOCK',
                state='IDLE',
                armed=False,
                offboard_active=False,
                landed=True,
                position_world_enu=(0.0, 0.0, 0.0),
                yaw_rad=0.0,
            )

        def execute_waypoints(self, waypoints_world_enu, *, path_version: int, target_yaw_rad=None):
            return MotionCommandResult(accepted=True, state='TRACKING', message=f'v{path_version}')

        def abort(self, reason: str) -> MotionCommandResult:
            return MotionCommandResult(accepted=True, state='ABORT', message=reason)

    backend = _DummyBackend()
    assert isinstance(backend, MotionBackendProtocol)
    fb = backend.get_feedback()
    assert fb.backend == 'MOCK'
    res = backend.execute_waypoints([(1.0, 2.0, 1.5)], path_version=3)
    assert res.accepted and res.message == 'v3'
    assert backend.abort('test').state == 'ABORT'


def test_safety_guard_enforces_isolated_sitl_runtime_abc():
    """SafetyGuard rejects fake SITL instances that do not subclass IsolatedSITLRuntime."""

    class _FakeInstance:
        def check(self) -> None:
            return None

    guard = SafetyGuard(mode=AdapterMode.SITL_CONTROL, enable_real_control=False)
    verdict = guard.evaluate(
        preflight=None,
        health=None,
        trajectory_report=None,
        operator_authorized=True,
        coordinate_origin_calibrated=True,
        sitl_instance=_FakeInstance(),
    )
    assert not verdict.allow_control
    assert 'invalid SITL isolation' in verdict.blocking_reasons
    assert not isinstance(_FakeInstance(), IsolatedSITLRuntime)


def test_ports_reexport_and_backend_contract_surface():
    """backends.base re-exports canonical core.ports and all 3 backends expose backend_mode/get_feedback."""
    assert BaseBackendMode is MotionBackendMode
    assert BaseBackendProtocol is MotionBackendProtocol

    for rel in (
        'sky_sentinel_motion/sky_sentinel_motion/backends/kinematic/driver_node.py',
        'sky_sentinel_motion/sky_sentinel_motion/backends/observe_only/observe_node.py',
        'sky_sentinel_motion/sky_sentinel_motion/backends/px4_sitl/sitl_motion_node.py',
    ):
        text = (SRC_ROOT / rel).read_text(encoding='utf-8')
        assert 'def backend_mode(' in text, f'{rel} missing backend_mode property'
        assert 'def get_feedback(' in text, f'{rel} missing get_feedback method'
        assert '/sky_sentinel/motion/status' in text, f'{rel} missing unified status publisher'
