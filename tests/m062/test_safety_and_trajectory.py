"""Automated tests for M0.6.2 SafetyGuard isolation, TrajectoryManager, and Telemetry evaluation."""
from __future__ import annotations

import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

PKG_SRC = Path(__file__).resolve().parents[2] / 'drone_ws/src/sky_sentinel_motion'
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from sky_sentinel_motion.backends.px4_sitl.preflight import evaluate_preflight
from sky_sentinel_motion.core.models import AdapterMode, REPO_ROOT
from sky_sentinel_motion.core.health_monitor import HealthMonitor
from sky_sentinel_motion.core.safety_guard import SafetyGuard
from sky_sentinel_motion.monitoring.telemetry_recorder import TelemetryRecorder
from sky_sentinel_motion.core.trajectory_manager import (
    CoordinateOriginNotCalibratedError,
    TrajectoryManager,
)

TRAJ_CFG = PKG_SRC / 'config/candidate_trajectory.json'
POLICY_CFG = REPO_ROOT / 'config/m061r2/px4_safety_policy.json'


def _healthy_snapshot():
    hm = HealthMonitor()
    hm.update_clock(10.0, 100.0)
    hm.update_lidar(10.0, 100.0, 2000)
    hm.update_imu(10.0, 100.0, (0.0, 0.0, 0.0), (0.0, 0.0, 9.81))
    hm.update_lio(10.0, 100.0, (4.0, 14.0, 0.1), (0.0, 0.0, 0.0, 1.0))
    hm.update_tf_status(True, 100.0)
    hm.update_px4_status(10.0, 100.0, nav_state=2, failsafe=False, gcs_connection_lost=False)
    hm.update_px4_local_position(
        10.0, 100.0, xy_valid=True, z_valid=True, position_ned=(0.0, 0.0, 0.0),
        dead_reckoning=False, xy_reset_counter=0, z_reset_counter=0, heading_reset_counter=0,
    )
    hm.update_control_publishers({}, 100.0)
    return hm.evaluate(100.05)


class TestSafetyAndTrajectory(unittest.TestCase):
    def test_unapproved_null_params_and_default_config_block_real_control(self):
        policy = json.loads(POLICY_CFG.read_text(encoding='utf-8'))
        self.assertIs(policy['enable_real_control'], False)
        self.assertIs(policy['auto_write_px4_parameters'], False)

        # Even with matching binary & runtime commit, null safety params MUST block control
        preflight = evaluate_preflight(
            policy,
            binary_info={
                'exists': True,
                'sha256': policy['expected_binary']['sha256'],
                'git_commit': policy['expected_binary']['git_commit'],
            },
            runtime_version={'PX4 git-hash': policy['expected_binary']['git_commit'][:10]},
            observed_params={k: 1.0 for k in policy['required_safety_parameters']},
        )
        self.assertFalse(preflight.allow_real_control)

        traj = TrajectoryManager.from_file(TRAJ_CFG)
        guard = SafetyGuard(mode=AdapterMode.SITL_CONTROL, enable_real_control=False)
        verdict = guard.evaluate(
            preflight=preflight,
            health=_healthy_snapshot(),
            trajectory_report=traj.validate(),
            operator_authorized=True,
            coordinate_origin_calibrated=True,
        )
        self.assertFalse(verdict.allow_control)
        self.assertFalse(guard.authorize_action('publish_setpoint')[0])

    def test_missing_operator_authorization_blocks_control(self):
        traj = TrajectoryManager.from_file(TRAJ_CFG)
        guard = SafetyGuard(mode=AdapterMode.MOCK, enable_real_control=False)
        verdict = guard.evaluate(
            preflight=None,
            health=_healthy_snapshot(),
            trajectory_report=traj.validate(),
            operator_authorized=False,
            coordinate_origin_calibrated=True,
            allow_offline_mock=True,
        )
        self.assertFalse(verdict.allow_control)
        self.assertIn('operator authorization not granted', verdict.blocking_reasons)

    def test_ground_truth_rejected_as_control_input(self):
        for bad in ('/sky_sentinel/gt/imu_pose', 'ground_truth_odom', 'gt_model'):
            with self.assertRaises(ValueError):
                SafetyGuard.assert_no_ground_truth_in_control_input(bad)
        # LIO / PX4 sources are allowed
        SafetyGuard.assert_no_ground_truth_in_control_input('/Odometry')
        SafetyGuard.assert_no_ground_truth_in_control_input('/fmu/out/vehicle_local_position')

    def test_trajectory_origin_required_no_identity_fallback(self):
        traj = TrajectoryManager.from_file(TRAJ_CFG)
        with self.assertRaises(CoordinateOriginNotCalibratedError):
            traj.world_enu_to_px4_local_enu((4.0, 14.0, 1.0))

        traj.set_validated_px4_origin_world_enu((4.0, 14.0, 0.055))
        loc = traj.world_enu_to_px4_local_enu((4.5, 14.0, 1.0))
        self.assertAlmostEqual(loc[0], 0.5, places=6)
        self.assertAlmostEqual(loc[1], 0.0, places=6)
        self.assertAlmostEqual(loc[2], 0.945, places=6)
        back = traj.px4_local_enu_to_world_enu(loc)
        self.assertAlmostEqual(back[0], 4.5, places=6)
        self.assertAlmostEqual(back[1], 14.0, places=6)
        self.assertAlmostEqual(back[2], 1.0, places=6)

    def test_trajectory_bounds_and_discontinuity_detection(self):
        base = json.loads(TRAJ_CFG.read_text(encoding='utf-8'))
        traj_ok = TrajectoryManager(base)
        rep_ok = traj_ok.validate()
        self.assertTrue(rep_ok.valid)
        self.assertTrue(len(rep_ok.unapproved_thresholds) > 0)

        # Out-of-bounds waypoint
        oob = copy.deepcopy(base)
        oob['waypoints'][3]['world_enu'] = [9.0, 14.0, 1.0]
        rep_oob = TrajectoryManager(oob).validate()
        self.assertFalse(rep_oob.valid)
        self.assertTrue(any('exceeds Zone-A bounds' in e for e in rep_oob.errors))

        # Discontinuous segment injection
        traj_disc = TrajectoryManager(base)
        traj_disc.segments[2].start_world_enu = (4.2, 14.0, 1.0)
        rep_disc = traj_disc.validate()
        self.assertFalse(rep_disc.valid)
        self.assertTrue(any('discontinuity' in e for e in rep_disc.errors))

    def test_telemetry_four_metrics_and_missing_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            rec = TelemetryRecorder(
                test_id='unit_test_eval',
                mode='MOCK',
                config_version='m0.6.2-candidate-v1',
                output_dir=Path(tmp),
            )
            for i in range(20):
                t_ns = (1000 + i * 20) * 1_000_000  # 50 Hz
                gt_p = (4.0, 14.0, 1.0)
                lio_p = (4.01, 13.99, 0.995)  # known bias (+0.01, -0.01, -0.005)
                px4_p = (4.02, 14.0, 1.0)
                tgt_p = (4.0, 14.0, 1.0)
                rec.record_gt_pose(t_ns, 1.0 + i * 0.02, gt_p)
                rec.record_lio_world(t_ns, 1.0 + i * 0.02, lio_p)
                rec.record_px4_local(t_ns, 1.0 + i * 0.02, (0.0, 0.0, -1.0), px4_p)
                rec.record_target_and_setpoint(t_ns, 1.0 + i * 0.02, tgt_p)

            summary = rec.evaluate()
            rec.close()
            self.assertTrue((Path(tmp) / 'unit_test_eval_telemetry.jsonl').is_file())
            self.assertTrue((Path(tmp) / 'unit_test_eval_metadata.json').is_file())

            m_lio = summary['metrics']['lio_vs_gt']
            self.assertEqual(m_lio['matched_count'], 20)
            self.assertAlmostEqual(m_lio['mean_xyz_m'][0], 0.01, places=5)
            self.assertAlmostEqual(m_lio['mean_xyz_m'][1], -0.01, places=5)
            self.assertAlmostEqual(m_lio['mean_xyz_m'][2], -0.005, places=5)
            self.assertIn('NOT independent', summary['metrics']['lio_vs_px4_consistency']['note'])


if __name__ == '__main__':
    unittest.main()
