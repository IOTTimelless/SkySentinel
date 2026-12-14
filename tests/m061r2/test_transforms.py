from pathlib import Path
import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'm061r2'))

from transforms import (
    OneShotWorldAnchorGuard,
    assert_same_reference_point,
    compose_se3,
    enu_flu_to_ned_frd_quat,
    enu_to_ned_pos,
    flu_to_frd_vec,
    frd_to_flu_vec,
    invert_se3,
    ned_frd_to_enu_flu_quat,
    ned_to_enu_pos,
    transform_point,
)


class TransformTests(unittest.TestCase):
    def test_enu_ned_position_roundtrip(self):
        p_enu = np.array([4.0, 14.0, 1.5])
        p_ned = enu_to_ned_pos(p_enu)
        np.testing.assert_allclose(p_ned, [14.0, 4.0, -1.5], atol=1e-12)
        np.testing.assert_allclose(ned_to_enu_pos(p_ned), p_enu, atol=1e-12)

    def test_flu_frd_vector_roundtrip(self):
        v_flu = np.array([1.2, -0.5, 0.3])
        v_frd = flu_to_frd_vec(v_flu)
        np.testing.assert_allclose(v_frd, [1.2, 0.5, -0.3], atol=1e-12)
        np.testing.assert_allclose(frd_to_flu_vec(v_frd), v_flu, atol=1e-12)

    def test_enu_flu_to_ned_frd_quaternion_roundtrip(self):
        for euler in ([0.0, 0.0, 0.0], [0.15, -0.25, 1.2], [-0.4, 0.3, -2.1]):
            q_enu = Rotation.from_euler('xyz', euler).as_quat()
            q_ned_wxyz = enu_flu_to_ned_frd_quat(q_enu)
            q_back = ned_frd_to_enu_flu_quat(q_ned_wxyz)
            # q and -q represent the same rotation
            dot = abs(float(np.dot(q_enu, q_back)))
            self.assertAlmostEqual(dot, 1.0, places=9)

    def test_quaternion_rotation_and_translation(self):
        # 90 deg yaw around +Z maps [1, 0, 0.14] -> [0, 1, 0.14]; plus translation [4, 14, 0.055]
        q_yaw90 = Rotation.from_euler('xyz', [0.0, 0.0, np.pi / 2.0]).as_quat()
        out = transform_point([4.0, 14.0, 0.055], q_yaw90, [1.0, 0.0, 0.14])
        np.testing.assert_allclose(out, [4.0, 15.0, 0.195], atol=1e-12)

        # SE(3) compose & inverse round-trip
        t_ab = np.array([4.0, 14.0, 0.075])
        q_ab = Rotation.from_euler('xyz', [0.1, -0.2, 0.7]).as_quat()
        t_bc = np.array([0.0, 0.0, 0.14])
        q_bc = Rotation.from_euler('xyz', [0.0, 0.3, -0.4]).as_quat()
        t_ac, q_ac = compose_se3(t_ab, q_ab, t_bc, q_bc)
        t_ca, q_ca = invert_se3(t_ac, q_ac)
        t_id, q_id = compose_se3(t_ac, q_ac, t_ca, q_ca)
        np.testing.assert_allclose(t_id, [0.0, 0.0, 0.0], atol=1e-12)
        self.assertAlmostEqual(abs(float(np.dot(q_id, [0.0, 0.0, 0.0, 1.0]))), 1.0, places=12)

    def test_reference_point_mismatch_detection(self):
        # Valid same reference points
        assert_same_reference_point('iris_mid360::ros_imu_link', 'body')
        assert_same_reference_point('iris_mid360', 'base_link')
        assert_same_reference_point('iris_mid360::mid360_link', 'mid360_s1_sensor')

        # Mismatched reference points must raise ValueError
        for gt_ref, est_ref in (
            ('iris_mid360', 'body'),
            ('iris_mid360::ros_imu_link', 'mid360_s1_sensor'),
            ('base_link', 'ros_imu_link'),
            ('iris_mid360::mid360_link', 'body'),
        ):
            with self.assertRaises(ValueError):
                assert_same_reference_point(gt_ref, est_ref)

    def test_prohibit_dynamic_ground_truth_correction_of_lio(self):
        guard = OneShotWorldAnchorGuard()
        with self.assertRaises(RuntimeError):
            guard.transform_lio_to_world([0.0, 0.0, 0.0])

        guard.set_initial_anchor([4.0, 14.0, 0.075], [0.0, 0.0, 0.0, 1.0])
        self.assertTrue(guard.is_locked)
        p = guard.transform_lio_to_world([0.01, -0.02, -0.005])
        np.testing.assert_allclose(p, [4.01, 13.98, 0.070], atol=1e-12)

        # Attempting any second/dynamic GT anchor update MUST raise RuntimeError
        with self.assertRaisesRegex(RuntimeError, 'dynamic Ground Truth correction prohibited'):
            guard.set_initial_anchor([4.0, 14.0, 0.18], [0.0, 0.0, 0.0, 1.0])


if __name__ == '__main__':
    unittest.main()
