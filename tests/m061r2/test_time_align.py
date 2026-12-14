from pathlib import Path
import sys
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'm061r2'))

from time_align import align_by_sim_timestamp, audit_timestamps


class TimeAlignmentTests(unittest.TestCase):
    def test_exact_and_interpolated_sim_timestamp_alignment_not_by_index(self):
        # GT at 50 Hz (every 20 ms), linear ramp x(t) = t_s
        gt_t = np.array([1_000_000_000 + i * 20_000_000 for i in range(50)], dtype=np.int64)
        gt_v = np.column_stack([(gt_t - 1_000_000_000) / 1e9, np.zeros(50), np.full(50, 0.075)])

        # Est at 10 Hz starting 110 ms later (offset from GT index 0!)
        # Includes both exact timestamps (1.120s) and midpoint timestamps (1.130s)
        est_t = np.array([1_120_000_000, 1_130_000_000, 1_220_000_000, 1_310_000_000], dtype=np.int64)
        est_v = np.column_stack([(est_t - 1_000_000_000) / 1e9, np.zeros(4), np.full(4, 0.075)])

        res = align_by_sim_timestamp(est_t, est_v, gt_t, gt_v)
        self.assertEqual(len(res.matched_times_ns), 4)
        self.assertEqual(res.exact_matches, 2)
        self.assertEqual(res.interpolated_matches, 2)
        np.testing.assert_allclose(res.matched_est, res.matched_gt, atol=1e-12)

    def test_out_of_order_timestamps_detected_and_rejected(self):
        gt_t = np.array([1_000_000_000, 1_020_000_000, 1_040_000_000, 1_060_000_000], dtype=np.int64)
        gt_v = np.zeros((4, 3))
        est_t = np.array([1_010_000_000, 1_050_000_000, 1_030_000_000], dtype=np.int64)
        est_v = np.zeros((3, 3))

        audit = audit_timestamps(est_t)
        self.assertEqual(audit.out_of_order_count, 1)
        with self.assertRaisesRegex(ValueError, 'backward/out-of-order'):
            align_by_sim_timestamp(est_t, est_v, gt_t, gt_v, reject_non_monotonic=True)

    def test_timestamp_reversal_detected_and_rejected(self):
        gt_t = np.array([1_000_000_000, 1_020_000_000, 990_000_000], dtype=np.int64)
        gt_v = np.zeros((3, 3))
        est_t = np.array([1_010_000_000], dtype=np.int64)
        est_v = np.zeros((1, 3))

        audit = audit_timestamps(gt_t)
        self.assertEqual(audit.non_monotonic_count, 1)
        with self.assertRaisesRegex(ValueError, 'Ground Truth timestamps contain backward'):
            align_by_sim_timestamp(est_t, est_v, gt_t, gt_v)

    def test_missing_data_gap_and_out_of_range_dropped(self):
        # GT at 20 ms intervals with a 500 ms dropout between 1.04s and 1.54s
        gt_t = np.array(
            [1_000_000_000, 1_020_000_000, 1_040_000_000, 1_540_000_000, 1_560_000_000, 1_580_000_000],
            dtype=np.int64,
        )
        gt_v = np.zeros((6, 3))
        # Est has: 1 before range, 1 good, 1 inside 500ms dropout, 1 good, 1 after range
        est_t = np.array(
            [950_000_000, 1_020_000_000, 1_300_000_000, 1_560_000_000, 1_700_000_000],
            dtype=np.int64,
        )
        est_v = np.zeros((5, 3))

        res = align_by_sim_timestamp(est_t, est_v, gt_t, gt_v)
        self.assertEqual(len(res.matched_times_ns), 2)
        self.assertEqual(res.dropped['out_of_range'], 2)
        self.assertEqual(res.dropped['gap_exceeded'], 1)


if __name__ == '__main__':
    unittest.main()
