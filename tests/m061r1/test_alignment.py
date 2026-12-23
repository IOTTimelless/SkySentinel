import unittest
import numpy as np

from sky_sentinel_mapping.core.time_align import align_by_sim_timestamp


class AlignmentTests(unittest.TestCase):
    def test_timestamp_interpolation(self):
        # Use nanosecond timestamps (matching align_by_sim_timestamp contract)
        res = align_by_sim_timestamp(
            est_times_ns=np.array([2_000_000_000], dtype=np.int64),
            est_values=np.array([0.0]),
            gt_times_ns=np.array([1_000_000_000, 3_000_000_000], dtype=np.int64),
            gt_values=np.array([0.0, 8.0]),
            max_gap_s=5.0,
        )
        self.assertEqual(res.interpolated_matches, 1)
        self.assertAlmostEqual(float(res.matched_gt[0]), 4.0)

    def test_no_extrapolation(self):
        res = align_by_sim_timestamp(
            est_times_ns=np.array([6_000_000_000], dtype=np.int64),
            est_values=np.array([0.0]),
            gt_times_ns=np.array([1_000_000_000, 5_000_000_000], dtype=np.int64),
            gt_values=np.array([0.0, 8.0]),
            max_gap_s=5.0,
        )
        self.assertEqual(len(res.matched_times_ns), 0)
        self.assertEqual(res.dropped["out_of_range"], 1)

    def test_duplicate_timestamps_rejected(self):
        with self.assertRaisesRegex(ValueError, "duplicates"):
            align_by_sim_timestamp(
                est_times_ns=np.array([1_000_000_000], dtype=np.int64),
                est_values=np.array([0.0]),
                gt_times_ns=np.array([1_000_000_000, 1_000_000_000], dtype=np.int64),
                gt_values=np.array([0.0, 2.0]),
            )


if __name__ == "__main__":
    unittest.main()
