import unittest

from apps.ground_station.gateway.control_policy import ControlPolicy, ControlRejection


class ControlPolicyTest(unittest.TestCase):
    def test_observe_only_and_kinematic_reject_motion(self):
        with self.assertRaises(ControlRejection):
            ControlPolicy(mode="OBSERVE_ONLY").validate_command("HOVER", status=None)
        with self.assertRaises(ControlRejection):
            ControlPolicy(mode="KINEMATIC").validate_command("HOVER", status={"online": True, "age_s": 0.2})

    def test_sitl_control_accepts_safe_command_with_fresh_status(self):
        policy = ControlPolicy(mode="SITL_CONTROL", status_timeout_s=2.0)
        result = policy.validate_command("HOVER", status={"online": True, "age_s": 0.2})
        self.assertEqual(result.command, "HOVER")

    def test_rejects_stale_status_and_duplicate_revision(self):
        policy = ControlPolicy(mode="SITL_CONTROL", status_timeout_s=2.0)
        with self.assertRaises(ControlRejection):
            policy.validate_command("LAND", status={"online": True, "age_s": 3.0})
        policy.accept_revision(4)
        with self.assertRaises(ControlRejection):
            policy.validate_path({"path_revision": 4, "waypoints": []})

    def test_accepts_dense_multi_leg_path_and_reports_count_over_limit(self):
        policy = ControlPolicy(mode="SITL_CONTROL", status_timeout_s=2.0)
        dense = [{"x": float(i) * 0.1, "y": 0.0, "z": 2.0} for i in range(120)]
        self.assertEqual(policy.validate_path({"path_revision": 1, "waypoints": dense}), 1)
        too_many = [{"x": float(i) * 0.1, "y": 0.0, "z": 2.0} for i in range(policy.MAX_WAYPOINTS + 1)]
        with self.assertRaises(ControlRejection) as ctx:
            policy.validate_path({"path_revision": 2, "waypoints": too_many})
        self.assertIn(str(policy.MAX_WAYPOINTS + 1), str(ctx.exception))
        self.assertIn(str(policy.MAX_WAYPOINTS), str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
