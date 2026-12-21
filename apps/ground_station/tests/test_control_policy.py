import unittest

from apps.ground_station.gateway.control_policy import ControlPolicy, ControlRejection


class ControlPolicyTest(unittest.TestCase):
    def test_observe_only_rejects_motion(self):
        with self.assertRaises(ControlRejection):
            ControlPolicy(mode="OBSERVE_ONLY").validate_command("HOVER", status=None)

    def test_kinematic_accepts_safe_command_with_fresh_status(self):
        policy = ControlPolicy(mode="KINEMATIC", status_timeout_s=2.0)
        result = policy.validate_command("HOVER", status={"online": True, "age_s": 0.2})
        self.assertEqual(result.command, "HOVER")

    def test_rejects_stale_status_and_duplicate_revision(self):
        policy = ControlPolicy(mode="KINEMATIC", status_timeout_s=2.0)
        with self.assertRaises(ControlRejection):
            policy.validate_command("LAND", status={"online": True, "age_s": 3.0})
        policy.accept_revision(4)
        with self.assertRaises(ControlRejection):
            policy.validate_path({"path_revision": 4, "waypoints": []})


if __name__ == "__main__":
    unittest.main()
