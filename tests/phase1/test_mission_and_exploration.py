"""Unit tests for sky_sentinel_mission lifecycle and sky_sentinel_exploration config loading."""
import unittest

from sky_sentinel_mission.core.lifecycle import MissionLifecycle, MissionPhase


class MissionAndExplorationTest(unittest.TestCase):
    def test_full_mission_lifecycle_happy_path(self):
        targets = [
            {"id": "A1", "xyz": [0.0, 0.0, 2.0], "yaw": 0.0, "type": "station"},
            {"id": "A2", "xyz": [2.1, 0.0, 2.0], "yaw": 0.0, "type": "inspection"},
        ]
        lc = MissionLifecycle(targets=targets, timeout_s=120.0)
        self.assertEqual(lc.phase, MissionPhase.IDLE)

        lc.start_exploration(sim_time_s=1.0)
        self.assertEqual(lc.phase, MissionPhase.EXPLORING)

        lc.begin_map_handover("COVERAGE_TARGET_REACHED", sim_time_s=20.0)
        self.assertEqual(lc.phase, MissionPhase.MAP_HANDOVER)

        with self.assertRaises(ValueError):
            lc.start_navigation("", sim_time_s=21.0)

        lc.start_navigation("sha256deadbeef:1234", sim_time_s=21.0)
        self.assertEqual(lc.phase, MissionPhase.NAVIGATING)

        for i in range(2):
            lc.activate_target(i)
            lc.mark_target_arrived(i)

        lc.complete(sim_time_s=45.0)
        self.assertEqual(lc.phase, MissionPhase.COMPLETED)
        self.assertTrue(lc.is_terminal)
        self.assertEqual(lc.summary()["targets_arrived"], 2)

        # Terminal state cannot transition further
        with self.assertRaises(ValueError):
            lc.start_exploration(sim_time_s=50.0)

    def test_mission_cancel_and_timeout(self):
        lc = MissionLifecycle(targets=[{"id": "A1", "xyz": [0, 0, 2], "yaw": 0}], timeout_s=10.0)
        lc.start_exploration(sim_time_s=0.0)
        lc.cancel(sim_time_s=2.0)
        self.assertEqual(lc.phase, MissionPhase.ABORTED)
        self.assertEqual(lc.targets[0].status, "ABORTED")

        lc2 = MissionLifecycle(targets=[], timeout_s=5.0)
        lc2.transition(MissionPhase.EXPLORING, "go", wall_time_s=100.0)
        self.assertFalse(lc2.check_timeout(wall_time_s=104.0))
        self.assertTrue(lc2.check_timeout(wall_time_s=106.0))
        self.assertEqual(lc2.phase, MissionPhase.ABORTED)
        self.assertEqual(lc2.abort_reason, "mission_timeout")

    def test_exploration_launch_loads_mode_a_tunnel_yaml(self):
        import importlib.util
        from pathlib import Path

        launch_file = (
            Path(__file__).resolve().parents[2]
            / "drone_ws/src/sky_sentinel_exploration/launch/mode_a_exploration.launch.py"
        )
        spec = importlib.util.spec_from_file_location("mode_a_launch", launch_file)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        cfg = mod._load_tunnel_config()
        self.assertEqual(cfg["lidar_to_imu_z_offset_m"], 0.14)
        self.assertEqual(cfg["lidar_to_base_z_offset_m"], 0.16)
        ld = mod.generate_launch_description()
        self.assertGreater(len(ld.entities), 5)


if __name__ == "__main__":
    unittest.main()
