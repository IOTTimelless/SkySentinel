"""Automated unit and integration-contract tests for SkySentinel M1 Mode A reuse."""
from __future__ import annotations

from pathlib import Path
import subprocess
import sys
import unittest

PROJECT = Path(__file__).resolve().parents[2]

PKG_SRC = PROJECT / "drone_ws/src/sky_sentinel_exploration"
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from sky_sentinel_exploration.core.control_isolation import (  # noqa: E402
    FORBIDDEN_PX4_CONTROL_TOPICS,
    audit_control_isolation,
)
from sky_sentinel_exploration.core.termination_policy import (  # noqa: E402
    ExplorationHistory,
    TerminationConfig,
    TerminationEvaluator,
    TerminationReason,
    TrajectoryRecord,
)
from sky_sentinel_exploration.core.tunnel_zones import (  # noqa: E402
    ExplorationCoverageTracker,
    WorldAnchor,
    classify_tunnel_zones,
    primary_tunnel_zone,
)


class TestM1TunnelZonesAndCoverage(unittest.TestCase):
    def test_world_anchor_roundtrip(self) -> None:
        anchor = WorldAnchor(origin_x=4.0, origin_y=14.0, origin_z=0.055, yaw_rad=0.25)
        cam_pt = (6.5, -2.3, 1.45)
        world_pt = anchor.camera_init_to_world(*cam_pt)
        recovered = anchor.world_to_camera_init(*world_pt)
        for a, b in zip(cam_pt, recovered):
            self.assertAlmostEqual(a, b, places=9)

    def test_tunnel_zone_classification(self) -> None:
        self.assertEqual(primary_tunnel_zone(4.0, 14.0), "A")
        self.assertEqual(primary_tunnel_zone(12.0, 14.0), "B")
        self.assertEqual(primary_tunnel_zone(14.0, 22.0), "C")
        self.assertEqual(primary_tunnel_zone(12.0, 6.0), "D")
        self.assertEqual(primary_tunnel_zone(28.0, 6.0), "E")
        self.assertEqual(primary_tunnel_zone(20.0, 14.0), "B")  # B & F overlap
        self.assertIn("F", classify_tunnel_zones(20.0, 14.0))
        self.assertEqual(primary_tunnel_zone(30.0, 22.0), "G")
        self.assertEqual(primary_tunnel_zone(30.0, 14.0), "H")
        self.assertEqual(primary_tunnel_zone(-5.0, 14.0), "OUTSIDE")

    def test_coverage_and_efficiency_metrics(self) -> None:
        tracker = ExplorationCoverageTracker(
            cell_size_m=0.5,
            voxel_size_m=0.25,
            box_min_world=(1.0, 10.0, 0.2),
            box_max_world=(21.0, 18.0, 3.5),
        )
        tracker.update_robot_pose(4.0, 14.0, 1.5)
        tracker.update_robot_pose(9.0, 14.0, 1.5)
        tracker.update_observed_points(
            [(10.0, 14.0, 1.5), (10.0, 15.0, 1.5), (10.0, 13.0, 1.5)],
            robot_world=(9.0, 14.0, 1.5),
        )
        summary = tracker.summary(elapsed_s=10.0)
        self.assertGreater(summary["covered_area_m2"], 0.0)
        self.assertGreater(summary["coverage_ratio"], 0.0)
        self.assertAlmostEqual(summary["path_length_m"], 5.0, places=3)
        self.assertGreater(summary["efficiency_m2_per_s"], 0.0)
        self.assertGreater(summary["efficiency_m2_per_m"], 0.0)
        self.assertIn("A", summary["visited_zones"])
        self.assertIn("B", summary["visited_zones"])


class TestM1TerminationAndHistory(unittest.TestCase):
    def test_no_frontier_idle_terminates(self) -> None:
        ev = TerminationEvaluator(
            TerminationConfig(
                max_duration_s=120.0,
                no_frontier_idle_s=10.0,
                planning_stall_s=30.0,
                min_exploration_s_before_idle_stop=5.0,
            )
        )
        ev.start(0.0)
        ev.notify_frontiers(4)
        ev.notify_trajectory(2.0)
        done, reason, _ = ev.evaluate(now_s=6.0, coverage_ratio=0.2)
        self.assertFalse(done)
        self.assertEqual(reason, TerminationReason.NONE)

        ev.notify_frontiers(0)
        done, reason, _ = ev.evaluate(now_s=13.0, coverage_ratio=0.4)
        self.assertTrue(done)
        self.assertEqual(reason, TerminationReason.NO_FRONTIER_IDLE)

    def test_zero_displacement_trajectories_trigger_planning_stall(self) -> None:
        ev = TerminationEvaluator(
            TerminationConfig(
                max_duration_s=0.0,
                no_frontier_idle_s=18.0,
                planning_stall_s=30.0,
                min_exploration_s_before_idle_stop=10.0,
                min_trajectory_displacement_m=0.05,
            )
        )
        ev.start(0.0)
        ev.notify_frontiers(6)
        ev.notify_trajectory(5.0, displacement_m=0.8)
        for t in (10.0, 20.0, 30.0, 34.0):
            ev.notify_trajectory(t, displacement_m=0.0)
        done, reason, _ = ev.evaluate(now_s=34.0, coverage_ratio=0.31)
        self.assertFalse(done)
        self.assertEqual(reason, TerminationReason.NONE)

        ev.notify_trajectory(35.5, displacement_m=0.02)
        done, reason, _ = ev.evaluate(now_s=35.5, coverage_ratio=0.31)
        self.assertTrue(done)
        self.assertEqual(reason, TerminationReason.PLANNING_STALL)

    def test_coverage_target_terminates(self) -> None:
        ev = TerminationEvaluator(TerminationConfig(coverage_target_ratio=0.75))
        ev.start(0.0)
        done, reason, _ = ev.evaluate(now_s=20.0, coverage_ratio=0.76)
        self.assertTrue(done)
        self.assertEqual(reason, TerminationReason.COVERAGE_TARGET_REACHED)

    def test_safety_violation_terminates_immediately(self) -> None:
        ev = TerminationEvaluator()
        ev.start(0.0)
        done, reason, detail = ev.evaluate(
            now_s=1.0,
            coverage_ratio=0.05,
            safety_ok=False,
            safety_detail="PX4 control publisher detected",
        )
        self.assertTrue(done)
        self.assertEqual(reason, TerminationReason.SAFETY_VIOLATION)
        self.assertIn("PX4", detail)

    def test_history_tracks_multi_zone_trajectories(self) -> None:
        hist = ExplorationHistory()
        hist.record_zone(0.0, "A", (4.0, 14.0, 1.5))
        hist.record_zone(5.0, "B", (10.0, 14.0, 1.5))
        hist.record_trajectory(
            TrajectoryRecord(
                traj_id=1,
                timestamp_s=2.0,
                start_cam=(0.0, 0.0, 1.45),
                end_cam=(5.0, 0.0, 1.45),
                start_world=(4.0, 14.0, 1.5),
                end_world=(9.0, 14.0, 1.5),
                start_zone="A",
                end_zone="B",
                num_ctrl_pts=12,
                displacement_m=5.0,
            )
        )
        d = hist.to_dict()
        self.assertEqual(d["trajectory_count"], 1)
        self.assertEqual(d["unique_target_zones"], ["B"])
        self.assertEqual(len(d["zone_transitions"]), 2)


class TestM1ControlIsolationAndReuseContract(unittest.TestCase):
    def test_isolation_passes_when_no_px4_or_mode_b_nodes(self) -> None:
        res = audit_control_isolation(
            enable_real_control=False,
            px4_topic_pub_counts={t: 0 for t in FORBIDDEN_PX4_CONTROL_TOPICS},
            active_node_names=["exploration_node", "traj_server", "mode_a_exploration_supervisor"],
        )
        self.assertTrue(res.ok)

    def test_isolation_blocks_px4_publishers_and_mode_b_conflict(self) -> None:
        res = audit_control_isolation(
            enable_real_control=False,
            px4_topic_pub_counts={"/fmu/in/trajectory_setpoint": 1},
            active_node_names=["exploration_node", "layered_path_offboard"],
        )
        self.assertFalse(res.ok)
        self.assertIn("layered_path_offboard", res.conflicting_nodes)

    def test_isolation_blocks_enable_real_control_true(self) -> None:
        res = audit_control_isolation(
            enable_real_control=True,
            px4_topic_pub_counts={},
            active_node_names=[],
        )
        self.assertFalse(res.ok)

    def test_launch_reuses_underlay_fuel_without_px4_control(self) -> None:
        launch_text = (PKG_SRC / "launch/mode_a_exploration.launch.py").read_text()
        self.assertIn('package="exploration_manager"', launch_text)
        self.assertIn('executable="exploration_node"', launch_text)
        self.assertIn('package="plan_manage"', launch_text)
        self.assertIn('executable="traj_server"', launch_text)
        self.assertIn('package="waypoint_generator"', launch_text)
        self.assertIn('package="my_mission"', launch_text)
        self.assertIn('executable="fuel_input_bridge"', launch_text)
        self.assertNotIn("fuel_pos_cmd_to_px4", launch_text)
        self.assertNotIn("mode_a_offboard_mission", launch_text)
        self.assertIn('"enable_real_control": False', launch_text)

    def test_launcher_blocks_sitl_control_mode(self) -> None:
        res = subprocess.run(
            [sys.executable, str(PROJECT / "scripts/m1_mode_a_start.py"), "--mode", "sitl_control"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 4)
        self.assertIn("BLOCKED", res.stderr)


if __name__ == "__main__":
    unittest.main()
