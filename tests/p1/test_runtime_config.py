"""Pure unit tests for runtime profile schema validation and Underlay root resolution."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys
import unittest
from unittest import mock

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import skysentinel_runtime as rt  # noqa: E402


def _base_profile(name: str = "test_zone") -> dict:
    return {
        "profile": name,
        "scene": "industrial_zone_a",
        "scene_version": "v1",
        "mode": "KINEMATIC",
        "motion_backend": "KINEMATIC",
        "ros_domain_id": 205,
        "gcs_port": 8770,
        "gazebo_master_uri": "http://127.0.0.1:11605",
        "map_frame": "world",
        "expected_frame": "world",
        "spawn_world": [4.0, 14.0, 1.505],
        "navigation_config": "drone_ws/src/sky_sentinel_navigation/config/navigation_default.yaml",
        "archive_dir": "apps/logs/gcs3_archive",
        "evidence_dir": "logs/runtime",
        "mission": False,
        "exploration": True,
    }


class TestRuntimeConfig(unittest.TestCase):
    def _write_temp_profile(self, tmp: Path, data: dict, name: str = "test_zone") -> None:
        cfg_dir = tmp / "config" / "runtime"
        cfg_dir.mkdir(parents=True, exist_ok=True)
        (cfg_dir / f"{name}.json").write_text(json.dumps(data), encoding="utf-8")
        nav_path = tmp / data["navigation_config"]
        nav_path.parent.mkdir(parents=True, exist_ok=True)
        nav_path.write_text("# stub\n", encoding="utf-8")

    def test_valid_real_profiles_load(self) -> None:
        for name in ("zone_a_exploration", "zone_c_inspection"):
            data = rt.read_profile(REPO_ROOT, name)
            self.assertEqual(data["profile"], name)

    def test_invalid_ros_domain_id_rejected(self) -> None:
        import tempfile

        for bad in (-1, 233, 235, True, "205", 205.5):
            with tempfile.TemporaryDirectory() as td:
                tmp = Path(td)
                data = _base_profile()
                data["ros_domain_id"] = bad
                self._write_temp_profile(tmp, data)
                with self.assertRaises(SystemExit) as ctx:
                    rt.read_profile(tmp, "test_zone")
                self.assertIn("ros_domain_id", str(ctx.exception))

    def test_invalid_gcs_port_rejected(self) -> None:
        import tempfile

        for bad in (0, -5, 65536, False, "8770", 8770.0):
            with tempfile.TemporaryDirectory() as td:
                tmp = Path(td)
                data = _base_profile()
                data["gcs_port"] = bad
                self._write_temp_profile(tmp, data)
                with self.assertRaises(SystemExit) as ctx:
                    rt.read_profile(tmp, "test_zone")
                self.assertIn("gcs_port", str(ctx.exception))

    def test_invalid_spawn_world_rejected(self) -> None:
        import tempfile

        for bad in ([1.0, 2.0], [1.0, 2.0, True], [1.0, float("nan"), 3.0], [1.0, float("inf"), 3.0], "1,2,3"):
            with tempfile.TemporaryDirectory() as td:
                tmp = Path(td)
                data = _base_profile()
                data["spawn_world"] = bad
                self._write_temp_profile(tmp, data)
                with self.assertRaises(SystemExit) as ctx:
                    rt.read_profile(tmp, "test_zone")
                self.assertIn("spawn_world", str(ctx.exception))

    def test_resolve_underlay_root_env_and_default(self) -> None:
        with mock.patch.dict("os.environ", {"SKY_SENTINEL_UNDERLAY_ROOT": "/custom/underlay"}, clear=False):
            self.assertEqual(rt.resolve_underlay_root(), Path("/custom/underlay"))
        with mock.patch.dict("os.environ", {"SKY_SENTINEL_UNDERLAY_ROOT": "  "}, clear=False):
            self.assertEqual(rt.resolve_underlay_root(), Path("/workspace/mid360-uav-sim"))
        env_without = {k: v for k, v in dict(__import__("os").environ).items() if k != "SKY_SENTINEL_UNDERLAY_ROOT"}
        with mock.patch.dict("os.environ", env_without, clear=True):
            self.assertEqual(rt.resolve_underlay_root(), Path("/workspace/mid360-uav-sim"))

    def test_px4_safety_policy_ssot_valid(self) -> None:
        canonical = REPO_ROOT / "drone_ws/src/sky_sentinel_motion/config/px4_safety_policy.json"
        data = json.loads(canonical.read_text(encoding="utf-8"))
        self.assertIsInstance(data, dict)
        if "enable_real_control" in data:
            self.assertIs(data["enable_real_control"], False)

    def test_world_anchor_ssot_consistent(self) -> None:
        expected = (4.0, 14.0, 0.055)
        tunnel = json.loads((REPO_ROOT / "config/maps/zone_c/tunnel.json").read_text(encoding="utf-8"))
        mapping = yaml.safe_load(
            (REPO_ROOT / "drone_ws/src/sky_sentinel_mapping/config/mapping_default.yaml").read_text(encoding="utf-8")
        )
        motion = yaml.safe_load(
            (REPO_ROOT / "drone_ws/src/sky_sentinel_motion/config/motion_default.yaml").read_text(encoding="utf-8")
        )
        mode_a = yaml.safe_load(
            (REPO_ROOT / "drone_ws/src/sky_sentinel_exploration/config/mode_a_tunnel.yaml").read_text(encoding="utf-8")
        )
        self.assertEqual(tuple(float(v) for v in tunnel["world_from_map_xyz"]), expected)
        self.assertEqual(
            tuple(float(v) for v in mapping["sky_sentinel_map_snapshot"]["ros__parameters"]["world_from_map_xyz"]),
            expected,
        )
        kin = motion["sky_sentinel_kinematic_driver"]["ros__parameters"]
        self.assertEqual((float(kin["origin_x"]), float(kin["origin_y"]), float(kin["origin_z"])), expected)
        anchor = mode_a["mode_a_adaptation"]["world_anchor"]
        self.assertEqual((float(anchor["origin_x"]), float(anchor["origin_y"]), float(anchor["origin_z"])), expected)

    def test_lidar_z_offsets_ssot_consistent(self) -> None:
        extrinsics = yaml.safe_load(
            (REPO_ROOT / "drone_ws/src/sky_sentinel_description/config/sensor_extrinsics.yaml").read_text(
                encoding="utf-8"
            )
        )
        mode_a = yaml.safe_load(
            (REPO_ROOT / "drone_ws/src/sky_sentinel_exploration/config/mode_a_tunnel.yaml").read_text(encoding="utf-8")
        )
        mid360 = extrinsics["frames"]["mid360_link"]
        adapt = mode_a["mode_a_adaptation"]
        self.assertEqual(float(mid360["lidar_to_imu_z_offset_m"]), 0.14)
        self.assertEqual(float(mid360["lidar_to_base_z_offset_m"]), 0.16)
        self.assertEqual(float(adapt["lidar_to_imu_z_offset_m"]), float(mid360["lidar_to_imu_z_offset_m"]))
        self.assertEqual(float(adapt["lidar_to_base_z_offset_m"]), float(mid360["lidar_to_base_z_offset_m"]))

    def test_gcs2_kinematic_start_rejects_missing_map_before_spawn(self) -> None:
        import subprocess
        import sys

        res = subprocess.run(
            [
                sys.executable,
                str(REPO_ROOT / "scripts/gcs2_kinematic_start.py"),
                "--mission",
                "--map",
                "/tmp/skysentinel_does_not_exist.bt",
            ],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        self.assertNotEqual(res.returncode, 0)
        self.assertIn("--map must be an existing file", res.stderr + res.stdout)

    def test_apply_env_profile_overrides(self) -> None:
        base = _base_profile("zone_a_exploration")
        with mock.patch.dict(
            "os.environ",
            {
                "SKY_SENTINEL_ROS_DOMAIN_ID": "219",
                "SKY_SENTINEL_GAZEBO_MASTER_URI": "http://127.0.0.1:11649",
                "SKY_SENTINEL_ARCHIVE_DIR": "/tmp/archive",
                "SKY_SENTINEL_EVIDENCE_DIR": "/tmp/evidence",
            },
            clear=False,
        ):
            overridden = rt.apply_env_profile_overrides(base)
        self.assertEqual(overridden["ros_domain_id"], 219)
        self.assertEqual(overridden["gazebo_master_uri"], "http://127.0.0.1:11649")
        self.assertEqual(overridden["archive_dir"], "/tmp/archive")
        self.assertEqual(overridden["evidence_dir"], "/tmp/evidence")
        # Original dict must remain unchanged.
        self.assertEqual(base["ros_domain_id"], 205)
        self.assertEqual(base["gazebo_master_uri"], "http://127.0.0.1:11605")


if __name__ == "__main__":
    unittest.main()
