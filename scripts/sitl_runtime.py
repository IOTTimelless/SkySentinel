#!/usr/bin/env python3
"""Owned PX4 SITL runtime for the unified SkySentinel start entry point."""
from __future__ import annotations
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]

class OwnedProcesses:
    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self.items = []

    def start(self, name: str, command: list[str], env: dict[str, str], cwd: str | None = None):
        stream = (self.log_dir / f"{name}.log").open("w", encoding="utf-8")
        proc = subprocess.Popen(command, cwd=cwd, env=env, stdout=stream,
                                stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                start_new_session=True)
        self.items.append((name, proc, stream))
        return proc

    def stop(self) -> None:
        for _name, proc, _stream in reversed(self.items):
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                except (ProcessLookupError, OSError):
                    pass
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline and any(proc.poll() is None for _n, proc, _s in self.items):
            time.sleep(0.1)
        for _name, proc, _stream in reversed(self.items):
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except (ProcessLookupError, OSError):
                    pass
        for _name, proc, stream in self.items:
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass
            stream.close()

def load_profile(name: str) -> dict:
    path = ROOT / "config" / "runtime" / f"{name}.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("profile") != name:
        raise RuntimeError(f"profile mismatch: {path}")
    return data

def wait_for_marker(path: Path, process: subprocess.Popen, timeout: float = 180.0) -> dict:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"m0_5_start exited with {process.returncode}")
        if path.is_file():
            return json.loads(path.read_text(encoding="utf-8"))
        time.sleep(0.5)
    raise RuntimeError(f"timeout waiting for PX4 marker: {path}")

def _pick_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile", required=True, choices=("zone_c_inspection", "zone_a_exploration", "aws_warehouse", "ltu_cave"))
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    profile = load_profile(args.profile)
    log_dir = Path(args.log_dir).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    spawn_path = log_dir / "sitl_spawn.json"
    # M0.5 initializes FAST-LIO with the vehicle resting on the Gazebo floor
    # before Motion takes over. Keep the profile's XY start location, while
    # using the proven initialization height instead of a mission cruise
    # altitude that the startup settle check would reject.
    spawn_xyz = profile["spawn_world"]
    spawn = dict(x=spawn_xyz[0], y=spawn_xyz[1], z=0.3)
    spawn.update(roll=0.0, pitch=0.0, yaw=0.0)
    spawn_path.write_text(json.dumps(spawn, indent=2) + "\n", encoding="utf-8")
    env = os.environ.copy()
    # PX4's Micro XRCE-DDS bridge needs the same DDS domain but cannot be
    # discovered when ROS_LOCALHOST_ONLY filters the agent's participant.
    # Phase 2 SITL uses localhost-only=0 for this reason. KINEMATIC remains
    # isolated by its own runtime profile.
    env.update({"SKY_SENTINEL_PROJECT_ROOT": str(ROOT), "M05_SPAWN_CONFIG": str(spawn_path),
                "ROS_DOMAIN_ID": str(profile["ros_domain_id"]), "ROS_LOCALHOST_ONLY": "0",
                "GAZEBO_MASTER_URI": str(profile["gazebo_master_uri"]), "PYTHONUNBUFFERED": "1"})
    models_dir = profile.get("models_dir")
    if models_dir:
        models_path = (ROOT / models_dir).resolve()
        existing_gmp = env.get("GAZEBO_MODEL_PATH", "")
        if str(models_path) not in existing_gmp.split(":"):
            env["GAZEBO_MODEL_PATH"] = f"{models_path}:{existing_gmp}" if existing_gmp else str(models_path)
        existing_grp = env.get("GAZEBO_RESOURCE_PATH", "")
        if str(models_path.parent) not in existing_grp.split(":"):
            env["GAZEBO_RESOURCE_PATH"] = f"{models_path.parent}:{existing_grp}" if existing_grp else str(models_path.parent)
    owned = OwnedProcesses(log_dir)
    stopping = False
    def stop_handler(_signum, _frame):
        nonlocal stopping
        stopping = True
        owned.stop()
    signal.signal(signal.SIGTERM, stop_handler)
    signal.signal(signal.SIGINT, stop_handler)
    try:
        m05_cmd = [sys.executable, str(ROOT / "scripts" / "m0_5_start.py"),
                   "--spawn-config", str(spawn_path), "--log-dir", str(log_dir / "px4_stack")]
        if profile.get("world_file"):
            m05_cmd.extend(["--world-file", str((ROOT / profile["world_file"]).resolve())])
        if models_dir:
            m05_cmd.extend(["--models-dir", str((ROOT / models_dir).resolve())])
        m05 = owned.start("m05_sitl", m05_cmd, env, cwd=str(ROOT))
        marker = wait_for_marker(log_dir / "px4_stack" / "sitl_ready.json", m05)
        px4_workdir = Path(marker["px4_workdir"]).resolve()
        px4_log_root = px4_workdir / "log"
        if not px4_log_root.is_dir():
            raise RuntimeError(f"PX4 Logger directory missing: {px4_log_root}")
        gcs_core_url = None
        if (ROOT / "drone_ws" / "install" / "sky_sentinel_gcs_core").is_dir():
            gcs_core_port = _pick_free_port()
            gcs_core_url = f"http://127.0.0.1:{gcs_core_port}"
            env["GCS_CORE_URL"] = gcs_core_url
            owned.start("gcs_core", ["ros2", "run", "sky_sentinel_gcs_core", "gcs_core_node", "--port", str(gcs_core_port)], env, cwd=str(ROOT))
        if args.profile == "zone_c_inspection":
            system_cmd = ["ros2", "launch", "sky_sentinel_mission", "skysentinel_full_system.launch.py",
                          "use_sim_time:=true", "motion_backend:=sitl_control", f"px4_workdir:={px4_workdir}",
                          f"mission_config:={ROOT / profile['mission_config']}", f"map_bt_path:={ROOT / profile['map']}",
                          f"output_dir:={log_dir / 'mission'}", "sitl_max_speed_mps:=0.50"]
            owned.start("sky_sentinel_sitl_stack", system_cmd, env, cwd=str(ROOT))
            owned.start("route_planner", ["ros2", "run", "sky_sentinel_navigation", "route_planner_node",
                                          "--ros-args", "-p", "use_sim_time:=true",
                                          "-p", f"map_bt_path:={ROOT / profile['map']}"], env, cwd=str(ROOT))
        else:
            owned.start("robot_description", ["ros2", "launch", "sky_sentinel_description", "robot_description.launch.py", "use_sim_time:=true"], env, cwd=str(ROOT))
            owned.start("sitl_motion", ["ros2", "run", "sky_sentinel_motion", "sitl_motion_node", "--ros-args", "-p", "use_sim_time:=true", "-p", "mode:=SITL_CONTROL", "-p", "enable_real_control:=false", "-p", "enable_sitl_control:=true", "-p", f"px4_workdir:={px4_workdir}", "-p", f"telemetry_dir:={log_dir}"], env, cwd=str(ROOT))
            anchor = profile.get("world_anchor")
            if isinstance(anchor, (list, tuple)) and len(anchor) == 3:
                ax, ay, az = float(anchor[0]), float(anchor[1]), float(anchor[2])
            else:
                ax, ay, az = float(profile["spawn_world"][0]), float(profile["spawn_world"][1]), 0.055
            owned.start(
                "mapping",
                [
                    "ros2",
                    "launch",
                    "sky_sentinel_mapping",
                    "mapping.launch.py",
                    "enable_world_anchor:=false",
                    "enable_live_octomap:=true",
                    f"world_from_map_xyz:={ax},{ay},{az}",
                    f"snapshot_dir:={log_dir / 'snapshots'}",
                ],
                env,
                cwd=str(ROOT),
            )
            owned.start("route_planner", ["ros2", "run", "sky_sentinel_navigation", "route_planner_node",
                                          "--ros-args", "-p", "use_sim_time:=true",
                                          "-p", "use_exploration_snapshot:=true",
                                          "-p", f"expected_origin_xyz:=[{ax}, {ay}, {az}]"], env, cwd=str(ROOT))
            bounds = ["use_sim_time:=true", "auto_trigger:=false", "shutdown_on_terminate:=false", "stop_stack_on_supervisor_exit:=false", f"origin_x:={ax}", f"origin_y:={ay}", f"origin_z:={az}", f"report_path:={log_dir / 'exploration.json'}"]
            eb = profile.get("explore_bounds_local")
            if isinstance(eb, (list, tuple)) and len(eb) == 6:
                for side, b in (("min", eb[:3]), ("max", eb[3:6])):
                    for axis, value, offset in zip("xyz", b, (ax, ay, az)):
                        bounds.extend((f"box_{side}_{axis}:={float(value)}", f"box_{side}_world_{axis}:={float(value) + offset}"))
            owned.start("mode_a_exploration", ["ros2", "launch", "sky_sentinel_exploration", "mode_a_exploration.launch.py", *bounds], env, cwd=str(ROOT))
        (log_dir / "px4_log_root").write_text(str(px4_log_root) + "\n", encoding="utf-8")
        ready_payload = {"profile": args.profile, "px4_workdir": str(px4_workdir), "px4_log_root": str(px4_log_root), "session_log_dir": str(log_dir)}
        if gcs_core_url:
            ready_payload["gcs_core_url"] = gcs_core_url
        (log_dir / "sitl_ready.json").write_text(json.dumps(ready_payload, indent=2) + "\n", encoding="utf-8")
        print(f"SITL runtime ready; PX4 workdir: {px4_workdir}; ULog root: {px4_log_root}", flush=True)
        while not stopping:
            for name, proc, _stream in owned.items:
                if proc.poll() is not None:
                    raise RuntimeError(f"{name} exited with {proc.returncode}")
            time.sleep(1.0)
        return 0
    except (OSError, RuntimeError, ValueError, json.JSONDecodeError) as exc:
        print(f"SITL runtime failed: {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        owned.stop()

if __name__ == "__main__":
    raise SystemExit(main())
