#!/usr/bin/env python3
"""SkySentinel M1 Mode A launcher and validation supervisor.

Modes:
  - observe_sitl: Attach reused Underlay Mode A FUEL stack to an already-running
    M0.5 static SITL (FAST-LIO2 + Mid-360 + PX4 read-only). Zero /fmu/in/* control.
  - gazebo_kinematic: Launch pure Gazebo industrial utility tunnel (NO PX4) with
    real Mid-360 LiDAR plugin + kinematic driver + reused Underlay Mode A FUEL stack
    for multi-zone closed-loop exploration validation without PX4 motion control.
  - sitl_control: Fail-closed blocked (exit code 4) during M1.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

PROJECT = Path(__file__).resolve().parents[1]
OLD = Path(os.environ.get("SKY_SENTINEL_UNDERLAY_ROOT", "").strip() or "/workspace/mid360-uav-sim")
MODEL_SDF = OLD / "PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_mid360/iris_mid360.sdf"
WORLD_SRC = PROJECT / "drone_ws/src/sky_sentinel_world/worlds/sky_sentinel_utility_tunnel_world.world"
CONFLICT_PROCS = {
    "layered_path_offboard",
    "layered_global_planner",
    "local_cost_volume_apf",
    "global_replan_manager",
    "fuel_pos_cmd_to_px4",
    "mode_a_offboard_mission",
}


def find_conflicting_processes() -> list[str]:
    found: list[str] = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            cmdline = (entry / "cmdline").read_bytes().decode("utf-8", errors="ignore")
        except OSError:
            continue
        for token in CONFLICT_PROCS:
            if token in cmdline:
                found.append(f"{entry.name}:{token}")
    return found


def render_kinematic_world(
    dest: Path,
    *,
    inspection_assets: bool = False,
    device_states: dict[str, str] | None = None,
    world_src: Path | None = None,
) -> Path:
    """Render SkySentinel or external static world with gazebo_ros_state enabled (no PX4)."""
    pkg_dir = PROJECT / "drone_ws/src/sky_sentinel_world"
    src_path = Path(world_src) if world_src else WORLD_SRC
    raw = src_path.read_text(encoding="utf-8")
    raw = raw.replace("package://sky_sentinel_world/", f"file://{pkg_dir}/")
    tree = ET.ElementTree(ET.fromstring(raw))
    world = tree.getroot().find("./world")
    if world is None:
        raise RuntimeError(f"Missing <world> element in world file: {src_path}")
    if inspection_assets:
        import yaml

        sys.path.insert(0, str(pkg_dir / "scripts"))
        try:
            from device_state import build_model
        finally:
            sys.path.pop(0)
        devices = yaml.safe_load((pkg_dir / "config" / "inspection_targets.yaml").read_text())["devices"]
        device_states = device_states or {}
        for device in devices:
            state = device_states.get(device["device_id"], "normal")
            if state not in ("normal", "anomaly"):
                raise ValueError(f"invalid inspection state for {device['device_id']}: {state}")
            world.append(build_model(device, state).find("model"))
    # Inject gazebo_ros_state so /set_entity_state is available for kinematic sensor motion.
    has_state = any(
        p.get("filename") == "libgazebo_ros_state.so" for p in world.findall("plugin")
    )
    if not has_state:
        plugin = ET.SubElement(
            world,
            "plugin",
            {"name": "gazebo_ros_state", "filename": "libgazebo_ros_state.so"},
        )
        ros_el = ET.SubElement(plugin, "ros")
        ET.SubElement(ros_el, "namespace").text = "/"
        ET.SubElement(plugin, "update_rate").text = "50.0"
    dest.parent.mkdir(parents=True, exist_ok=True)
    tree.write(dest, encoding="utf-8", xml_declaration=False)
    return dest


def render_kinematic_iris_sdf(dest: Path) -> Path:
    """Render static sensor-only iris_mid360 SDF (keeps real Mid-360 plugin, strips PX4 plugins)."""
    tree = ET.parse(MODEL_SDF)
    model = tree.getroot().find("./model")
    if model is None:
        raise RuntimeError("Missing <model> element in iris_mid360.sdf")
    # Remove top-level PX4/rotors plugins so no PX4 MAVLink/motor dynamics run.
    for plugin in list(model.findall("plugin")):
        model.remove(plugin)
    static_el = model.find("static")
    if static_el is None:
        static_el = ET.SubElement(model, "static")
    static_el.text = "true"
    # Fix IMU noise entries to avoid Gazebo Classic warnings.
    imu = model.find("./link[@name='ros_imu_link']/sensor[@name='ros_imu_sensor']/imu")
    if imu is not None:
        for ch in ("angular_velocity", "linear_acceleration"):
            grp = imu.find(ch)
            if grp is not None:
                for ax in ("x", "y", "z"):
                    item = grp.find(ax)
                    if item is not None and item.find("noise") is None:
                        ET.SubElement(item, "noise", {"type": "none"})
    dest.parent.mkdir(parents=True, exist_ok=True)
    tree.write(dest, encoding="utf-8", xml_declaration=False)
    return dest


class ProcessGroupSupervisor:
    """Starts and cleanly terminates only its own child process groups."""

    def __init__(self, log_dir: Path) -> None:
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.procs: list[tuple[str, subprocess.Popen, object]] = []

    def spawn(self, name: str, cmd: list[str], env: dict[str, str] | None = None, cwd: Path | str | None = None) -> subprocess.Popen:
        log_file = (self.log_dir / f"{name}.log").open("w", encoding="utf-8")
        proc = subprocess.Popen(
            cmd,
            stdout=log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=env or os.environ.copy(),
            cwd=str(cwd) if cwd else None,
        )
        self.procs.append((name, proc, log_file))
        return proc

    def exited_process(self) -> tuple[str, int] | None:
        """Return the first child that has exited, without changing ownership."""
        for name, proc, _lf in self.procs:
            code = proc.poll()
            if code is not None:
                return name, code
        return None

    def _wait_all(self, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        for _name, proc, _lf in reversed(self.procs):
            if proc.poll() is None:
                rem = max(0.05, deadline - time.monotonic())
                try:
                    proc.wait(timeout=rem)
                except subprocess.TimeoutExpired:
                    pass

    def _signal_alive(self, sig: int) -> None:
        for _name, proc, _lf in reversed(self.procs):
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    pass

    def stop_all(self, sigint_timeout_s: float = 12.0, sigterm_timeout_s: float = 6.0) -> None:
        self._signal_alive(signal.SIGINT)
        self._wait_all(sigint_timeout_s)
        if any(proc.poll() is None for _name, proc, _lf in self.procs):
            self._signal_alive(signal.SIGTERM)
            self._wait_all(sigterm_timeout_s)
        if any(proc.poll() is None for _name, proc, _lf in self.procs):
            self._signal_alive(signal.SIGKILL)
            self._wait_all(2.0)
        for _name, _proc, lf in self.procs:
            try:
                lf.close()
            except OSError:
                pass
        self.procs.clear()


def wait_for_service(service_name: str, timeout_s: float = 30.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        out = subprocess.run(
            ["ros2", "service", "list"],
            capture_output=True,
            text=True,
            check=False,
        )
        if service_name in out.stdout.splitlines():
            return True
        time.sleep(0.5)
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description="SkySentinel M1 Mode A exploration launcher")
    parser.add_argument(
        "--mode",
        choices=["observe_sitl", "gazebo_kinematic", "sitl_control"],
        default="observe_sitl",
    )
    parser.add_argument("--duration-s", type=float, default=60.0)
    parser.add_argument("--report-path", type=str, default="")
    parser.add_argument("--log-dir", type=str, default="")
    parser.add_argument("--box-max-x", type=float, default=34.0)
    parser.add_argument("--box-min-y", type=float, default=-11.0)
    parser.add_argument("--box-max-y", type=float, default=11.0)
    parser.add_argument("--resolution", type=float, default=0.15)
    args = parser.parse_args()

    if args.mode == "sitl_control":
        print(
            "BLOCKED: sitl_control is disabled during M1 (enable_real_control=false; "
            "M0.6.3 flight safety gates remain in effect).",
            file=sys.stderr,
        )
        return 4

    conflicts = find_conflicting_processes()
    if conflicts:
        print(f"ERROR: Conflicting Mode A/B control processes active: {conflicts}", file=sys.stderr)
        return 2

    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_dir = Path(args.log_dir) if args.log_dir else PROJECT / "logs" / f"m1_{args.mode}_{stamp}"
    report_path = (
        Path(args.report_path)
        if args.report_path
        else log_dir / f"m1_{args.mode}_report.json"
    )
    report_path.parent.mkdir(parents=True, exist_ok=True)

    sup = ProcessGroupSupervisor(log_dir)
    run_tmp = Path(tempfile.mkdtemp(prefix=f"skysentinel-m1-{args.mode}-"))

    def _sig_handler(_signum, _frame):
        sup.stop_all()
        sys.exit(130)

    signal.signal(signal.SIGTERM, _sig_handler)
    signal.signal(signal.SIGINT, _sig_handler)

    try:
        if args.mode == "gazebo_kinematic":
            world_file = render_kinematic_world(run_tmp / "tunnel_kinematic.world")
            sdf_file = render_kinematic_iris_sdf(run_tmp / "iris_mid360_kinematic.sdf")

            sup.spawn(
                "gzserver",
                [
                    "gzserver",
                    "--verbose",
                    "-s",
                    "libgazebo_ros_init.so",
                    "-s",
                    "libgazebo_ros_factory.so",
                    str(world_file),
                ],
            )
            if not wait_for_service("/spawn_entity", timeout_s=40.0):
                raise RuntimeError("Timed out waiting for Gazebo /spawn_entity service")
            if not wait_for_service("/set_entity_state", timeout_s=20.0):
                raise RuntimeError("Timed out waiting for Gazebo /set_entity_state service")

            spawn_res = subprocess.run(
                [
                    "ros2",
                    "run",
                    "gazebo_ros",
                    "spawn_entity.py",
                    "-entity",
                    "iris_mid360",
                    "-file",
                    str(sdf_file),
                    "-x",
                    "4.0",
                    "-y",
                    "14.0",
                    "-z",
                    "1.505",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            if spawn_res.returncode != 0:
                raise RuntimeError(f"spawn_entity failed: {spawn_res.stderr or spawn_res.stdout}")

            sup.spawn(
                "static_tf_lidar",
                [
                    "ros2",
                    "run",
                    "tf2_ros",
                    "static_transform_publisher",
                    "0",
                    "0",
                    "0.16",
                    "0",
                    "0",
                    "0",
                    "body",
                    "mid360_s1_sensor",
                ],
            )
            sup.spawn(
                "static_tf_world",
                [
                    "ros2",
                    "run",
                    "tf2_ros",
                    "static_transform_publisher",
                    "4.0",
                    "14.0",
                    "0.055",
                    "0",
                    "0",
                    "0",
                    "world",
                    "camera_init",
                ],
            )
            sup.spawn(
                "kinematic_driver_node",
                [
                    "ros2",
                    "run",
                    "sky_sentinel_motion",
                    "kinematic_driver_node",
                    "--ros-args",
                    "-p",
                    "use_sim_time:=true",
                ],
            )
            time.sleep(2.0)

        # Launch reused Underlay Mode A FUEL stack + SkySentinel exploration_supervisor.
        sup.spawn(
            "mode_a_exploration",
            [
                "ros2",
                "launch",
                "sky_sentinel_exploration",
                "mode_a_exploration.launch.py",
                "use_sim_time:=true",
                "sensor_z_offset:=0.16" if args.mode == "gazebo_kinematic" else "sensor_z_offset:=0.14",
                f"resolution:={args.resolution}",
                f"box_max_x:={args.box_max_x}",
                f"box_min_y:={args.box_min_y}",
                f"box_max_y:={args.box_max_y}",
                f"max_duration_s:={args.duration_s}",
                f"report_path:={report_path}",
                "shutdown_on_terminate:=false",
            ],
        )

        print(f"M1 Mode A ({args.mode}) running for up to {args.duration_s:.1f}s; report -> {report_path}")
        deadline = time.monotonic() + args.duration_s + 12.0
        while time.monotonic() < deadline:
            time.sleep(1.0)
            if report_path.exists():
                try:
                    data = json.loads(report_path.read_text())
                    if data.get("terminated"):
                        print(
                            f"Exploration terminated early: {data.get('termination_reason')} "
                            f"({data.get('termination_detail')})"
                        )
                        break
                except (OSError, json.JSONDecodeError):
                    pass

        if report_path.exists():
            data = json.loads(report_path.read_text())
            print(
                json.dumps(
                    {
                        "mode": args.mode,
                        "report_path": str(report_path),
                        "termination_reason": data.get("termination_reason"),
                        "counts": data.get("counts"),
                        "coverage": data.get("coverage"),
                        "unique_target_zones": data.get("history", {}).get("unique_target_zones"),
                        "isolation_ok": (data.get("isolation_audit") or {}).get("ok"),
                    },
                    indent=2,
                    ensure_ascii=False,
                )
            )
            return 0
        print("WARNING: No exploration report generated before exit.", file=sys.stderr)
        return 1
    finally:
        sup.stop_all()


if __name__ == "__main__":
    raise SystemExit(main())
