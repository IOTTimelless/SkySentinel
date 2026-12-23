#!/usr/bin/env python3
"""Owned lifecycle entry point for SkySentinel KINEMATIC profiles."""
from __future__ import annotations
import argparse, json, math, os, signal, socket, subprocess, sys, time, urllib.request
import shutil
from pathlib import Path

REQUIRED_SOURCES = ("clock", "motion", "odom", "camera", "camera_info", "pointcloud", "tf")
REQUIRED_SERVICES = (
    "/sky_sentinel/motion/command",
    "/sky_sentinel/motion/execute_path",
    "/sky_sentinel/navigation/plan_route",
    "/sky_sentinel/mission/trigger",
    "/sky_sentinel/mode_a/command",
    "/sky_sentinel/perception/inspect_device",
)
MISSION_SERVICES = tuple(item for item in REQUIRED_SERVICES if item != '/sky_sentinel/mode_a/command')
EXPLORATION_SERVICES = tuple(item for item in REQUIRED_SERVICES if item not in ('/sky_sentinel/mission/trigger', '/sky_sentinel/perception/inspect_device'))
PROFILE_SERVICE_NAMES = {
    'mission': ('motion_command', 'execute_path', 'plan_route', 'mission_trigger', 'inspect_device'),
    'exploration': ('motion_command', 'execute_path', 'plan_route', 'exploration_command'),
}

def resolve_underlay_root() -> Path:
    """Resolve Underlay root from SKY_SENTINEL_UNDERLAY_ROOT or default container path."""
    raw = os.environ.get("SKY_SENTINEL_UNDERLAY_ROOT", "").strip()
    return Path(raw) if raw else Path("/workspace/mid360-uav-sim")


def read_profile(root: Path, name: str) -> dict:
    path = root / "config" / "runtime" / f"{name}.json"
    if not path.is_file(): raise SystemExit(f"profile not found: {path}")
    try: data = json.loads(path.read_text())
    except json.JSONDecodeError as exc: raise SystemExit(f"invalid profile JSON: {path}: {exc}")
    if data.get("profile") != name or data.get("mode") != "KINEMATIC": raise SystemExit(f"profile {name} must declare matching KINEMATIC mode")
    if bool(data.get("mission")) == bool(data.get("exploration")): raise SystemExit("profile must select exactly one of mission or exploration")
    for key in ("scene", "scene_version", "ros_domain_id", "gcs_port", "gazebo_master_uri", "map_frame", "expected_frame", "spawn_world", "motion_backend", "navigation_config", "archive_dir", "evidence_dir"):
        if key not in data: raise SystemExit(f"profile missing {key}: {path}")
    domain_id = data["ros_domain_id"]
    if isinstance(domain_id, bool) or not isinstance(domain_id, int) or not (0 <= domain_id <= 232):
        raise SystemExit(f"profile invalid ros_domain_id (expected int in 0..232): {domain_id!r}")
    gcs_port = data["gcs_port"]
    if isinstance(gcs_port, bool) or not isinstance(gcs_port, int) or not (1 <= gcs_port <= 65535):
        raise SystemExit(f"profile invalid gcs_port (expected int in 1..65535): {gcs_port!r}")
    spawn_world = data["spawn_world"]
    if (
        not isinstance(spawn_world, (list, tuple))
        or len(spawn_world) != 3
        or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in spawn_world)
    ):
        raise SystemExit(f"profile invalid spawn_world (expected 3 finite numbers): {spawn_world!r}")
    if data["map_frame"] != data["expected_frame"]: raise SystemExit(f"profile frame mismatch: map_frame={data['map_frame']} expected_frame={data['expected_frame']}")
    resources = [data.get("map", ""), data.get("mission_config", ""), data["navigation_config"]]
    if data.get("map"):
        resources.append(str(Path(data["map"]).with_suffix(".json")))
    for relative in resources:
        if relative and not (root / relative).is_file(): raise SystemExit(f"profile resource not found: {root / relative}")
    return data

def state_dir(root: Path) -> Path:
    path = Path(os.environ.get("SKY_SENTINEL_RUNTIME_DIR", str(root / "logs" / "runtime")))
    path.mkdir(parents=True, exist_ok=True); return path

def manifest_path(root: Path) -> Path: return state_dir(root) / "instance.json"
def load_manifest(root: Path):
    path = manifest_path(root)
    if not path.is_file(): return None
    try: data = json.loads(path.read_text())
    except json.JSONDecodeError: return None
    return data if isinstance(data.get("pid"), int) else None

def pid_alive(pid: int) -> bool:
    try: os.kill(pid, 0); return True
    except OSError: return False

def process_group_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
        return True
    except OSError:
        return False

def sourced_environment(root: Path, base: dict[str, str]) -> dict[str, str]:
    result = subprocess.run(
        ["bash", "-lc", "source scripts/env.sh && env -0"],
        cwd=root, env=base, capture_output=True, check=True, timeout=10,
    )
    environment = {}
    for item in result.stdout.split(b"\0"):
        if b"=" in item:
            key, value = item.split(b"=", 1)
            environment[key.decode()] = value.decode(errors="surrogateescape")
    return environment

def port_free(port: int) -> bool:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", port)); return True
    except OSError: return False
    finally: sock.close()

def writable_directory_probe(directory: Path) -> str | None:
    """Return a concrete preflight error when a directory cannot be used.

    ``os.access`` is insufficient when the runtime runs as root or when a
    mount has changed underneath the process.  Creating and removing a small
    probe gives the startup gate the same filesystem operation that the
    archive and evidence writers will need.
    """
    if not directory.exists():
        return f"directory does not exist: {directory}"
    if not directory.is_dir():
        return f"path is not a directory: {directory}"
    probe = directory / f".skysentinel_write_probe_{os.getpid()}"
    try:
        probe.write_bytes(b"probe")
        probe.unlink()
    except OSError as exc:
        try:
            probe.unlink(missing_ok=True)
        except OSError:
            pass
        return f"directory is not writable: {directory}: {exc}"
    return None

def preflight(root: Path, profile: dict) -> int:
    problems = []
    underlay = resolve_underlay_root()
    if not (underlay / "drone_ws/install/setup.bash").is_file(): problems.append(f"underlay unavailable: {underlay}")
    overlay = Path(os.environ.get("SKY_SENTINEL_INSTALL_ROOT", str(root / "drone_ws/install")))
    if not (overlay / "local_setup.bash").is_file(): problems.append(f"overlay unavailable: {overlay}")
    if shutil.disk_usage(root).free < 2 * 1024 * 1024 * 1024: problems.append("less than 2 GiB free in repository filesystem")
    for relative in (profile["archive_dir"], profile["evidence_dir"]):
        directory = root / relative
        try:
            directory.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            problems.append(f"cannot prepare directory: {directory}: {exc}")
            continue
        problem = writable_directory_probe(directory)
        if problem:
            problems.append(problem)
    for directory in (root / "logs", root / "apps" / "logs"):
        if directory.exists() and not os.access(directory, os.W_OK): problems.append(f"directory is not writable: {directory}")
    if not port_free(int(profile["gcs_port"])): problems.append(f"GCS port is occupied: {profile['gcs_port']}")
    if not str(profile["gazebo_master_uri"]).startswith("http://127.0.0.1:"): problems.append("gazebo_master_uri must be loopback")
    existing = load_manifest(root)
    if existing and pid_alive(int(existing["pid"])): problems.append(f"owned instance already running: pid {existing['pid']}")
    print(json.dumps({"profile": profile["profile"], "scene": profile["scene"], "scene_version": profile["scene_version"], "map_frame": profile["map_frame"], "mode": profile["mode"], "problems": problems}, ensure_ascii=False, indent=2))
    return 1 if problems else 0

def profile_required_services(profile: dict):
    return MISSION_SERVICES if profile.get('mission') else EXPLORATION_SERVICES

def manifest_required_service_names(manifest: dict):
    recorded = tuple(manifest.get('required_services', ()))
    if recorded:
        return recorded
    profile = str(manifest.get('profile', '')).lower()
    return PROFILE_SERVICE_NAMES.get('mission' if 'inspection' in profile else 'exploration', ())

def gateway_ready(port: int, required_services):
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/health", timeout=2) as response: data = json.loads(response.read())
        sources = data.get("sources", {}); fresh = all(name in sources for name in REQUIRED_SOURCES)
        services = data.get('services', {}); fresh = fresh and all(services.get(name, False) for name in required_services)
        return bool(data.get("ok")) and fresh, data
    except (OSError, ValueError, json.JSONDecodeError): return False, {}

def ros_services_ready(root: Path, env: dict[str, str], required_services) -> bool:
    try:
        result = subprocess.run(
            ["bash", "-lc", "source scripts/env.sh && ros2 service list"],
            cwd=root, env=env, capture_output=True, text=True, timeout=5,
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    services = set(result.stdout.split()) if result.returncode == 0 else set()
    return all(service in services for service in required_services)

def runtime_environment(root: Path, profile: dict, log_dir: Path) -> dict[str, str]:
    archive_dir = (root / profile["archive_dir"]).resolve()
    evidence_dir = (root / profile["evidence_dir"]).resolve()
    archive_dir.mkdir(parents=True, exist_ok=True)
    evidence_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.update({
        "ROS_DOMAIN_ID": str(profile["ros_domain_id"]),
        "ROS_LOCALHOST_ONLY": "1",
        "GAZEBO_MASTER_URI": profile["gazebo_master_uri"],
        "GCS_MODE": "KINEMATIC",
        "GCS_PORT": str(profile["gcs_port"]),
        "GCS_RUN_DIR": str(log_dir),
        "GCS_ARCHIVE_DIR": str(archive_dir),
        "GCS_EVIDENCE_DIR": str(evidence_dir),
        "PYTHONUNBUFFERED": "1",
    })
    return env

def start(root: Path, profile: dict) -> int:
    if preflight(root, profile): return 2
    runtime = state_dir(root); log_dir = runtime / f"{profile['profile']}_{time.strftime('%Y%m%d_%H%M%S')}"; log_dir.mkdir(parents=True, exist_ok=True)
    env = runtime_environment(root, profile, log_dir)
    required_services = profile_required_services(profile)
    env["GCS_REQUIRED_SERVICES"] = ",".join({
        "/sky_sentinel/motion/command": "motion_command",
        "/sky_sentinel/motion/execute_path": "execute_path",
        "/sky_sentinel/navigation/plan_route": "plan_route",
        "/sky_sentinel/mission/trigger": "mission_trigger",
        "/sky_sentinel/mode_a/command": "exploration_command",
        "/sky_sentinel/perception/inspect_device": "inspect_device",
    }[service] for service in required_services)
    env = sourced_environment(root, env)
    command = [sys.executable, "scripts/gcs2_kinematic_start.py", "--log-dir", str(log_dir)]
    if profile["mission"]: command += ["--mission", "--mission-config", str(root / profile["mission_config"]), "--map", str(root / profile["map"])]
    else: command += ["--exploration"]
    command += ["--spawn-world", *[str(value) for value in profile["spawn_world"]]]
    output = (log_dir / "supervisor.log").open("w", encoding="utf-8")
    proc = subprocess.Popen(command, cwd=root, env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    manifest = {"pid": proc.pid, "profile": profile["profile"], "mode": "KINEMATIC", "ros_domain_id": profile["ros_domain_id"], "gazebo_master_uri": profile["gazebo_master_uri"], "gcs_port": profile["gcs_port"], "log_dir": str(log_dir), "started_at": time.time(), "required_services": tuple(env["GCS_REQUIRED_SERVICES"].split(',')), "command": command}
    manifest_path(root).write_text(json.dumps(manifest, indent=2) + "\n")
    deadline = time.monotonic() + 60; ready = False; details = {}
    while time.monotonic() < deadline and proc.poll() is None:
        ready, details = gateway_ready(int(profile["gcs_port"]), tuple(env["GCS_REQUIRED_SERVICES"].split(',')))
        ready = ready and ros_services_ready(root, env, required_services)
        if ready: break
        time.sleep(1)
    manifest["state"] = "READY" if ready else "ERROR"; manifest["ready_at"] = time.time() if ready else None; manifest_path(root).write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps({"state": manifest["state"], "pid": proc.pid, "profile": profile["profile"], "log_dir": str(log_dir), "gateway": details}, ensure_ascii=False))
    if not ready: stop(root); return 1
    return 0

def status(root: Path) -> int:
    manifest = load_manifest(root)
    if not manifest: print(json.dumps({"state": "STOPPED"})); return 0
    required_services = manifest_required_service_names(manifest)
    alive = pid_alive(int(manifest["pid"])); gateway_ok, details = gateway_ready(int(manifest.get("gcs_port", 0)), required_services) if alive else (False, {})
    state = "READY" if alive and gateway_ok else "DEGRADED" if alive else "STOPPED"
    print(json.dumps({**manifest, "state": state, "pid_alive": alive, "gateway": details}, ensure_ascii=False, indent=2)); return 0

def stop(root: Path) -> int:
    manifest = load_manifest(root)
    if not manifest or not pid_alive(int(manifest["pid"])): manifest_path(root).unlink(missing_ok=True); print(json.dumps({"state": "STOPPED"})); return 0
    pid = int(manifest["pid"])
    escalation = "SIGINT"
    try: os.killpg(pid, signal.SIGINT)
    except ProcessLookupError: pass
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline and process_group_alive(pid): time.sleep(.25)
    if process_group_alive(pid):
        escalation = "SIGTERM"
        os.killpg(pid, signal.SIGTERM)
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and process_group_alive(pid): time.sleep(.25)
    if process_group_alive(pid):
        escalation = "SIGKILL"
        os.killpg(pid, signal.SIGKILL)
    manifest_path(root).unlink(missing_ok=True); print(json.dumps({"state": "STOPPED", "pid": pid, "escalation": escalation})); return 0

def apply_profile_overrides(
    profile: dict,
    *,
    ros_domain_id: int | None = None,
    gcs_port: int | None = None,
    gazebo_master_uri: str | None = None,
    archive_dir: str | None = None,
    evidence_dir: str | None = None,
) -> dict:
    """Apply optional isolated runtime overrides with strict validation."""
    data = dict(profile)
    if ros_domain_id is not None:
        if isinstance(ros_domain_id, bool) or not isinstance(ros_domain_id, int) or not (0 <= ros_domain_id <= 232):
            raise SystemExit(f"invalid override ros_domain_id (expected int in 0..232): {ros_domain_id!r}")
        data["ros_domain_id"] = ros_domain_id
    if gcs_port is not None:
        if isinstance(gcs_port, bool) or not isinstance(gcs_port, int) or not (1 <= gcs_port <= 65535):
            raise SystemExit(f"invalid override gcs_port (expected int in 1..65535): {gcs_port!r}")
        data["gcs_port"] = gcs_port
    if gazebo_master_uri is not None:
        uri = str(gazebo_master_uri).strip()
        if not uri.startswith("http://127.0.0.1:"):
            raise SystemExit(f"invalid override gazebo_master_uri (must be loopback): {uri!r}")
        data["gazebo_master_uri"] = uri
    if archive_dir is not None and str(archive_dir).strip():
        data["archive_dir"] = str(archive_dir).strip()
    if evidence_dir is not None and str(evidence_dir).strip():
        data["evidence_dir"] = str(evidence_dir).strip()
    return data


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo-root", type=Path, required=True)
    parser.add_argument("command", choices=("preflight", "start", "status", "stop"))
    parser.add_argument("--profile", default="zone_c_inspection")
    parser.add_argument("--ros-domain-id", type=int, default=None)
    parser.add_argument("--gcs-port", type=int, default=None)
    parser.add_argument("--gazebo-master-uri", default=None)
    parser.add_argument("--archive-dir", default=None)
    parser.add_argument("--evidence-dir", default=None)
    args = parser.parse_args()
    root = args.repo_root.resolve()
    if args.command in ("preflight", "start"):
        profile = apply_profile_overrides(
            read_profile(root, args.profile),
            ros_domain_id=args.ros_domain_id,
            gcs_port=args.gcs_port,
            gazebo_master_uri=args.gazebo_master_uri,
            archive_dir=args.archive_dir,
            evidence_dir=args.evidence_dir,
        )
    else:
        profile = None
    return {"preflight": lambda: preflight(root, profile), "start": lambda: start(root, profile), "status": lambda: status(root), "stop": lambda: stop(root)}[args.command]()

if __name__ == "__main__": raise SystemExit(main())
