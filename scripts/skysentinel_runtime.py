#!/usr/bin/env python3
"""Owned lifecycle entry point and RuntimeManager for SkySentinel scenarios."""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Callable
from urllib.parse import urlparse
import urllib.request
import uuid

REQUIRED_SOURCES = ("clock", "motion", "odom", "camera", "camera_info", "pointcloud", "tf")
REQUIRED_SERVICES = (
    "/sky_sentinel/motion/command",
    "/sky_sentinel/motion/execute_path",
    "/sky_sentinel/navigation/plan_route",
    "/sky_sentinel/mission/trigger",
    "/sky_sentinel/mode_a/command",
    "/sky_sentinel/perception/inspect_device",
)
SERVICE_KEY_MAP = {
    "/sky_sentinel/motion/command": "motion_command",
    "/sky_sentinel/motion/execute_path": "execute_path",
    "/sky_sentinel/navigation/plan_route": "plan_route",
    "/sky_sentinel/mission/trigger": "mission_trigger",
    "/sky_sentinel/mode_a/command": "exploration_command",
    "/sky_sentinel/perception/inspect_device": "inspect_device",
}
MISSION_SERVICES = tuple(item for item in REQUIRED_SERVICES if item != "/sky_sentinel/mode_a/command")
EXPLORATION_SERVICES = tuple(
    item for item in REQUIRED_SERVICES
    if item not in ("/sky_sentinel/mission/trigger", "/sky_sentinel/perception/inspect_device")
)
PROFILE_SERVICE_NAMES = {
    "mission": ("motion_command", "execute_path", "plan_route", "mission_trigger", "inspect_device"),
    "exploration": ("motion_command", "execute_path", "plan_route", "exploration_command"),
}

RUNTIME_STATES = ("IDLE", "STARTING", "READY", "SWITCHING", "STOPPING", "ERROR")
ALLOWED_ACTIONS = ("START", "STOP", "SWITCH", "RESTART")
ALLOWED_PROFILES = (
    {"id": "zone_c_inspection", "label_zh": "C区工业巡检", "label_en": "Zone C Inspection"},
    {"id": "zone_a_exploration", "label_zh": "A区自主探索", "label_en": "Zone A Exploration"},
    {"id": "aws_warehouse", "label_zh": "AWS 工业仓储", "label_en": "AWS Warehouse"},
    {"id": "ltu_cave", "label_zh": "LTU 复杂洞穴", "label_en": "LTU Cave"},
)
ALLOWED_PROFILE_IDS = frozenset(item["id"] for item in ALLOWED_PROFILES)
DEFAULT_PROFILE = "zone_c_inspection"

STEP_LABELS_ZH = {
    "idle": "待机",
    "queued": "已接收请求，准备执行",
    "preflight": "环境与端口预检",
    "preflight_failed": "预检失败",
    "env_source_failed": "ROS 环境加载失败",
    "profile_invalid": "场景配置无效",
    "spawning_sim": "启动 Gazebo 仿真环境",
    "spawning_bridge": "启动 ROS 2 节点与桥接",
    "waiting_sources": "等待传感器与定位数据源",
    "waiting_services": "等待 ROS 服务与地图加载",
    "ready": "系统就绪",
    "stopping_previous": "正在停止上一场景",
    "stopping_bridge": "正在停止 ROS 桥接与保存档案",
    "stopping_sim": "正在退出 Gazebo 与节点",
    "stopping_cleanup": "正在清理临时资源",
    "stopping_processes": "正在停止仿真进程",
    "exploration_complete": "自主探索已完成",
    "process_exited": "子进程异常退出",
    "start_failed": "启动失败",
    "shutdown": "已关闭",
}

SOURCE_LABELS_ZH = {
    "clock": "仿真时钟 /clock",
    "motion": "运动状态",
    "odom": "里程计 /Odometry",
    "camera": "RGB 相机图像",
    "camera_info": "相机内参",
    "pointcloud": "激光点云",
    "tf": "坐标变换 TF",
    "map_slice": "导航地图切片",
}

SERVICE_LABELS_ZH = {
    "motion_command": "运动控制服务",
    "execute_path": "路径执行服务",
    "plan_route": "路径规划服务",
    "mission_trigger": "巡检任务服务",
    "exploration_command": "探索控制服务",
    "inspect_device": "设备识别服务",
}

ALLOWED_MODES = (
    {"id": "SITL_CONTROL", "label_zh": "PX4 SITL 仿真", "label_en": "PX4 SITL"},
)
ALLOWED_MODE_IDS = frozenset(item["id"] for item in ALLOWED_MODES)
DEFAULT_MODE = "SITL_CONTROL"


class RuntimeValidationError(ValueError):
    """Raised when a runtime control request violates the strict allowlist."""


class RuntimeConflictError(RuntimeError):
    """Raised when a runtime transition conflicts with busy state or active tasks."""


def timestamp_tag() -> str:
    """Return a microsecond-precision timestamp to avoid same-second log collisions."""
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")


def resolve_underlay_root() -> Path:
    """Resolve Underlay root from SKY_SENTINEL_UNDERLAY_ROOT or default container path."""
    raw = os.environ.get("SKY_SENTINEL_UNDERLAY_ROOT", "").strip()
    return Path(raw) if raw else Path("/workspace/mid360-uav-sim")


def extract_uri_port(uri: str) -> int | None:
    """Extract numeric port from an HTTP loopback URI."""
    try:
        parsed = urlparse(str(uri).strip())
        if parsed.scheme != "http" or parsed.hostname != "127.0.0.1":
            return None
        return parsed.port
    except ValueError:
        return None


def pick_free_port() -> int:
    """Bind an ephemeral loopback port and return its number."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def read_profile(root: Path, name: str) -> dict:
    path = root / "config" / "runtime" / f"{name}.json"
    if not path.is_file():
        raise SystemExit(f"profile not found: {path}")
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise SystemExit(f"invalid profile JSON: {path}: {exc}")
    if data.get("profile") != name:
        raise SystemExit(f"profile {name} does not match its file")
    if bool(data.get("mission")) == bool(data.get("exploration")):
        raise SystemExit("profile must select exactly one of mission or exploration")
    for key in (
        "scene", "scene_version", "ros_domain_id", "gcs_port", "gazebo_master_uri",
        "map_frame", "expected_frame", "spawn_world", "motion_backend",
        "navigation_config", "archive_dir", "evidence_dir",
    ):
        if key not in data:
            raise SystemExit(f"profile missing {key}: {path}")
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
    if data["map_frame"] != data["expected_frame"]:
        raise SystemExit(f"profile frame mismatch: map_frame={data['map_frame']} expected_frame={data['expected_frame']}")
    resources = [data.get("map", ""), data.get("mission_config", ""), data["navigation_config"]]
    if data.get("map"):
        resources.append(str(Path(data["map"]).with_suffix(".json")))
    for relative in resources:
        if relative and not (root / relative).is_file():
            raise SystemExit(f"profile resource not found: {root / relative}")
    return data


def state_dir(root: Path) -> Path:
    path = Path(os.environ.get("SKY_SENTINEL_RUNTIME_DIR", str(root / "logs" / "runtime")))
    path.mkdir(parents=True, exist_ok=True)
    return path


def manifest_path(root: Path) -> Path:
    return state_dir(root) / "instance.json"


def load_manifest(root: Path):
    path = manifest_path(root)
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return None
    return data if isinstance(data.get("pid"), int) else None


def _proc_stat(pid: int) -> tuple[str, int] | None:
    """Return process state and Linux start ticks, excluding vanished PIDs."""
    try:
        fields = (Path(f"/proc/{pid}/stat").read_text(encoding="ascii").split())
        # /proc/<pid>/stat field 3 is state and field 22 is starttime.
        return fields[2], int(fields[21])
    except (OSError, ValueError, IndexError):
        return None


def pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    state = _proc_stat(pid)
    return state is not None and state[0] not in {"Z", "X"}


def process_group_alive(pgid: int) -> bool:
    if pgid <= 0:
        return False
    proc_root = Path("/proc")
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        state = _proc_stat(int(entry.name))
        if state is None or state[0] in {"Z", "X"}:
            continue
        try:
            fields = (entry / "stat").read_text(encoding="ascii").split()
            if int(fields[4]) == pgid:
                return True
        except (OSError, ValueError, IndexError):
            continue
    return False


def manifest_owner_alive(manifest: dict) -> bool:
    """Validate an instance manifest against a live, matching supervisor."""
    try:
        pid = int(manifest["pid"])
        pgid = int(manifest.get("pgid") or pid)
    except (TypeError, ValueError):
        return False
    proc = _proc_stat(pid)
    if proc is None or proc[0] in {"Z", "X"}:
        return False
    recorded_ticks = manifest.get("pid_start_ticks")
    if recorded_ticks is not None:
        try:
            if proc[1] != int(recorded_ticks):
                return False
        except (TypeError, ValueError):
            return False
    try:
        cmdline = (Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" "))
    except OSError:
        return False
    command = " ".join(str(item) for item in manifest.get("command", ()))
    known_scripts = ("scripts/skysentinel_runtime.py", "scripts/sitl_runtime.py", "scripts/gcs2_kinematic_start.py")
    if not any(script.encode() in cmdline or script in command for script in known_scripts):
        return False
    return process_group_alive(pgid)


def terminate_process_group(
    pgid: int,
    *,
    sigint_timeout: float = 15.0,
    sigterm_timeout: float = 10.0,
) -> str:
    """Gracefully terminate an owned process group via SIGINT -> SIGTERM -> SIGKILL."""
    if not process_group_alive(pgid):
        return "ALREADY_EXITED"
    escalation = "SIGINT"
    try:
        os.killpg(pgid, signal.SIGINT)
    except ProcessLookupError:
        return "ALREADY_EXITED"
    deadline = time.monotonic() + max(0.0, sigint_timeout)
    while time.monotonic() < deadline and process_group_alive(pgid):
        time.sleep(0.2)
    if process_group_alive(pgid):
        escalation = "SIGTERM"
        try:
            os.killpg(pgid, signal.SIGTERM)
        except ProcessLookupError:
            return escalation
        deadline = time.monotonic() + max(0.0, sigterm_timeout)
        while time.monotonic() < deadline and process_group_alive(pgid):
            time.sleep(0.2)
    if process_group_alive(pgid):
        escalation = "SIGKILL"
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    return escalation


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
        sock.bind(("127.0.0.1", port))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def writable_directory_probe(directory: Path) -> str | None:
    """Return a concrete preflight error when a directory cannot be used."""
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


def preflight_problems(
    root: Path,
    profile: dict,
    *,
    check_gcs_port: bool = True,
    check_manifest: bool = True,
) -> list[str]:
    """Collect preflight validation errors without modifying external state."""
    problems: list[str] = []
    underlay = resolve_underlay_root()
    if not (underlay / "drone_ws/install/setup.bash").is_file():
        problems.append(f"underlay unavailable: {underlay}")
    overlay = Path(os.environ.get("SKY_SENTINEL_INSTALL_ROOT", str(root / "drone_ws/install")))
    if not (overlay / "local_setup.bash").is_file():
        problems.append(f"overlay unavailable: {overlay}")
    if shutil.disk_usage(root).free < 2 * 1024 * 1024 * 1024:
        problems.append("less than 2 GiB free in repository filesystem")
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
        if directory.exists() and not os.access(directory, os.W_OK):
            problems.append(f"directory is not writable: {directory}")
    if check_gcs_port and not port_free(int(profile["gcs_port"])):
        problems.append(f"GCS port is occupied: {profile['gcs_port']}")
    gazebo_uri = str(profile["gazebo_master_uri"])
    gazebo_port = extract_uri_port(gazebo_uri)
    if gazebo_port is None:
        problems.append("gazebo_master_uri must be loopback")
    elif not port_free(gazebo_port):
        problems.append(f"Gazebo master port is occupied: {gazebo_port}")
    if check_manifest:
        existing = load_manifest(root)
        if existing:
            if manifest_owner_alive(existing):
                pid = int(existing["pid"])
                pgid = int(existing.get("pgid") or pid)
                problems.append(f"owned instance already running: pid {pid} (pgid {pgid})")
            else:
                # A dead or zombie supervisor must never block a new session.
                manifest_path(root).unlink(missing_ok=True)
    return problems


def preflight(root: Path, profile: dict) -> int:
    problems = preflight_problems(root, profile)
    print(json.dumps({
        "profile": profile["profile"],
        "scene": profile["scene"],
        "scene_version": profile["scene_version"],
        "map_frame": profile["map_frame"],
        "mode": profile["mode"],
        "problems": problems,
    }, ensure_ascii=False, indent=2))
    return 1 if problems else 0


def profile_required_services(profile: dict):
    return MISSION_SERVICES if profile.get("mission") else EXPLORATION_SERVICES


def profile_required_service_names(profile: dict) -> tuple[str, ...]:
    return tuple(SERVICE_KEY_MAP[service] for service in profile_required_services(profile))


def manifest_required_service_names(manifest: dict):
    recorded = tuple(manifest.get("required_services", ()))
    if recorded:
        return recorded
    profile = str(manifest.get("profile", "")).lower()
    return PROFILE_SERVICE_NAMES.get("mission" if "inspection" in profile else "exploration", ())


def gateway_ready(port: int, required_services):
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/health", timeout=2) as response:
            data = json.loads(response.read())
        sources = data.get("sources", {})
        fresh = all(name in sources for name in REQUIRED_SOURCES)
        services = data.get("services", {})
        fresh = fresh and all(services.get(name, False) for name in required_services)
        return bool(data.get("ok")) and fresh, data
    except (OSError, ValueError, json.JSONDecodeError):
        return False, {}


def bridge_ready(port: int, required_services) -> tuple[bool, dict]:
    """Check both /api/bridge/status and /api/health on a per-session ROS bridge."""
    bridge_ok = False
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/bridge/status", timeout=2) as response:
            bridge_status = json.loads(response.read())
        bridge_ok = bool(bridge_status.get("ok")) and bool(bridge_status.get("ros", True))
    except (OSError, ValueError, json.JSONDecodeError):
        return False, {}
    if not bridge_ok:
        return False, {}
    return gateway_ready(port, required_services)


def ros_services_ready(root: Path, env: dict[str, str], required_services) -> bool:
    try:
        result = subprocess.run(
            ["bash", "-lc", "source scripts/env.sh && ros2 service list --no-daemon"],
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
    if not env.get("DISPLAY"):
        x11_dir = Path("/tmp/.X11-unix")
        if x11_dir.is_dir():
            candidates = sorted(
                (int(p.name[1:]) for p in x11_dir.iterdir() if p.name.startswith("X") and p.name[1:].isdigit()),
            )
            if 1 in candidates:
                env["DISPLAY"] = ":1"
            elif candidates:
                env["DISPLAY"] = f":{candidates[0]}"
    env.update({
        "ROS_DOMAIN_ID": str(profile["ros_domain_id"]),
        "ROS_LOCALHOST_ONLY": "1",
        "GAZEBO_MASTER_URI": profile["gazebo_master_uri"],
        "GCS_MODE": "SITL_CONTROL",
        "GCS_PORT": str(profile["gcs_port"]),
        "GCS_RUN_DIR": str(log_dir),
        "GCS_ARCHIVE_DIR": str(archive_dir),
        "GCS_EVIDENCE_DIR": str(evidence_dir),
        "PYTHONUNBUFFERED": "1",
    })
    models_dir = profile.get("models_dir")
    if models_dir:
        models_path = (root / models_dir).resolve()
        existing_gmp = env.get("GAZEBO_MODEL_PATH", "")
        env["GAZEBO_MODEL_PATH"] = f"{models_path}:{existing_gmp}" if existing_gmp else str(models_path)
        existing_grp = env.get("GAZEBO_RESOURCE_PATH", "")
        env["GAZEBO_RESOURCE_PATH"] = f"{models_path.parent}:{existing_grp}" if existing_grp else str(models_path.parent)
    return env


def _sim_command(root: Path, profile: dict, log_dir: Path, *, no_gateway: bool = False) -> list[str]:
    if profile.get("_runtime_mode") == "SITL_CONTROL":
        return [
            sys.executable,
            str(root / "scripts" / "sitl_runtime.py"),
            "--profile", str(profile["profile"]),
            "--log-dir", str(log_dir),
        ]
    command = [sys.executable, "scripts/gcs2_kinematic_start.py", "--log-dir", str(log_dir)]
    if no_gateway:
        command.append("--no-gateway")
    if profile["mission"]:
        command += [
            "--mission",
            "--mission-config", str(root / profile["mission_config"]),
            "--map", str(root / profile["map"]),
        ]
    else:
        command += ["--exploration", "--keep-alive-after-explore"]
    if profile.get("world_file"):
        command += ["--world-file", str((root / profile["world_file"]).resolve())]
    if profile.get("models_dir"):
        command += ["--gz-cwd", str((root / profile["models_dir"]).resolve().parent)]
    if profile.get("world_anchor"):
        command += ["--world-anchor", *[str(value) for value in profile["world_anchor"]]]
    if profile.get("explore_bounds_local"):
        command += ["--explore-bounds", *[str(value) for value in profile["explore_bounds_local"]]]
    command += ["--spawn-world", *[str(value) for value in profile["spawn_world"]]]
    return command


class RuntimeManager:
    """Thread-safe lifecycle manager for SkySentinel simulation scenarios."""

    def __init__(
        self,
        repo_root: Path | str,
        *,
        has_active_task_cb: Callable[[], bool] | None = None,
        has_active_recording_cb: Callable[[], bool] | None = None,
        on_session_change_cb: Callable[[str | None, str], None] | None = None,
        on_state_change_cb: Callable[[dict], None] | None = None,
        bridge_launcher: Callable[[dict, int], subprocess.Popen] | None = None,
        bridge_port: int | None = None,
        ready_timeout_s: float = 60.0,
        stop_sigint_timeout_s: float = 15.0,
        stop_sigterm_timeout_s: float = 10.0,
    ) -> None:
        self.repo_root = Path(repo_root).resolve()
        self._has_active_task_cb = has_active_task_cb
        self._has_active_recording_cb = has_active_recording_cb
        self._on_session_change_cb = on_session_change_cb
        self._on_state_change_cb = on_state_change_cb
        self._bridge_launcher = bridge_launcher
        self._fixed_bridge_port = bridge_port
        self._ready_timeout_s = ready_timeout_s
        self._stop_sigint_timeout_s = stop_sigint_timeout_s
        self._stop_sigterm_timeout_s = stop_sigterm_timeout_s

        self._state_lock = threading.RLock()
        self._op_lock = threading.Lock()
        self._stop_monitor = threading.Event()
        self._monitor_thread: threading.Thread | None = None

        self._runtime_state: str = "IDLE"
        self._session_epoch: int = 0
        self._session_id: str | None = None
        self._active_profile: str | None = None
        self._active_mode: str = DEFAULT_MODE
        self._operation_id: str | None = None
        self._operation_action: str | None = None
        self._operation_started_at: float | None = None
        self._step: str = "idle"
        self._step_detail: str = ""
        self._progress: int = 0
        self._waiting_for: list[str] = []
        self._steps: list[dict] = []
        self._error: str | None = None
        self._error_code: str | None = None
        self._ros_domain_id: int | None = None
        self._gazebo_master_uri: str | None = None
        self._required_services: tuple[str, ...] = ()
        self._log_dir: str | None = None

        self._sim_proc: subprocess.Popen | None = None
        self._sim_pid: int | None = None
        self._sim_pgid: int | None = None
        self._sim_log = None

        self._bridge_proc: subprocess.Popen | None = None
        self._bridge_pid: int | None = None
        self._bridge_pgid: int | None = None
        self._bridge_port: int | None = None
        self._bridge_log = None

    @property
    def bridge_url(self) -> str | None:
        with self._state_lock:
            if self._bridge_port is not None and self._runtime_state == "READY":
                return f"http://127.0.0.1:{self._bridge_port}"
            return None

    def get_bridge_url(self) -> str | None:
        return self.bridge_url

    def _safe_has_active_task(self) -> bool:
        if self._has_active_task_cb is None:
            return False
        try:
            return bool(self._has_active_task_cb())
        except Exception:
            return False

    def _safe_has_active_recording(self) -> bool:
        if self._has_active_recording_cb is None:
            return False
        try:
            return bool(self._has_active_recording_cb())
        except Exception:
            return False

    def _emit_state(self) -> None:
        if self._on_state_change_cb is not None:
            try:
                self._on_state_change_cb(self.status_dict())
            except Exception:
                pass

    def _emit_session_change(self, session_id: str | None, runtime_state: str) -> None:
        if self._on_session_change_cb is not None:
            try:
                self._on_session_change_cb(session_id, runtime_state)
            except Exception:
                pass

    def _reset_steps(self, step_ids: tuple[str, ...]) -> None:
        with self._state_lock:
            self._operation_started_at = time.monotonic()
            self._waiting_for = []
            self._step_detail = ""
            self._steps = [
                {
                    "id": sid,
                    "label_zh": STEP_LABELS_ZH.get(sid, sid),
                    "status": "pending",
                    "elapsed_s": None,
                    "detail": "",
                }
                for sid in step_ids
            ]

    def _mark_step(self, step_id: str, status: str, *, detail: str = "", elapsed_s: float | None = None) -> None:
        with self._state_lock:
            for item in self._steps:
                if item["id"] == step_id:
                    item["status"] = status
                    if detail or status == "done":
                        item["detail"] = detail
                    if elapsed_s is not None:
                        item["elapsed_s"] = round(float(elapsed_s), 2)
                    break

    def _set_state(
        self,
        runtime_state: str,
        *,
        step: str | None = None,
        step_detail: str | None = None,
        waiting_for: list[str] | None = None,
        progress: int | None = None,
        error: str | None = None,
        error_code: str | None = None,
        clear_error: bool = False,
    ) -> None:
        if runtime_state not in RUNTIME_STATES:
            raise ValueError(f"invalid runtime state: {runtime_state}")
        with self._state_lock:
            self._runtime_state = runtime_state
            if step is not None:
                self._step = step
            if step_detail is not None:
                self._step_detail = step_detail
            if waiting_for is not None:
                self._waiting_for = list(waiting_for)
            if progress is not None:
                self._progress = max(0, min(100, int(progress)))
            if clear_error:
                self._error = None
                self._error_code = None
            elif error is not None:
                self._error = error
                if error_code is not None:
                    self._error_code = error_code
        self._emit_state()

    def _new_session_id(self) -> str:
        with self._state_lock:
            self._session_epoch += 1
            self._session_id = f"sess-{self._session_epoch}-{uuid.uuid4().hex[:8]}"
            return self._session_id

    def status_dict(self) -> dict:
        """Return the exact shared runtime status JSON contract."""
        with self._state_lock:
            elapsed = (
                round(max(0.0, time.monotonic() - self._operation_started_at), 1)
                if self._operation_started_at is not None
                and self._runtime_state in ("STARTING", "SWITCHING", "STOPPING")
                else None
            )
            return {
                "runtime_state": self._runtime_state,
                "session_id": self._session_id,
                "active_profile": self._active_profile,
                "active_mode": self._active_mode,
                "operation_id": self._operation_id,
                "operation_action": self._operation_action,
                "step": self._step,
                "step_label_zh": STEP_LABELS_ZH.get(self._step, self._step),
                "step_detail": self._step_detail,
                "waiting_for": list(self._waiting_for),
                "steps": [dict(s) for s in self._steps],
                "elapsed_s": elapsed,
                "timeout_s": round(float(self._ready_timeout_s), 1),
                "progress": self._progress,
                "error": self._error,
                "error_code": self._error_code,
                "ros_domain_id": self._ros_domain_id,
                "allowed_profiles": [dict(item) for item in ALLOWED_PROFILES],
                "allowed_modes": [dict(item) for item in ALLOWED_MODES],
                "has_active_task": self._safe_has_active_task(),
                "has_active_recording": self._safe_has_active_recording(),
            }

    @staticmethod
    def validate_profile(profile: str | None) -> str:
        if profile is None or profile == "":
            return DEFAULT_PROFILE
        if not isinstance(profile, str) or profile not in ALLOWED_PROFILE_IDS:
            raise RuntimeValidationError(f"profile not in allowlist: {profile!r}")
        return profile

    @staticmethod
    def validate_mode(mode: str | None) -> str:
        # All runtime profiles share the PX4 SITL backend. Legacy callers may
        # still send KINEMATIC or OBSERVE_ONLY, but they are normalized here so
        # a scene switch cannot silently create a second control architecture.
        return DEFAULT_MODE

    def _check_active_work_guard(self, action: str, *, force: bool = False) -> None:
        if force:
            return
        active_task = self._safe_has_active_task()
        active_rec = self._safe_has_active_recording()
        if active_task or active_rec:
            reasons = []
            if active_task:
                reasons.append("active task")
            if active_rec:
                reasons.append("active recording")
            raise RuntimeConflictError(
                f"cannot {action} while {' and '.join(reasons)} in progress"
            )

    def _close_log_handle(self, handle) -> None:
        if handle is not None:
            try:
                handle.close()
            except OSError:
                pass

    def _cleanup_owned_processes(self) -> None:
        """Stop owned bridge first (to flush recording), then owned sim supervisor."""
        with self._state_lock:
            bridge_pgid = self._bridge_pgid
            sim_pgid = self._sim_pgid
            sim_pid = self._sim_pid
            bridge_log = self._bridge_log
            sim_log = self._sim_log
            self._bridge_proc = None
            self._bridge_pid = None
            self._bridge_pgid = None
            self._bridge_port = None
            self._bridge_log = None
            self._sim_proc = None
            self._sim_pid = None
            self._sim_pgid = None
            self._sim_log = None

        if bridge_pgid is not None:
            terminate_process_group(
                bridge_pgid,
                sigint_timeout=min(5.0, self._stop_sigint_timeout_s),
                sigterm_timeout=min(5.0, self._stop_sigterm_timeout_s),
            )
        if sim_pgid is not None:
            terminate_process_group(
                sim_pgid,
                sigint_timeout=self._stop_sigint_timeout_s,
                sigterm_timeout=self._stop_sigterm_timeout_s,
            )
        self._close_log_handle(bridge_log)
        self._close_log_handle(sim_log)

        existing = load_manifest(self.repo_root)
        if existing and sim_pid is not None and int(existing.get("pid", -1)) == sim_pid:
            manifest_path(self.repo_root).unlink(missing_ok=True)

    def _stop_monitor_thread(self) -> None:
        self._stop_monitor.set()
        thread = self._monitor_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        self._monitor_thread = None

    def _start_monitor_thread(self, session_id: str, profile_name: str, log_dir: Path) -> None:
        self._stop_monitor_thread()
        self._stop_monitor.clear()

        def _watch() -> None:
            while not self._stop_monitor.wait(0.5):
                with self._state_lock:
                    if self._session_id != session_id or self._runtime_state != "READY":
                        return
                    sim_proc = self._sim_proc
                    bridge_proc = self._bridge_proc
                sim_rc = sim_proc.poll() if sim_proc is not None else None
                bridge_rc = bridge_proc.poll() if bridge_proc is not None else None
                if sim_rc is None and bridge_rc is None:
                    continue
                # Check Mode A clean terminal exit.
                if sim_rc == 0 and profile_name in ("zone_a_exploration", "aws_warehouse", "ltu_cave"):
                    report_path = log_dir / "exploration.json"
                    try:
                        report = json.loads(report_path.read_text(encoding="utf-8"))
                    except (OSError, ValueError):
                        report = {}
                    if report.get("terminated"):
                        self._cleanup_owned_processes()
                        with self._state_lock:
                            if self._session_id != session_id:
                                return
                            self._session_id = None
                            self._active_profile = None
                            self._ros_domain_id = None
                            self._gazebo_master_uri = None
                            self._required_services = ()
                        self._set_state("IDLE", step="exploration_complete", progress=100, clear_error=True)
                        self._emit_session_change(None, "IDLE")
                        return
                if not self._op_lock.acquire(blocking=False):
                    return
                try:
                    with self._state_lock:
                        if self._session_id != session_id or self._runtime_state != "READY":
                            return
                    if sim_rc is not None:
                        detail = _read_last_log_line(log_dir / "supervisor.log")
                        msg = (
                            f"simulation supervisor exited unexpectedly (code={sim_rc}): {detail}"
                            if detail
                            else f"simulation supervisor exited unexpectedly (code={sim_rc})"
                        )
                    else:
                        detail = _read_last_log_line(log_dir / "bridge.log")
                        msg = (
                            f"ROS bridge exited unexpectedly (code={bridge_rc}): {detail}"
                            if detail
                            else f"ROS bridge exited unexpectedly (code={bridge_rc})"
                        )
                    self._cleanup_owned_processes()
                    self._set_state("ERROR", step="process_exited", progress=0, error=msg)
                    self._emit_session_change(session_id, "ERROR")
                finally:
                    self._op_lock.release()
                return

        self._monitor_thread = threading.Thread(target=_watch, name=f"rt-mon-{session_id}", daemon=True)
        self._monitor_thread.start()

    def _spawn_bridge(self, env: dict[str, str], port: int, log_dir: Path) -> subprocess.Popen:
        if self._bridge_launcher is not None:
            return self._bridge_launcher(env, port)
        cmd = [
            sys.executable,
            str(self.repo_root / "apps/ground_station/gateway/gateway.py"),
            "--role", "bridge",
            "--bridge-port", str(port),
        ]
        log_file = (log_dir / "bridge.log").open("w", encoding="utf-8")
        self._bridge_log = log_file
        return subprocess.Popen(
            cmd,
            cwd=self.repo_root,
            env=env,
            stdout=log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def _do_start(
        self,
        profile_name: str,
        mode: str,
        operation_id: str,
        *,
        initial_state: str = "STARTING",
        keep_steps: bool = False,
    ) -> dict:
        if not keep_steps:
            self._reset_steps((
                "preflight",
                "spawning_sim",
                "spawning_bridge",
                "waiting_sources",
                "waiting_services",
                "ready",
            ))
        t0 = time.monotonic()
        self._mark_step("preflight", "running", detail="检查依赖、地图资源与端口")
        try:
            profile = apply_env_profile_overrides(read_profile(self.repo_root, profile_name))
        except SystemExit as exc:
            msg = str(exc)
            self._mark_step("preflight", "failed", detail=msg, elapsed_s=time.monotonic() - t0)
            self._set_state("ERROR", step="profile_invalid", step_detail=msg, progress=0, error=msg, error_code="profile_invalid")
            self._emit_session_change(None, "ERROR")
            return self.status_dict()

        session_id = self._new_session_id()
        required_ros_services = profile_required_services(profile)
        required_service_names = profile_required_service_names(profile)
        with self._state_lock:
            self._operation_id = operation_id
            self._active_profile = profile_name
            self._active_mode = mode
            self._ros_domain_id = int(profile["ros_domain_id"])
            self._gazebo_master_uri = str(profile["gazebo_master_uri"])
            self._required_services = required_service_names
        base_pct = 20 if keep_steps else 8
        self._set_state(initial_state, step="preflight", step_detail="正在检查环境、Underlay、Overlay 与端口", progress=base_pct, clear_error=True)

        problems = preflight_problems(self.repo_root, profile, check_gcs_port=False, check_manifest=True)
        if problems:
            msg = "; ".join(problems)
            self._mark_step("preflight", "failed", detail=msg, elapsed_s=time.monotonic() - t0)
            self._set_state("ERROR", step="preflight_failed", step_detail=msg, progress=0, error=msg, error_code="preflight_failed")
            self._emit_session_change(session_id, "ERROR")
            return self.status_dict()
        self._mark_step("preflight", "done", detail="预检通过", elapsed_s=time.monotonic() - t0)

        log_dir = state_dir(self.repo_root) / f"{profile_name}_{timestamp_tag()}"
        log_dir.mkdir(parents=True, exist_ok=True)
        with self._state_lock:
            self._log_dir = str(log_dir)

        env = runtime_environment(self.repo_root, profile, log_dir)
        env["GCS_MODE"] = mode
        if mode == "SITL_CONTROL":
            # PX4's Micro XRCE-DDS agent and the bridge must share the
            # non-localhost DDS discovery setting used by Phase 2 SITL.
            env["ROS_LOCALHOST_ONLY"] = "0"
        env["GCS_REQUIRED_SERVICES"] = ",".join(required_service_names)
        env["GCS_SESSION_ID"] = session_id
        env["GCS_VERTICAL_PAD"] = "1" if mode == "SITL_CONTROL" else "0"
        sx, sy, sz = profile["spawn_world"]
        env["GCS_HOME_WORLD"] = f"{sx},{sy},{sz},0"
        if profile.get("mission_config"):
            env["GCS_MISSION_MANIFEST"] = str((self.repo_root / profile["mission_config"]).resolve())

        try:
            env = sourced_environment(self.repo_root, env)
        except (OSError, subprocess.SubprocessError) as exc:
            self._mark_step("preflight", "failed", detail=str(exc), elapsed_s=time.monotonic() - t0)
            self._set_state("ERROR", step="env_source_failed", step_detail=str(exc), progress=0, error=str(exc), error_code="env_source_failed")
            self._emit_session_change(session_id, "ERROR")
            return self.status_dict()

        b_port = self._fixed_bridge_port if self._fixed_bridge_port is not None else pick_free_port()
        profile = dict(profile)
        profile["_runtime_mode"] = mode
        sim_cmd = _sim_command(self.repo_root, profile, log_dir, no_gateway=True)
        t_sim = time.monotonic()
        self._mark_step("spawning_sim", "running", detail=f"ROS Domain {profile['ros_domain_id']}")
        self._set_state(initial_state, step="spawning_sim", step_detail=f"启动 Gazebo 与 {profile_name} 仿真栈", progress=30 if keep_steps else 22)

        try:
            sim_log = (log_dir / "supervisor.log").open("w", encoding="utf-8")
            self._sim_log = sim_log
            sim_proc = subprocess.Popen(
                sim_cmd,
                cwd=self.repo_root,
                env=env,
                stdout=sim_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            with self._state_lock:
                self._sim_proc = sim_proc
                self._sim_pid = sim_proc.pid
                self._sim_pgid = os.getpgid(sim_proc.pid)
            self._mark_step("spawning_sim", "done", detail=f"PID {sim_proc.pid}", elapsed_s=time.monotonic() - t_sim)

            if mode == "SITL_CONTROL":
                marker = log_dir / "sitl_ready.json"
                deadline = time.monotonic() + 210.0
                while time.monotonic() < deadline and not marker.is_file():
                    if sim_proc.poll() is not None:
                        raise RuntimeError(f"SITL runtime exited during PX4 startup (code={sim_proc.returncode})")
                    time.sleep(0.5)
                if not marker.is_file():
                    raise RuntimeError("timeout waiting for SITL runtime readiness marker")
                try:
                    sitl_meta = json.loads(marker.read_text(encoding="utf-8"))
                    px4_log_root = Path(sitl_meta["px4_log_root"]).resolve()
                except (OSError, ValueError, KeyError) as exc:
                    raise RuntimeError(f"invalid SITL readiness marker: {exc}") from exc
                if not px4_log_root.is_dir():
                    raise RuntimeError(f"PX4 Logger directory is unavailable: {px4_log_root}")
                env["PX4_LOG_ROOT"] = str(px4_log_root)
                (log_dir / "px4_log_root").write_text(str(px4_log_root) + "\n", encoding="utf-8")
                if sitl_meta.get("gcs_core_url"):
                    env["GCS_CORE_URL"] = str(sitl_meta["gcs_core_url"])

            t_br = time.monotonic()
            self._mark_step("spawning_bridge", "running", detail=f"桥接端口 {b_port}")
            self._set_state(initial_state, step="spawning_bridge", step_detail=f"启动 ROS 2 桥接进程 (端口 {b_port})", progress=42 if keep_steps else 35)
            bridge_proc = self._spawn_bridge(env, b_port, log_dir)
            with self._state_lock:
                self._bridge_proc = bridge_proc
                self._bridge_pid = bridge_proc.pid
                self._bridge_pgid = os.getpgid(bridge_proc.pid)
                self._bridge_port = b_port
            self._mark_step("spawning_bridge", "done", detail=f"PID {bridge_proc.pid}", elapsed_s=time.monotonic() - t_br)

            manifest = {
                "pid": sim_proc.pid,
                "pid_start_ticks": (_proc_stat(sim_proc.pid) or ("?", 0))[1],
                "pgid": self._sim_pgid,
                "bridge_pid": bridge_proc.pid,
                "bridge_pgid": self._bridge_pgid,
                "bridge_port": b_port,
                "session_id": session_id,
                "profile": profile_name,
                "mode": mode,
                "ros_domain_id": profile["ros_domain_id"],
                "gazebo_master_uri": profile["gazebo_master_uri"],
                "gcs_port": profile["gcs_port"],
                "log_dir": str(log_dir),
                "started_at": time.time(),
                "required_services": list(required_service_names),
                "command": sim_cmd,
                "state": initial_state,
            }
            manifest_path(self.repo_root).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

            t_wait = time.monotonic()
            self._mark_step("waiting_sources", "running", detail="等待传感器与里程计话题")
            self._set_state(
                initial_state,
                step="waiting_sources",
                step_detail="等待 Gazebo 时钟、点云、相机与定位数据",
                waiting_for=[SOURCE_LABELS_ZH.get(n, n) for n in REQUIRED_SOURCES],
                progress=46,
            )
            deadline = time.monotonic() + self._ready_timeout_s
            ready = False
            last_health: dict = {}
            sources_done = False
            while time.monotonic() < deadline:
                if sim_proc.poll() is not None:
                    raise RuntimeError(f"simulation exited during startup (code={sim_proc.returncode})")
                if bridge_proc.poll() is not None:
                    raise RuntimeError(f"ROS bridge exited during startup (code={bridge_proc.returncode})")
                b_ok, last_health = bridge_ready(b_port, required_service_names)
                sources_map = last_health.get("sources", {}) if isinstance(last_health, dict) else {}
                services_map = last_health.get("services", {}) if isinstance(last_health, dict) else {}
                missing_src = [n for n in REQUIRED_SOURCES if not (sources_map.get(n) or {}).get("online", False)]
                missing_srv = [n for n in required_service_names if not services_map.get(n, False)]
                src_ratio = (len(REQUIRED_SOURCES) - len(missing_src)) / max(1, len(REQUIRED_SOURCES))
                srv_ratio = (len(required_service_names) - len(missing_srv)) / max(1, len(required_service_names))
                pct = 45 + int(25 * src_ratio) + int(25 * srv_ratio)
                if not missing_src and not sources_done:
                    sources_done = True
                    self._mark_step("waiting_sources", "done", detail=f"{len(REQUIRED_SOURCES)}/{len(REQUIRED_SOURCES)} 在线", elapsed_s=time.monotonic() - t_wait)
                    self._mark_step("waiting_services", "running", detail="等待 ROS 业务服务与地图")
                if not sources_done:
                    waiting_labels = [SOURCE_LABELS_ZH.get(n, n) for n in missing_src]
                    self._set_state(
                        initial_state,
                        step="waiting_sources",
                        step_detail=f"数据源 {len(REQUIRED_SOURCES) - len(missing_src)}/{len(REQUIRED_SOURCES)} 已就绪",
                        waiting_for=waiting_labels,
                        progress=min(95, pct),
                    )
                else:
                    waiting_labels = [SERVICE_LABELS_ZH.get(n, n) for n in missing_srv]
                    self._set_state(
                        initial_state,
                        step="waiting_services",
                        step_detail=f"ROS 服务 {len(required_service_names) - len(missing_srv)}/{len(required_service_names)} 已就绪",
                        waiting_for=waiting_labels,
                        progress=min(97, pct),
                    )
                if b_ok and ros_services_ready(self.repo_root, env, required_ros_services):
                    if not sources_done:
                        self._mark_step("waiting_sources", "done", detail=f"{len(REQUIRED_SOURCES)}/{len(REQUIRED_SOURCES)} 在线", elapsed_s=time.monotonic() - t_wait)
                    self._mark_step("waiting_services", "done", detail=f"{len(required_service_names)}/{len(required_service_names)} 就绪", elapsed_s=time.monotonic() - t_wait)
                    ready = True
                    break
                time.sleep(0.5)

            if not ready:
                detail = ""
                if isinstance(last_health, dict):
                    missing_src = [name for name in REQUIRED_SOURCES if name not in last_health.get("sources", {})]
                    services_map = last_health.get("services", {})
                    missing_srv = [name for name in required_service_names if not services_map.get(name, False)]
                    parts = []
                    if missing_src:
                        parts.append(f"missing sources={missing_src}")
                    if missing_srv:
                        parts.append(f"missing services={missing_srv}")
                    if parts:
                        detail = f" ({'; '.join(parts)})"
                cur_step = "waiting_services" if sources_done else "waiting_sources"
                self._mark_step(cur_step, "failed", detail=detail.strip() or "等待超时", elapsed_s=time.monotonic() - t_wait)
                raise RuntimeError(
                    f"timed out waiting for simulation/services after {self._ready_timeout_s:.0f}s{detail}"
                )

            manifest["state"] = "READY"
            manifest["ready_at"] = time.time()
            manifest_path(self.repo_root).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
            self._mark_step("ready", "done", detail=f"总耗时 {time.monotonic() - t0:.1f}s", elapsed_s=time.monotonic() - t0)
            self._set_state("READY", step="ready", step_detail="全部数据源与服务已就绪", waiting_for=[], progress=100, clear_error=True)
            self._emit_session_change(session_id, "READY")
            self._start_monitor_thread(session_id, profile_name, log_dir)
            return self.status_dict()
        except Exception as exc:
            self._cleanup_owned_processes()
            self._set_state("ERROR", step="start_failed", step_detail=str(exc), waiting_for=[], progress=0, error=str(exc), error_code="start_failed")
            self._emit_session_change(session_id, "ERROR")
            return self.status_dict()

    def _do_stop(self, operation_id: str, *, reason: str = "STOP") -> dict:
        self._reset_steps((
            "stopping_bridge",
            "stopping_sim",
            "stopping_cleanup",
        ))
        self._stop_monitor_thread()
        with self._state_lock:
            self._operation_id = operation_id
            self._operation_action = "STOP"
        t0 = time.monotonic()
        self._mark_step("stopping_bridge", "running", detail="停止 ROS 桥接与录像保存")
        self._set_state("STOPPING", step="stopping_bridge", step_detail="正在停止 ROS 2 桥接进程并保存档案", progress=25, clear_error=True)

        with self._state_lock:
            bridge_pgid = self._bridge_pgid
            sim_pgid = self._sim_pgid
            sim_pid = self._sim_pid
            bridge_log = self._bridge_log
            sim_log = self._sim_log
            self._bridge_proc = None
            self._bridge_pid = None
            self._bridge_pgid = None
            self._bridge_port = None
            self._bridge_log = None
            self._sim_proc = None
            self._sim_pid = None
            self._sim_pgid = None
            self._sim_log = None

        if bridge_pgid is not None:
            terminate_process_group(
                bridge_pgid,
                sigint_timeout=min(5.0, self._stop_sigint_timeout_s),
                sigterm_timeout=min(5.0, self._stop_sigterm_timeout_s),
            )
        self._mark_step("stopping_bridge", "done", detail="桥接已退出", elapsed_s=time.monotonic() - t0)

        t1 = time.monotonic()
        self._mark_step("stopping_sim", "running", detail="发送退出信号至 Gazebo 与业务节点")
        self._set_state("STOPPING", step="stopping_sim", step_detail="正在优雅退出 Gazebo 与 ROS 2 节点", progress=60)
        if sim_pgid is not None:
            terminate_process_group(
                sim_pgid,
                sigint_timeout=self._stop_sigint_timeout_s,
                sigterm_timeout=self._stop_sigterm_timeout_s,
            )
        self._mark_step("stopping_sim", "done", detail="仿真已退出", elapsed_s=time.monotonic() - t1)

        t2 = time.monotonic()
        self._mark_step("stopping_cleanup", "running", detail="释放端口、关闭日志与更新清单")
        self._set_state("STOPPING", step="stopping_cleanup", step_detail="正在清理临时资源与释放端口", progress=88)
        self._close_log_handle(bridge_log)
        self._close_log_handle(sim_log)
        existing = load_manifest(self.repo_root)
        if existing and sim_pid is not None and int(existing.get("pid", -1)) == sim_pid:
            manifest_path(self.repo_root).unlink(missing_ok=True)
        self._mark_step("stopping_cleanup", "done", detail="资源清理完成", elapsed_s=time.monotonic() - t2)

        with self._state_lock:
            self._session_id = None
            self._active_profile = None
            self._ros_domain_id = None
            self._gazebo_master_uri = None
            self._required_services = ()
        self._set_state("IDLE", step="idle", step_detail="仿真已安全停止，档案与日志已保留", waiting_for=[], progress=0, clear_error=True)
        self._emit_session_change(None, "IDLE")
        return self.status_dict()

    def start_scenario(self, profile: str = DEFAULT_PROFILE, mode: str = DEFAULT_MODE) -> dict:
        profile_name = self.validate_profile(profile)
        mode_name = self.validate_mode(mode)
        if not self._op_lock.acquire(blocking=False):
            raise RuntimeConflictError("runtime operation already in progress")
        try:
            with self._state_lock:
                if self._runtime_state == "READY":
                    raise RuntimeConflictError("scenario already running; use SWITCH or RESTART")
            op_id = f"op-{uuid.uuid4().hex[:8]}"
            return self._do_start(profile_name, mode_name, op_id, initial_state="STARTING")
        finally:
            self._op_lock.release()

    def stop_scenario(self, *, reason: str = "STOP", force: bool = False) -> dict:
        self._check_active_work_guard("stop", force=force)
        if not self._op_lock.acquire(blocking=False):
            raise RuntimeConflictError("runtime operation already in progress")
        try:
            op_id = f"op-{uuid.uuid4().hex[:8]}"
            return self._do_stop(op_id, reason=reason)
        finally:
            self._op_lock.release()

    def switch_scenario(self, profile: str, mode: str | None = None, *, force: bool = False) -> dict:
        profile_name = self.validate_profile(profile)
        mode_name = self.validate_mode(mode if mode is not None else self._active_mode)
        self._check_active_work_guard("switch", force=force)
        if not self._op_lock.acquire(blocking=False):
            raise RuntimeConflictError("runtime operation already in progress")
        try:
            op_id = f"op-{uuid.uuid4().hex[:8]}"
            self._stop_monitor_thread()
            with self._state_lock:
                self._operation_id = op_id
            self._set_state("SWITCHING", step="stopping_previous", progress=10, clear_error=True)
            self._cleanup_owned_processes()
            self._emit_session_change(None, "SWITCHING")
            return self._do_start(profile_name, mode_name, op_id, initial_state="SWITCHING")
        finally:
            self._op_lock.release()

    def restart_scenario(self, *, force: bool = False) -> dict:
        with self._state_lock:
            profile_name = self._active_profile or DEFAULT_PROFILE
            mode_name = self._active_mode or DEFAULT_MODE
        return self.switch_scenario(profile_name, mode_name, force=force)

    def control(
        self,
        action: str,
        request_id: str,
        profile: str | None = None,
        mode: str | None = None,
    ) -> dict:
        """Validate and dispatch an async runtime lifecycle transition."""
        if not isinstance(action, str) or action not in ALLOWED_ACTIONS:
            raise RuntimeValidationError(f"unsupported action: {action!r}")
        if not isinstance(request_id, str) or not request_id.strip():
            raise RuntimeValidationError("request_id must be a non-empty string")
        target_profile = self.validate_profile(profile) if action in ("START", "SWITCH") else (
            self.validate_profile(profile) if profile is not None else (self._active_profile or DEFAULT_PROFILE)
        )
        target_mode = self.validate_mode(mode) if mode is not None else (self._active_mode or DEFAULT_MODE)

        if self._op_lock.locked():
            raise RuntimeConflictError("runtime operation already in progress")
        with self._state_lock:
            cur_state = self._runtime_state
            if cur_state in ("STARTING", "SWITCHING", "STOPPING"):
                raise RuntimeConflictError(f"runtime is busy ({cur_state})")
            if action == "START" and cur_state == "READY":
                raise RuntimeConflictError("scenario already running; use SWITCH or RESTART")
            if action == "STOP" and cur_state == "IDLE":
                raise RuntimeConflictError("no active scenario to stop")

        if action in ("STOP", "SWITCH", "RESTART"):
            self._check_active_work_guard(action.lower())

        op_id = f"op-{request_id.strip()[:32]}-{uuid.uuid4().hex[:6]}"
        next_state = {
            "START": "STARTING",
            "STOP": "STOPPING",
            "SWITCH": "SWITCHING",
            "RESTART": "SWITCHING",
        }[action]

        if not self._op_lock.acquire(blocking=False):
            raise RuntimeConflictError("runtime operation already in progress")

        with self._state_lock:
            self._operation_id = op_id
            self._operation_action = action
            self._runtime_state = next_state
            self._step = "queued"
            self._step_detail = "已接受请求，正在启动后台操作"
            self._progress = 5
            self._error = None
            self._error_code = None
        self._emit_state()

        def _runner() -> None:
            try:
                if action == "START":
                    self._do_start(target_profile, target_mode, op_id, initial_state="STARTING")
                elif action == "STOP":
                    self._do_stop(op_id, reason="STOP")
                elif action in ("SWITCH", "RESTART"):
                    self._reset_steps((
                        "stopping_previous",
                        "preflight",
                        "spawning_sim",
                        "spawning_bridge",
                        "waiting_sources",
                        "waiting_services",
                        "ready",
                    ))
                    t_prev = time.monotonic()
                    self._stop_monitor_thread()
                    self._mark_step("stopping_previous", "running", detail="停止旧场景并保留历史档案")
                    self._set_state("SWITCHING", step="stopping_previous", step_detail="正在安全退出上一场景", progress=10, clear_error=True)
                    self._cleanup_owned_processes()
                    self._mark_step("stopping_previous", "done", detail="旧场景已退出", elapsed_s=time.monotonic() - t_prev)
                    self._emit_session_change(None, "SWITCHING")
                    self._do_start(target_profile, target_mode, op_id, initial_state="SWITCHING", keep_steps=True)
            finally:
                self._op_lock.release()

        threading.Thread(target=_runner, name=f"rt-{action.lower()}-{op_id}", daemon=True).start()
        return {
            "ok": True,
            "pending": True,
            "operation_id": op_id,
            "runtime_state": next_state,
        }

    def shutdown(self) -> None:
        """Stop monitor and gracefully terminate any owned scenario processes."""
        self._stop_monitor_thread()
        with self._op_lock:
            self._cleanup_owned_processes()
            with self._state_lock:
                self._session_id = None
                self._active_profile = None
                self._ros_domain_id = None
                self._gazebo_master_uri = None
                self._required_services = ()
                self._runtime_state = "IDLE"
                self._step = "shutdown"
                self._progress = 0


def start(root: Path, profile: dict) -> int:
    if preflight(root, profile):
        return 2
    runtime = state_dir(root)
    log_dir = runtime / f"{profile['profile']}_{timestamp_tag()}"
    log_dir.mkdir(parents=True, exist_ok=True)
    env = runtime_environment(root, profile, log_dir)
    required_services = profile_required_services(profile)
    service_names = profile_required_service_names(profile)
    env["GCS_REQUIRED_SERVICES"] = ",".join(service_names)
    env = sourced_environment(root, env)
    command = _sim_command(root, profile, log_dir, no_gateway=False)
    output = (log_dir / "supervisor.log").open("w", encoding="utf-8")
    proc = subprocess.Popen(
        command, cwd=root, env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
    )
    pgid = os.getpgid(proc.pid)
    manifest = {
        "pid": proc.pid,
        "pid_start_ticks": (_proc_stat(proc.pid) or ("?", 0))[1],
        "pgid": pgid,
        "profile": profile["profile"],
        "mode": "SITL_CONTROL",
        "ros_domain_id": profile["ros_domain_id"],
        "gazebo_master_uri": profile["gazebo_master_uri"],
        "gcs_port": profile["gcs_port"],
        "log_dir": str(log_dir),
        "started_at": time.time(),
        "required_services": list(service_names),
        "command": command,
    }
    manifest_path(root).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    deadline = time.monotonic() + 60
    ready = False
    details = {}
    while time.monotonic() < deadline and proc.poll() is None:
        ready, details = gateway_ready(int(profile["gcs_port"]), service_names)
        ready = ready and ros_services_ready(root, env, required_services)
        if ready:
            break
        time.sleep(1)
    manifest["state"] = "READY" if ready else "ERROR"
    manifest["ready_at"] = time.time() if ready else None
    manifest_path(root).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "state": manifest["state"],
        "pid": proc.pid,
        "profile": profile["profile"],
        "log_dir": str(log_dir),
        "gateway": details,
    }, ensure_ascii=False))
    if not ready:
        stop(root)
        return 1
    return 0


def status(root: Path) -> int:
    manifest = load_manifest(root)
    if not manifest:
        print(json.dumps({"state": "STOPPED"}))
        return 0
    required_services = manifest_required_service_names(manifest)
    pid = int(manifest["pid"])
    pgid = int(manifest.get("pgid") or pid)
    alive = manifest_owner_alive(manifest)
    gateway_ok, details = (
        gateway_ready(int(manifest.get("gcs_port", 0)), required_services) if alive else (False, {})
    )
    state = "READY" if alive and gateway_ok else "DEGRADED" if alive else "STOPPED"
    print(json.dumps(
        {**manifest, "state": state, "pid_alive": pid_alive(pid), "pgid_alive": process_group_alive(pgid), "gateway": details},
        ensure_ascii=False,
        indent=2,
    ))
    return 0


def stop(root: Path) -> int:
    manifest = load_manifest(root)
    if not manifest:
        print(json.dumps({"state": "STOPPED"}))
        return 0
    pid = int(manifest["pid"])
    pgid = int(manifest.get("pgid") or pid)
    bridge_pgid = manifest.get("bridge_pgid")
    escalation = "ALREADY_EXITED"
    if isinstance(bridge_pgid, int) and bridge_pgid > 0:
        terminate_process_group(bridge_pgid, sigint_timeout=5.0, sigterm_timeout=5.0)
    if manifest_owner_alive(manifest):
        escalation = terminate_process_group(pgid, sigint_timeout=15.0, sigterm_timeout=10.0)
    manifest_path(root).unlink(missing_ok=True)
    print(json.dumps({"state": "STOPPED", "pid": pid, "pgid": pgid, "escalation": escalation}))
    return 0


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


def _read_last_log_line(log_path: Path, max_len: int = 240) -> str:
    """Return the last non-empty line from a process log file for failure diagnostics."""
    try:
        lines = [line.strip() for line in log_path.read_text(encoding="utf-8", errors="ignore").splitlines() if line.strip()]
    except OSError:
        return ""
    if not lines:
        return ""
    for line in reversed(lines):
        if any(tok in line.lower() for tok in ("failed", "error", "traceback", "exception", "exited")):
            return line[:max_len]
    return lines[-1][:max_len]


def apply_env_profile_overrides(profile: dict) -> dict:
    """Apply optional isolated runtime overrides from SKY_SENTINEL_* env vars."""
    raw_domain = os.environ.get("SKY_SENTINEL_ROS_DOMAIN_ID", "").strip()
    raw_gcs_port = os.environ.get("SKY_SENTINEL_GCS_PORT", "").strip()
    raw_gz_uri = os.environ.get("SKY_SENTINEL_GAZEBO_MASTER_URI", "").strip()
    raw_archive = os.environ.get("SKY_SENTINEL_ARCHIVE_DIR", "").strip()
    raw_evidence = os.environ.get("SKY_SENTINEL_EVIDENCE_DIR", "").strip()
    try:
        ros_domain_id = int(raw_domain) if raw_domain else None
    except ValueError as exc:
        raise SystemExit(f"invalid SKY_SENTINEL_ROS_DOMAIN_ID: {raw_domain!r}") from exc
    try:
        gcs_port = int(raw_gcs_port) if raw_gcs_port else None
    except ValueError as exc:
        raise SystemExit(f"invalid SKY_SENTINEL_GCS_PORT: {raw_gcs_port!r}") from exc
    return apply_profile_overrides(
        profile,
        ros_domain_id=ros_domain_id,
        gcs_port=gcs_port,
        gazebo_master_uri=raw_gz_uri or None,
        archive_dir=raw_archive or None,
        evidence_dir=raw_evidence or None,
    )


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
    return {
        "preflight": lambda: preflight(root, profile),
        "start": lambda: start(root, profile),
        "status": lambda: status(root),
        "stop": lambda: stop(root),
    }[args.command]()


if __name__ == "__main__":
    raise SystemExit(main())
