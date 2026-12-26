#!/usr/bin/env python3
"""Opt-in Level-4 (L4) PX4 SITL simulation acceptance runner & ULog auditor.

Scope & Safety:
- PX4 SITL SIMULATION ONLY. Real hardware / physical flight is strictly out of scope.
- Fails closed if any repo config sets ``enable_real_control: true``.
- Launches an isolated Resident Gateway instance on a free port with dedicated
  runtime/archive directories and stops only the owned process group.
- Verifies:
  1. Config safety lock (``enable_real_control == false``).
  2. Live runtime health gates via ``/api/health`` (all required sources & services online,
     no failsafe, ``ekf_ev_active``).
  3. Runtime ROS 2 architecture boundaries (Mission does not publish ``/planning/pos_cmd``
     or ``/fmu/in/*``; ``/fmu/in/trajectory_setpoint`` has at most one authorized owner).
  4. Zone C end-to-end ``PT1..PT5`` custom inspection via ``POST /api/control/mission``,
     manifest integrity check, and terminal ``COMPLETED`` (5/5 completed, 0 failed,
     ``returned_home == true``).
  5. Automated PX4 ULog & ``px4.log`` audit (monotonic ``vehicle_visual_odometry``,
     zero ``vision_data_stopped`` transitions, zero airborne EKF resets, zero failsafe
     while armed, zero dead reckoning, zero timesync jumps).

Usage:
  python3 scripts/l4_sitl_acceptance.py audit-ulog <path.ulg> [--px4-log <px4.log>] [--output-json <out.json>]
  python3 scripts/l4_sitl_acceptance.py run [--output-json <out.json>] [--runtime-dir <dir>] [--mission-timeout-s 480]
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

REPO_ROOT = Path(__file__).resolve().parents[1]

# Validated corridor inspection points in Zone C (same coordinates verified via Chrome UI).
DEFAULT_ZONE_C_TARGETS: list[dict[str, object]] = [
    {"device_id": "PT1", "x": 13.81, "y": 17.61, "z": 2.06, "yaw": 0.0},
    {"device_id": "PT2", "x": 15.82, "y": 17.61, "z": 2.06, "yaw": 0.0},
    {"device_id": "PT3", "x": 17.82, "y": 17.61, "z": 2.06, "yaw": 0.0},
    {"device_id": "PT4", "x": 13.81, "y": 18.62, "z": 2.06, "yaw": 0.0},
    {"device_id": "PT5", "x": 15.82, "y": 18.62, "z": 2.06, "yaw": 0.0},
]

_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _pick_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _get_json(base: str, path: str, timeout: float = 5.0) -> tuple[int, dict]:
    req = urllib.request.Request(f"{base}{path}", method="GET")
    with _NO_PROXY_OPENER.open(req, timeout=timeout) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))


def _post_json(base: str, path: str, payload: dict, timeout: float = 20.0) -> tuple[int, dict]:
    req = urllib.request.Request(
        f"{base}{path}",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with _NO_PROXY_OPENER.open(req, timeout=timeout) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"HTTP {exc.code} on {path}: {body}") from exc


def _check_enable_real_control_false(repo_root: Path) -> dict:
    """Fail-closed check that no repo config enables real hardware control."""
    violations: list[str] = []
    checked = 0
    for root in (repo_root / "config", repo_root / "drone_ws" / "src"):
        if not root.exists():
            continue
        for json_path in sorted(root.rglob("*.json")):
            if "__pycache__" in json_path.parts:
                continue
            checked += 1
            try:
                data = json.loads(json_path.read_text(encoding="utf-8"))
            except Exception:
                continue
            if isinstance(data, dict) and "enable_real_control" in data and data["enable_real_control"] is not False:
                violations.append(str(json_path.relative_to(repo_root)))
        if yaml is not None:
            for yaml_path in sorted(root.rglob("*.yaml")):
                if "__pycache__" in yaml_path.parts:
                    continue
                checked += 1
                try:
                    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
                except Exception:
                    continue
                if not isinstance(data, dict):
                    continue
                stack = [data]
                while stack:
                    cur = stack.pop()
                    for k, v in cur.items():
                        if k == "enable_real_control" and v is True:
                            violations.append(str(yaml_path.relative_to(repo_root)))
                        elif isinstance(v, dict):
                            stack.append(v)
    return {"checked_files": checked, "violations": violations, "ok": not violations}


def _count_rising_edges(arr) -> int:
    if len(arr) < 2:
        return 0
    edges = 0
    prev = bool(arr[0] > 0)
    for val in arr[1:]:
        cur = bool(val > 0)
        if cur and not prev:
            edges += 1
        prev = cur
    return edges


def audit_ulog(
    ulog_path: Path,
    *,
    px4_log_path: Path | None = None,
) -> dict:
    """Audit a PX4 ULog (and optional px4.log) against L4 SITL stability gates."""
    try:
        import numpy as np
        from pyulog import ULog
    except ImportError as exc:
        raise RuntimeError(f"pyulog and numpy are required for ULog audit: {exc}") from exc

    if not ulog_path.is_file():
        raise FileNotFoundError(f"ULog not found: {ulog_path}")

    u = ULog(str(ulog_path))
    ds = {d.name: d.data for d in u.data_list}
    report: dict[str, object] = {
        "ulog_path": str(ulog_path),
        "size_bytes": ulog_path.stat().st_size,
        "datasets": len(ds),
    }

    # 1. External vision input monotonicity & cadence.
    ev_info = None
    if "vehicle_visual_odometry" in ds:
        ts = ds["vehicle_visual_odometry"]["timestamp"].astype(np.int64)
        dt_ms = np.diff(ts) / 1000.0
        ev_info = {
            "samples": int(len(ts)),
            "neg_dt": int(np.sum(dt_ms < 0)),
            "zero_dt": int(np.sum(dt_ms == 0)),
            "median_dt_ms": round(float(np.median(dt_ms)), 2) if len(dt_ms) else None,
            "p99_dt_ms": round(float(np.percentile(dt_ms, 99)), 2) if len(dt_ms) else None,
            "max_dt_ms": round(float(np.max(dt_ms)), 2) if len(dt_ms) else None,
            "gt_200ms": int(np.sum(dt_ms > 200.0)),
        }
    report["vehicle_visual_odometry"] = ev_info

    # 2. Armed window & failsafe check.
    arm_t0 = arm_t1 = None
    status_info = None
    if "vehicle_status" in ds:
        vs = ds["vehicle_status"]
        ts = vs["timestamp"].astype(np.int64)
        armed = vs["arming_state"] == 2
        if np.any(armed):
            arm_t0 = int(ts[armed][0])
            arm_t1 = int(ts[armed][-1])
        failsafe = vs["failsafe"].astype(bool)
        status_info = {
            "armed_duration_s": round((arm_t1 - arm_t0) / 1e6, 2) if arm_t0 is not None else 0.0,
            "failsafe_during_armed": int(np.sum(failsafe & armed)),
            "nav_states_armed": sorted(int(x) for x in set(vs["nav_state"][armed])) if np.any(armed) else [],
            "final_arming_state": int(vs["arming_state"][-1]) if len(vs["arming_state"]) else None,
        }
    report["vehicle_status"] = status_info

    # 3. Estimator event flags (note: PX4 latches these booleans; check rising edges during armed window).
    est_events: dict[str, dict[str, int]] = {}
    if "estimator_event_flags" in ds:
        ef = ds["estimator_event_flags"]
        ts = ef["timestamp"].astype(np.int64)
        mask = (ts >= arm_t0) & (ts <= arm_t1) if arm_t0 is not None else np.ones(len(ts), dtype=bool)
        for key in (
            "vision_data_stopped",
            "starting_vision_pos_fusion",
            "reset_pos_to_vision",
            "reset_hgt_to_ev",
            "reset_pos_to_last_known",
        ):
            if key in ef:
                arr = ef[key][mask]
                est_events[key] = {
                    "samples_high": int(np.sum(arr > 0)),
                    "rising_edges": _count_rising_edges(arr),
                    "initial_high": int(bool(len(arr) and arr[0] > 0)),
                }
    report["estimator_event_flags"] = est_events

    # 4. Estimator status flags & dead reckoning duration during armed window.
    est_flags: dict[str, object] = {}
    if "estimator_status_flags" in ds:
        sf = ds["estimator_status_flags"]
        ts = sf["timestamp"].astype(np.int64)
        mask = (ts >= arm_t0) & (ts <= arm_t1) if arm_t0 is not None else np.ones(len(ts), dtype=bool)
        for key in ("cs_ev_pos", "cs_ev_hgt", "cs_inertial_dead_reckoning"):
            if key in sf:
                arr = sf[key][mask]
                est_flags[key] = {
                    "count_1": int(np.sum(arr > 0)),
                    "count_0": int(np.sum(arr == 0)),
                    "total": int(len(arr)),
                }
        if "cs_inertial_dead_reckoning" in sf and np.any(mask):
            t_m = ts[mask]
            dr = sf["cs_inertial_dead_reckoning"][mask] > 0
            dur = 0.0
            for idx in range(len(dr) - 1):
                if dr[idx]:
                    dur += (int(t_m[idx + 1]) - int(t_m[idx])) / 1e6
            est_flags["dead_reckoning_duration_s"] = round(dur, 3)
    report["estimator_status_flags"] = est_flags

    # 5. Airborne local position reset counters (skip grounded pre-takeoff / post-landing).
    airborne_resets: dict[str, list[dict[str, object]]] = {}
    if "vehicle_local_position" in ds:
        lp = ds["vehicle_local_position"]
        ts = lp["timestamp"].astype(np.int64)
        air = (ts >= arm_t0) & (ts <= arm_t1) if arm_t0 is not None else np.zeros(len(ts), dtype=bool)
        if "vehicle_land_detected" in ds:
            ld = ds["vehicle_land_detected"]
            in_air = ld["landed"] == 0
            if np.any(in_air):
                t_ld = ld["timestamp"].astype(np.int64)
                air = air & (ts >= int(t_ld[in_air][0])) & (ts <= int(t_ld[in_air][-1]))
        for key in ("xy_reset_counter", "z_reset_counter", "heading_reset_counter"):
            changes: list[dict[str, object]] = []
            if key in lp and np.any(air):
                c = lp[key][air]
                t_a = ts[air]
                for idx in range(1, len(c)):
                    if c[idx] != c[idx - 1]:
                        changes.append({
                            "t_armed_s": round((int(t_a[idx]) - (arm_t0 or 0)) / 1e6, 2),
                            "from": int(c[idx - 1]),
                            "to": int(c[idx]),
                        })
            airborne_resets[key] = changes
    report["airborne_resets"] = airborne_resets

    # 6. ekf2_timestamps check (if present).
    ekf2_ts_info = None
    if "ekf2_timestamps" in ds and "timestamp" in ds["ekf2_timestamps"]:
        ts = ds["ekf2_timestamps"]["timestamp"].astype(np.int64)
        dt_ms = np.diff(ts) / 1000.0
        ekf2_ts_info = {
            "samples": int(len(ts)),
            "neg_dt": int(np.sum(dt_ms < 0)),
            "zero_dt": int(np.sum(dt_ms == 0)),
            "max_dt_ms": round(float(np.max(dt_ms)), 2) if len(dt_ms) else None,
        }
    report["ekf2_timestamps"] = ekf2_ts_info

    # 7. px4.log timesync jump check.
    timesync_jumps = 0
    px4_log_lines: list[str] = []
    if px4_log_path and px4_log_path.is_file():
        text = px4_log_path.read_text(encoding="utf-8", errors="replace")
        for line in text.splitlines():
            if "Time jump detected" in line or "timesync" in line.lower() and "reset" in line.lower():
                timesync_jumps += 1
                px4_log_lines.append(line.strip())
    report["px4_log"] = {
        "path": str(px4_log_path) if px4_log_path else None,
        "timesync_jumps": timesync_jumps,
        "matched_lines": px4_log_lines[:20],
    }

    # Gate evaluation.
    failures: list[str] = []
    if ev_info is None or ev_info["samples"] == 0:
        failures.append("missing vehicle_visual_odometry samples")
    else:
        if ev_info["neg_dt"] > 0:
            failures.append(f"vehicle_visual_odometry neg_dt={ev_info['neg_dt']}")
        if ev_info["zero_dt"] > 0:
            failures.append(f"vehicle_visual_odometry zero_dt={ev_info['zero_dt']}")
    if status_info is None or status_info["armed_duration_s"] <= 0.0:
        failures.append("vehicle was never armed in ULog")
    elif status_info["failsafe_during_armed"] > 0:
        failures.append(f"failsafe_during_armed={status_info['failsafe_during_armed']}")
    vs_stop = est_events.get("vision_data_stopped") or {}
    if vs_stop.get("samples_high", 0) > 0:
        failures.append(f"vision_data_stopped samples_high={vs_stop.get('samples_high')}")
    dr_s = float(est_flags.get("dead_reckoning_duration_s") or 0.0)
    if dr_s > 0.0:
        failures.append(f"dead_reckoning_duration_s={dr_s}")
    for key in ("xy_reset_counter", "z_reset_counter", "heading_reset_counter"):
        if airborne_resets.get(key):
            failures.append(f"airborne {key} changed: {airborne_resets[key]}")
    if timesync_jumps > 0:
        failures.append(f"timesync_jumps={timesync_jumps}")
    report["failures"] = failures
    report["pass"] = not failures
    return report


def _check_ros_topic_publishers(ros_domain_id: int | None = None) -> dict:
    """Inspect active ROS 2 topic publishers to ensure Mission never bypasses Motion."""
    result: dict[str, object] = {
        "ok": True,
        "ros_domain_id": ros_domain_id,
        "topics": {},
        "violations": [],
    }
    env = os.environ.copy()
    if ros_domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(ros_domain_id)
    for topic in ("/planning/pos_cmd", "/fmu/in/trajectory_setpoint", "/fmu/in/offboard_control_mode", "/fmu/in/vehicle_command"):
        pubs: list[str] = []
        attempts = 4 if topic == "/fmu/in/trajectory_setpoint" else 1
        try:
            for attempt in range(attempts):
                proc = subprocess.run(
                    ["ros2", "topic", "info", "-v", "--no-daemon", topic],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=12,
                    check=False,
                )
                pubs = re.findall(r"Node name:\s*(\S+)", proc.stdout.split("Subscription count:")[0])
                if pubs or attempt == attempts - 1:
                    break
                time.sleep(1.0)
            result["topics"][topic] = pubs
            for node in pubs:
                if "mission" in node.lower():
                    result["violations"].append(f"Mission node {node} publishes forbidden topic {topic}")
            if topic == "/fmu/in/trajectory_setpoint" and len(pubs) != 1:
                result["violations"].append(f"Expected exactly 1 publisher on {topic}, got {len(pubs)}: {pubs}")
        except Exception as exc:
            result["topics"][topic] = [f"<error: {exc}>"]
            result["violations"].append(f"Failed inspecting {topic}: {exc}")
    result["ok"] = not result["violations"]
    return result


def _validate_manifest(manifest_path: Path, expected_ids: list[str]) -> dict:
    if yaml is None or not manifest_path.is_file():
        return {"ok": False, "reason": f"manifest missing or yaml unavailable: {manifest_path}"}
    data = yaml.safe_load(manifest_path.read_text(encoding="utf-8")) or {}
    targets = data.get("targets") or []
    ids = [str(t.get("device_id")) for t in targets]
    bad_standoff: list[str] = []
    for t in targets:
        wp = t.get("world_position") or []
        op = t.get("observation_pose") or []
        if len(wp) == 3 and len(op) >= 3:
            dist = math.hypot(float(wp[0]) - float(op[0]), float(wp[1]) - float(op[1]))
            if dist < 1.0:
                bad_standoff.append(f"{t.get('device_id')}:{dist:.2f}m")
        else:
            bad_standoff.append(f"{t.get('device_id')}:missing_pose")
    ok = ids == expected_ids and not bad_standoff
    return {
        "ok": ok,
        "manifest_path": str(manifest_path),
        "target_ids": ids,
        "expected_ids": expected_ids,
        "bad_standoff": bad_standoff,
    }


def _find_latest_session_dir(roots: list[Path], profile: str, before: set[str]) -> Path | None:
    candidates: list[Path] = []
    for root in roots:
        if not root.is_dir():
            continue
        for p in root.iterdir():
            if p.is_dir() and p.name.startswith(f"{profile}_") and str(p) not in before:
                candidates.append(p)
    if not candidates:
        return None
    return max(candidates, key=lambda p: p.stat().st_mtime)


def _stop_gateway(gw_proc: subprocess.Popen, base: str, log_lines: list[str]) -> None:
    if gw_proc.poll() is not None:
        return
    try:
        _post_json(
            base,
            "/api/runtime/control",
            {"action": "STOP", "request_id": f"l4-stop-{int(time.time() * 1000)}"},
            timeout=15.0,
        )
    except Exception as exc:
        log_lines.append(f"STOP request warning: {exc}")
    deadline = time.monotonic() + 60.0
    while time.monotonic() < deadline:
        try:
            _, st = _get_json(base, "/api/runtime/status", timeout=3.0)
            if st.get("runtime_state") in ("IDLE", "ERROR"):
                log_lines.append(f"STOP reached runtime_state={st.get('runtime_state')}")
                break
        except Exception:
            break
        time.sleep(1.0)
    try:
        os.killpg(os.getpgid(gw_proc.pid), signal.SIGTERM)
    except ProcessLookupError:
        return
    for _ in range(20):
        if gw_proc.poll() is not None:
            return
        time.sleep(0.5)
    try:
        os.killpg(os.getpgid(gw_proc.pid), signal.SIGKILL)
    except ProcessLookupError:
        pass
    try:
        gw_proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        pass


def run_acceptance(args: argparse.Namespace) -> int:
    t0 = time.monotonic()
    run_id = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    runtime_dir = Path(args.runtime_dir or (REPO_ROOT / "logs" / f"l4_sitl_zone_c_{run_id}"))
    archive_dir = runtime_dir / "archive"
    mission_run_dir = runtime_dir / "missions"
    runtime_dir.mkdir(parents=True, exist_ok=True)
    archive_dir.mkdir(parents=True, exist_ok=True)
    mission_run_dir.mkdir(parents=True, exist_ok=True)

    output_json = Path(args.output_json or (runtime_dir / "l4_sitl_report.json"))
    gw_log = runtime_dir / "resident_gateway.log"
    gw_port = args.port or _pick_free_port()
    base = f"http://127.0.0.1:{gw_port}"

    report: dict[str, object] = {
        "scope": "PX4_SITL_SIMULATION_ONLY",
        "real_hardware_acceptance": False,
        "run_id": run_id,
        "profile": args.profile,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "runtime_dir": str(runtime_dir),
        "gcs_port": gw_port,
        "notes": [],
        "checks": {},
        "verdict": "FAIL",
    }

    # 1. Fail-closed config check.
    safety_lock = _check_enable_real_control_false(REPO_ROOT)
    report["checks"]["enable_real_control_lock"] = safety_lock
    if not safety_lock["ok"]:
        report["notes"].append(f"enable_real_control violations: {safety_lock['violations']}")
        output_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(report, indent=2, ensure_ascii=False))
        return 1

    session_roots = [runtime_dir, REPO_ROOT / "logs" / "runtime"]
    before_sessions = {
        str(p)
        for root in session_roots
        if root.is_dir()
        for p in root.iterdir()
    }

    env = os.environ.copy()
    env.update({
        "SKY_SENTINEL_RUNTIME_DIR": str(runtime_dir),
        "GCS_PORT": str(gw_port),
        "GCS_ARCHIVE_DIR": str(archive_dir),
        "GCS_RUN_DIR": str(mission_run_dir),
        "SKY_SENTINEL_GUI": os.environ.get("SKY_SENTINEL_GUI", "0"),
        "NO_PROXY": "127.0.0.1,localhost",
        "no_proxy": "127.0.0.1,localhost",
    })

    print(f"=== [L4 SITL] Starting Resident Gateway ({args.profile}, port={gw_port}, runtime_dir={runtime_dir}) ===", flush=True)
    with gw_log.open("w", encoding="utf-8") as log_fp:
        gw_proc = subprocess.Popen(
            ["bash", str(REPO_ROOT / "apps" / "ground_station" / "run_gateway.sh"), "--role", "resident"],
            env=env,
            stdout=log_fp,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    session_dir: Path | None = None
    try:
        # 2. Wait for Gateway IDLE.
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            if gw_proc.poll() is not None:
                raise RuntimeError(f"Resident Gateway exited early (rc={gw_proc.returncode})")
            try:
                code, st = _get_json(base, "/api/runtime/status", timeout=3.0)
                if code == 200 and st.get("runtime_state") == "IDLE":
                    break
            except Exception:
                pass
            time.sleep(0.5)
        else:
            raise RuntimeError("Timed out waiting for Resident Gateway IDLE state")

        # 3. Start SITL_CONTROL profile via production API.
        code, start_resp = _post_json(
            base,
            "/api/runtime/control",
            {
                "action": "START",
                "request_id": f"l4-start-{run_id}",
                "profile": args.profile,
                "mode": "SITL_CONTROL",
            },
            timeout=25.0,
        )
        if code not in (200, 202):
            raise RuntimeError(f"START rejected: HTTP {code} {start_resp}")

        deadline = time.monotonic() + 240.0
        rt: dict = {}
        while time.monotonic() < deadline:
            if gw_proc.poll() is not None:
                raise RuntimeError(f"Resident Gateway exited during START (rc={gw_proc.returncode})")
            _, rt = _get_json(base, "/api/runtime/status", timeout=5.0)
            rstate = rt.get("runtime_state")
            if rstate == "READY":
                break
            if rstate == "ERROR":
                raise RuntimeError(f"Runtime entered ERROR: {json.dumps(rt, ensure_ascii=False)}")
            time.sleep(1.0)
        else:
            raise RuntimeError(f"Runtime START timed out: {json.dumps(rt, ensure_ascii=False)}")

        session_dir = _find_latest_session_dir(session_roots, args.profile, before_sessions)
        ros_domain_id = rt.get("ros_domain_id")
        report["session_dir"] = str(session_dir) if session_dir else None
        report["ros_domain_id"] = ros_domain_id
        print(f"=== [L4 SITL] Runtime READY (session_dir={session_dir}, ros_domain_id={ros_domain_id}) ===", flush=True)

        # 4. Health gate check.
        _, health = _get_json(base, "/api/health", timeout=5.0)
        required_sources = health.get("required_sources") or {}
        missing_sources = sorted(k for k, v in required_sources.items() if not v)
        required_services = health.get("required_services") or {}
        offline_services = sorted(k for k, v in required_services.items() if not v)
        health_ok = bool(health.get("ok")) and bool(required_sources) and not missing_sources and bool(required_services) and not offline_services
        report["checks"]["health_gate"] = {
            "ok": health_ok,
            "missing_required_sources": missing_sources,
            "offline_required_services": offline_services,
        }
        if not health_ok:
            raise RuntimeError(f"Health gate failed: missing_sources={missing_sources} offline_services={offline_services}")

        # 5. Wait for Motion READY_HOVER (takeoff only if vertical_pad and grounded).
        # Note: Motion attaches /fmu/in/* publishers on demand during attach_sitl(),
        # so the live single-publisher boundary check runs right after READY_HOVER.
        deadline = time.monotonic() + 90.0
        takeoff_sent = False
        motion_state = None
        while time.monotonic() < deadline:
            _, st = _get_json(base, "/api/state", timeout=5.0)
            m = st.get("motion") or {}
            motion_state = m.get("motion_state")
            vertical_pad = bool((st.get("gateway") or {}).get("vertical_pad"))
            if motion_state == "READY_HOVER":
                break
            if motion_state == "ABORTED":
                raise RuntimeError(f"Motion ABORTED before mission: {m}")
            if vertical_pad and not takeoff_sent and motion_state in ("IDLE", "LANDED"):
                _post_json(
                    base,
                    "/api/control/command",
                    {"command": "TAKEOFF", "request_id": f"l4-takeoff-{run_id}"},
                    timeout=15.0,
                )
                takeoff_sent = True
            time.sleep(1.0)
        else:
            raise RuntimeError(f"Timed out waiting for READY_HOVER (last={motion_state})")
        report["checks"]["ready_hover"] = {"ok": True, "takeoff_sent": takeoff_sent}

        # 6. Live ROS 2 architecture boundary check while SITL_CONTROL is attached.
        ros_boundary = _check_ros_topic_publishers(ros_domain_id if isinstance(ros_domain_id, int) else None)
        report["checks"]["ros_architecture_boundary"] = ros_boundary
        if not ros_boundary["ok"]:
            raise RuntimeError(f"ROS architecture boundary violated: {ros_boundary['violations']}")

        # 7. Submit PT1..PT5 custom inspection mission via production API.
        expected_ids = [str(t["device_id"]) for t in DEFAULT_ZONE_C_TARGETS]
        _, mresp = _post_json(
            base,
            "/api/control/mission",
            {
                "command": "START",
                "request_id": f"l4-mission-{run_id}",
                "custom_targets": DEFAULT_ZONE_C_TARGETS,
            },
            timeout=25.0,
        )
        mission_id = mresp.get("mission_id")
        if not mission_id:
            raise RuntimeError(f"Mission START did not return mission_id: {mresp}")
        manifest_candidates = [mission_run_dir / f"{mission_id}.yaml"]
        if session_dir is not None:
            manifest_candidates.insert(0, session_dir / f"{mission_id}.yaml")
        manifest_path = next((p for p in manifest_candidates if p.is_file()), manifest_candidates[0])
        manifest_check = _validate_manifest(manifest_path, expected_ids)
        report["checks"]["mission_manifest"] = manifest_check
        if not manifest_check["ok"]:
            raise RuntimeError(f"Manifest validation failed: {manifest_check}")
        print(f"=== [L4 SITL] Mission {mission_id} submitted with {expected_ids} ===", flush=True)

        # 8. Wait for Mission terminal state (COMPLETED / ABORTED / FAILED / CANCELLED).
        deadline = time.monotonic() + float(args.mission_timeout_s)
        last_mission: dict = {}
        last_mission_state: dict = {}
        observed_states: list[str] = []
        target_statuses: dict[str, str] = {}
        last_print = 0.0
        while time.monotonic() < deadline:
            _, st = _get_json(base, "/api/state", timeout=5.0)
            mission_summary = st.get("mission") or {}
            ms_live = st.get("mission_state") or {}
            # Only trust mission summary matching the submitted mission_id.
            if mission_summary.get("mission_id") == mission_id:
                last_mission = mission_summary
            if isinstance(ms_live, dict) and (not ms_live.get("mission_id") or ms_live.get("mission_id") == mission_id):
                last_mission_state = ms_live
            mstate = str(
                last_mission.get("mission_state")
                or last_mission_state.get("mission_state")
                or last_mission_state.get("state")
                or ""
            ).upper()
            if mstate and (not observed_states or observed_states[-1] != mstate):
                observed_states.append(mstate)
            devices = last_mission_state.get("devices") or last_mission_state.get("targets") or []
            if isinstance(devices, list):
                for d in devices:
                    if isinstance(d, dict) and d.get("device_id"):
                        target_statuses[str(d["device_id"])] = str(d.get("status") or d.get("state") or "")
            elif isinstance(devices, dict):
                for k, v in devices.items():
                    target_statuses[str(k)] = str(v.get("status") if isinstance(v, dict) else v)
            now = time.monotonic()
            if now - last_print >= 15.0:
                print(
                    f"[L4 SITL] mission_state={mstate} motion={(st.get('motion') or {}).get('motion_state')} "
                    f"completed={last_mission.get('completed_devices', last_mission_state.get('completed_devices'))}/"
                    f"{last_mission.get('total_devices', len(expected_ids))} targets={target_statuses}",
                    flush=True,
                )
                last_print = now
            if mstate in ("COMPLETED", "PARTIAL", "ABORTED", "FAILED", "CANCELLED"):
                break
            time.sleep(1.5)
        else:
            raise RuntimeError(f"Mission timed out after {args.mission_timeout_s}s: summary={last_mission} live={last_mission_state}")

        # Inspect mission report JSON on disk (wait briefly for report flush).
        mission_report_data: dict | None = None
        if session_dir is not None and (session_dir / "mission").is_dir():
            report_deadline = time.monotonic() + 8.0
            while time.monotonic() < report_deadline:
                exact = session_dir / "mission" / f"{mission_id}_inspection_report.json"
                if exact.is_file():
                    mission_report_data = json.loads(exact.read_text(encoding="utf-8"))
                    break
                cand = sorted((session_dir / "mission").glob("*inspection_report.json"))
                if cand:
                    data = json.loads(cand[-1].read_text(encoding="utf-8"))
                    if data.get("mission_id") == mission_id:
                        mission_report_data = data
                        break
                time.sleep(0.5)

        final_mstate = str(
            (mission_report_data or {}).get("mission_state")
            or last_mission.get("mission_state")
            or last_mission_state.get("mission_state")
            or ""
        ).upper()
        returned_home = bool(
            (mission_report_data or {}).get("returned_home", last_mission_state.get("returned_home", False))
        )
        total_dev = int((mission_report_data or {}).get("total_devices", last_mission.get("total_devices", 0)))
        completed_dev = int((mission_report_data or {}).get("completed_devices", last_mission.get("completed_devices", 0)))
        failed_dev = int((mission_report_data or {}).get("failed_devices", last_mission.get("failed_devices", 0)))
        mission_ok = (
            final_mstate == "COMPLETED"
            and total_dev == len(expected_ids)
            and completed_dev == len(expected_ids)
            and failed_dev == 0
            and returned_home
        )
        per_device_results = [
            {
                "device_id": d.get("device_id"),
                "lifecycle_state": d.get("lifecycle_state") or d.get("status") or d.get("device_state"),
                "diagnostic_status": d.get("diagnostic_status"),
                "retry_count": d.get("retry_count"),
                "duration_sec": d.get("duration_sec"),
            }
            for d in ((mission_report_data or {}).get("records") or (mission_report_data or {}).get("devices") or [])
            if isinstance(d, dict)
        ]
        report["checks"]["mission_execution"] = {
            "ok": mission_ok,
            "mission_id": mission_id,
            "mission_state": final_mstate,
            "observed_states": observed_states,
            "total_devices": total_dev,
            "completed_devices": completed_dev,
            "failed_devices": failed_dev,
            "returned_home": returned_home,
            "target_statuses": target_statuses,
            "per_device_results": per_device_results,
            "report_summary": {
                k: (mission_report_data or {}).get(k)
                for k in (
                    "mission_id",
                    "mission_state",
                    "returned_home",
                    "arrived_devices",
                    "total_devices",
                    "completed_devices",
                    "abnormal_devices",
                    "failed_devices",
                    "skipped_devices",
                    "inspection_duration_sec",
                )
            } if mission_report_data else None,
        }
        print(f"=== [L4 SITL] Mission finished: state={final_mstate} {completed_dev}/{total_dev} failed={failed_dev} returned_home={returned_home} ===", flush=True)
    except Exception as exc:
        report["notes"].append(f"runtime_error: {exc}")
        print(f"[L4 SITL] ERROR: {exc}", file=sys.stderr, flush=True)
    finally:
        print("=== [L4 SITL] Stopping owned runtime cleanly ===", flush=True)
        _stop_gateway(gw_proc, base, report["notes"])

    # 9. Audit generated PX4 ULog & px4.log after clean shutdown.
    if session_dir is not None:
        ulogs = sorted(session_dir.rglob("*.ulg"))
        px4_log = session_dir / "px4_stack" / "px4.log"
        if ulogs:
            ulog_report = audit_ulog(ulogs[-1], px4_log_path=px4_log if px4_log.is_file() else None)
            report["checks"]["ulog_audit"] = {"ok": ulog_report["pass"], **ulog_report}
        else:
            report["checks"]["ulog_audit"] = {"ok": False, "error": f"no .ulg found under {session_dir}"}
    else:
        report["checks"]["ulog_audit"] = {"ok": False, "error": "session_dir not detected"}

    report["duration_s"] = round(time.monotonic() - t0, 2)
    all_ok = (
        len(report["checks"]) >= 6
        and all(bool(v.get("ok")) for v in report["checks"].values() if isinstance(v, dict))
        and not any(str(n).startswith("runtime_error:") for n in report["notes"])
    )
    report["verdict"] = "PASS" if all_ok else "FAIL"
    output_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"=== [L4 SITL] VERDICT: {report['verdict']} (report={output_json}) ===", flush=True)
    return 0 if all_ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Opt-in L4 PX4 SITL acceptance runner & ULog auditor.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_audit = sub.add_parser("audit-ulog", help="Audit an existing PX4 ULog file.")
    p_audit.add_argument("ulog", type=Path, help="Path to .ulg file.")
    p_audit.add_argument("--px4-log", type=Path, default=None, help="Optional path to px4.log.")
    p_audit.add_argument("--output-json", type=Path, default=None, help="Optional JSON output path.")

    p_run = sub.add_parser("run", help="Run live isolated PX4 SITL L4 acceptance (Zone C PT1..PT5).")
    p_run.add_argument("--profile", default="zone_c_inspection", help="Runtime profile (default: zone_c_inspection).")
    p_run.add_argument("--runtime-dir", type=Path, default=None, help="Isolated runtime/log directory.")
    p_run.add_argument("--port", type=int, default=None, help="Resident Gateway port (default: random free port).")
    p_run.add_argument("--output-json", type=Path, default=None, help="JSON report output path.")
    p_run.add_argument("--mission-timeout-s", type=float, default=480.0, help="Max seconds to wait for mission completion.")

    args = parser.parse_args()
    if args.cmd == "audit-ulog":
        res = audit_ulog(args.ulog, px4_log_path=args.px4_log)
        text = json.dumps(res, indent=2, ensure_ascii=False)
        if args.output_json:
            args.output_json.parent.mkdir(parents=True, exist_ok=True)
            args.output_json.write_text(text, encoding="utf-8")
        print(text)
        return 0 if res["pass"] else 1
    return run_acceptance(args)


if __name__ == "__main__":
    raise SystemExit(main())
