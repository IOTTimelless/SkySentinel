#!/usr/bin/env python3
"""Isolated end-to-end verification CLI for SkySentinel.

Reuses scripts/build.sh, scripts/run_tests.sh (L0/L1/L2), and
scripts/skysentinel_runtime.py (preflight/start/status/stop) with isolated
ROS_DOMAIN_ID, GCS port, Gazebo URI, and evidence directory.
Can be run directly on the host (auto-routing ROS/sim stages into
skysentinel-dev via docker exec) or inside the container.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import sys
import time
import urllib.request

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONTAINER = "skysentinel-dev"
DEFAULT_CONTAINER_REPO = "/workspace/SkySentinel"


@dataclass
class StageResult:
    name: str
    status: str  # PASS | FAIL | BLOCKED | NOT RUN
    exit_code: int | None
    duration_s: float
    command: str
    log_file: str | None
    summary: str


def _inside_container() -> bool:
    return Path("/.dockerenv").exists() or Path("/workspace/mid360-uav-sim").exists()


def _pick_free_port(preferred: int) -> int:
    for port in range(preferred, preferred + 40):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    return preferred


def _host_has_pytest() -> bool:
    proc = subprocess.run(
        [sys.executable, "-m", "pytest", "--version"],
        capture_output=True,
        text=True,
        check=False,
    )
    return proc.returncode == 0


def _docker_container_running(container: str) -> bool:
    proc = subprocess.run(
        ["docker", "inspect", "-f", "{{.State.Running}}", container],
        capture_output=True,
        text=True,
        check=False,
    )
    return proc.returncode == 0 and proc.stdout.strip() == "true"


def _to_container_path(host_path: Path, host_repo: Path, container_repo: str) -> str:
    rel = host_path.resolve().relative_to(host_repo.resolve())
    return str(Path(container_repo) / rel)


def _run_shell(
    cmd: str,
    *,
    in_container: bool,
    container: str,
    host_repo: Path,
    container_repo: str,
    log_file: Path,
    timeout_s: float | None = None,
) -> tuple[int, float, str]:
    start = time.monotonic()
    if in_container and not _inside_container():
        full_cmd = [
            "docker",
            "exec",
            "-i",
            container,
            "bash",
            "-lc",
            f"cd {shlex.quote(container_repo)} && {cmd}",
        ]
        display_cmd = f"docker exec {container} bash -lc {shlex.quote(cmd)}"
    else:
        full_cmd = ["bash", "-lc", f"cd {shlex.quote(str(host_repo))} && {cmd}"]
        display_cmd = cmd

    log_file.parent.mkdir(parents=True, exist_ok=True)
    try:
        proc = subprocess.run(
            full_cmd,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        combined = proc.stdout + ("\n--- STDERR ---\n" + proc.stderr if proc.stderr else "")
        log_file.write_text(combined, encoding="utf-8")
        return proc.returncode, round(time.monotonic() - start, 2), display_cmd
    except subprocess.TimeoutExpired as exc:
        out = (exc.stdout or "") if isinstance(exc.stdout, str) else ""
        err = (exc.stderr or "") if isinstance(exc.stderr, str) else ""
        log_file.write_text(
            f"[TIMEOUT after {timeout_s}s]\n{out}\n--- STDERR ---\n{err}\n",
            encoding="utf-8",
        )
        return 124, round(time.monotonic() - start, 2), display_cmd


def _tail_summary(log_file: Path, max_lines: int = 4) -> str:
    if not log_file.is_file():
        return ""
    lines = [line.strip() for line in log_file.read_text(encoding="utf-8", errors="ignore").splitlines() if line.strip()]
    if not lines:
        return "(empty output)"
    return " | ".join(lines[-max_lines:])[:400]


def _poll_health(port: int, *, in_container: bool, container: str) -> dict[str, object]:
    if not in_container or _inside_container():
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/health", timeout=3) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            return _summarize_health_payload(data)
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            return {"ok": False, "error": str(exc)}

    py_snippet = (
        "import json, urllib.request; "
        f"resp = urllib.request.urlopen('http://127.0.0.1:{port}/api/health', timeout=3); "
        "print(resp.read().decode('utf-8'))"
    )
    proc = subprocess.run(
        ["docker", "exec", container, "python3", "-c", py_snippet],
        capture_output=True,
        text=True,
        timeout=8,
        check=False,
    )
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout or f"rc={proc.returncode}").strip()
        return {"ok": False, "error": err[:240]}
    try:
        data = json.loads(proc.stdout)
        return _summarize_health_payload(data)
    except json.JSONDecodeError as exc:
        return {"ok": False, "error": f"invalid json: {exc}"}


def _summarize_health_payload(data: dict[str, object]) -> dict[str, object]:
    sources = data.get("sources") or {}
    online = sorted(k for k, v in sources.items() if isinstance(v, dict) and v.get("online"))
    return {
        "ok": bool(data.get("ok")),
        "system_state": data.get("system_state"),
        "online_sources": online,
    }


def _render_markdown(report: dict[str, object]) -> str:
    lines = [
        f"# SkySentinel Verification Report (`{report['run_id']}`)",
        "",
        f"- **Overall Verdict**: `{report['verdict']}`",
        f"- **Timestamp (UTC)**: `{report['timestamp_utc']}`",
        f"- **Profile**: `{report['profile']}`",
        f"- **Isolation**: `ROS_DOMAIN_ID={report['isolation']['ros_domain_id']}`, "
        f"`GCS_PORT={report['isolation']['gcs_port']}`, "
        f"`GAZEBO_MASTER_URI={report['isolation']['gazebo_master_uri']}`",
        f"- **Output Dir**: `{report['output_dir']}`",
        "",
        "## Stage Results",
        "",
        "| Stage | Status | Exit | Duration (s) | Log | Summary |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for st in report["stages"]:
        exit_str = "-" if st["exit_code"] is None else str(st["exit_code"])
        log_str = f"`{st['log_file']}`" if st["log_file"] else "-"
        summary = str(st["summary"]).replace("|", "\\|").replace("\n", " ")
        lines.append(
            f"| `{st['name']}` | **{st['status']}** | `{exit_str}` | {st['duration_s']} | {log_str} | {summary} |"
        )

    sim_summary = report.get("sim_summary")
    if isinstance(sim_summary, dict) and sim_summary:
        lines.extend([
            "",
            "## Simulation Health & Snapshot Summary",
            "",
            f"- **Samples**: `{sim_summary.get('sample_count', 0)}` (healthy: `{sim_summary.get('healthy_samples', 0)}`)",
            f"- **Observed Online Sources**: `{sim_summary.get('observed_online_sources', [])}`",
            f"- **ROS Graph Snapshot**: `{sim_summary.get('ros_graph_log', '-')}`",
        ])
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Isolated end-to-end verification runner for SkySentinel.")
    parser.add_argument("--run-id", default=None, help="Unique run identifier (default: timestamp_pid).")
    parser.add_argument("--profile", default="zone_c_inspection", help="Simulation profile for --run-sim.")
    parser.add_argument("--build", action="store_true", help="Run scripts/build.sh inside container before tests.")
    parser.add_argument(
        "--build-packages",
        default="",
        help="Comma-separated ROS 2 packages for incremental build (implies --build).",
    )
    parser.add_argument(
        "--tiers",
        default="L0,L1,L2",
        help="Comma-separated test tiers to run (subset of L0,L1,L2; empty to skip).",
    )
    parser.add_argument("--run-sim", action="store_true", help="Run isolated Gazebo/SITL runtime verification.")
    parser.add_argument("--sim-duration-s", type=float, default=25.0, help="Health polling window in seconds.")
    parser.add_argument("--sim-interval-s", type=float, default=5.0, help="Health polling interval in seconds.")
    parser.add_argument(
        "--probe-cmd",
        default="",
        help="Optional verification probe command run inside the container while sim is active.",
    )
    parser.add_argument("--probe-timeout-s", type=float, default=180.0, help="Timeout for --probe-cmd.")
    parser.add_argument("--ros-domain-id", type=int, default=None, help="Isolated ROS_DOMAIN_ID (default: 200..232).")
    parser.add_argument("--gcs-port", type=int, default=None, help="Isolated GCS port (default: free >= 8795).")
    parser.add_argument("--gazebo-master-uri", default=None, help="Isolated GAZEBO_MASTER_URI.")
    parser.add_argument("--docker-container", default=DEFAULT_CONTAINER, help="Target ROS/Gazebo container name.")
    parser.add_argument("--container-repo-root", default=DEFAULT_CONTAINER_REPO, help="Repo path inside container.")
    parser.add_argument("--output-dir", type=Path, default=None, help="Evidence & report directory.")
    parser.add_argument("--continue-on-fail", action="store_true", help="Continue remaining stages after a failure.")
    args = parser.parse_args()

    run_id = args.run_id or f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{os.getpid()}"
    output_dir = (args.output_dir or (REPO_ROOT / "logs" / "verify" / run_id)).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    if args.ros_domain_id is not None:
        ros_domain_id = args.ros_domain_id
    else:
        # Avoid default profile domains (204=zone_c_inspection, 205=zone_a_exploration).
        ros_domain_id = 206 + (os.getpid() % 27)
    gcs_port = args.gcs_port if args.gcs_port is not None else _pick_free_port(8795)
    gz_port = _pick_free_port(11635)
    gazebo_master_uri = args.gazebo_master_uri or f"http://127.0.0.1:{gz_port}"

    tiers = [t.strip().upper() for t in args.tiers.split(",") if t.strip()]
    invalid_tiers = [t for t in tiers if t not in {"L0", "L1", "L2"}]
    if invalid_tiers:
        print(f"ERROR: Unsupported tiers {invalid_tiers}; allowed: L0, L1, L2", file=sys.stderr)
        return 2

    host_has_pytest = _host_has_pytest()
    l1_needs_container = ("L1" in tiers) and (not _inside_container()) and (not host_has_pytest)
    need_container = bool(args.build or args.build_packages.strip() or l1_needs_container or ("L2" in tiers) or args.run_sim)
    container_ready = _inside_container() or (not need_container) or _docker_container_running(args.docker_container)

    stages: list[StageResult] = []
    sim_summary: dict[str, object] = {}
    aborted = False

    def record(stage: StageResult) -> None:
        nonlocal aborted
        stages.append(stage)
        if stage.status in {"FAIL", "BLOCKED"} and not args.continue_on_fail:
            aborted = True

    def rel_log(p: Path) -> str:
        try:
            return str(p.relative_to(REPO_ROOT))
        except ValueError:
            return str(p)

    # 1. Build stage
    if args.build or args.build_packages.strip():
        pkgs = [p.strip() for p in args.build_packages.split(",") if p.strip()]
        pkg_args = (" --packages-select " + " ".join(shlex.quote(p) for p in pkgs)) if pkgs else ""
        log_file = output_dir / "stage_build.log"
        if not container_ready:
            record(StageResult("build", "BLOCKED", 3, 0.0, f"./scripts/build.sh{pkg_args}", None,
                               f"Container {args.docker_container} is not running"))
        else:
            cmd = f"unset COLCON_PREFIX_PATH AMENT_PREFIX_PATH && ./scripts/build.sh{pkg_args}"
            rc, dur, disp = _run_shell(
                cmd,
                in_container=True,
                container=args.docker_container,
                host_repo=REPO_ROOT,
                container_repo=args.container_repo_root,
                log_file=log_file,
                timeout_s=600.0,
            )
            record(StageResult("build", "PASS" if rc == 0 else "FAIL", rc, dur, disp, rel_log(log_file), _tail_summary(log_file)))
    else:
        stages.append(StageResult("build", "NOT RUN", None, 0.0, "-", None, "Skipped (pass --build or --build-packages to enable)"))

    # 2. Tier L0 / L1 / L2
    for tier in ("L0", "L1", "L2"):
        stage_name = f"tier_{tier}"
        if tier not in tiers:
            stages.append(StageResult(stage_name, "NOT RUN", None, 0.0, "-", None, "Not selected in --tiers"))
            continue
        if aborted:
            stages.append(StageResult(stage_name, "NOT RUN", None, 0.0, "-", None, "Skipped due to earlier failure"))
            continue
        log_file = output_dir / f"stage_{stage_name}.log"
        use_container = (tier == "L2") or (tier == "L1" and l1_needs_container)
        if use_container and not container_ready:
            record(StageResult(stage_name, "BLOCKED", 3, 0.0, f"./scripts/run_tests.sh --tier {tier}", None,
                               f"Container {args.docker_container} is not running"))
            continue
        if tier == "L2":
            cmd = "source scripts/env.sh && ./scripts/run_tests.sh --tier L2"
        else:
            cmd = f"./scripts/run_tests.sh --tier {tier}"
        rc, dur, disp = _run_shell(
            cmd,
            in_container=use_container,
            container=args.docker_container,
            host_repo=REPO_ROOT,
            container_repo=args.container_repo_root,
            log_file=log_file,
            timeout_s=300.0,
        )
        status = "PASS" if rc == 0 else ("BLOCKED" if rc in (3, 4) else "FAIL")
        record(StageResult(stage_name, status, rc, dur, disp, rel_log(log_file), _tail_summary(log_file)))

    # 3. Isolated real simulation loop
    if not args.run_sim:
        stages.append(StageResult("sim_e2e", "NOT RUN", None, 0.0, "-", None, "Skipped (pass --run-sim to enable)"))
    elif aborted:
        stages.append(StageResult("sim_e2e", "NOT RUN", None, 0.0, "-", None, "Skipped due to earlier failure"))
    elif not container_ready:
        record(StageResult("sim_e2e", "BLOCKED", 3, 0.0, "skysentinel_runtime.py", None,
                           f"Container {args.docker_container} is not running"))
    else:
        runtime_dir = output_dir / "runtime"
        archive_dir = output_dir / "archive"
        evidence_dir = output_dir / "evidence"
        for d in (runtime_dir, archive_dir, evidence_dir):
            d.mkdir(parents=True, exist_ok=True)

        c_runtime = str(runtime_dir) if _inside_container() else _to_container_path(runtime_dir, REPO_ROOT, args.container_repo_root)
        c_archive = str(archive_dir) if _inside_container() else _to_container_path(archive_dir, REPO_ROOT, args.container_repo_root)
        c_evidence = str(evidence_dir) if _inside_container() else _to_container_path(evidence_dir, REPO_ROOT, args.container_repo_root)

        env_prefix = (
            f"SKY_SENTINEL_RUNTIME_DIR={shlex.quote(c_runtime)} "
            f"SKY_SENTINEL_ROS_DOMAIN_ID={ros_domain_id} "
            f"SKY_SENTINEL_GAZEBO_MASTER_URI={shlex.quote(gazebo_master_uri)} "
            f"SKY_SENTINEL_ARCHIVE_DIR={shlex.quote(c_archive)} "
            f"SKY_SENTINEL_EVIDENCE_DIR={shlex.quote(c_evidence)} "
            f"SKY_SENTINEL_START_WAIT_S=240 "
        )

        # start full isolated PX4 SITL + resident gateway + gcs_core via start.sh
        st_log = output_dir / "stage_sim_start.log"
        rc_start, dur_start, disp_start = _run_shell(
            f"{env_prefix} ./start.sh --inside-container --headless --no-qgc --no-gui-tools "
            f"--profile {shlex.quote(args.profile)} --port {gcs_port}",
            in_container=True,
            container=args.docker_container,
            host_repo=REPO_ROOT,
            container_repo=args.container_repo_root,
            log_file=st_log,
            timeout_s=270.0,
        )
        started_ok = (rc_start == 0)
        record(StageResult("sim_start", "PASS" if started_ok else "FAIL", rc_start, dur_start, disp_start,
                           rel_log(st_log), _tail_summary(st_log)))

        try:
            if started_ok:
                # Query actual ros_domain_id from /api/runtime/status
                actual_domain = ros_domain_id
                dom_proc = subprocess.run(
                    [
                        "docker", "exec", args.docker_container, "python3", "-c",
                        f"import json, urllib.request; d=json.loads(urllib.request.urlopen('http://127.0.0.1:{gcs_port}/api/runtime/status', timeout=3).read()); print(d.get('ros_domain_id') or '')",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=8,
                    check=False,
                ) if not _inside_container() else None
                if dom_proc and dom_proc.returncode == 0 and dom_proc.stdout.strip().isdigit():
                    actual_domain = int(dom_proc.stdout.strip())
                    ros_domain_id = actual_domain

                # Poll health & capture ROS graph snapshot
                health_log = output_dir / "stage_sim_health.json"
                samples: list[dict[str, object]] = []
                observed_sources: set[str] = set()
                poll_start = time.monotonic()
                deadline = poll_start + max(1.0, float(args.sim_duration_s))
                interval = max(1.0, float(args.sim_interval_s))
                while True:
                    h = _poll_health(gcs_port, in_container=True, container=args.docker_container)
                    for src in h.get("online_sources") or []:
                        observed_sources.add(str(src))
                    samples.append({"elapsed_s": round(time.monotonic() - poll_start, 2), "health": h})
                    now = time.monotonic()
                    if now >= deadline:
                        break
                    time.sleep(min(interval, max(0.0, deadline - now)))
                health_log.write_text(json.dumps(samples, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                healthy_count = sum(1 for s in samples if bool((s.get("health") or {}).get("ok")))

                graph_log = output_dir / "stage_sim_ros_graph.log"
                _run_shell(
                    f"source scripts/env.sh && ROS_DOMAIN_ID={actual_domain} "
                    "bash -c 'echo \"=== NODES ===\"; ros2 node list; echo \"=== TOPICS ===\"; ros2 topic list'",
                    in_container=True,
                    container=args.docker_container,
                    host_repo=REPO_ROOT,
                    container_repo=args.container_repo_root,
                    log_file=graph_log,
                    timeout_s=30.0,
                )

                sim_summary = {
                    "sample_count": len(samples),
                    "healthy_samples": healthy_count,
                    "observed_online_sources": sorted(observed_sources),
                    "ros_graph_log": rel_log(graph_log),
                }
                health_ok = healthy_count > 0
                record(StageResult(
                    "sim_health",
                    "PASS" if health_ok else "FAIL",
                    0 if health_ok else 1,
                    round(time.monotonic() - poll_start, 2),
                    f"GET http://127.0.0.1:{gcs_port}/api/health ({len(samples)} samples)",
                    rel_log(health_log),
                    f"healthy={healthy_count}/{len(samples)}, sources={sorted(observed_sources)}",
                ))

                # Optional custom scenario probe command
                if args.probe_cmd.strip():
                    probe_log = output_dir / "stage_sim_probe.log"
                    probe_env = (
                        f"source scripts/env.sh && "
                        f"export ROS_DOMAIN_ID={actual_domain} "
                        f"GCS_PORT={gcs_port} "
                        f"GAZEBO_MASTER_URI={shlex.quote(gazebo_master_uri)} "
                        f"VERIFY_EVIDENCE_DIR={shlex.quote(c_evidence)} "
                        f"VERIFY_RUNTIME_DIR={shlex.quote(c_runtime)} && "
                        f"{args.probe_cmd}"
                    )
                    p_rc, p_dur, p_disp = _run_shell(
                        probe_env,
                        in_container=True,
                        container=args.docker_container,
                        host_repo=REPO_ROOT,
                        container_repo=args.container_repo_root,
                        log_file=probe_log,
                        timeout_s=float(args.probe_timeout_s),
                    )
                    record(StageResult(
                        "sim_probe",
                        "PASS" if p_rc == 0 else "FAIL",
                        p_rc,
                        p_dur,
                        p_disp,
                        rel_log(probe_log),
                        _tail_summary(probe_log),
                    ))
        finally:
            prev_int = signal.signal(signal.SIGINT, signal.SIG_IGN)
            prev_term = signal.signal(signal.SIGTERM, signal.SIG_IGN)
            try:
                stop_log = output_dir / "stage_sim_stop.log"
                s_rc, s_dur, s_disp = _run_shell(
                    f"{env_prefix} ./stop.sh --inside-container --port {gcs_port}",
                    in_container=True,
                    container=args.docker_container,
                    host_repo=REPO_ROOT,
                    container_repo=args.container_repo_root,
                    log_file=stop_log,
                    timeout_s=90.0,
                )
                stages.append(StageResult(
                    "sim_stop",
                    "PASS" if s_rc == 0 else "FAIL",
                    s_rc,
                    s_dur,
                    s_disp,
                    rel_log(stop_log),
                    _tail_summary(stop_log),
                ))
            finally:
                signal.signal(signal.SIGINT, prev_int)
                signal.signal(signal.SIGTERM, prev_term)

    statuses = [s.status for s in stages]
    if "FAIL" in statuses:
        verdict = "FAIL"
        exit_code = 1
    elif "BLOCKED" in statuses:
        verdict = "BLOCKED"
        exit_code = 3
    else:
        verdict = "PASS"
        exit_code = 0

    report = {
        "run_id": run_id,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "verdict": verdict,
        "profile": args.profile,
        "output_dir": rel_log(output_dir),
        "isolation": {
            "ros_domain_id": ros_domain_id,
            "gcs_port": gcs_port,
            "gazebo_master_uri": gazebo_master_uri,
        },
        "stages": [asdict(s) for s in stages],
        "sim_summary": sim_summary,
    }

    report_json = output_dir / "report.json"
    report_md = output_dir / "report.md"
    report_json.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    report_md.write_text(_render_markdown(report), encoding="utf-8")

    print(json.dumps({
        "verdict": verdict,
        "run_id": run_id,
        "report_json": rel_log(report_json),
        "report_md": rel_log(report_md),
        "stages": [{"name": s.name, "status": s.status, "duration_s": s.duration_s} for s in stages],
    }, indent=2, ensure_ascii=False))
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
