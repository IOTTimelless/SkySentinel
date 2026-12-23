#!/usr/bin/env python3
"""Optional opt-in reliability/soak runner reusing scripts/skysentinel_runtime.py."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request

REPO_ROOT = Path(__file__).resolve().parents[1]


def _run_runtime(repo_root: Path, runtime_dir: Path, *args: str) -> subprocess.CompletedProcess[str]:
    env = os.environ.copy()
    env["SKY_SENTINEL_RUNTIME_DIR"] = str(runtime_dir)
    return subprocess.run(
        [sys.executable, str(repo_root / "scripts" / "skysentinel_runtime.py"), "--repo-root", str(repo_root), *args],
        cwd=repo_root,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )


def _proc_metrics(root_pid: int) -> dict[str, int | float]:
    """Collect RSS (MiB), FD count, and thread count for root_pid and direct/descendant group members."""
    rss_kb = 0
    threads = 0
    fds = 0
    pids: list[int] = []
    try:
        target_pgid = os.getpgid(root_pid)
    except OSError:
        return {"pids": 0, "rss_mb": 0.0, "threads": 0, "fds": 0}
    proc_root = Path("/proc")
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            if os.getpgid(pid) != target_pgid:
                continue
            status = (entry / "status").read_text(encoding="utf-8", errors="ignore")
            for line in status.splitlines():
                if line.startswith("VmRSS:"):
                    rss_kb += int(line.split()[1])
                elif line.startswith("Threads:"):
                    threads += int(line.split()[1])
            fds += len(list((entry / "fd").iterdir()))
            pids.append(pid)
        except OSError:
            continue
    return {"pids": len(pids), "rss_mb": round(rss_kb / 1024.0, 2), "threads": threads, "fds": fds}


def _poll_health(port: int) -> dict[str, object]:
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/health", timeout=3) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        sources = data.get("sources") or {}
        online = sorted(k for k, v in sources.items() if isinstance(v, dict) and v.get("online"))
        archive_status = ((data.get("modules") or {}).get("archive_store") or {}).get("status")
        return {
            "ok": bool(data.get("ok")),
            "system_state": data.get("system_state"),
            "online_sources": online,
            "archive_status": archive_status,
        }
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        return {"ok": False, "error": str(exc)}


def main() -> int:
    parser = argparse.ArgumentParser(description="Opt-in SkySentinel KINEMATIC reliability soak runner.")
    parser.add_argument("--repo-root", type=Path, default=REPO_ROOT)
    parser.add_argument("--profile", default="zone_c_inspection")
    parser.add_argument("--duration-s", type=float, default=300.0)
    parser.add_argument("--interval-s", type=float, default=10.0)
    parser.add_argument("--runtime-dir", type=Path, default=None)
    parser.add_argument("--ros-domain-id", type=int, default=None)
    parser.add_argument("--gcs-port", type=int, default=None)
    parser.add_argument("--gazebo-master-uri", default=None)
    parser.add_argument("--archive-dir", default=None)
    parser.add_argument("--evidence-dir", default=None)
    parser.add_argument("--output-json", type=Path, default=None)
    args = parser.parse_args()

    repo_root = args.repo_root.resolve()
    runtime_dir = (args.runtime_dir or (repo_root / "logs" / f"soak_{args.profile}_{os.getpid()}")).resolve()
    runtime_dir.mkdir(parents=True, exist_ok=True)
    interval_s = max(0.5, float(args.interval_s))
    duration_s = max(0.0, float(args.duration_s))

    override_args: list[str] = []
    if args.ros_domain_id is not None:
        override_args += ["--ros-domain-id", str(args.ros_domain_id)]
    if args.gcs_port is not None:
        override_args += ["--gcs-port", str(args.gcs_port)]
    if args.gazebo_master_uri is not None:
        override_args += ["--gazebo-master-uri", args.gazebo_master_uri]
    if args.archive_dir is not None:
        override_args += ["--archive-dir", args.archive_dir]
    if args.evidence_dir is not None:
        override_args += ["--evidence-dir", args.evidence_dir]

    stop_requested = False

    def _on_signal(_signum, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    samples: list[dict[str, object]] = []
    start_wall = time.monotonic()
    stop_info: dict[str, object] = {}
    exit_code = 0

    preflight = _run_runtime(repo_root, runtime_dir, "preflight", "--profile", args.profile, *override_args)
    if preflight.returncode != 0:
        sys.stderr.write(preflight.stdout + preflight.stderr)
        return preflight.returncode

    started = _run_runtime(repo_root, runtime_dir, "start", "--profile", args.profile, *override_args)
    if started.returncode != 0:
        sys.stderr.write(started.stdout + started.stderr)
        _run_runtime(repo_root, runtime_dir, "stop")
        return started.returncode

    try:
        manifest = json.loads((runtime_dir / "instance.json").read_text(encoding="utf-8"))
        root_pid = int(manifest["pid"])
        gcs_port = int(manifest["gcs_port"])
        deadline = time.monotonic() + duration_s
        while not stop_requested:
            now = time.monotonic()
            health = _poll_health(gcs_port)
            metrics = _proc_metrics(root_pid)
            samples.append({
                "elapsed_s": round(now - start_wall, 2),
                "health": health,
                "proc": metrics,
            })
            if now >= deadline:
                break
            sleep_s = min(interval_s, max(0.0, deadline - now))
            time.sleep(sleep_s)
    finally:
        prev_int = signal.signal(signal.SIGINT, signal.SIG_IGN)
        prev_term = signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            stopped = _run_runtime(repo_root, runtime_dir, "stop")
            try:
                stop_info = json.loads(stopped.stdout.strip().splitlines()[-1])
            except (IndexError, json.JSONDecodeError):
                stop_info = {"raw": stopped.stdout.strip(), "rc": stopped.returncode}
            if stopped.returncode != 0:
                exit_code = stopped.returncode
        finally:
            signal.signal(signal.SIGINT, prev_int)
            signal.signal(signal.SIGTERM, prev_term)

    healthy_count = sum(1 for s in samples if bool((s.get("health") or {}).get("ok")))
    summary = {
        "profile": args.profile,
        "runtime_dir": str(runtime_dir),
        "duration_s": round(time.monotonic() - start_wall, 2),
        "sample_count": len(samples),
        "healthy_samples": healthy_count,
        "stop_requested": stop_requested,
        "stop": stop_info,
        "samples": samples,
    }
    text = json.dumps(summary, indent=2, ensure_ascii=False)
    if args.output_json is not None:
        args.output_json.parent.mkdir(parents=True, exist_ok=True)
        args.output_json.write_text(text + "\n", encoding="utf-8")
    print(text)
    if samples and healthy_count == 0 and exit_code == 0:
        exit_code = 1
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
