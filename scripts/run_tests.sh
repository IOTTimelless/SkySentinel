#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

usage() {
  cat <<'EOF'
Usage: scripts/run_tests.sh --tier <L0|L1|L2|L3|L4|all-ci>

Tiers:
  L0      Static syntax, engineering consistency, shell syntax
  L1      Pure-logic / ROS-independent unit tests (pytest required)
  L2      ROS 2 node & interface integration tests (ROS 2 env required)
  L3      Gazebo simulation / closed-loop checks (Gazebo + SKY_SENTINEL_RUN_L3=1)
  L4      PX4 SITL simulation validation (gated behind SKY_SENTINEL_RUN_L4=1; real hardware OUT_OF_SCOPE)
  all-ci  Run L0 followed by L1
EOF
}

TIER=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --tier)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --tier requires a value." >&2
        usage >&2
        exit 2
      fi
      TIER="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ -z "$TIER" ]]; then
  echo "ERROR: Missing required --tier argument." >&2
  usage >&2
  exit 2
fi

PY_L1_PATHS=".:drone_ws/src/sky_sentinel_mapping:drone_ws/src/sky_sentinel_motion:drone_ws/src/sky_sentinel_navigation:drone_ws/src/sky_sentinel_mission:drone_ws/src/sky_sentinel_perception:drone_ws/src/sky_sentinel_exploration"

L1_TESTS=(
  tests/assets/test_model_assets.py
  tests/gcs/test_archive_store.py
  tests/gcs/test_flightlog_native.py
  tests/gcs/test_gateway_context_and_diagnostics.py
  tests/gcs/test_gateway_modules.py
  tests/gcs/test_perception_correlation.py
  tests/gcs/test_runtime_profile.py
  tests/m061r1/test_alignment.py
  tests/m061r1/test_dry_run.py
  tests/m061r1/test_geometry.py
  tests/m061r2/test_gt_plugin.py
  tests/m061r2/test_px4_preflight.py
  tests/m061r2/test_time_align.py
  tests/m061r2/test_transforms.py
  tests/m062/test_health_monitor.py
  tests/m062/test_motion_state_machine.py
  tests/m062/test_px4_adapter.py
  tests/m062/test_safety_and_trajectory.py
  tests/m062/test_sitl_ev_grace.py
  tests/m062/test_sitl_uorb_target_grace.py
  tests/m062/test_sitl_control_tick_abort_skip.py
  tests/m1/test_mode_a_integration.py
  tests/m1/test_native_explorer.py
  tests/m4/test_perception_pipeline.py
  tests/m5/test_inspection_mission.py
  tests/p1/test_runtime_config.py
  tests/p1/test_time_sync_and_frames.py
  tests/p2/test_fault_and_concurrency.py
  tests/phase1/test_snapshot_core.py
  tests/phase1/test_volume_slices.py
  tests/phase2/test_architecture_boundaries.py
  tests/test_m05.py
  tests/test_m05_time.py
  tests/test_m05_world_anchor.py
  apps/ground_station/tests/test_control_policy.py
  apps/ground_station/tests/test_gateway_contract.py
  apps/ground_station/tests/test_gateway_refactor.py
  drone_ws/src/sky_sentinel_world/test/test_device_states.py
  drone_ws/src/sky_sentinel_world/test/test_inspection_assets.py
  drone_ws/src/sky_sentinel_world/test/test_layout.py
  drone_ws/src/sky_sentinel_world/test/test_navigation_obstacles.py
)

L2_TESTS=(
  tests/m062/test_observe_only_node.py
  tests/m063/test_session.py
  tests/m2/test_navigation.py
  tests/m2r1/test_geometry.py
  tests/m3/test_mission.py
  tests/mapping/test_sensor_rays.py
  tests/mapping/test_snapshot_service.py
  tests/phase1/test_mapping_package.py
  tests/phase1/test_mission_and_exploration.py
  tests/phase1/test_mission_quick_accept.py
  tests/phase1/test_navigation_package.py
  tests/phase2/test_mission_navigator.py
  tests/phase2/test_unified_motion.py
)

run_l0() {
  echo "=== [L0] Python syntax check ==="
  python3 -m compileall -q drone_ws/src scripts tests apps/ground_station/tests
  echo "=== [L0] Engineering consistency check ==="
  python3 scripts/check_engineering_consistency.py
  echo "=== [L0] Shell syntax check ==="
  shopt -s globstar nullglob
  bash -n scripts/*.sh scripts/**/*.sh
  echo "=== [L0] PASS ==="
}

run_l1() {
  echo "=== [L1] Pure-logic / ROS-independent unit tests ==="
  if ! python3 -m pytest --version >/dev/null 2>&1; then
    echo "ERROR: L1 requires pytest in python3 (python3 -m pytest not available)." >&2
    exit 3
  fi
  local failed=0
  for test_file in "${L1_TESTS[@]}"; do
    echo "--- pytest ${test_file} ---"
    if ! PYTHONPATH="${PY_L1_PATHS}${PYTHONPATH:+:$PYTHONPATH}" python3 -m pytest -q "${test_file}"; then
      failed=1
    fi
  done
  if [[ -x "$ROOT/drone_ws/build/sky_sentinel_gcs_core/test_gcs_core" ]]; then
    echo "--- C++ gtest: test_gcs_core ---"
    if ! "$ROOT/drone_ws/build/sky_sentinel_gcs_core/test_gcs_core"; then
      failed=1
    fi
  elif [[ -d "$ROOT/drone_ws/build/sky_sentinel_gcs_core" || -d "$ROOT/drone_ws/install/sky_sentinel_gcs_core" ]]; then
    if command -v colcon >/dev/null 2>&1; then
      echo "--- colcon test sky_sentinel_gcs_core ---"
      if ! (
        set +u
        [[ -f /opt/ros/humble/setup.bash ]] && source /opt/ros/humble/setup.bash
        set -u
        cd "$ROOT/drone_ws" && colcon test --packages-select sky_sentinel_gcs_core && colcon test-result --verbose --test-result-base build
      ); then
        failed=1
      fi
    else
      echo "WARN: sky_sentinel_gcs_core is built but colcon is not in PATH; skipping C++ tests."
    fi
  fi
  if [[ "$failed" -ne 0 ]]; then
    echo "=== [L1] FAIL ===" >&2
    exit 1
  fi
  echo "=== [L1] PASS ==="
}

run_l2() {
  echo "=== [L2] ROS 2 integration tests ==="
  if ! python3 -c "import rclpy, octomap_msgs, sensor_msgs_py" >/dev/null 2>&1; then
    echo "ERROR: L2 requires a sourced ROS 2 environment with rclpy, octomap_msgs, and sensor_msgs_py (e.g. inside skysentinel-dev after 'source scripts/env.sh')." >&2
    exit 3
  fi
  if ! python3 -m pytest --version >/dev/null 2>&1; then
    echo "ERROR: L2 requires pytest in python3." >&2
    exit 3
  fi
  PYTHONPATH="${PY_L1_PATHS}${PYTHONPATH:+:$PYTHONPATH}" python3 -m pytest -q "${L2_TESTS[@]}"
  echo "=== [L2] PASS ==="
}

run_l3() {
  echo "=== [L3] Gazebo simulation / closed-loop validation ==="
  if ! command -v gzserver >/dev/null 2>&1 || ! command -v ros2 >/dev/null 2>&1; then
    echo "ERROR: L3 requires Gazebo (gzserver) and ROS 2 (ros2) in PATH (run inside skysentinel-dev after 'source scripts/env.sh')." >&2
    exit 3
  fi
  if [[ "${SKY_SENTINEL_RUN_L3:-0}" != "1" ]]; then
    echo "ERROR: L3 launches a live Gazebo runtime and is gated behind SKY_SENTINEL_RUN_L3=1." >&2
    echo "Example: SKY_SENTINEL_RUN_L3=1 ./scripts/run_tests.sh --tier L3" >&2
    exit 4
  fi

  L3_PROFILE="${SKY_SENTINEL_L3_PROFILE:-zone_c_inspection}"
  local profile="$L3_PROFILE"
  local runtime_dir="${SKY_SENTINEL_RUNTIME_DIR:-$ROOT/logs/l3_runtime_${profile}_$$}"
  local archive_dir="${GCS_ARCHIVE_DIR:-$runtime_dir/archive}"
  L3_GW_PORT="${SKY_SENTINEL_L3_PORT:-}"
  if [[ -z "$L3_GW_PORT" ]]; then
    L3_GW_PORT="$(python3 - <<'PY'
import socket
with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
    s.bind(("127.0.0.1", 0))
    print(s.getsockname()[1])
PY
)"
  fi
  local gw_port="$L3_GW_PORT"
  mkdir -p "$runtime_dir" "$archive_dir"
  local gw_log="$runtime_dir/resident_gateway.log"
  L3_GW_PID=""

  cleanup_l3() {
    local rc=$?
    set +e
    echo "=== [L3] Stopping owned runtime (${L3_PROFILE:-unknown}) via Resident Gateway ==="
    if [[ -n "${L3_GW_PID:-}" ]] && kill -0 "$L3_GW_PID" 2>/dev/null; then
      python3 - "$L3_GW_PORT" <<'PY' || true
import json, sys, time, urllib.request
port = int(sys.argv[1])
base = f"http://127.0.0.1:{port}"
try:
    req = urllib.request.Request(
        f"{base}/api/runtime/control",
        data=json.dumps({"action": "STOP", "request_id": f"l3-stop-{int(time.time()*1000)}"}).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    urllib.request.urlopen(req, timeout=10).read()
except Exception as exc:
    print(f"[L3 cleanup] STOP request warning: {exc}")
deadline = time.monotonic() + 45
while time.monotonic() < deadline:
    try:
        with urllib.request.urlopen(f"{base}/api/runtime/status", timeout=3) as resp:
            st = json.loads(resp.read().decode("utf-8"))
        if st.get("runtime_state") in ("IDLE", "ERROR"):
            print(f"[L3 cleanup] runtime_state={st.get('runtime_state')}")
            break
    except Exception:
        break
    time.sleep(1.0)
PY
      kill -TERM -- "-$L3_GW_PID" 2>/dev/null || kill -TERM "$L3_GW_PID" 2>/dev/null || true
      for _ in $(seq 1 15); do
        kill -0 "$L3_GW_PID" 2>/dev/null || break
        sleep 0.5
      done
      if kill -0 "$L3_GW_PID" 2>/dev/null; then
        kill -KILL -- "-$L3_GW_PID" 2>/dev/null || kill -KILL "$L3_GW_PID" 2>/dev/null || true
      fi
      wait "$L3_GW_PID" 2>/dev/null || true
    fi
    exit "$rc"
  }
  trap cleanup_l3 EXIT INT TERM

  local t_start
  t_start=$(date +%s)
  echo "=== [L3] Starting Resident Gateway ($profile, port=$gw_port, runtime_dir=$runtime_dir) ==="
  SKY_SENTINEL_RUNTIME_DIR="$runtime_dir" \
    GCS_PORT="$gw_port" \
    GCS_ARCHIVE_DIR="$archive_dir" \
    SKY_SENTINEL_GUI="${SKY_SENTINEL_GUI:-0}" \
    setsid bash "$ROOT/apps/ground_station/run_gateway.sh" --role resident >"$gw_log" 2>&1 &
  L3_GW_PID=$!
  local gw_pid="$L3_GW_PID"

  echo "=== [L3] Starting owned runtime via POST /api/runtime/control and verifying health gates ==="
  python3 - "$gw_port" "$profile" "$gw_pid" "$gw_log" <<'PY'
import json, os, sys, time, urllib.error, urllib.request

port = int(sys.argv[1])
profile = sys.argv[2]
gw_pid = int(sys.argv[3])
gw_log = sys.argv[4]
base = f"http://127.0.0.1:{port}"

def get_json(path, timeout=5):
    with urllib.request.urlopen(f"{base}{path}", timeout=timeout) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))

def post_json(path, payload, timeout=15):
    req = urllib.request.Request(
        f"{base}{path}",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"HTTP {exc.code} on {path}: {body}") from exc

def gw_alive():
    try:
        os.kill(gw_pid, 0)
        return True
    except OSError:
        return False

def dump_log_tail():
    try:
        lines = open(gw_log, encoding="utf-8", errors="replace").read().splitlines()
        return "\n".join(lines[-25:])
    except OSError:
        return ""

# 1. Wait for resident gateway to accept requests in IDLE state.
deadline = time.monotonic() + 20
status = None
while time.monotonic() < deadline:
    if not gw_alive():
        raise SystemExit(f"Resident gateway exited early:\n{dump_log_tail()}")
    try:
        code, status = get_json("/api/runtime/status", timeout=3)
        if code == 200 and status.get("runtime_state") == "IDLE":
            break
    except Exception:
        pass
    time.sleep(0.5)
else:
    raise SystemExit(f"Timed out waiting for resident gateway IDLE state: {status}\n{dump_log_tail()}")

# 2. Trigger scenario START via the production Resident Gateway API.
code, start_resp = post_json(
    "/api/runtime/control",
    {
        "action": "START",
        "request_id": f"l3-start-{int(time.time()*1000)}",
        "profile": profile,
        "mode": "SITL_CONTROL",
    },
    timeout=20,
)
if code not in (200, 202):
    raise SystemExit(f"START rejected: HTTP {code} {start_resp}")

# 3. Poll until READY (or fail immediately on ERROR / timeout).
deadline = time.monotonic() + 240
rt = {}
while time.monotonic() < deadline:
    if not gw_alive():
        raise SystemExit(f"Resident gateway exited during START:\n{dump_log_tail()}")
    _, rt = get_json("/api/runtime/status", timeout=5)
    st = rt.get("runtime_state")
    if st == "READY":
        break
    if st == "ERROR":
        raise SystemExit(f"L3 runtime entered ERROR: {json.dumps(rt, ensure_ascii=False)}")
    time.sleep(1.0)
else:
    raise SystemExit(f"L3 runtime START timed out: {json.dumps(rt, ensure_ascii=False)}")

# 4. Strict health gate verification (bridge /api/health proxied by resident).
h_code, health = get_json("/api/health", timeout=5)
if h_code != 200:
    raise SystemExit(f"L3 /api/health returned HTTP {h_code}: {health}")
ok = bool(health.get("ok"))
sources = health.get("sources") or {}
online_sources = sorted(k for k, v in sources.items() if isinstance(v, dict) and v.get("online"))
required_sources = health.get("required_sources") or {}
missing_required_sources = sorted(k for k, v in required_sources.items() if not v)
required_services = health.get("required_services") or {}
offline_required_services = sorted(k for k, v in required_services.items() if not v)


print(json.dumps({
    "profile": rt.get("active_profile"),
    "runtime_state": rt.get("runtime_state"),
    "session_id": rt.get("session_id"),
    "gateway_ok": ok,
    "online_sources": online_sources,
    "required_sources_count": len(required_sources),
    "missing_required_sources": missing_required_sources,
    "required_services_count": len(required_services),
    "offline_required_services": offline_required_services,
}, ensure_ascii=False))

if (
    rt.get("runtime_state") != "READY"
    or not ok
    or not required_sources
    or missing_required_sources
    or not required_services
    or offline_required_services
):
    raise SystemExit(
        f"L3 health gate failed: state={rt.get('runtime_state')} gateway_ok={ok} "
        f"missing_required_sources={missing_required_sources} "
        f"offline_required_services={offline_required_services} health={health}"
    )
PY

  local t_end
  t_end=$(date +%s)
  echo "=== [L3] PASS (${profile}, $((t_end - t_start))s) ==="
}

run_l4() {
  echo "=== [L4] PX4 SITL simulation validation (real hardware OUT_OF_SCOPE) ==="
  if [[ "${SKY_SENTINEL_RUN_L4:-0}" != "1" ]]; then
    echo "BLOCKED: L4 (PX4 SITL, ARM, Offboard, real flight) is explicitly gated and NOT RUN in P0. Set SKY_SENTINEL_RUN_L4=1 for authorized PX4 SITL simulation only." >&2
    exit 4
  fi
  if ! command -v gzserver >/dev/null 2>&1 || ! command -v ros2 >/dev/null 2>&1; then
    echo "ERROR: L4 requires Gazebo (gzserver) and ROS 2 (ros2) in PATH (run inside skysentinel-dev after 'source scripts/env.sh')." >&2
    exit 3
  fi
  if ! python3 -c "import pyulog, numpy" >/dev/null 2>&1; then
    echo "ERROR: L4 requires pyulog and numpy in python3 for automated ULog auditing." >&2
    exit 3
  fi
  local l4_args=(run --profile "${SKY_SENTINEL_L4_PROFILE:-zone_c_inspection}")
  [[ -n "${SKY_SENTINEL_L4_RUNTIME_DIR:-}" ]] && l4_args+=(--runtime-dir "$SKY_SENTINEL_L4_RUNTIME_DIR")
  [[ -n "${SKY_SENTINEL_L4_OUTPUT_JSON:-}" ]] && l4_args+=(--output-json "$SKY_SENTINEL_L4_OUTPUT_JSON")
  [[ -n "${SKY_SENTINEL_L4_MISSION_TIMEOUT_S:-}" ]] && l4_args+=(--mission-timeout-s "$SKY_SENTINEL_L4_MISSION_TIMEOUT_S")
  python3 "$ROOT/scripts/l4_sitl_acceptance.py" "${l4_args[@]}"
}

case "$TIER" in
  L0) run_l0 ;;
  L1) run_l1 ;;
  L2) run_l2 ;;
  L3) run_l3 ;;
  L4) run_l4 ;;
  all-ci)
    run_l0
    run_l1
    ;;
  *)
    echo "ERROR: Invalid tier '$TIER'." >&2
    usage >&2
    exit 2
    ;;
esac
