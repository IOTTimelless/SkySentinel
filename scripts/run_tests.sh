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
  L4      PX4 SITL / hardware validation (explicitly gated, NOT RUN in P0)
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
  tests/gcs/test_flight_log.py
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
  tests/m1/test_mode_a_integration.py
  tests/m4/test_perception_pipeline.py
  tests/m5/test_inspection_mission.py
  tests/p1/test_runtime_config.py
  tests/p2/test_fault_and_concurrency.py
  tests/phase1/test_snapshot_core.py
  tests/phase1/test_volume_slices.py
  tests/phase2/test_architecture_boundaries.py
  tests/test_m05.py
  tests/test_m05_time.py
  tests/test_m05_world_anchor.py
  apps/ground_station/tests/test_control_policy.py
  apps/ground_station/tests/test_gateway_contract.py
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

  local profile="${SKY_SENTINEL_L3_PROFILE:-zone_c_inspection}"
  local runtime_dir="${SKY_SENTINEL_RUNTIME_DIR:-$ROOT/logs/l3_runtime_${profile}_$$}"
  mkdir -p "$runtime_dir"

  cleanup_l3() {
    local rc=$?
    echo "=== [L3] Stopping owned runtime ($profile) ==="
    SKY_SENTINEL_RUNTIME_DIR="$runtime_dir" python3 scripts/skysentinel_runtime.py --repo-root "$ROOT" stop || true
    exit "$rc"
  }
  trap cleanup_l3 EXIT INT TERM

  local t_start
  t_start=$(date +%s)
  echo "=== [L3] Preflight ($profile, runtime_dir=$runtime_dir) ==="
  SKY_SENTINEL_RUNTIME_DIR="$runtime_dir" python3 scripts/skysentinel_runtime.py --repo-root "$ROOT" preflight --profile "$profile"

  echo "=== [L3] Starting owned runtime ($profile) ==="
  SKY_SENTINEL_RUNTIME_DIR="$runtime_dir" python3 scripts/skysentinel_runtime.py --repo-root "$ROOT" start --profile "$profile"

  echo "=== [L3] Verifying Gateway /api/health and owned status ==="
  local status_json
  status_json="$(SKY_SENTINEL_RUNTIME_DIR="$runtime_dir" python3 scripts/skysentinel_runtime.py --repo-root "$ROOT" status)"
  python3 - "$status_json" <<'PY'
import json, sys
data = json.loads(sys.argv[1])
state = data.get("state")
gw = data.get("gateway") or {}
ok = bool(gw.get("ok"))
sources = gw.get("sources") or {}
online = [k for k, v in sources.items() if isinstance(v, dict) and v.get("online")]
print(json.dumps({
    "profile": data.get("profile"),
    "state": state,
    "pid_alive": data.get("pid_alive"),
    "gateway_ok": ok,
    "online_sources": sorted(online),
}, ensure_ascii=False))
if state != "READY" or not ok:
    raise SystemExit(f"L3 health gate failed: state={state} gateway_ok={ok}")
PY

  local t_end
  t_end=$(date +%s)
  echo "=== [L3] PASS (${profile}, $((t_end - t_start))s) ==="
}

run_l4() {
  echo "=== [L4] PX4 SITL / hardware validation ==="
  echo "BLOCKED: L4 (PX4 SITL, ARM, Offboard, real flight) is explicitly gated and NOT RUN in P0. Requires separate user authorization." >&2
  exit 4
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
