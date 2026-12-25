#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
GCS_PORT="${GCS_PORT:-8769}"
RUNTIME_DIR="${SKY_SENTINEL_RUNTIME_DIR:-$REPO_ROOT/logs/runtime}"
GATEWAY_PID_FILE="$RUNTIME_DIR/gateway.pid"
QGC_BRIDGE_PID_FILE="$RUNTIME_DIR/qgc_bridge.pid"
QGC_BRIDGE_DOMAIN_FILE="$RUNTIME_DIR/qgc_bridge.domain"
GZCLIENT_PID_FILE="$RUNTIME_DIR/gzclient.pid"
GZCLIENT_URI_FILE="$RUNTIME_DIR/gzclient.uri"
RVIZ2_PID_FILE="$RUNTIME_DIR/rviz2.pid"
RVIZ2_DOMAIN_FILE="$RUNTIME_DIR/rviz2.domain"
QGC_GCS_PID_FILE="$RUNTIME_DIR/qgc_gcs.pid"
INSIDE_CONTAINER=0
DOCKER_CONTAINER="${SKY_SENTINEL_DOCKER_CONTAINER:-skysentinel-dev}"
ORIG_ARGS=("$@")

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for --port" >&2
        exit 2
      fi
      GCS_PORT="$2"
      shift 2
      ;;
    --inside-container)
      INSIDE_CONTAINER=1
      shift
      ;;
    -h|--help)
      echo "Usage: ./stop.sh [--port 8769]"
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

BASE_URL="http://127.0.0.1:${GCS_PORT}"
STOP_EPOCH_S=$(date +%s)
log_step() {
  local icon="$1"
  shift
  local now
  now=$(date +%s)
  printf "[%s +%2ds] %s\n" "$icon" "$((now - STOP_EPOCH_S))" "$*"
}

is_in_container() {
  [[ -f "/.dockerenv" ]] || [[ -f "/opt/ros/humble/setup.bash" ]]
}

stop_pid_group() {
  local pid_file="$1"
  local label="$2"
  if [[ ! -f "$pid_file" ]]; then
    return 0
  fi
  local pid
  pid=$(tr -d '[:space:]' < "$pid_file" || true)
  if [[ "$pid" =~ ^[0-9]+$ ]]; then
    log_step "…" "正在退出 ${label} 进程组 (pgid=$pid)..."
    python3 - "$pid" <<'PY' || true
import os, signal, sys, time
pid = int(sys.argv[1])
def pg_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
        return True
    except OSError:
        return False

def kill_pg(pgid: int, sig: int) -> None:
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        pass

if pg_alive(pid):
    kill_pg(pid, signal.SIGINT)
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and pg_alive(pid):
        time.sleep(0.2)
if pg_alive(pid):
    kill_pg(pid, signal.SIGTERM)
    deadline = time.monotonic() + 4.0
    while time.monotonic() < deadline and pg_alive(pid):
        time.sleep(0.2)
if pg_alive(pid):
    kill_pg(pid, signal.SIGKILL)
PY
    log_step "✓" "${label} 已退出"
  fi
  rm -f "$pid_file"
}

if ! is_in_container && [[ "$INSIDE_CONTAINER" -eq 0 ]]; then
  stop_pid_group "$QGC_GCS_PID_FILE" "SkySentinelGCS 桌面地面站"
  if command -v docker >/dev/null 2>&1 && [[ "$(docker inspect -f '{{.State.Running}}' "$DOCKER_CONTAINER" 2>/dev/null || true)" == "true" ]]; then
    docker exec "$DOCKER_CONTAINER" /workspace/SkySentinel/stop.sh --inside-container "${ORIG_ARGS[@]}"
    exit 0
  fi
fi

log_step "…" "正在停止 SkySentinel (端口 $GCS_PORT)..."

# 0. Stop GUI visualization windows (RViz2, Gazebo Client) and QGC ROS2 bridge first.
stop_pid_group "$RVIZ2_PID_FILE" "RViz2 可视化窗口"
rm -f "$RVIZ2_DOMAIN_FILE"
stop_pid_group "$GZCLIENT_PID_FILE" "Gazebo 3D 窗口"
rm -f "$GZCLIENT_URI_FILE"
stop_pid_group "$QGC_BRIDGE_PID_FILE" "QGC ROS2 桥接"
rm -f "$QGC_BRIDGE_DOMAIN_FILE"

# 1. Ask resident Gateway to stop any active scenario cleanly.
python3 - "$BASE_URL" "$STOP_EPOCH_S" <<'PY' || true
import json, sys, time, urllib.error, urllib.request
base_url, stop_epoch = sys.argv[1], float(sys.argv[2])
try:
    with urllib.request.urlopen(f"{base_url}/api/runtime/status", timeout=1.5) as resp:
        st = json.loads(resp.read())
except Exception:
    sys.exit(0)

if st.get("runtime_state") in ("READY", "STARTING", "SWITCHING", "STOPPING"):
    if st.get("runtime_state") != "STOPPING":
        body = json.dumps({
            "action": "STOP",
            "request_id": f"stop-{int(time.time() * 1000)}",
        }).encode("utf-8")
        req = urllib.request.Request(
            f"{base_url}/api/runtime/control",
            data=body,
            headers={"Content-Type": "application/json", "Origin": base_url},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=3):
                pass
        except urllib.error.HTTPError:
            pass
    last_sig = ""
    deadline = time.monotonic() + 28.0
    while time.monotonic() < deadline:
        try:
            with urllib.request.urlopen(f"{base_url}/api/runtime/status", timeout=1.5) as resp:
                cur = json.loads(resp.read())
        except Exception:
            break
        state = cur.get("runtime_state", "")
        step = cur.get("step_label_zh") or cur.get("step") or ""
        pct = cur.get("progress", 0)
        sig = f"{state}|{step}|{pct}"
        elapsed = int(time.time() - stop_epoch)
        if sig != last_sig:
            print(f"[… +{elapsed:2d}s] {state} {pct:3d}% · {step}", flush=True)
            last_sig = sig
        if state in ("IDLE", "ERROR"):
            break
        time.sleep(0.4)
    else:
        print("[✗] 等待场景停止超时，将继续回收自有进程组。", file=sys.stderr, flush=True)
PY

# 2. Gracefully terminate the owned resident Gateway process group.
if [[ -f "$GATEWAY_PID_FILE" ]]; then
  GW_PID=$(tr -d '[:space:]' < "$GATEWAY_PID_FILE" || true)
  if [[ "$GW_PID" =~ ^[0-9]+$ ]]; then
    log_step "…" "正在退出常驻 Gateway 进程组 (pgid=$GW_PID)..."
    python3 - "$GW_PID" <<'PY'
import os, signal, sys, time
pid = int(sys.argv[1])
def pg_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
        return True
    except OSError:
        return False

def kill_pg(pgid: int, sig: int) -> None:
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        pass

if pg_alive(pid):
    kill_pg(pid, signal.SIGINT)
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline and pg_alive(pid):
        time.sleep(0.2)
if pg_alive(pid):
    kill_pg(pid, signal.SIGTERM)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline and pg_alive(pid):
        time.sleep(0.2)
if pg_alive(pid):
    kill_pg(pid, signal.SIGKILL)
PY
    log_step "✓" "常驻 Gateway 已退出"
  fi
  rm -f "$GATEWAY_PID_FILE"
fi

# 3. Fallback cleanup for any remaining owned supervisor recorded in instance.json.
if [[ -f "$RUNTIME_DIR/instance.json" ]]; then
  log_step "…" "清理残留的实例清单与仿真进程..."
  "$REPO_ROOT/scripts/skysentinel.sh" stop >/dev/null || true
  log_step "✓" "残留资源已清理"
fi

log_step "✓" "SkySentinel 已安全停止，历史巡检档案与日志已保留。"
