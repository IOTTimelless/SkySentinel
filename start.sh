#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
GCS_PORT="${GCS_PORT:-8769}"
RUNTIME_DIR="${SKY_SENTINEL_RUNTIME_DIR:-$REPO_ROOT/logs/runtime}"
GATEWAY_PID_FILE="$RUNTIME_DIR/gateway.pid"
GATEWAY_LOG_FILE="$RUNTIME_DIR/gateway.log"
AUTOSTART=1
GUI=1
DEFAULT_PROFILE="zone_c_inspection"
DEFAULT_MODE="SITL_CONTROL"

if [[ "${SKY_SENTINEL_NO_AUTOSTART:-0}" == "1" ]]; then
  AUTOSTART=0
fi

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-autostart)
      AUTOSTART=0
      shift
      ;;
    --headless)
      GUI=0
      shift
      ;;
    --profile)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for --profile" >&2
        exit 2
      fi
      DEFAULT_PROFILE="$2"
      shift 2
      ;;
    --mode)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for --mode" >&2
        exit 2
      fi
      DEFAULT_MODE="$2"
      shift 2
      ;;
    --port)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for --port" >&2
        exit 2
      fi
      GCS_PORT="$2"
      shift 2
      ;;
    -h|--help)
      echo "Usage: ./start.sh [--no-autostart] [--headless] [--profile zone_c_inspection|zone_a_exploration|aws_warehouse] [--mode SITL_CONTROL|KINEMATIC|OBSERVE_ONLY] [--port 8769]"
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

case "$DEFAULT_PROFILE" in
  zone_c_inspection|zone_a_exploration|aws_warehouse) ;;
  *)
    echo "Unsupported profile: $DEFAULT_PROFILE" >&2
    exit 2
    ;;
esac

case "$DEFAULT_MODE" in
  SITL_CONTROL|KINEMATIC|OBSERVE_ONLY) ;;
  *)
    echo "Unsupported mode: $DEFAULT_MODE" >&2
    exit 2
    ;;
esac

UNDERLAY_ROOT="${SKY_SENTINEL_UNDERLAY_ROOT:-/workspace/mid360-uav-sim}"
START_EPOCH_S=$(date +%s)
log_step() {
  local icon="$1"
  shift
  local now
  now=$(date +%s)
  printf "[%s +%2ds] %s\n" "$icon" "$((now - START_EPOCH_S))" "$*"
}

log_step "…" "环境检查：验证只读 Underlay 依赖..."
if [[ ! -f "$UNDERLAY_ROOT/drone_ws/install/setup.bash" ]]; then
  log_step "✗" "Underlay 不可用: $UNDERLAY_ROOT" >&2
  echo "请设置 SKY_SENTINEL_UNDERLAY_ROOT 指向已验证的只读 Underlay 目录。" >&2
  exit 1
fi
log_step "✓" "环境检查通过 ($UNDERLAY_ROOT)"

OVERLAY_SETUP="$REPO_ROOT/drone_ws/install/local_setup.bash"
NEED_BUILD=0
if [[ ! -f "$OVERLAY_SETUP" ]]; then
  NEED_BUILD=1
elif [[ -d "$REPO_ROOT/drone_ws/src" ]]; then
  if find "$REPO_ROOT/drone_ws/src" -type f -newer "$OVERLAY_SETUP" -print -quit | grep -q .; then
    NEED_BUILD=1
  fi
fi

if [[ "$NEED_BUILD" -eq 1 ]]; then
  log_step "…" "构建准备：检测到 Overlay 缺失或源码更新，正在执行增量构建..."
  env -u COLCON_PREFIX_PATH -u AMENT_PREFIX_PATH "$REPO_ROOT/scripts/build.sh"
  log_step "✓" "Overlay 构建完成"
else
  log_step "✓" "构建准备：Overlay 构建产物已是最新"
fi

STATUS_URL="http://127.0.0.1:${GCS_PORT}/api/runtime/status"
BASE_URL="http://127.0.0.1:${GCS_PORT}"

check_gateway() {
  python3 - "$STATUS_URL" <<'PY'
import json, sys, urllib.request
try:
    with urllib.request.urlopen(sys.argv[1], timeout=1.5) as resp:
        data = json.loads(resp.read())
    # Reuse a resident Gateway only when it is in a usable lifecycle state.
    # An old ERROR response keeps the browser connected to a dead session and
    # must be replaced by a fresh resident process.
    reusable = {"IDLE", "STARTING", "READY", "SWITCHING", "STOPPING"}
    sys.exit(0 if resp.status == 200 and isinstance(data, dict) and data.get("runtime_state") in reusable else 1)
except Exception:
    sys.exit(1)
PY
}

if check_gateway; then
  echo "SkySentinel Ground Station is already running: $BASE_URL"
  exit 0
fi

# If the port is already occupied by a non-resident or legacy process, attempt
# targeted cleanup of stale SkySentinel gateway.py processes (no pkill).
if ! python3 - "$GCS_PORT" "$$" <<'PY'
import os, signal, socket, sys, time
from pathlib import Path

port = int(sys.argv[1])
self_pid = int(sys.argv[2])
my_pid = os.getpid()

def port_is_free(p: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("127.0.0.1", p))
            return True
        except OSError:
            return False

if port_is_free(port):
    sys.exit(0)

# Find stale SkySentinel gateway.py processes via /proc cmdline only.
targets: list[int] = []
for entry in Path("/proc").iterdir():
    if not entry.name.isdigit():
        continue
    pid = int(entry.name)
    if pid in (self_pid, my_pid):
        continue
    try:
        raw = (entry / "cmdline").read_bytes()
    except OSError:
        continue
    cmd = raw.replace(b"\x00", b" ").decode("utf-8", errors="ignore")
    if "apps/ground_station/gateway/gateway.py" in cmd:
        targets.append(pid)

if targets:
    print(f"Stopping stale SkySentinel gateway.py process(es) occupying port {port}: {targets}")
    for pid in targets:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        alive = []
        for pid in targets:
            try:
                os.kill(pid, 0)
                alive.append(pid)
            except OSError:
                pass
        if not alive:
            break
        time.sleep(0.1)
    for pid in targets:
        try:
            os.kill(pid, 0)
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and not port_is_free(port):
        time.sleep(0.1)

sys.exit(0 if port_is_free(port) else 1)
PY
then
  echo "Error: port ${GCS_PORT} is still in use by a non-SkySentinel process." >&2
  echo "To run alongside it, pick a free port: ./start.sh --port 18769" >&2
  echo "Or inspect processes manually: ps -eo pid,cmd | grep '[g]ateway.py'" >&2
  exit 1
fi

mkdir -p "$RUNTIME_DIR"
touch "$GATEWAY_LOG_FILE"

log_step "…" "Gateway 初始化：启动常驻地面站服务 (端口 $GCS_PORT)..."
export GCS_PORT
export SKY_SENTINEL_GUI="$GUI"
setsid "$REPO_ROOT/apps/ground_station/run_gateway.sh" --role resident >>"$GATEWAY_LOG_FILE" 2>&1 < /dev/null &
GATEWAY_PID=$!
echo "$GATEWAY_PID" > "$GATEWAY_PID_FILE"

READY=0
for _ in $(seq 1 30); do
  if ! kill -0 "$GATEWAY_PID" 2>/dev/null; then
    log_step "✗" "常驻 Gateway 异常退出 (pid=$GATEWAY_PID)，最近日志：" >&2
    tail -n 30 "$GATEWAY_LOG_FILE" >&2 || true
    rm -f "$GATEWAY_PID_FILE"
    exit 1
  fi
  if check_gateway; then
    READY=1
    break
  fi
  sleep 0.5
done

if [[ "$READY" -ne 1 ]]; then
  log_step "✗" "等待常驻 Gateway 超时 ($STATUS_URL)，最近日志：" >&2
  tail -n 30 "$GATEWAY_LOG_FILE" >&2 || true
  exit 1
fi
log_step "✓" "Gateway 已就绪 (pid=$GATEWAY_PID)"

if [[ "$AUTOSTART" -eq 1 ]]; then
  log_step "…" "正在启动默认场景 ${DEFAULT_PROFILE} (${DEFAULT_MODE})，地面站地址: $BASE_URL"
  python3 - "$BASE_URL" "$DEFAULT_PROFILE" "$DEFAULT_MODE" "$START_EPOCH_S" <<'PY' || true
import json, sys, time, urllib.request
base_url, profile, mode, start_epoch = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
try:
    with urllib.request.urlopen(f"{base_url}/api/runtime/status", timeout=2) as resp:
        st = json.loads(resp.read())
    if st.get("runtime_state") == "IDLE":
        body = json.dumps({
            "action": "START",
            "request_id": f"autostart-{int(time.time() * 1000)}",
            "profile": profile,
            "mode": mode,
        }).encode("utf-8")
        req = urllib.request.Request(
            f"{base_url}/api/runtime/control",
            data=body,
            headers={"Content-Type": "application/json", "Origin": base_url},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=3):
            pass
    last_sig = ""
    deadline = time.monotonic() + 75.0
    while time.monotonic() < deadline:
        try:
            with urllib.request.urlopen(f"{base_url}/api/runtime/status", timeout=2) as resp:
                cur = json.loads(resp.read())
        except Exception:
            time.sleep(0.5)
            continue
        state = cur.get("runtime_state", "")
        step = cur.get("step_label_zh") or cur.get("step") or ""
        detail = cur.get("step_detail") or ""
        pct = cur.get("progress", 0)
        waiting = cur.get("waiting_for") or []
        wait_txt = f" | 等待: {', '.join(waiting[:3])}{'...' if len(waiting) > 3 else ''}" if waiting else ""
        sig = f"{state}|{step}|{pct}|{detail}|{wait_txt}"
        elapsed = int(time.time() - start_epoch)
        if sig != last_sig:
            icon = "✓" if state == "READY" else ("✗" if state == "ERROR" else "…")
            msg = f"[{icon} +{elapsed:2d}s] {state} {pct:3d}% · {step}"
            if detail:
                msg += f" · {detail}"
            msg += wait_txt
            print(msg, flush=True)
            last_sig = sig
        if state == "READY":
            break
        if state == "ERROR":
            print(f"[✗ +{elapsed:2d}s] 启动失败：{cur.get('error') or '未知错误'}", file=sys.stderr, flush=True)
            print("建议：可打开地面站“系统管理”查看各阶段详情或重试启动。", file=sys.stderr, flush=True)
            break
        time.sleep(0.6)
except KeyboardInterrupt:
    print("\n已停止终端等待，后台地面站仍在运行。", flush=True)
except Exception as exc:
    print(f"Auto-start skipped: {exc}", file=sys.stderr)
PY
fi

log_step "✓" "SkySentinel 地面站已可用: $BASE_URL"
echo "    停止命令: ./stop.sh"
