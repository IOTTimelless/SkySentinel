#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
GCS_PORT="${GCS_PORT:-8769}"
QGC_BRIDGE_PORT="${QGC_BRIDGE_PORT:-19450}"
QGC_VIDEO_RTP_PORT="${QGC_VIDEO_RTP_PORT:-5600}"
RUNTIME_DIR="${SKY_SENTINEL_RUNTIME_DIR:-$REPO_ROOT/logs/runtime}"
GATEWAY_PID_FILE="$RUNTIME_DIR/gateway.pid"
GATEWAY_LOG_FILE="$RUNTIME_DIR/gateway.log"
QGC_BRIDGE_PID_FILE="$RUNTIME_DIR/qgc_bridge.pid"
QGC_BRIDGE_LOG_FILE="$RUNTIME_DIR/qgc_bridge.log"
QGC_BRIDGE_DOMAIN_FILE="$RUNTIME_DIR/qgc_bridge.domain"
GZCLIENT_PID_FILE="$RUNTIME_DIR/gzclient.pid"
GZCLIENT_LOG_FILE="$RUNTIME_DIR/gzclient.log"
GZCLIENT_URI_FILE="$RUNTIME_DIR/gzclient.uri"
RVIZ2_PID_FILE="$RUNTIME_DIR/rviz2.pid"
RVIZ2_LOG_FILE="$RUNTIME_DIR/rviz2.log"
RVIZ2_DOMAIN_FILE="$RUNTIME_DIR/rviz2.domain"
QGC_GCS_PID_FILE="$RUNTIME_DIR/qgc_gcs.pid"
QGC_GCS_LOG_FILE="$RUNTIME_DIR/qgc_gcs.log"
AUTOSTART=1
GUI=1
ENABLE_QGC="${SKY_SENTINEL_ENABLE_QGC:-1}"
ENABLE_GUI_TOOLS="${SKY_SENTINEL_ENABLE_GUI_TOOLS:-1}"
INSIDE_CONTAINER=0
DOCKER_CONTAINER="${SKY_SENTINEL_DOCKER_CONTAINER:-skysentinel-dev}"
DEFAULT_PROFILE="zone_c_inspection"
DEFAULT_MODE="SITL_CONTROL"
ORIG_ARGS=("$@")

if [[ "${SKY_SENTINEL_NO_AUTOSTART:-0}" == "1" ]]; then
  AUTOSTART=0
fi

# 自动探测本机 X11 DISPLAY，避免在未继承桌面环境变量的终端中静默跳过 GUI
if [[ -z "${DISPLAY:-}" ]]; then
  for _xnum in 1 0 2; do
    if [[ -S "/tmp/.X11-unix/X${_xnum}" ]]; then
      export DISPLAY=":${_xnum}"
      break
    fi
  done
  if [[ -n "${DISPLAY:-}" && -z "${XAUTHORITY:-}" ]]; then
    if [[ -f "/run/user/$(id -u)/gdm/Xauthority" ]]; then
      export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
    elif [[ -f "${HOME}/.Xauthority" ]]; then
      export XAUTHORITY="${HOME}/.Xauthority"
    fi
  fi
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
    --no-qgc)
      ENABLE_QGC=0
      shift
      ;;
    --no-gui-tools)
      ENABLE_GUI_TOOLS=0
      shift
      ;;
    --inside-container)
      INSIDE_CONTAINER=1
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
      DEFAULT_MODE="SITL_CONTROL"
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
      echo "Usage: ./start.sh [--no-autostart] [--headless] [--no-qgc] [--profile zone_c_inspection|zone_a_exploration|aws_warehouse|ltu_cave] [--port 8769]"
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

case "$DEFAULT_PROFILE" in
  zone_c_inspection|zone_a_exploration|aws_warehouse|ltu_cave) ;;
  *)
    echo "Unsupported profile: $DEFAULT_PROFILE" >&2
    exit 2
    ;;
esac

DEFAULT_MODE="SITL_CONTROL"

START_EPOCH_S=$(date +%s)
log_step() {
  local icon="$1"
  shift
  local now
  now=$(date +%s)
  printf "[%s +%2ds] %s\n" "$icon" "$((now - START_EPOCH_S))" "$*"
}

is_in_container() {
  [[ -f "/.dockerenv" ]] || [[ -f "/opt/ros/humble/setup.bash" ]]
}

tcp_port_open() {
  local port="$1"
  python3 - "$port" <<'PY'
import socket, sys
port = int(sys.argv[1])
with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
    s.settimeout(0.8)
    sys.exit(0 if s.connect_ex(("127.0.0.1", port)) == 0 else 1)
PY
}

stop_owned_pgid() {
  local pid_file="$1"
  if [[ ! -f "$pid_file" ]]; then
    return 0
  fi
  local pid
  pid=$(tr -d '[:space:]' < "$pid_file" || true)
  if [[ "$pid" =~ ^[0-9]+$ ]]; then
    python3 - "$pid" <<'PY' || true
import os, signal, sys, time
pid = int(sys.argv[1])
def alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except OSError:
        return False
for sig, wait_s in ((signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
    if not alive(pid):
        break
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        break
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline and alive(pid):
        time.sleep(0.1)
PY
  fi
  rm -f "$pid_file"
}

resolve_qgc_ros_domain() {
  python3 - "http://127.0.0.1:${GCS_PORT}/api/runtime/status" "$REPO_ROOT/config/runtime/${DEFAULT_PROFILE}.json" "${ROS_DOMAIN_ID:-0}" <<'PY'
import json, sys, urllib.request
from pathlib import Path
status_url, profile_path, fallback = sys.argv[1], Path(sys.argv[2]), sys.argv[3]
try:
    with urllib.request.urlopen(status_url, timeout=1.5) as resp:
        data = json.loads(resp.read())
    dom = data.get("ros_domain_id")
    if isinstance(dom, int) and 0 <= dom <= 232:
        print(dom)
        sys.exit(0)
except Exception:
    pass
try:
    prof = json.loads(profile_path.read_text(encoding="utf-8"))
    dom = prof.get("ros_domain_id")
    if isinstance(dom, int) and 0 <= dom <= 232:
        print(dom)
        sys.exit(0)
except Exception:
    pass
print(fallback)
PY
}

start_qgc_bridge_container() {
  local domain_id
  domain_id=$(resolve_qgc_ros_domain)
  local prev_domain=""
  if [[ -f "$QGC_BRIDGE_DOMAIN_FILE" ]]; then
    prev_domain=$(tr -d '[:space:]' < "$QGC_BRIDGE_DOMAIN_FILE" || true)
  fi

  if [[ -f "$QGC_BRIDGE_PID_FILE" ]]; then
    local bpid
    bpid=$(tr -d '[:space:]' < "$QGC_BRIDGE_PID_FILE" || true)
    if [[ "$bpid" =~ ^[0-9]+$ ]] && kill -0 "$bpid" 2>/dev/null && tcp_port_open "$QGC_BRIDGE_PORT"; then
      if [[ "$prev_domain" == "$domain_id" ]]; then
        log_step "✓" "QGC ROS2 桥接已在运行 (pid=$bpid, ROS_DOMAIN_ID=$domain_id, TCP 127.0.0.1:$QGC_BRIDGE_PORT)"
        return 0
      fi
      log_step "…" "检测到场景 ROS_DOMAIN_ID 变更 ($prev_domain -> $domain_id)，正在重启 QGC ROS2 桥接..."
      stop_owned_pgid "$QGC_BRIDGE_PID_FILE"
    else
      stop_owned_pgid "$QGC_BRIDGE_PID_FILE"
    fi
  fi

  local bridge_bin="$REPO_ROOT/apps/qgc_gcs/bridge/build/qgc_ros2_bridge/qgc_ros2_bridge"
  if [[ ! -x "$bridge_bin" ]]; then
    log_step "…" "QGC 桥接尚未编译，正在执行构建..."
    "$REPO_ROOT/apps/qgc_gcs/bridge/scripts/build_bridge.sh" >>"$QGC_BRIDGE_LOG_FILE" 2>&1
  fi

  mkdir -p "$RUNTIME_DIR"
  touch "$QGC_BRIDGE_LOG_FILE"
  log_step "…" "启动 QGC ROS2 桥接与视频推流 (ROS_DOMAIN_ID=$domain_id, TCP :$QGC_BRIDGE_PORT, RTP :$QGC_VIDEO_RTP_PORT)..."
  setsid env \
    ROS_DOMAIN_ID="$domain_id" \
    ROS_LOCALHOST_ONLY=0 \
    QGC_BRIDGE_PORT="$QGC_BRIDGE_PORT" \
    QGC_VIDEO_RTP_PORT="$QGC_VIDEO_RTP_PORT" \
    "$REPO_ROOT/apps/qgc_gcs/bridge/scripts/run_bridge.sh" >>"$QGC_BRIDGE_LOG_FILE" 2>&1 < /dev/null &
  local bpid=$!
  echo "$bpid" > "$QGC_BRIDGE_PID_FILE"
  echo "$domain_id" > "$QGC_BRIDGE_DOMAIN_FILE"

  local ready=0
  for _ in $(seq 1 20); do
    if ! kill -0 "$bpid" 2>/dev/null; then
      log_step "✗" "QGC ROS2 桥接异常退出 (pid=$bpid)，最近日志：" >&2
      tail -n 20 "$QGC_BRIDGE_LOG_FILE" >&2 || true
      rm -f "$QGC_BRIDGE_PID_FILE"
      return 1
    fi
    if tcp_port_open "$QGC_BRIDGE_PORT"; then
      ready=1
      break
    fi
    sleep 0.5
  done

  if [[ "$ready" -ne 1 ]]; then
    log_step "✗" "等待 QGC ROS2 桥接就绪超时 (127.0.0.1:$QGC_BRIDGE_PORT)，日志: $QGC_BRIDGE_LOG_FILE" >&2
    return 1
  fi
  log_step "✓" "QGC ROS2 桥接已就绪 (pid=$bpid, ROS_DOMAIN_ID=$domain_id, TCP 127.0.0.1:$QGC_BRIDGE_PORT)"
}

resolve_gazebo_master_uri() {
  python3 - "$RUNTIME_DIR/instance.json" <<'PY'
import json, sys
from pathlib import Path
p = Path(sys.argv[1])
try:
    data = json.loads(p.read_text(encoding="utf-8"))
    uri = data.get("gazebo_master_uri")
    if isinstance(uri, str) and uri.startswith("http://"):
        print(uri)
        sys.exit(0)
except Exception:
    pass
print("")
PY
}

start_gazebo_and_rviz_container() {
  if [[ "$GUI" -ne 1 || "$ENABLE_GUI_TOOLS" -ne 1 || -z "${DISPLAY:-}" ]]; then
    return 0
  fi

  local domain_id
  domain_id=$(resolve_qgc_ros_domain)
  local gz_uri
  gz_uri=$(resolve_gazebo_master_uri)

  mkdir -p "$RUNTIME_DIR"

  # 1. Start Gazebo 3D Client (gzclient) attached to active instance's GAZEBO_MASTER_URI
  if [[ -n "$gz_uri" ]] && command -v gzclient >/dev/null 2>&1; then
    local prev_uri=""
    [[ -f "$GZCLIENT_URI_FILE" ]] && prev_uri=$(tr -d '[:space:]' < "$GZCLIENT_URI_FILE" || true)
    local need_gz=1
    if [[ -f "$GZCLIENT_PID_FILE" ]]; then
      local gpid
      gpid=$(tr -d '[:space:]' < "$GZCLIENT_PID_FILE" || true)
      if [[ "$gpid" =~ ^[0-9]+$ ]] && kill -0 "$gpid" 2>/dev/null && [[ "$prev_uri" == "$gz_uri" ]]; then
        log_step "✓" "Gazebo 3D 窗口已在运行 (pid=$gpid, URI=$gz_uri)"
        need_gz=0
      else
        stop_owned_pgid "$GZCLIENT_PID_FILE"
      fi
    fi
    if [[ "$need_gz" -eq 1 ]]; then
      touch "$GZCLIENT_LOG_FILE"
      local sw_gl=()
      if [[ ! -e /dev/dri/renderD128 && ! -e /dev/dri/card0 ]]; then
        sw_gl=(LIBGL_ALWAYS_SOFTWARE=1)
      fi
      log_step "…" "启动 Gazebo 3D 窗口 (GAZEBO_MASTER_URI=$gz_uri)..."
      setsid env \
        DISPLAY="$DISPLAY" \
        QT_X11_NO_MITSHM=1 \
        "${sw_gl[@]}" \
        GAZEBO_MASTER_URI="$gz_uri" \
        gzclient >>"$GZCLIENT_LOG_FILE" 2>&1 < /dev/null &
      local gpid=$!
      echo "$gpid" > "$GZCLIENT_PID_FILE"
      echo "$gz_uri" > "$GZCLIENT_URI_FILE"
      sleep 1.0
      if kill -0 "$gpid" 2>/dev/null; then
        log_step "✓" "Gazebo 3D 窗口已启动 (pid=$gpid, 日志: $GZCLIENT_LOG_FILE)"
      else
        log_step "✗" "Gazebo 3D 窗口启动失败，日志: $GZCLIENT_LOG_FILE" >&2
        rm -f "$GZCLIENT_PID_FILE"
      fi
    fi
  fi

  # 2. Start RViz2 attached to active instance's ROS_DOMAIN_ID
  local rviz_cfg="$REPO_ROOT/drone_ws/src/sky_sentinel_mission/rviz/skysentinel_full_mission.rviz"
  local prev_rviz_dom=""
  [[ -f "$RVIZ2_DOMAIN_FILE" ]] && prev_rviz_dom=$(tr -d '[:space:]' < "$RVIZ2_DOMAIN_FILE" || true)
  local need_rviz=1
  if [[ -f "$RVIZ2_PID_FILE" ]]; then
    local rpid
    rpid=$(tr -d '[:space:]' < "$RVIZ2_PID_FILE" || true)
    if [[ "$rpid" =~ ^[0-9]+$ ]] && kill -0 "$rpid" 2>/dev/null && [[ "$prev_rviz_dom" == "$domain_id" ]]; then
      log_step "✓" "RViz2 窗口已在运行 (pid=$rpid, ROS_DOMAIN_ID=$domain_id)"
      need_rviz=0
    else
      stop_owned_pgid "$RVIZ2_PID_FILE"
    fi
  fi
  if [[ "$need_rviz" -eq 1 ]]; then
    touch "$RVIZ2_LOG_FILE"
    log_step "…" "启动 RViz2 可视化窗口 (ROS_DOMAIN_ID=$domain_id)..."
    setsid bash -c "
      set +u
      source /opt/ros/humble/setup.bash
      [[ -f '$REPO_ROOT/drone_ws/install/setup.bash' ]] && source '$REPO_ROOT/drone_ws/install/setup.bash'
      export DISPLAY='$DISPLAY'
      export QT_X11_NO_MITSHM=1
      export ROS_DOMAIN_ID='$domain_id'
      export ROS_LOCALHOST_ONLY=0
      if [[ -f '$rviz_cfg' ]]; then
        exec rviz2 -d '$rviz_cfg' --ros-args -p use_sim_time:=true
      else
        exec rviz2 --ros-args -p use_sim_time:=true
      fi
    " >>"$RVIZ2_LOG_FILE" 2>&1 < /dev/null &
    local rpid=$!
    echo "$rpid" > "$RVIZ2_PID_FILE"
    echo "$domain_id" > "$RVIZ2_DOMAIN_FILE"
    sleep 1.0
    if kill -0 "$rpid" 2>/dev/null; then
      log_step "✓" "RViz2 窗口已启动 (pid=$rpid, 日志: $RVIZ2_LOG_FILE)"
    else
      log_step "✗" "RViz2 窗口启动失败，日志: $RVIZ2_LOG_FILE" >&2
      rm -f "$RVIZ2_PID_FILE"
    fi
  fi
}

ensure_qgc_chinese_domestic_ini() {
  python3 - <<'PY' || true
import configparser
from pathlib import Path

ini_dir = Path.home() / ".config" / "SkySentinel"
ini_dir.mkdir(parents=True, exist_ok=True)
ini_path = ini_dir / "SkySentinelGCS Daily.ini"

cfg = configparser.RawConfigParser()
cfg.optionxform = str
if ini_path.exists():
    cfg.read(ini_path, encoding="utf-8")

if not cfg.has_section("General"):
    cfg.add_section("General")
cfg.set("General", "qLocaleLanguage", "58")
cfg.set("General", "indoorPalette", "1")
cur_url = cfg.get("General", "customURL", fallback="")
if "autonavi.com" not in cur_url and "tianditu.gov.cn" not in cur_url:
    cfg.set("General", "customURL", '"https://webrd01.is.autonavi.com/appmaptile?lang=zh_cn&size=1&scale=1&style=8&x={x}&y={y}&z={z}"')

if not cfg.has_section("FlightMap"):
    cfg.add_section("FlightMap")
cfg.set("FlightMap", "mapProvider", "CustomURL")
cfg.set("FlightMap", "mapType", "Custom")

if not cfg.has_section("FlightMapPosition"):
    cfg.add_section("FlightMapPosition")
try:
    lat = float(cfg.get("FlightMapPosition", "Latitude", fallback="0"))
    lon = float(cfg.get("FlightMapPosition", "Longitude", fallback="0"))
except ValueError:
    lat, lon = 0.0, 0.0
if not (3.0 <= lat <= 54.0 and 73.0 <= lon <= 136.0):
    cfg.set("FlightMapPosition", "Latitude", "39.9042")
    cfg.set("FlightMapPosition", "Longitude", "116.4074")
    cfg.set("FlightMapPosition", "FlightMapZoom", "15")

if not cfg.has_section("MainWindowState"):
    cfg.add_section("MainWindowState")
try:
    w = int(cfg.get("MainWindowState", "width", fallback="0"))
    h = int(cfg.get("MainWindowState", "height", fallback="0"))
except ValueError:
    w, h = 0, 0
if w < 1280 or h < 760:
    cfg.set("MainWindowState", "width", "1440")
    cfg.set("MainWindowState", "height", "860")
    cfg.set("MainWindowState", "x", "60")
    cfg.set("MainWindowState", "y", "40")

with ini_path.open("w", encoding="utf-8") as f:
    cfg.write(f, space_around_delimiters=False)
PY
}

start_qgc_desktop_host() {
  local qgc_bin="$REPO_ROOT/apps/qgc_gcs/build/Release/SkySentinelGCS"
  if [[ ! -x "$qgc_bin" ]]; then
    log_step "✗" "未找到 QGC 桌面端可执行文件: $qgc_bin" >&2
    echo "请先运行: ./apps/qgc_gcs/scripts/build_qgc.sh" >&2
    return 1
  fi

  if [[ -f "$QGC_GCS_PID_FILE" ]]; then
    local qpid
    qpid=$(tr -d '[:space:]' < "$QGC_GCS_PID_FILE" || true)
    if [[ "$qpid" =~ ^[0-9]+$ ]] && kill -0 "$qpid" 2>/dev/null; then
      log_step "✓" "SkySentinelGCS 桌面地面站已在运行 (pid=$qpid)"
      return 0
    fi
    rm -f "$QGC_GCS_PID_FILE"
  fi

  ensure_qgc_chinese_domestic_ini
  mkdir -p "$RUNTIME_DIR"
  touch "$QGC_GCS_LOG_FILE"
  log_step "…" "启动 SkySentinelGCS 桌面地面站窗口（全中文 + 国内高德地图）..."
  (
    # shellcheck disable=SC1091
    source "$REPO_ROOT/apps/qgc_gcs/scripts/env.sh"
    export LANG="${LANG:-zh_CN.UTF-8}"
    setsid "$qgc_bin" >>"$QGC_GCS_LOG_FILE" 2>&1 < /dev/null &
    echo "$!" > "$QGC_GCS_PID_FILE"
  )
  local qpid
  qpid=$(tr -d '[:space:]' < "$QGC_GCS_PID_FILE" || true)
  sleep 1.2
  if [[ -z "$qpid" ]] || ! kill -0 "$qpid" 2>/dev/null; then
    log_step "✗" "SkySentinelGCS 桌面地面站启动失败，最近日志：" >&2
    tail -n 25 "$QGC_GCS_LOG_FILE" >&2 || true
    rm -f "$QGC_GCS_PID_FILE"
    return 1
  fi
  log_step "✓" "SkySentinelGCS 桌面地面站已启动 (pid=$qpid, 日志: $QGC_GCS_LOG_FILE)"
}

# Host transparent wrapper: run container-side ROS2/Web/Gazebo/RViz2/Bridge, then launch host SkySentinelGCS GUI.
if ! is_in_container && [[ "$INSIDE_CONTAINER" -eq 0 ]]; then
  if ! command -v docker >/dev/null 2>&1; then
    log_step "✗" "当前在宿主机环境且未检测到 docker 命令，无法拉起 ROS2/Gazebo 容器。" >&2
    exit 1
  fi
  if [[ "$(docker inspect -f '{{.State.Running}}' "$DOCKER_CONTAINER" 2>/dev/null || true)" != "true" ]]; then
    log_step "✗" "容器 $DOCKER_CONTAINER 未运行，请先启动容器: docker start $DOCKER_CONTAINER" >&2
    exit 1
  fi
  if [[ "$GUI" -eq 1 && -n "${DISPLAY:-}" ]] && command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
  fi
  log_step "…" "宿主机入口：正在通过容器 $DOCKER_CONTAINER 拉起 Web / Gazebo / RViz2 / QGC 桥接..."
  DOCKER_ENV_ARGS=(
    -e "QT_X11_NO_MITSHM=1"
    -e "GCS_PORT=$GCS_PORT"
    -e "QGC_BRIDGE_PORT=$QGC_BRIDGE_PORT"
    -e "QGC_VIDEO_RTP_PORT=$QGC_VIDEO_RTP_PORT"
    -e "SKY_SENTINEL_ENABLE_QGC=$ENABLE_QGC"
    -e "SKY_SENTINEL_ENABLE_GUI_TOOLS=$ENABLE_GUI_TOOLS"
    -e "SKY_SENTINEL_NO_AUTOSTART=${SKY_SENTINEL_NO_AUTOSTART:-0}"
  )
  if [[ -n "${DISPLAY:-}" ]]; then
    DOCKER_ENV_ARGS+=(-e "DISPLAY=$DISPLAY")
  fi
  if [[ -n "${XAUTHORITY:-}" ]]; then
    DOCKER_ENV_ARGS+=(-e "XAUTHORITY=$XAUTHORITY")
  fi
  if [[ -n "${SKY_SENTINEL_START_WAIT_S:-}" ]]; then
    DOCKER_ENV_ARGS+=(-e "SKY_SENTINEL_START_WAIT_S=$SKY_SENTINEL_START_WAIT_S")
  fi
  docker exec "${DOCKER_ENV_ARGS[@]}" "$DOCKER_CONTAINER" \
    /workspace/SkySentinel/start.sh --inside-container "${ORIG_ARGS[@]}"

  if [[ "$ENABLE_QGC" -eq 1 && "$GUI" -eq 1 ]]; then
    start_qgc_desktop_host
  fi
  log_step "✓" "全部组件已就绪：Web=http://127.0.0.1:${GCS_PORT} | QGC Bridge=127.0.0.1:${QGC_BRIDGE_PORT} | Gazebo & RViz2 & SkySentinelGCS"
  echo "    停止命令: ./stop.sh"
  exit 0
fi

UNDERLAY_ROOT="${SKY_SENTINEL_UNDERLAY_ROOT:-/workspace/mid360-uav-sim}"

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
  log_step "✓" "SkySentinel Web 地面站已在运行: $BASE_URL"
  if [[ "$ENABLE_QGC" -eq 1 ]]; then
    start_qgc_bridge_container
  fi
  start_gazebo_and_rviz_container
  exit 0
fi

# Clean up any stale owned instance/bridge recorded in instance.json before
# checking port occupancy.
if [[ -f "$RUNTIME_DIR/instance.json" ]]; then
  log_step "…" "清理残留的实例清单与桥接进程..."
  "$REPO_ROOT/scripts/skysentinel.sh" stop >/dev/null 2>&1 || true
fi

# If the port is already occupied by a non-resident or legacy process, attempt
# targeted cleanup of stale SkySentinel resident/legacy gateway.py processes (no pkill).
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
    if "apps/ground_station/gateway/gateway.py" in cmd and ("--role resident" in cmd or "--role" not in cmd):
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
  python3 - "$BASE_URL" "$DEFAULT_PROFILE" "$DEFAULT_MODE" "$START_EPOCH_S" <<'PY'
import json, os, sys, time, urllib.request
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
    deadline = time.monotonic() + float(os.environ.get("SKY_SENTINEL_START_WAIT_S", "240"))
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
            sys.exit(1)
        time.sleep(0.6)
    else:
        print(f"[✗] 等待场景 {profile} 就绪超时。", file=sys.stderr, flush=True)
        sys.exit(1)
except KeyboardInterrupt:
    print("\n已停止终端等待，后台地面站仍在运行。", flush=True)
except Exception as exc:
    print(f"Auto-start failed: {exc}", file=sys.stderr)
    sys.exit(1)
PY
fi

if [[ "$ENABLE_QGC" -eq 1 ]]; then
  start_qgc_bridge_container
fi
start_gazebo_and_rviz_container

if [[ "$INSIDE_CONTAINER" -eq 0 ]]; then
  log_step "✓" "SkySentinel 地面站已可用: $BASE_URL"
  if [[ "$ENABLE_QGC" -eq 1 && "$GUI" -eq 1 ]]; then
    echo "    提示：当前在容器内运行，QGC ROS2 桥接已就绪 (127.0.0.1:${QGC_BRIDGE_PORT})；"
    echo "          请在宿主机执行 ./start.sh（或直接运行宿主机 SkySentinelGCS）以打开桌面地面站窗口。"
  fi
  echo "    停止命令: ./stop.sh"
fi
