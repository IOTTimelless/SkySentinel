#!/usr/bin/env bash
set -euo pipefail

# Launch qgc_ros2_bridge (127.0.0.1:19450) and ros2_gst_video_bridge (udp://127.0.0.1:5600)
# inside skysentinel-dev with scoped PID cleanup (never uses broad pkill/killall).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BRIDGE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${BRIDGE_DIR}/../../.." && pwd)"
BUILD_DIR="${BRIDGE_DIR}/build"
DRONE_WS_INSTALL="${REPO_ROOT}/drone_ws/install"

if [[ ! -x "${BUILD_DIR}/qgc_ros2_bridge/qgc_ros2_bridge" ]]; then
    echo "[ERROR] Bridge binaries not built yet. Run: ${SCRIPT_DIR}/build_bridge.sh" >&2
    exit 1
fi

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${DRONE_WS_INSTALL}/setup.bash" ]]; then
    source "${DRONE_WS_INSTALL}/setup.bash"
fi
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export QGC_BRIDGE_PORT="${QGC_BRIDGE_PORT:-19450}"
VIDEO_PORT="${QGC_VIDEO_RTP_PORT:-5600}"

PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do
        if kill -0 "${pid}" 2>/dev/null; then
            kill -TERM "${pid}" 2>/dev/null || true
            wait "${pid}" 2>/dev/null || true
        fi
    done
}
trap cleanup INT TERM EXIT

"${BUILD_DIR}/qgc_ros2_bridge/qgc_ros2_bridge" \
    --ros-args -p "video_stream_uri:=udp://127.0.0.1:${VIDEO_PORT}" -p "video_codec:=H264_RTP" &
PIDS+=("$!")

"${BUILD_DIR}/ros2_gst_video_bridge/ros2_gst_video_bridge" \
    --ros-args -p "target_host:=127.0.0.1" -p "target_port:=${VIDEO_PORT}" &
PIDS+=("$!")

echo "[qgc_bridge] Running qgc_ros2_bridge (PID ${PIDS[0]}) on 127.0.0.1:${QGC_BRIDGE_PORT}"
echo "[qgc_bridge] Running ros2_gst_video_bridge (PID ${PIDS[1]}) -> udp://127.0.0.1:${VIDEO_PORT} (H264_RTP)"
wait -n "${PIDS[@]}"
