#!/usr/bin/env bash
set -euo pipefail

# Build qgc_ros2_bridge and ros2_gst_video_bridge inside skysentinel-dev (ROS 2 Humble).
# Outputs go strictly into apps/qgc_gcs/bridge/build without modifying drone_ws.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BRIDGE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${BRIDGE_DIR}/../../.." && pwd)"
BUILD_DIR="${BRIDGE_DIR}/build"
DRONE_WS_INSTALL="${REPO_ROOT}/drone_ws/install"

if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck disable=SC1091
    set +u
    source /opt/ros/humble/setup.bash
    if [[ -f "${DRONE_WS_INSTALL}/setup.bash" ]]; then
        source "${DRONE_WS_INSTALL}/setup.bash"
    fi
    set -u
else
    echo "[ERROR] /opt/ros/humble/setup.bash not found. Run inside skysentinel-dev container." >&2
    exit 1
fi

cmake -S "${BRIDGE_DIR}" -B "${BUILD_DIR}" -G Ninja \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DBUILD_TESTING=ON

cmake --build "${BUILD_DIR}" --parallel "$(nproc)"

if [[ "${RUN_TESTS:-1}" == "1" ]]; then
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi
