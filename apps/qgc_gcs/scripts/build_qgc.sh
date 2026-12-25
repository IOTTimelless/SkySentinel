#!/usr/bin/env bash
# Incremental build script for SkySentinel QGC v5 Desktop GCS.
# Supports out-of-tree custom plugin via QGC_CUSTOM_SOURCE_DIR without mutating upstream tracked files.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/env.sh"

# Avoid slow socks proxy fallback during CMake CPM fetches when HTTP(S) proxy is present
if [[ -n "${https_proxy:-}${HTTPS_PROXY:-}" ]]; then
    unset all_proxy ALL_PROXY
fi

BUILD_TYPE="${QGC_BUILD_TYPE:-Release}"
CUSTOM_DIR="${QGC_CUSTOM_SOURCE_DIR}"
BUILD_DIR="${QGC_BUILD_DIR}"
USE_CUSTOM=1
CONFIGURE_ONLY=0
CLEAN_BUILD=0
ENABLE_TESTING="${QGC_BUILD_TESTING:-OFF}"
JOBS="${QGC_BUILD_JOBS:-$(nproc)}"
TARGET=""
EXTRA_CMAKE_ARGS=()

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --build-type <Release|Debug>  CMake build type (default: ${BUILD_TYPE})
  --custom-dir <path>           Custom plugin source dir (default: ${CUSTOM_DIR})
  --no-custom                   Build upstream QGC without custom plugin symlink
  --build-dir <path>            Build output dir (default: ${BUILD_DIR})
  --jobs <N>                    Parallel build jobs (default: ${JOBS})
  --target <name>               Build a specific CMake/Ninja target
  --enable-testing              Pass -DQGC_BUILD_TESTING=ON
  --configure-only              Run CMake configure step only
  --clean                       Remove build directory before configuring
  --cmake-arg <arg>             Extra argument passed to CMake (repeatable)
  -h, --help                    Show this help message

Environment variables:
  QGC_CUSTOM_SOURCE_DIR         Default custom plugin directory
  QGC_BUILD_DIR                 Default build directory
  QGC_CPM_SOURCE_CACHE          CPM cache directory (default: /data/cache/qgc-cpm)
  QGC_ENABLE_GST_VIDEOSTREAMING Override GStreamer video backend (auto-detected if unset)
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --build-type)
            BUILD_TYPE="$2"
            shift 2
            ;;
        --custom-dir)
            CUSTOM_DIR="$2"
            USE_CUSTOM=1
            shift 2
            ;;
        --no-custom)
            USE_CUSTOM=0
            shift
            ;;
        --build-dir)
            BUILD_DIR="$2"
            shift 2
            ;;
        --jobs|-j)
            JOBS="$2"
            shift 2
            ;;
        --target)
            TARGET="$2"
            shift 2
            ;;
        --enable-testing)
            ENABLE_TESTING="ON"
            shift
            ;;
        --configure-only)
            CONFIGURE_ONLY=1
            shift
            ;;
        --clean)
            CLEAN_BUILD=1
            shift
            ;;
        --cmake-arg)
            EXTRA_CMAKE_ARGS+=("$2")
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] Unknown argument: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

# 1. Fail-closed preflight checks
if [[ ! -f "${QGC_UPSTREAM_DIR}/CMakeLists.txt" ]]; then
    echo "[ERROR] QGC upstream not found at ${QGC_UPSTREAM_DIR}" >&2
    exit 1
fi

if [[ ! -d "${QT_ROOT_DIR}/lib/cmake/Qt6" ]]; then
    echo "[ERROR] Qt ${QGC_QT_VERSION} SDK not found at ${QT_ROOT_DIR}" >&2
    echo "        Install via: /data/tools/qt6/.venv/bin/aqt install-qt linux desktop ${QGC_QT_VERSION} linux_gcc_64 -O /data/tools/qt6 -m ..." >&2
    exit 1
fi

if ! command -v ninja >/dev/null 2>&1; then
    echo "[ERROR] ninja not found in PATH (expected /data/tools/bin/ninja)" >&2
    exit 1
fi

# 2. Manage upstream/custom symlink cleanly (QGC v5 detects ${CMAKE_SOURCE_DIR}/custom)
UPSTREAM_CUSTOM_LINK="${QGC_UPSTREAM_DIR}/custom"
if [[ "${USE_CUSTOM}" -eq 1 ]]; then
    if [[ -d "${CUSTOM_DIR}" && -f "${CUSTOM_DIR}/CMakeLists.txt" ]]; then
        if [[ -e "${UPSTREAM_CUSTOM_LINK}" && ! -L "${UPSTREAM_CUSTOM_LINK}" ]]; then
            echo "[ERROR] ${UPSTREAM_CUSTOM_LINK} exists and is not a symlink; refusing to overwrite." >&2
            exit 1
        fi
        ln -sfn "${CUSTOM_DIR}" "${UPSTREAM_CUSTOM_LINK}"
        echo "[INFO] Linked custom plugin: ${UPSTREAM_CUSTOM_LINK} -> ${CUSTOM_DIR}"
    else
        echo "[WARN] Custom plugin CMakeLists.txt not found at ${CUSTOM_DIR}; building without custom overlay."
        if [[ -L "${UPSTREAM_CUSTOM_LINK}" ]]; then
            rm -f "${UPSTREAM_CUSTOM_LINK}"
        fi
    fi
else
    if [[ -L "${UPSTREAM_CUSTOM_LINK}" ]]; then
        rm -f "${UPSTREAM_CUSTOM_LINK}"
    fi
fi

# 3. Auto-detect GStreamer dev headers if not explicitly overridden
GST_FLAG="${QGC_ENABLE_GST_VIDEOSTREAMING:-}"
if [[ -z "${GST_FLAG}" ]]; then
    if pkg-config --exists gstreamer-1.0 gstreamer-video-1.0 gstreamer-gl-1.0 2>/dev/null; then
        GST_FLAG="ON"
    else
        GST_FLAG="OFF"
        echo "[WARN] GStreamer dev pkg-config not found on host; setting QGC_ENABLE_GST_VIDEOSTREAMING=OFF (QtMultimedia fallback available)."
    fi
fi

mkdir -p "${QGC_CPM_SOURCE_CACHE}"
if [[ "${CLEAN_BUILD}" -eq 1 && -d "${BUILD_DIR}" ]]; then
    echo "[INFO] Cleaning build directory: ${BUILD_DIR}"
    rm -rf "${BUILD_DIR}"
fi
mkdir -p "${BUILD_DIR}"

CMAKE_ARGS=(
    -S "${QGC_UPSTREAM_DIR}"
    -B "${BUILD_DIR}"
    -G Ninja
    "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}"
    "-DCMAKE_PREFIX_PATH=${QT_ROOT_DIR}"
    "-DQt6_DIR=${QT_ROOT_DIR}/lib/cmake/Qt6"
    "-DQGC_CPM_SOURCE_CACHE=${QGC_CPM_SOURCE_CACHE}"
    "-DQGC_BUILD_TESTING=${ENABLE_TESTING}"
    "-DQGC_ENABLE_GST_VIDEOSTREAMING=${GST_FLAG}"
    "-DQGC_DISABLE_APM_MAVLINK=ON"
    "-DQGC_DISABLE_APM_PLUGIN=ON"
    "-DQGC_DISABLE_APM_PLUGIN_FACTORY=ON"
    "-DSKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL=ON"
)

if [[ "${GST_FLAG}" == "OFF" ]]; then
    CMAKE_ARGS+=("-DQGC_ENABLE_QT_VIDEOSTREAMING=ON")
fi

if [[ ${#EXTRA_CMAKE_ARGS[@]} -gt 0 ]]; then
    CMAKE_ARGS+=("${EXTRA_CMAKE_ARGS[@]}")
fi

echo "[INFO] Configuring QGC v5 (${BUILD_TYPE}) in ${BUILD_DIR}"
cmake "${CMAKE_ARGS[@]}"

if [[ "${CONFIGURE_ONLY}" -eq 1 ]]; then
    echo "[OK] CMake configure finished (--configure-only)."
    exit 0
fi

BUILD_CMD=(cmake --build "${BUILD_DIR}" --parallel "${JOBS}")
if [[ -n "${TARGET}" ]]; then
    BUILD_CMD+=(--target "${TARGET}")
fi

echo "[INFO] Building QGC v5 with ${JOBS} jobs..."
"${BUILD_CMD[@]}"
echo "[OK] Build finished: ${BUILD_DIR}"
