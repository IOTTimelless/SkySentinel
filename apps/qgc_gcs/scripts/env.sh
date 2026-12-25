#!/usr/bin/env bash
# SkySentinel QGC v5 user-space Qt 6.8.3 + Ninja environment loader.
# Usage: source apps/qgc_gcs/scripts/env.sh

_SKYSENTINEL_QGC_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export SKY_SENTINEL_QGC_ROOT="$(cd "${_SKYSENTINEL_QGC_SCRIPT_DIR}/.." && pwd)"
export SKY_SENTINEL_REPO_ROOT="$(cd "${SKY_SENTINEL_QGC_ROOT}/../.." && pwd)"

export QGC_QT_VERSION="${QGC_QT_VERSION:-6.8.3}"
export QT_BASE_DIR="${QT_BASE_DIR:-/data/tools/qt6}"

if [[ -z "${QT_ROOT_DIR:-}" ]]; then
    if [[ -d "${QT_BASE_DIR}/${QGC_QT_VERSION}/gcc_64" ]]; then
        export QT_ROOT_DIR="${QT_BASE_DIR}/${QGC_QT_VERSION}/gcc_64"
    elif [[ -d "${QT_BASE_DIR}/${QGC_QT_VERSION}/linux_gcc_64" ]]; then
        export QT_ROOT_DIR="${QT_BASE_DIR}/${QGC_QT_VERSION}/linux_gcc_64"
    else
        export QT_ROOT_DIR="${QT_BASE_DIR}/${QGC_QT_VERSION}/gcc_64"
    fi
fi

export QGC_UPSTREAM_DIR="${QGC_UPSTREAM_DIR:-${SKY_SENTINEL_QGC_ROOT}/upstream}"
export QGC_CUSTOM_SOURCE_DIR="${QGC_CUSTOM_SOURCE_DIR:-${SKY_SENTINEL_QGC_ROOT}/custom}"
export QGC_BUILD_DIR="${QGC_BUILD_DIR:-${SKY_SENTINEL_QGC_ROOT}/build}"
export QGC_CPM_SOURCE_CACHE="${QGC_CPM_SOURCE_CACHE:-/data/cache/qgc-cpm}"

if [[ -d "/data/tools/bin" ]]; then
    case ":${PATH}:" in
        *":/data/tools/bin:"*) ;;
        *) export PATH="/data/tools/bin:${PATH}" ;;
    esac
fi

if [[ -d "${QT_ROOT_DIR}/bin" ]]; then
    case ":${PATH}:" in
        *":${QT_ROOT_DIR}/bin:"*) ;;
        *) export PATH="${QT_ROOT_DIR}/bin:${PATH}" ;;
    esac
fi

export Qt6_DIR="${QT_ROOT_DIR}/lib/cmake/Qt6"
export CMAKE_PREFIX_PATH="${QT_ROOT_DIR}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export PKG_CONFIG_PATH="${QT_ROOT_DIR}/lib/pkgconfig${PKG_CONFIG_PATH:+:${PKG_CONFIG_PATH}}"
export LD_LIBRARY_PATH="${QT_ROOT_DIR}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
if [[ -d "${QT_BASE_DIR}/ext_libs/usr/lib/x86_64-linux-gnu" ]]; then
    export LD_LIBRARY_PATH="${QT_BASE_DIR}/ext_libs/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH}"
fi
export QT_PLUGIN_PATH="${QT_ROOT_DIR}/plugins"
export QML2_IMPORT_PATH="${QT_ROOT_DIR}/qml"
export QML_IMPORT_PATH="${QT_ROOT_DIR}/qml"

if [[ "${1:-}" == "--check" ]]; then
    if [[ ! -d "${QT_ROOT_DIR}/lib/cmake/Qt6" ]]; then
        echo "[ERROR] Qt ${QGC_QT_VERSION} SDK not found at ${QT_ROOT_DIR}" >&2
        return 1 2>/dev/null || exit 1
    fi
    if ! command -v ninja >/dev/null 2>&1; then
        echo "[ERROR] ninja not found in PATH (expected /data/tools/bin/ninja)" >&2
        return 1 2>/dev/null || exit 1
    fi
    echo "[OK] QT_ROOT_DIR=${QT_ROOT_DIR}"
    echo "[OK] ninja=$(command -v ninja) ($(ninja --version))"
    echo "[OK] cmake=$(command -v cmake) ($(cmake --version | head -n 1))"
fi
