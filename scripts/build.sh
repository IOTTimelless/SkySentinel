#!/usr/bin/env bash
set -eo pipefail

underlay_root="${SKY_SENTINEL_UNDERLAY_ROOT:-/workspace/mid360-uav-sim}"
underlay="$underlay_root/drone_ws/install/setup.bash"
workspace=$(cd "$(dirname "$0")/../drone_ws" && pwd)

if [[ ! -f "$underlay" || ! -d "$workspace/src" ]]; then
  echo 'Missing underlay or SkySentinel workspace; run inside skysentinel-dev.' >&2
  exit 1
fi
if [[ -n "${COLCON_PREFIX_PATH:-}" || -n "${AMENT_PREFIX_PATH:-}" ]]; then
  echo 'Use a clean shell without an existing ROS overlay before building.' >&2
  exit 1
fi
source "$underlay"
cd "$workspace"
colcon build --symlink-install "$@"
