#!/usr/bin/env bash
# ROS setup.bash legitimately reads optional unset environment variables
# (for example COLCON_TRACE), so nounset would break environment loading.
set -eo pipefail

# Canonical user-facing launcher. Historical M0/M1/M2 scripts remain available
# for evidence replay, while new runs use one explicit runtime backend.
repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
backend=${SKY_SENTINEL_MOTION_BACKEND:-kinematic}
case "$backend" in
  kinematic|observe_only|sitl_control) ;;
  *) echo "invalid SKY_SENTINEL_MOTION_BACKEND=$backend (expected kinematic|observe_only|sitl_control)" >&2; exit 2 ;;
esac

source "$repo_root/scripts/env.sh"
exec ros2 launch sky_sentinel_mission skysentinel_full_system.launch.py \
  motion_backend:="$backend" \
  "${@}"
