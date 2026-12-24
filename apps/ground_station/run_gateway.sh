#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
if [[ -f "$root/scripts/env.sh" ]]; then
  # Source ROS env when present; resident mode itself works without rclpy.
  source "$root/scripts/env.sh" || true
fi
if [[ -d "$root/.cache/flightlog-deps" ]]; then
  export PYTHONPATH="$root/.cache/flightlog-deps:${PYTHONPATH:-}"
fi
set -u
if [[ $# -eq 0 ]]; then
  exec python3 "$root/apps/ground_station/gateway/gateway.py" --resident
fi
exec python3 "$root/apps/ground_station/gateway/gateway.py" "$@"
