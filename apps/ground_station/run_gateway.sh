#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
source "$root/scripts/env.sh"
exec python3 "$root/apps/ground_station/gateway/gateway.py"
