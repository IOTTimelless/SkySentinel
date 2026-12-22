#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
source "$root/scripts/env.sh"
set -u
exec python3 "$root/apps/ground_station/gateway/gateway.py"
