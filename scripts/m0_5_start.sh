#!/usr/bin/env bash
set -eo pipefail
source /workspace/SkySentinel/scripts/env.sh
exec python3 /workspace/SkySentinel/scripts/m0_5_start.py "$@"
