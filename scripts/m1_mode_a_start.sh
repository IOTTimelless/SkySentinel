#!/usr/bin/env bash
set -eo pipefail
script_dir=$(cd "$(dirname "$0")" && pwd)
source "$script_dir/env.sh"
set -u
exec python3 "$script_dir/m1_mode_a_start.py" "$@"
