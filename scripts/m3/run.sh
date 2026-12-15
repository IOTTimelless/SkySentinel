#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source scripts/env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=103 GAZEBO_MASTER_URI=http://127.0.0.1:11503 OPENBLAS_NUM_THREADS=1
mkdir -p logs
exec python3 scripts/m3/run.py "$@"
