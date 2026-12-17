# SkySentinel Quickstart Guide

## Prerequisites

- Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11
- Read-only Underlay checkout (`/workspace/mid360-uav-sim` inside `skysentinel-dev`, or override with `SKY_SENTINEL_UNDERLAY_ROOT`)
- See [`dependencies/README.md`](../../dependencies/README.md) and [`dependencies/versions.yaml`](../../dependencies/versions.yaml) for reproduction boundaries.

## 1. Build the Overlay

Run in a clean shell without an active ROS overlay:

```bash
export SKY_SENTINEL_UNDERLAY_ROOT=/workspace/mid360-uav-sim
./scripts/build.sh
source ./scripts/env.sh
```

## 2. Launch the System (`scripts/bringup.sh`)

Choose one explicit motion backend via `SKY_SENTINEL_MOTION_BACKEND`:

```bash
# Fast kinematic regression backend (no PX4 control)
SKY_SENTINEL_MOTION_BACKEND=kinematic ./scripts/bringup.sh

# Read-only telemetry observation (zero /fmu/in/* publishers)
SKY_SENTINEL_MOTION_BACKEND=observe_only ./scripts/bringup.sh

# Safety-gated PX4 SITL backend (isolated SITL only; enable_real_control remains false)
SKY_SENTINEL_MOTION_BACKEND=sitl_control ./scripts/bringup.sh px4_workdir:=/path/to/px4-instance
```

## 3. Run Verification Checks

```bash
# Static architecture, config, safety-gate, and Markdown link checks
python3 -m compileall -q drone_ws/src scripts tests
python3 scripts/check_engineering_consistency.py

# Full ROS 2 + unit regression suite (per-file isolation)
source ./scripts/env.sh
for f in $(find tests drone_ws/src/sky_sentinel_world/test -name "test_*.py" | sort); do
  python3 -m pytest -q "$f"
done
```
