# SkySentinel — Autonomous Industrial Inspection UAV System

SkySentinel is a ROS 2, Gazebo Classic and PX4 SITL research system for autonomous inspection in industrial utility tunnels. It combines Mid-360 sensing, FAST-LIO2 localization, exploration, 3D navigation, typed motion backends, simulated equipment perception and multi-target mission reporting.

> **Evidence boundary:** KINEMATIC simulation, OBSERVE_ONLY telemetry and PX4 SITL_CONTROL are separate runtime modes. Historical acceptance records remain under [`docs/validation/`](docs/validation/); this project does not claim physical-flight acceptance.

## Current capabilities

- Gazebo industrial tunnel, modular robot description and independent equipment assets.
- Underlay reuse for FAST-LIO2, FUEL/frontier exploration, OctoMap and layered planning.
- Versioned map snapshots, route arbitration and dynamic replanning adapters.
- Unified typed Mission → Navigation → Motion contract (`ExecutePath`, `MotionCommand`, `MotionStatus`).
- KINEMATIC regression, OBSERVE_ONLY and safety-gated PX4 SITL motion backends.
- Camera quality gating, device recognition, anomaly results and structured inspection reports.
- Historical M0–M6 and Phase 2 evidence, tests and failure records.

## Quick start

The project expects a verified ROS 2 Humble Underlay. Set its checkout if the default container path is unavailable:

```bash
export SKY_SENTINEL_UNDERLAY_ROOT=/workspace/mid360-uav-sim
./scripts/build.sh
source ./scripts/env.sh
SKY_SENTINEL_MOTION_BACKEND=kinematic ./scripts/bringup.sh
```

`observe_only` is read-only with respect to PX4 control. `sitl_control` requires an isolated, verified PX4 SITL environment and explicit safety gates:

```bash
SKY_SENTINEL_MOTION_BACKEND=sitl_control ./scripts/bringup.sh px4_workdir:=/path/to/px4-instance
```

These commands are entrypoints, not a claim that a fresh machine can reproduce the full environment. See [`dependencies/`](dependencies/), [`docs/architecture/overview.md`](docs/architecture/overview.md) and [`docs/roadmap/current_status.md`](docs/roadmap/current_status.md).

## Project structure

- `drone_ws/src/`: ten formal ROS 2 packages.
- `scripts/`: build, bringup and historical evidence/replay tools; long-running business logic lives in packages.
- `config/`: system-level runtime inputs.
- `docs/`: current architecture, interfaces, validation evidence and archived history.
- `logs/`: experimental output; not a substitute for source or acceptance records.

## Status and limitations

Latest governance verification in `skysentinel-dev` completed a clean isolated 10-package `colcon build` (`13.0 s`), `32/32` test files (`152/152` automated tests passing), expanded static/CI checks (Python syntax, boundary checks, YAML/JSON config & `enable_real_control=false` validation, Markdown links, and 14 pure-Python CI unit test suites), and `scripts/bringup.sh` runtime checks across `kinematic`, `observe_only` (zero `/fmu/in/*` publishers), and `sitl_control` (fail-closed `TAKEOFF` rejection without a verified SITL workdir). Historical live Gazebo M4 perception (`66` samples, Macro F1 `1.0000`), M5/M6 multi-target inspection (`71.85 s`), and Phase 2 5-target PX4 SITL inspection (`487.70 s`) remain archived under [`docs/validation/`](docs/validation/). These are controlled simulation results. GCS is not represented by a formal `apps/ground_station` package in this checkout. Open technical debt and exact validation boundaries are tracked in [`docs/validation/engineering_consolidation_report.md`](docs/validation/engineering_consolidation_report.md) and [`docs/roadmap/current_status.md`](docs/roadmap/current_status.md).

## Documentation and attribution

Start with [`docs/README.md`](docs/README.md) (see also [`docs/interfaces/ros2_interfaces.md`](docs/interfaces/ros2_interfaces.md) and [`docs/guides/quickstart.md`](docs/guides/quickstart.md)). Third-party reuse and license notes are maintained in package documentation, including [`sky_sentinel_description/THIRD_PARTY_LICENSES.md`](drone_ws/src/sky_sentinel_description/THIRD_PARTY_LICENSES.md). The root project license is intentionally left to the repository owner.
