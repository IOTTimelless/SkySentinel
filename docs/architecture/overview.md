# SkySentinel 当前架构

> 本文是当前实现的唯一总体架构入口。历史阶段报告位于 `docs/validation/`，不覆盖本文；目标能力若未被源码和运行记录证明，会标为 `PLANNED`、`BLOCKED` 或 `NOT RUN`。

## 定位

SkySentinel 是基于 ROS 2、Gazebo Classic 和 PX4 SITL 的工业管廊自主巡检无人机仿真工程。当前仓库包含 10 个正式 ROS 2 package，使用宿主机或 `skysentinel-dev` 中已经构建的 Underlay。真实硬件和真实飞行不属于本仓库验收范围。

## 运行架构

```mermaid
flowchart LR
  G[Gazebo Classic / PX4 SITL] --> D[Description + World]
  D --> S[Mid-360 / IMU / Camera]
  S --> U[Underlay: FAST-LIO2 / PX4 / planners]
  U --> M[Mapping]
  M --> E[Exploration]
  M --> N[Navigation]
  E --> N
  N -->|typed ExecutePath / MotionCommand| MO[Motion]
  MO -->|KINEMATIC or OBSERVE_ONLY or gated SITL_CONTROL| G
  P[Perception] --> MI[Mission]
  N --> MI
  MI -->|mission sequencing only| MO
  MI --> GS[optional GCS / visualization]
```

## Package responsibilities

| Package | Responsibility | Current status |
|---|---|---|
| `sky_sentinel_description` | URDF/Xacro, sensor extrinsics, robot TF launch | implemented |
| `sky_sentinel_world` | Gazebo world, industrial models, ground-truth assets | implemented |
| `sky_sentinel_gt_plugin` | simulation truth for evaluation only | implemented; never used for control |
| `sky_sentinel_msgs` | typed perception, mission and motion contracts | implemented |
| `sky_sentinel_mapping` | world anchor, map snapshots, volume and transforms | implemented |
| `sky_sentinel_exploration` | Mode A exploration supervision and termination | implemented with Underlay algorithms |
| `sky_sentinel_navigation` | layered global planning, APF/replanning and route arbitration | implemented with Underlay adapters |
| `sky_sentinel_motion` | KINEMATIC, OBSERVE_ONLY and gated SITL motion backends, safety and feedback | implemented; SITL remains safety-gated |
| `sky_sentinel_perception` | camera quality, device detection and anomaly result | implemented in controlled simulation |
| `sky_sentinel_mission` | target ordering, inspection lifecycle, reporting and orchestration | implemented; delegates movement via typed Motion services |

## Control ownership

Mission chooses targets and order. Navigation produces and versions routes. Motion is the only execution owner. Mission no longer publishes `/planning/pos_cmd` or performs local interpolation; it calls `/sky_sentinel/motion/execute_path` and `/sky_sentinel/motion/command`, then waits for `MotionStatus` feedback. The Motion package retains an explicitly documented external trajectory adapter for legacy Underlay experiments; it is not used by the formal Mission launch.

`KINEMATIC` is a fast regression backend. `OBSERVE_ONLY` subscribes to runtime state without publishing PX4 control. `SITL_CONTROL` requires explicit enablement, verified PX4/SITL processes, safety policy and unique control ownership. A successful SITL run is evidence for the recorded configuration only; it does not establish physical-flight acceptance.

## Entrypoints and configuration

Use `scripts/bringup.sh` as the canonical entrypoint. Set `SKY_SENTINEL_MOTION_BACKEND` to `kinematic`, `observe_only` or `sitl_control`; pass launch arguments for mission/map/output paths. `scripts/m0_5_*`, `m062_*`, `m063_*` and phase-specific scripts remain evidence/replay tools. `scripts/env.sh` accepts `SKY_SENTINEL_UNDERLAY_ROOT` and fails closed when the Underlay is absent.

System configuration belongs in package `config/` files and mission examples. Generated logs belong in `logs/` or an explicit `output_dir`. Ground truth remains in the world package and is not an input to perception or control.

## Verification boundary

In `skysentinel-dev`, the current consolidated codebase has been verified with a clean isolated 10-package `colcon build` (13.0 s), 32/32 test files (152/152 automated tests passing), static CI checks (syntax, boundaries, config schema, safety defaults, doc links), and `scripts/bringup.sh` startup/shutdown checks across `kinematic`, `observe_only` (zero `/fmu/in/*` publishers), and `sitl_control` (fail-closed `TAKEOFF` rejection without a verified SITL workdir). Live PX4 SITL flight evidence is archived in [`docs/validation/Phase2_sitl_acceptance_report.md`](../validation/Phase2_sitl_acceptance_report.md). No claim of fresh-machine reproduction, GCS completion, or physical-flight acceptance is made by this document.
