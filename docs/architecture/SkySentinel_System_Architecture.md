# SkySentinel System Architecture

## Scope and current status

SkySentinel is a ROS 2 Humble overlay for the industrial inspection UAV simulation. The verified GCS-4 delivery boundary is Gazebo Classic KINEMATIC simulation. The read-only Underlay provides the existing sensor, localization, exploration, and planning implementations. The Overlay owns business contracts, safety boundaries, mission orchestration, perception, runtime profiles, and web ground-station integration.

PX4, ARM, Offboard, /fmu/in/*, and physical flight are outside this acceptance boundary. Ground Truth topics are evaluation and visualization inputs only. They are not consumed by navigation control or perception inference.

## Runtime architecture

~~~mermaid
flowchart LR
  O[Operator browser] <--> SSE[Gateway REST/SSE]
  SSE -->|typed ROS 2 clients| M[Mission]
  SSE -->|typed ROS 2 clients| N[Navigation]
  SSE -->|typed ROS 2 clients| E[Exploration]
  SSE -->|typed ROS 2 clients| P[Perception]
  M --> N
  M --> P
  N -->|ExecutePath| MOT[Motion and SafetyGuard]
  E -->|map handover| MAP[Mapping]
  MAP --> N
  MOT -->|KINEMATIC| GZ[Gazebo]
  GZ --> S[Camera, Mid-360, clock]
  S --> U[Underlay FAST-LIO / Mode A / Mode B]
  U --> MAP
  S --> SSE
  P -->|results and media| A[ArchiveStore]
  M -->|mission and inspection records| A
  A -->|history and reports| SSE
~~~

The production runtime entry point is scripts/skysentinel.sh, backed by scripts/skysentinel_runtime.py. A profile owns its ROS domain, Gazebo loopback URI, Gateway port, map, mission configuration, archive directory, evidence directory, and process manifest. start waits for source freshness and profile-specific services before reporting READY. stop signals only the process group recorded for that instance.

## Responsibilities and interfaces

| Component | Responsibility | Main interfaces |
|---|---|---|
| sky_sentinel_world | Gazebo world and industrial model assets | world files, SDF models, resource paths |
| sky_sentinel_description | UAV URDF/Xacro and sensor TF | robot description, static TF |
| sky_sentinel_mapping | world anchoring, map snapshots, map revision and clearance data | mapping snapshot service, map snapshot files |
| sky_sentinel_exploration | Mode A supervision, frontier progress and handover | mode_a command and status |
| sky_sentinel_navigation | route planning, clearance checks, path versioning and replanning | plan_route service, map_slice topic |
| sky_sentinel_motion | sole execution owner and safety gate | motion command, execute_path, motion status |
| sky_sentinel_perception | fresh image quality gate, detection, state and anomaly result | inspect service, perception result |
| sky_sentinel_mission | target ordering, observation lifecycle, return-home and report assembly | mission trigger, mission state, mission summary |
| Gateway | browser adapter, source freshness, business service proxy and archive API | REST, SSE and typed ROS 2 clients |
| ArchiveStore | SQLite records, media hashes, reports and review history | SQLite archive, media directory, report endpoints |

The Gateway subscribes to /clock, /Odometry, /cloud_registered, /drone/camera/image_raw, /drone/camera/camera_info, MotionStatus, MissionSummary, mission state, map slices, exploration status, and PerceptionResult. Its control clients are limited to existing business services. It does not publish PX4 control topics or call Gazebo state mutation services as an operator control path.

## Source-backed data and control flow

The browser never becomes a second robot controller. REST requests are accepted by the Gateway, checked against mode, freshness, path/map revision, and service readiness, and then forwarded through the typed ROS 2 business interface. The response reports acceptance or rejection. Completion is reported later from Motion, Navigation, Mission, Perception, or ArchiveStore feedback.

| Data | Authoritative source | Gateway presentation | Control use |
|---|---|---|---|
| Simulation time | `/clock` | ROS time, age, sequence | freshness and timeout checks |
| Position and velocity | `/Odometry` plus configured TF | `camera_init` pose and velocity | Motion and Navigation feedback |
| Motion state | `sky_sentinel_msgs/MotionStatus` | mode, goal status, health | task readiness and terminal state |
| Point cloud | `/cloud_registered` | point count and frame | map and visualization only |
| RGB | `/drone/camera/image_raw` and CameraInfo | latest fresh frame | Perception input and recording |
| Map | Navigation map slice and handover result | revision, frame, bounds | route planning and stale-path rejection |
| Device result | typed Perception result | detection, state, confidence | Mission completion and archive |
| Archive | SQLite and content-addressed media | history, media, report | persistence and review |

Ground Truth is retained for evaluation artifacts and visualization. It is not an input to the active Navigation, Motion, or Perception decision path.

## Startup and shutdown sequence

~~~mermaid
sequenceDiagram
  participant Op as Operator
  participant R as Runtime entry
  participant G as Gateway
  participant ROS as ROS 2 services/topics
  participant Sim as Gazebo/KINEMATIC stack
  Op->>R: preflight(profile)
  R->>R: validate resources, ports, directories, map metadata
  Op->>R: start(profile)
  R->>Sim: start owned process group
  Sim-->>ROS: publish clock, sensors, TF, Motion state
  R->>G: start with profile environment
  G-->>R: source and service readiness
  R-->>Op: READY with instance manifest
  Op->>G: submit mission or exploration request
  G->>ROS: typed business service request
  ROS-->>G: acceptance/rejection and later feedback
  G-->>Op: SSE state and REST history
  Op->>R: stop
  R->>G: stop new mutations and close event stream
  R->>Sim: terminate only owned process group
  R-->>Op: STOPPED and retained logs
~~~

`READY` is not inferred from process existence. It requires fresh profile-required sources, healthy Motion feedback, and profile-required services. A missing or stale required source changes the system to `DEGRADED`. Shutdown is scoped by the instance manifest and does not affect historical ROS domains or unrelated processes.

## Data and coordinate flow

Sensor timestamps and ROS simulation time are retained in Gateway source records. Odometry is exposed in camera_init, MotionStatus and map data use world, and camera images use camera_link according to the active runtime source. TF health checks the configured world to camera_init relation. Device positions, observation poses, navigation goals, and camera poses remain separate values in mission and perception records.

Zone A and Zone C are separate profiles. Zone A uses its exploration launch and map handover flow. Zone C uses config/maps/zone_c/tunnel.bt, its metadata sidecar, and gcs2_zone_c_mission.yaml. A profile cannot silently substitute the other profile's map or mission resources.

## Mission state flow

~~~mermaid
stateDiagram-v2
  [*] --> READY
  READY --> INSPECTING: mission accepted
  INSPECTING --> PAUSED: pause accepted
  PAUSED --> INSPECTING: resume accepted
  INSPECTING --> RETURNING: all targets complete
  INSPECTING --> FAILED: navigation or perception failure
  PAUSED --> CANCELLED: cancel accepted
  INSPECTING --> CANCELLED: cancel accepted
  RETURNING --> COMPLETED: home reached
  RETURNING --> FAILED: return failure
  COMPLETED --> READY
  FAILED --> READY
  CANCELLED --> READY
~~~

Motion feedback is the source of arrival and execution state. A service response records acceptance or rejection only. A mission is successful only after the robot-side terminal state and inspection/archive results are received. A stale image, unavailable TF, expired path, unsafe endpoint, or unavailable archive prevents the affected operation from being reported as successful.

## Health and lifecycle

Gateway health distinguishes source freshness from module diagnostics and exposes the lifecycle field system_state. INITIALIZING means that no required source is ready yet, READY means that all profile-required sources and services are fresh and Motion reports healthy, DEGRADED means that the process is running with a missing or stale requirement, and ERROR means that ROS is unavailable. Navigation, Mission, Perception, IMU, SSE, and ArchiveStore remain visible in module diagnostics.

Gateway health distinguishes source freshness from module diagnostics. The profile readiness gate requires fresh clock, motion, odom, camera, camera_info, pointcloud, and tf sources plus the services declared by the profile. Navigation, Mission, Perception, SSE, and ArchiveStore remain visible in module diagnostics. ArchiveStore initialization failure is reported as offline while read-only ROS monitoring can remain available. Recording and archive mutations are rejected until the store recovers.

The intended lifecycle is:

~~~text
preflight -> STARTING -> INITIALIZING -> READY
READY -> DEGRADED when a required source becomes stale
READY/DEGRADED -> STOPPING -> STOPPED
~~~

The Gateway exposes `system_state`, source age, sequence, ROS timestamp, frame, service readiness, and module-specific reasons through `/api/health` and the SSE stream. Archive mutations are disabled when ArchiveStore is unavailable. A browser may continue to display read-only telemetry while the system is `DEGRADED`, but it must not show a control operation as successful without the corresponding robot-side terminal feedback.

The formal Zone C KINEMATIC profile does not launch the historical Mode A Underlay nodes. The separate Mode A KINEMATIC shutdown faults previously observed in `fuel_input_bridge`, `exploration_supervisor`, `waypoint_generator`, and `traj_server` were resolved on 2026-12-23 via minimal archived Underlay shutdown patches (`dependencies/patches/`) and Overlay cleanup/timeout fixes (`docs/validation/evidence/gcs4/underlay_shutdown_fixed_20261223.json`).

## Safety boundaries

- Motion is the only module allowed to execute a path or motion command.
- Mission and Gateway do not publish /planning/pos_cmd as an operator control shortcut.
- Navigation rejects unsafe or stale endpoints and expired path revisions.
- OBSERVE_ONLY is read-only and rejects motion operations.
- enable_real_control remains disabled by default.
- Ground Truth is excluded from control and perception inference.
- Runtime stop is scoped to the profile-owned process group.
- Media files are written to a temporary .partial path and atomically renamed before SQLite metadata is committed. A write or replace failure removes the temporary file and leaves no final media record.

## Evidence boundary

GCS-4 (KINEMATIC boundary) is **`PASS`** as of 2026-12-23 after verifying clean exit (`0`) for all 5 Mode A nodes (`docs/validation/evidence/gcs4/underlay_shutdown_fixed_20261223.json`). PX4 SITL, ARM, Offboard, and physical flight remain `OUT_OF_SCOPE`. The authoritative status is `docs/validation/GCS-4_acceptance_report.md` and its coverage matrix.

## P1 Architecture Refactors (2026-12-23)

Implemented in the current codebase (reflecting actual code, not idealized targets):

- **Mapping `core/` decoupling**: `sky_sentinel_mapping/core/volume.py` exposes pure-NumPy `Volume.slice_arrays()`; ROS `OccupancyGrid` conversion moved to `ros_interface/occupancy_grid_adapter.py`, and `find_read_tree_binary()` uses `AMENT_PREFIX_PATH` instead of `ament_index_python`. `scripts/check_engineering_consistency.py` now forbids `nav_msgs`, `ament_index_python`, `tf2_ros`, `octomap_msgs`, `sky_sentinel_msgs`, `cv_bridge`, and `builtin_interfaces` anywhere inside `core/`. `route_planner_node.py:179` also guards `release_request is None`.
- **Motion contract & `core/` purity**: `sky_sentinel_motion/core/path_tracker.py` exports `GOAL_STATUS_SUCCEEDED = 'SUCCEEDED'` and both `kinematic/driver_node.py` and `px4_sitl/sitl_motion_node.py` use it for `goal_reached` (fixing the prior `'REACHED'` mismatch). `sky_sentinel_motion/core/models.py` no longer imports `ament_index_python`.
- **Gateway modular split (REST/SSE compatible)**: `apps/ground_station/gateway/gateway.py` (`882` → `832` lines) delegates health/cached integrity scans to `health.py` (`IntegrityScanCache`, TTL `30.0s` + write invalidation, removing the 1 Hz full SHA-256 scan) and frame decoding/JPEG encoding, locked `MediaRecorder` (with clean shutdown), and deduplicated inspection archival to `media_service.py`. Duplicated RPC polling is consolidated in `_call_service()`; missions record `REQUESTED` → `RUNNING` only upon Mission service acceptance; `perception_result()` prefers explicit `m.mission_id`.
- **Runtime profile validation & Underlay relocation**: `scripts/skysentinel_runtime.py` adds `resolve_underlay_root()` (`SKY_SENTINEL_UNDERLAY_ROOT`) and validates `ros_domain_id` (`0..232`), `gcs_port` (`1..65535`), and `spawn_world` (3 finite numbers, no `bool`). Seven scripts (`m0_5_start.py`, `m1_mode_a_start.py`, `run_skysentinel_mission.py`, `m4/evaluate_gazebo_perception.py`, `m2r1/live.py`, `m3/run.py`, `m2final/trial.py`) now honor `SKY_SENTINEL_UNDERLAY_ROOT`.

### Known Remaining Technical Debt

- `InspectionMissionNode` uses an in-process `MissionNavigator` rather than routing every plan through `RoutePlannerNode`.
- Long-running navigation/mission operations still use ROS 2 `.srv` interfaces (mitigated in `inspection_mission_node.py` via quick-accept + tracked background worker thread rather than migrating to `.action`).
- Four independent `camera_init <-> world` transform helpers remain across `tunnel_zones.py`, `mission_navigator.py`, `driver_node.py`, and `world_anchor_node.py`.

## P1-Final Architecture Hardening (2026-12-23)

- **Snapshot `core/` decoupling**: `sky_sentinel_mapping/core/snapshot.py` defines pure `BinaryOctreeSnapshot` + `save_snapshot_bytes()` with zero ROS message duck-typing and no hardcoded `sky_sentinel_exploration` path; ROS `octomap_msgs/Octomap` conversion and default provenance live in `ros_interface/octomap_adapter.py`. The `sky_sentinel_motion -> sky_sentinel_mapping` dependency is intentionally retained as a clean, acyclic pure-core DAG (no extra common package).
- **Mission runtime authority & quick-accept**: `inspection_mission_node.py` is the canonical runtime Mission node; `_handle_trigger('START')` now validates preconditions, rejects duplicate `START` while active, spawns a tracked background worker thread (`destroy_node()` cancels and joins), and returns `accepted=True` immediately. Timeout paths call `remove_pending_request(fut)`. `mission_orchestrator_node.py` is explicitly scoped as a legacy M3 skeleton (not wired into runtime, incompatible `/sky_sentinel/mission/state` schema — do not co-launch).
- **Config SSOT consolidation**: `drone_ws/src/sky_sentinel_motion/config/px4_safety_policy.json` is the active runtime SSOT; `scripts/m062_start.py`, `tests/m061r2/test_px4_preflight.py`, and `tests/m062/test_safety_and_trajectory.py` now point to it. Historical `config/m061r2/px4_safety_policy.json` and `config/m061r1/px4_safety.json` remain untouched for P3. Read-only drift guards in `tests/p1/test_runtime_config.py` check policy SHA-256 parity, `world_anchor`, and LiDAR Z offsets without editing `mode_a_tunnel.yaml` (preserving `tunnel.json` SHA-256 provenance).
- **Gateway lifecycle & recording hardening**: `archive_store.py` `_recover_open_missions()` recovers both `'REQUESTED'` and `'RUNNING'`; `promote_mission_running()` guards `WHERE status='REQUESTED'` so terminal statuses are never overwritten; `_mission_done()` records `'RESULT_UNKNOWN'` on RPC exception; `payload_capture()` invalidates `integrity_cache` immediately after `add_media()`; `MediaRecorder.start()` uses a unique per-session temp filename (`{stem}.{uuid8}{suffix}`).

## P2 Reliability, Concurrency & Observability Hardening (2026-12-23)

- **Mission worker stop ordering**: `inspection_mission_node.py` adds `self._stop_event` and `stop_worker(timeout=5.0)` invoked from both `destroy_node()` and `main()` `finally:`, with `self._lock` guarding `scheduler`/`state` reads and `START` check-and-set.
- **SQLite concurrency & terminal immutability**: `archive_store.py` enables `PRAGMA busy_timeout=5000`, restricts `finish_mission()` to `WHERE mission_id=? AND ended_utc IS NULL`, and exposes `inspection_mission_id()` so late perception results never get reassigned to a newer mission.
- **End-to-end `mission_id` correlation contract (closed)**: `InspectDevice.srv` request and `PerceptionResult.msg` append optional `string mission_id`, wired end-to-end through `inspection_mission_node.py` → `sky_sentinel_perception` → `gateway.py` → `archive_store.py`. Active-`mission_state` fallback inference has been removed; `gateway.py` strictly preserves existing DB bindings for `inspection_id`, validates explicit `mission_id`, and archives unknown IDs with `mission_id=None` plus a `perception_unknown_mission_id` audit event.
- **C++ RAII teardown & bounds hardening**: `sky_sentinel_gt_plugin/src/ground_truth_plugin.cpp` disconnects `update_connection_` outside `lifecycle_mutex_` first (avoiding lock-order inversion), then sets `shutting_down_ = true` under `lifecycle_mutex_` before resetting publishers and `node_` to serialize against in-flight `OnWorldUpdate()` callbacks; `sky_sentinel_mapping/src/read_tree.cpp` adds `std::isfinite` bounds check (`exit 5`) and early output-stream check (`exit 6`).
- **Lightweight observability, fail-fast CLI & isolated soak overrides**: `apps/ground_station/gateway/health.py` adds backwards-compatible `reason` strings (`stale:`/`missing:`/`service_missing:`) on offline entries; `scripts/skysentinel_runtime.py stop()` reports `escalation` (`SIGINT`/`SIGTERM`/`SIGKILL`) and adds `apply_profile_overrides()` (`--ros-domain-id`, `--gcs-port`, `--gazebo-master-uri`, `--archive-dir`, `--evidence-dir`, validated non-mutating); `scripts/run_reliability_soak.py` forwards all 5 override flags; `scripts/gcs2_kinematic_start.py` fails fast if `--map` does not exist before spawning `gzserver`.

### P2-Final Acceptance Boundary (Clarified in P3)

- **3/3 full auto-inspections (`T1` + `T2`, `returned_home=true`)**: `PASS`.
- **10-minute mixed-lifecycle stability (`605.1s`)**: `PASS` (includes 3 inspections, active cancel, recording, and Gateway restart/recovery).
- **Continuous 10-minute full-stack online**: **NOT fully verified** — killing the supervisor-owned `gateway` child intentionally triggered fail-closed teardown of Gazebo + Overlay; the restarted standalone `gateway` truthfully reported `ok=false` with flat RSS (`156.9 -> 156.93 MB`).
- **60-minute continuous soak**: `OUT_OF_SCOPE`.

## P3 Repository Governance & Slimming (2026-12-23)

- Removed legacy `mission_orchestrator_node.py`, `launch/mission.launch.py`, and `config/mission_default.yaml` (canonical runtime Mission node is `inspection_mission_node.py`).
- Removed unreferenced `config/m061r1/px4_safety.json` and duplicate `config/m061r2/px4_safety_policy.json` (SSOT: `drone_ws/src/sky_sentinel_motion/config/px4_safety_policy.json`).
- Removed unreferenced scripts (`scripts/gcs3_sse_probe.py`, `scripts/m2r1/live.rviz`), unreferenced intermediate media (`docs/validation/m2final/demo1/rviz.mp4`, `9.17 MiB`), duplicate JSONs (`baseline_geometry.json`, `live_geometry.json`), 9 duplicate `m3/r{8..15,17}/scene.world.gz` copies, and obsolete GCS-0 prompt handouts (`docs/gcs/next_stage_prompt.md`, `docs/gcs/root_agents_addendum.md`).
- Hardened `.gitignore` with `.pytest_cache/`, `.coverage`, `*.sqlite3*`, `*.db`, and `*.partial`.
- Updated `tests/README.md`, `docs/roadmap/current_status.md`, `docs/gcs/README.md`, and `docs/architecture/runtime_dataflow.md` to match current源码与验证结果.
