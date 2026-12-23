# SkySentinel Deployment Guide

The verified runtime is ROS 2 Humble, Gazebo Classic 11, and the SkySentinel Overlay inside `skysentinel-dev`. The Underlay is read-only.

## Verified boundary

This guide describes the reproducible **KINEMATIC** delivery path. It does not start PX4, ARM, Offboard, `SITL_CONTROL`, or a physical vehicle. The host checkout is `/data/workspace/SkySentinel`; the verified container checkout is `/workspace/SkySentinel`. The Underlay must be mounted read-only at `/workspace/mid360-uav-sim` inside the container.

The active profile is the authority for the world, map, mission manifest, navigation configuration, ROS domain, Gateway port, archive directory, evidence directory, and initial pose. Do not combine a Zone A map or runtime directory with a Zone C mission.

## Environment preparation

Run these checks from the repository root before building.

```bash
test -f AGENTS.md
test -d drone_ws/src
test -d config/runtime
docker inspect skysentinel-dev >/dev/null
docker exec skysentinel-dev test -d /workspace/mid360-uav-sim
docker exec skysentinel-dev bash -lc 'source /opt/ros/humble/setup.bash && ros2 --version'
```

Build the Overlay in the container. The explicit `--base-paths drone_ws/src` excludes historical package copies preserved under `logs/`.

```bash
docker exec -it -w /workspace/SkySentinel skysentinel-dev bash -lc '
  source /opt/ros/humble/setup.bash
  colcon build --base-paths drone_ws/src --symlink-install
  source install/setup.bash
  python3 scripts/check_engineering_consistency.py
'
```

The validated clean-checkout evidence is `docs/validation/evidence/gcs4/fresh_checkout_runtime_20261223_latest.json`.

## Unified entry

For the interactive desktop workflow, run `./start.sh` inside `skysentinel-dev`. This starts the resident Web Gateway and the default KINEMATIC scene with Gazebo and RViz2 windows on the host X11 display. Both viewers inherit the scene's Gazebo URI and ROS domain and are stopped by the scene supervisor. Use `./start.sh --headless` on machines without a graphical display, and `./stop.sh` to stop the resident Gateway and scene. For an already running resident Gateway, stop it before changing the graphical mode.

The standalone profile CLI below remains headless by default. Set `SKY_SENTINEL_GUI=1` for graphical profile runs.

```bash
./scripts/skysentinel.sh preflight --profile zone_c_inspection
./scripts/skysentinel.sh start --profile zone_c_inspection
./scripts/skysentinel.sh status
./scripts/skysentinel.sh stop
```

Use `zone_a_exploration` for Mode A exploration. Profiles bind their map, mission manifest, ROS domain, Gazebo loopback URI, and Gateway port. The entry point starts KINEMATIC only. PX4, ARM, and Offboard are not started.

`preflight` checks the Underlay, profile resources, Gateway port, loopback URI, and an owned running instance. `start` waits for Gateway health and clock, motion, odometry, and camera sources before writing `READY`. `status` reports `READY`, `DEGRADED`, or `STOPPED`. `stop` signals only the process group recorded in `logs/runtime/instance.json`.

The host currently has no container port mapping. Start the existing local-only proxy after the profile is ready, using the Gateway port reported by the profile. The verified Zone C example is:

```bash
python3 scripts/gcs2_loopback.py --port 18765 --gateway-port 8769
```

Open `http://127.0.0.1:18765/` in a browser. The proxy binds only to host loopback and does not expose ROS or the Gateway outside the machine. Historical GCS2/GCS3 instances are not adopted or stopped by this entry point.

The browser and Gateway were verified with a real KINEMATIC instance. The current GCS-4 evidence remains `PARTIAL / IN PROGRESS` because a current owned Mode A run reproduced unresolved Underlay shutdown faults. Browser-visible archive initialization failure and same-port Gateway recovery are covered.

## Readiness and browser verification

Do not start a mission until the profile reports `READY` and the health endpoint reports the required sources online.

```bash
docker exec -w /workspace/SkySentinel skysentinel-dev ./scripts/skysentinel.sh status
curl -sS http://127.0.0.1:<gateway-port>/api/health
```

The health response includes source age, ROS time, sequence, frame, service readiness, module diagnostics, and `system_state`. `READY` requires the profile's required services plus fresh clock, Motion, odometry, camera, camera info, point cloud, and TF. `DEGRADED` blocks new control work until the failed requirement recovers.

Start the local-only browser proxy only after the Gateway is ready, using the Gateway port from the active profile and a free host loopback port.

```bash
python3 scripts/gcs2_loopback.py --port 18765 --gateway-port <gateway-port>
```

Open `http://127.0.0.1:18765/` and confirm the active KINEMATIC mode, system state, world-frame pose, point-cloud status, RGB status, and current profile before submitting a task. The proxy binds to `127.0.0.1` only.

## Preflight write and readiness checks

Preflight performs a real create/remove write probe in the archive and evidence directories. A regular file at either configured directory or a read-only filesystem fails before any simulator process is started. Start waits for clock, motion, odometry, camera, camera info, point cloud, and TF sources plus profile services before reporting READY. The Gateway health response exposes INITIALIZING, READY, DEGRADED, and ERROR through system_state.

## Verified environment and dependency boundary

The verified build environment is the `skysentinel-dev` container with ROS 2 Humble, Gazebo Classic 11, Python 3, and the read-only Underlay mounted at `/workspace/mid360-uav-sim`. The Overlay is built from `drone_ws/src` so historical package copies under `logs/` are excluded. A fresh checkout built all 10 Overlay packages on 2026-12-23 and independently reached `READY`, reported healthy required sources and profile services, then stopped cleanly on ROS Domain `211`, Gazebo `11611`, and Gateway port `8801`. See `docs/validation/evidence/gcs4/fresh_checkout_runtime_20261223_latest.json`.

## Storage and logs

Runtime logs are written below `logs/runtime/<profile>_<timestamp>/`. The Gateway archive uses `apps/logs/gcs3_archive/` for SQLite, images, and videos. Evidence summaries belong under `docs/validation/evidence/gcs4/`. Do not commit generated `build/`, `install/`, runtime logs, SQLite files, or large media unless a specific evidence artifact is intentionally selected.

## Test and evidence commands

Run the focused regression suite after changing Gateway, archive, runtime, or mission integration code.

```bash
docker exec skysentinel-dev bash -lc '
  cd /workspace/SkySentinel
  source /opt/ros/humble/setup.bash
  source install/setup.bash 2>/dev/null || true
  export PYTHONPATH=/workspace/SkySentinel/drone_ws/src/sky_sentinel_mission:$PYTHONPATH
  python3 -m pytest -q apps/ground_station/tests tests/gcs tests/m5/test_inspection_mission.py
'
python3 scripts/check_engineering_consistency.py
git diff --check
```

Runtime evidence belongs below `docs/validation/evidence/gcs4/` and must include the profile, Git revision, run identifier, task identifiers, and the exact KINEMATIC boundary. Keep failed runs alongside successful runs.

## Demonstration sequence

The three GCS-4 demonstrations use separate profiles and therefore separate simulator instances.

1. Run `zone_a_exploration` and use the browser to start exploration. Record coverage termination, map handover, a route preview against the handed-over revision, and the resulting Motion terminal state.
2. Run `zone_c_inspection` and submit T2 → T1 from the browser. Record actual motion, RGB, inspection results, return-home, and the HTML/JSON report.
3. Run the isolated anomaly/recovery profile. Record the abnormal result, human review, Gateway disconnect/recovery, historical query, and report export as one continuous session when the browser environment supports it.

The repository now includes continuous real-browser recordings for the A, B, and C demonstration flows. A disposable real `EROFS` active-write probe is recorded in the GCS-4 coverage matrix. Host-wide disk-full and power-loss behavior remain outside the verified boundary.

## Safe stop and post-run checks

Stop the active profile from the same container and workspace that started it.

```bash
docker exec -w /workspace/SkySentinel skysentinel-dev ./scripts/skysentinel.sh stop
docker exec -w /workspace/SkySentinel skysentinel-dev ./scripts/skysentinel.sh status
```

The final status must be `STOPPED`. Verify that the profile Gateway port is released and retain the runtime manifest and logs. Stop only the proxy PID started for the current browser session. Do not use `pkill` or `killall`, and do not adopt or stop historical instances.

## Profile-specific startup

For Zone C, run the preflight and start commands above, wait for the JSON state `READY`, then start the loopback proxy with `python3 scripts/gcs2_loopback.py --port 18765 --gateway-port 8769` and open `http://127.0.0.1:18765/`. For Zone A use `--profile zone_a_exploration`, which starts the exploration profile and its independent ROS/Gazebo identifiers. Do not start a second instance with the same profile while `status` reports a live owned process or while its Gateway port is occupied.

## Troubleshooting

- `GCS port is occupied` means another Gateway is listening. Inspect the owning runtime and use its existing browser proxy, or stop only the instance recorded by its own manifest.
- `underlay unavailable` means the command is outside the verified container or the read-only Underlay mount is missing.
- `profile resource not found` means the profile's map, metadata sidecar, mission, or navigation configuration is incomplete.
- `DEGRADED` means the runtime process exists but one or more required Gateway freshness checks failed. Inspect `/api/health` and stop new motion requests until the source recovers.
- A failed mission or stale sensor must remain in the evidence log. Do not replace it with a synthetic success record.

## Demonstration boundary

The current GCS-4 evidence is `PARTIAL / IN PROGRESS`. Zone A exploration and handover, Zone C inspection, recovery tests, KINEMATIC archive evidence, three continuous browser demonstrations, a real isolated `EROFS` active-write probe, and a 3600-second integrated moving workload are recorded. The current owned Mode A shutdown evidence reproduces unresolved Underlay lifecycle faults. PX4, ARM, Offboard, and physical flight are outside this deployment guide's verified scope.
