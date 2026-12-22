# SkySentinel Deployment Guide

The verified runtime is ROS 2 Humble, Gazebo Classic 11, and the SkySentinel Overlay inside `skysentinel-dev`. The Underlay is read-only.

## Unified entry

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

The browser and Gateway were verified with a real KINEMATIC instance. The current GCS-4 evidence remains `PARTIAL / IN PROGRESS` because the Zone A and recovery/review continuous demonstration recordings remain outstanding, and production filesystem failure during an active archive write has not been verified. Browser-visible archive initialization failure and same-port Gateway recovery are covered.

## Preflight write and readiness checks

Preflight performs a real create/remove write probe in the archive and evidence directories. A regular file at either configured directory or a read-only filesystem fails before any simulator process is started. Start waits for clock, motion, odometry, camera, camera info, point cloud, and TF sources plus profile services before reporting READY. The Gateway health response exposes INITIALIZING, READY, DEGRADED, and ERROR through system_state.

## Verified environment and dependency boundary

The verified build environment is the `skysentinel-dev` container with ROS 2 Humble, Gazebo Classic 11, Python 3, and the read-only Underlay mounted at `/workspace/mid360-uav-sim`. The Overlay is built from `drone_ws/src` so historical package copies under `logs/` are excluded. A fresh checkout built all 10 Overlay packages on 2026-12-23 and independently reached `READY`, reported healthy required sources and profile services, then stopped cleanly on ROS Domain `211`, Gazebo `11611`, and Gateway port `8801`. See `docs/validation/evidence/gcs4/fresh_checkout_runtime_20261223_latest.json`.

## Storage and logs

Runtime logs are written below `logs/runtime/<profile>_<timestamp>/`. The Gateway archive uses `apps/logs/gcs3_archive/` for SQLite, images, and videos. Evidence summaries belong under `docs/validation/evidence/gcs4/`. Do not commit generated `build/`, `install/`, runtime logs, SQLite files, or large media unless a specific evidence artifact is intentionally selected.

## Profile-specific startup

For Zone C, run the preflight and start commands above, wait for the JSON state `READY`, then start the loopback proxy with `python3 scripts/gcs2_loopback.py --port 18765 --gateway-port 8769` and open `http://127.0.0.1:18765/`. For Zone A use `--profile zone_a_exploration`, which starts the exploration profile and its independent ROS/Gazebo identifiers. Do not start a second instance with the same profile while `status` reports a live owned process or while its Gateway port is occupied.

## Troubleshooting

- `GCS port is occupied` means another Gateway is listening. Inspect the owning runtime and use its existing browser proxy, or stop only the instance recorded by its own manifest.
- `underlay unavailable` means the command is outside the verified container or the read-only Underlay mount is missing.
- `profile resource not found` means the profile's map, metadata sidecar, mission, or navigation configuration is incomplete.
- `DEGRADED` means the runtime process exists but one or more required Gateway freshness checks failed. Inspect `/api/health` and stop new motion requests until the source recovers.
- A failed mission or stale sensor must remain in the evidence log. Do not replace it with a synthetic success record.

## Demonstration boundary

The current GCS-4 evidence is `PARTIAL / IN PROGRESS`. Zone A exploration and handover, Zone C inspection, recovery tests, KINEMATIC archive evidence, and a 3600-second integrated moving workload are recorded. The complete Zone A and recovery/review continuous recordings and production filesystem failure during an active archive write remain outstanding. PX4, ARM, Offboard, and physical flight are outside this deployment guide's verified scope.
