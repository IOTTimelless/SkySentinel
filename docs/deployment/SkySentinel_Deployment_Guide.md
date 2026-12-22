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

The browser and Gateway were verified with a real KINEMATIC instance. The current GCS-4 evidence remains `PARTIAL / IN PROGRESS` because isolated RGB-only and TF/localization fault injections, three continuous demonstration recordings, and a longer moving-and-recording workload remain outstanding.

## Verified environment and dependency boundary

The verified build environment is the `skysentinel-dev` container with ROS 2 Humble, Gazebo Classic 11, Python 3, and the read-only Underlay mounted at `/workspace/mid360-uav-sim`. The Overlay is built from `drone_ws/src` so historical package copies under `logs/` are excluded. A fresh `git archive HEAD` checkout built all 10 Overlay packages on 2026-12-23. A formal profile preflight in that checkout was blocked by the existing instance occupying port `8769`, and the existing process was deliberately preserved. See `docs/validation/evidence/gcs4/fresh_checkout_build_20261223.json`.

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

The current GCS-4 evidence is `PARTIAL / IN PROGRESS`. Zone A exploration and handover, Zone C inspection, recovery tests, and KINEMATIC archive evidence are recorded separately. The complete 60-minute integrated workload and continuous A/B/C recordings remain outstanding. PX4, ARM, Offboard, and physical flight are outside this deployment guide's verified scope.
