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
