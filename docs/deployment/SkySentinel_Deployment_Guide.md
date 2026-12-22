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

The host currently has no container port mapping. Browser access therefore requires an explicit local proxy or a future local-only port mapping. Historical GCS2/GCS3 instances are not adopted or stopped by this entry point.
