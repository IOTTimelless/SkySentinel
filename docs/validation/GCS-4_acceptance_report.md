# GCS-4 System Integration Acceptance

## Status

**BLOCKED / IN PROGRESS.** Source audit, KINEMATIC profiles, and an owned lifecycle entry point are implemented. The 60-minute run, three start-stop cycles, three T2-to-T1 missions, Zone A exploration demo, and full recovery matrix are `NOT RUN`, so GCS-4 is not PASS.

## Completed

- Audited the 10 ROS 2 Overlay packages, Gateway, frontend, contracts, and Underlay boundary.
- Confirmed `scripts/bringup.sh` is a business launch subset and does not start complete Gazebo, mapping, navigation, or Gateway orchestration.
- Added `config/runtime/zone_a_exploration.json` and `config/runtime/zone_c_inspection.json`, binding each scene to its own runtime resources.
- Added `scripts/skysentinel.sh` and `scripts/skysentinel_runtime.py` with preflight, start, status, stop, PID manifest, loopback port checks, Gateway data-source readiness, and owned process-group stopping.
- Added architecture and deployment documentation with explicit KINEMATIC, OBSERVE_ONLY, and SITL_CONTROL boundaries.

## Evidence and limits

- Baseline was `main` at `5096a93`, clean at task start.
- `skysentinel-dev` is running with the Overlay and read-only Underlay mounted, without host port mappings.
- Existing domain 196 read-only checks showed KINEMATIC `READY_HOVER`, `health_ok=true`, pose `(4.0,14.0,1.5)`, `/clock` about `9.96 Hz`, and `/Odometry` about `19.87 Hz`.
- Existing historical instances were preserved and not stopped.
- Host preflight reports the container Underlay path unavailable. Container-side preflight and unified-entry runtime verification are `NOT RUN`.
- Container-side `zone_c_inspection` preflight passed. A fresh isolated instance reached `READY` with Gateway `ok=true`, `KINEMATIC`, and fresh `clock`, `motion`, `odom`, and `camera` sources. `status` reported `READY`, then `stop` returned `STOPPED` for the recorded PID. Existing historical domains were unaffected.
- Overlay build using `colcon --base-paths drone_ws/src` completed all 10 packages. A first build without `--base-paths` was rejected because preserved historical checkout copies under `logs/` created duplicate package names.

## Risks

Gateway, Mission, and historical process ownership still need runtime verification under the new entry point. Long-run stability, three missions, Zone A map handover, media/database recovery, and browser continuity remain `NOT RUN`. PX4 SITL, ARM, Offboard, and real flight remain blocked.
