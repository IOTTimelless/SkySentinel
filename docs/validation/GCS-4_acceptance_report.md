# GCS-4 System Integration Acceptance

## Status

**BLOCKED / IN PROGRESS.** Source audit, KINEMATIC profiles, and an owned lifecycle entry point are implemented. The 60-minute run, three start-stop cycles, three T2-to-T1 missions, Zone A exploration demo, and full recovery matrix are `NOT RUN`, so GCS-4 is not PASS.

## Completed

- Audited the 10 ROS 2 Overlay packages, Gateway, frontend, contracts, and Underlay boundary.
- Confirmed `scripts/bringup.sh` is a business launch subset and does not start complete Gazebo, mapping, navigation, or Gateway orchestration.
- Added `config/runtime/zone_a_exploration.json` and `config/runtime/zone_c_inspection.json`, binding each scene to its own runtime resources.
- Added `scripts/skysentinel.sh` and `scripts/skysentinel_runtime.py` with preflight, start, status, stop, PID manifest, loopback port checks, Gateway data-source readiness, and owned process-group stopping.
- Added architecture and deployment documentation with explicit KINEMATIC, OBSERVE_ONLY, and SITL_CONTROL boundaries.
- Strengthened profile preflight in commit `6209220` to require `navigation_config`, archive/evidence directories, and matching `map_frame`/`expected_frame` before startup.

## Evidence and limits

- Baseline was `main` at `5096a93`, clean at task start.
- `skysentinel-dev` is running with the Overlay and read-only Underlay mounted, without host port mappings.
- Existing domain 196 read-only checks showed KINEMATIC `READY_HOVER`, `health_ok=true`, pose `(4.0,14.0,1.5)`, `/clock` about `9.96 Hz`, and `/Odometry` about `19.87 Hz`.
- Existing historical instances were preserved and not stopped.
- Host preflight reports the container Underlay path unavailable. Container-side preflight and unified-entry runtime verification are `NOT RUN`.
- Container-side `zone_c_inspection` preflight passed. A first lifecycle trial reached `READY` and `STOPPED`, then exposed a real cleanup defect because the shell wrapper allowed the child runtime to outlive the owned PID group. That failure is preserved in `docs/validation/evidence/gcs4/lifecycle_20261222_195520.jsonl`. The entry point was corrected in commit `23eba86` to launch the runtime directly and wait for the owned process group, with port reuse handling completed in `065d54e`. Three fresh post-fix cycles reached `READY`, reported live Gateway sources, returned `STOPPED`, and released port `8769` after each stop. Evidence is in `docs/validation/evidence/gcs4/lifecycle_fixed_20261222_195701.jsonl`.
- Each post-fix cycle reported Gateway `ok=true`, mode `KINEMATIC`, and live `clock`, `motion`, `odom`, `camera`, `camera_info`, `pointcloud`, `map_slice`, and `mission_state` sources. Historical domains and processes were preserved.
- Zone A exploration profile was also started and stopped once through the unified entry point. Gateway reported live `map_handover`, `exploration`, `clock`, `motion`, `odom`, `camera`, `camera_info`, and `pointcloud` sources, with `status` remaining `READY` before a clean `STOPPED`. This is a startup/readiness check only. The full 60-second exploration and map-handover acceptance remains `NOT RUN`.
- The existing GCS-3 evidence contains three real Zone C T2→T1 missions with return-home and complete T1/T2 lifecycle records, plus browser recovery and report evidence. Those records remain valid historical acceptance evidence, but they were not re-executed through the new profile lifecycle entry in this GCS-4 run.
- Overlay build using `colcon --base-paths drone_ws/src` completed all 10 packages. A first build without `--base-paths` was rejected because preserved historical checkout copies under `logs/` created duplicate package names.
- A real browser session reached `http://127.0.0.1:18765/` through the loopback proxy and rendered the formal GCS page. The page showed `KINEMATIC`, `READY_HOVER`, `world`, live point-cloud count and revision, actual pose and velocity, and an RGB image. The 60-second sampler recorded 27/27 healthy Gateway responses, 27/27 `READY_HOVER` states, and 27/27 successful RGB frame responses. Evidence is `docs/validation/evidence/gcs4/stability_60s_20261222_200558.jsonl`.
- The formal Zone C runtime then completed a continuous 60-minute stability sample. It produced 359 samples over `3591.7 s`, with `359/359` healthy Gateway responses, `359/359` RGB frame responses, all required sources online in every sample, and Motion `READY_HOVER` in every sample. The detailed runtime log remains under the ignored runtime directory and the committed summary is `docs/validation/evidence/gcs4/stability_60min_summary.json`. The sample was idle hover, so it does not cover moving navigation, recording, or active inspection load.
- Stopping the loopback proxy produced connection-reset records in `/tmp/skysentinel-gcs4-loopback.log`, and the browser was left without an active Gateway stream. This verifies a real disconnect event, but a browser-side recovery after proxy restart was not completed in this run.
- After restarting the proxy and the isolated Zone C runtime, a real browser reload recovered the formal page and again displayed `KINEMATIC`, `READY_HOVER`, world point-cloud data, actual pose, and RGB. The browser first remained on its expected offline/error state until reload, then resynchronized from the new Gateway `started_at`. This is a verified recovery after the controlled disconnect, with the limitation that recovery required a page reload.

## Risks

Gateway, Mission, and historical process ownership still need runtime verification under the new entry point. The required 60-minute run, three missions, Zone A map handover, media/database recovery, browser reconnect, and full recovery matrix remain `NOT RUN`. The completed 60-second browser and source sample is insufficient for long-run acceptance. PX4 SITL, ARM, Offboard, and real flight remain blocked.
