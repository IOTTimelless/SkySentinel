"""Formal SITL motion execution controller owned by sky_sentinel_motion.

Extracts the long-lived SITL control loop, single DDS participant verification,
uORB feedback synchronization, safety authorization, and mission execution
out of scripts/m063_run.py. Optional fault injection hooks may be passed by
experiment harnesses without mixing fault scripts into the motion package.
"""
from __future__ import annotations

from dataclasses import asdict
import fcntl
import json
import math
import os
from pathlib import Path
import re
import signal
import time
from typing import Callable, Optional

import rclpy
from px4_msgs.msg import VehicleAttitude
from rclpy.qos import qos_profile_sensor_data

from sky_sentinel_motion.backends.observe_only.observe_node import MotionNode
from sky_sentinel_motion.backends.px4_sitl.instance import BASE, ROOT, Instance, require
from sky_sentinel_motion.core.models import AdapterMode
from sky_sentinel_motion.core.safety_guard import SafetyGuard
from sky_sentinel_motion.core.state_machine import AbortPhase, MotionState
from sky_sentinel_motion.ros_interface.conversions import CONTROL_TOPICS_MONITORED


def verify_single_dds_participant(node, own: bool) -> str:
    """Verify unique PX4 DDS participant and strict control-source exclusivity."""
    ids = set()
    for topic in CONTROL_TOPICS_MONITORED:
        pubs = node.get_publishers_info_by_topic(topic)
        subs = node.get_subscriptions_info_by_topic(topic)
        require(
            len(pubs) == int(own) and all(p.node_name == node.get_name() for p in pubs),
            'control conflict ' + topic,
        )
        require(len(subs) == 1, 'ambiguous receiver ' + topic)
        ids.add(bytes(subs[0].endpoint_gid[:12]))
    for suffix in ('vehicle_status', 'vehicle_local_position', 'timesync_status', 'vehicle_attitude'):
        pubs = node.get_publishers_info_by_topic('/fmu/out/' + suffix)
        require(len(pubs) == 1, 'ambiguous ' + suffix)
        ids.add(bytes(pubs[0].endpoint_gid[:12]))
    require(len(ids) == 1, 'mixed DDS participants')
    return ids.pop().hex()


def evaluate_trajectory_setpoint_freshness(
    inst: Instance,
    now_wall: float,
    *,
    previous_timestamp_us: int | None,
    last_change_wall: float | None,
    max_age_wall_s: float = 0.3,
) -> tuple[list[str], int, float]:
    """Check setpoint progress using one local wall-clock domain.

    PX4 overwrites the incoming SITL trajectory timestamp with its own HRT
    receipt time. That timestamp cannot be compared with Gazebo ``/clock``.
    A continuously published setpoint makes the PX4 timestamp advance between
    samples, so the safe observable here is the local monotonic time since the
    last observed timestamp change.
    """
    timestamp_us = int(inst.read('trajectory_setpoint').get('timestamp', 0))
    if timestamp_us <= 0:
        return ['stale_px4_target'], timestamp_us, last_change_wall or now_wall

    if previous_timestamp_us is None or timestamp_us != previous_timestamp_us:
        last_change_wall = now_wall
    elif last_change_wall is None:
        last_change_wall = now_wall

    failures = []
    if now_wall - last_change_wall > max_age_wall_s:
        failures.append('stale_px4_target')
    return failures, timestamp_us, last_change_wall


def evaluate_uorb_feedback_failures(
    inst: Instance,
    sim_time_s: float,
    *,
    max_age_s: float = 0.3,
    max_lead_s: float = 0.3,
    check_setpoint_age: bool = True,
) -> list[str]:
    """Check external vision fusion active flag and optional setpoint age.

    Callers that evaluate setpoint freshness via
    :func:`evaluate_trajectory_setpoint_freshness` on a local monotonic clock
    pass ``check_setpoint_age=False``. Default ``True`` preserves compatibility
    with legacy ``m063_run.feedback_failures`` checks.
    """
    failures: list[str] = []
    if check_setpoint_age:
        age = sim_time_s - int(inst.read('trajectory_setpoint').get('timestamp', 0)) * 1e-6
        if not -max_lead_s <= age <= max_age_s:
            failures.append('stale_px4_target')
    if inst.read('estimator_status_flags').get('cs_ev_pos') != 'True':
        failures.append('ev_inactive')
    return failures


class SITLMissionExecutor:
    """Runs a gated SITL controlled-motion mission on top of MotionNode."""

    def __init__(
        self,
        node: MotionNode,
        instance: Instance,
        output_dir: Path,
        fault_hook: Optional[Callable[[MotionNode, Instance, Path, float], Optional[int]]] = None,
        wall_timeout_s: float = 160.0,
    ):
        self.node = node
        self.inst = instance
        self.out = Path(output_dir)
        self.fault_hook = fault_hook
        self.wall_timeout_s = float(wall_timeout_s)

    def execute(self) -> int:
        n, inst, out = self.node, self.inst, self.out
        fsm, adapter, rec = n.fsm, n.adapter, n.recorder
        vs = adapter.state
        cfg = inst.cfg

        report = n.trajectory.validate(
            world_sdf_path=inst.run / 'world.sdf',
            model_sdf_path=inst.run / 'iris_mid360_runtime.sdf',
        )
        require(
            report.valid
            and min(
                s['collision_sphere_clearance_lower_bound_m']
                for s in report.geometry_audit['segments'].values()
            )
            >= cfg['min_nonfloor_clearance_m'],
            'geometry',
        )

        fsm.config.position_tolerance_m = cfg['arrival_xy_m']
        fsm.config.altitude_tolerance_m = cfg['arrival_z_m']
        fsm.config.settle_speed_mps = cfg['settle_speed_mps']
        require(cfg['land_handover_z'] == 0.25, 'unverified approach')
        fsm.config.sitl_land_handover_z = cfg['land_handover_z']

        attitude: dict = {}

        def on_attitude(msg):
            q = list(map(float, msg.q))
            attitude.update(
                wall=time.monotonic(),
                q=q,
                tilt=2.0 * math.asin(min(1.0, math.hypot(q[1], q[2]))),
            )

        n.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude', on_attitude, qos_profile_sensor_data
        )

        start = time.monotonic()
        while time.monotonic() - start < 6.0:
            rclpy.spin_once(n, timeout_sec=0.05)
            n._poll_tf_and_control_graph(time.monotonic())

        gid = verify_single_dds_participant(n, False)
        require(
            vs.arming_state == 1
            and not vs.is_offboard
            and vs.pre_flight_checks_pass
            and not vs.failsafe,
            'PX4 not ready',
        )
        require(
            n.trajectory.has_validated_origin
            and math.dist(n._latest_lio_world, (4, 14, 0.075)) < 0.08
            and abs(vs.heading_ned - math.pi / 2.0) < 0.15,
            'origin',
        )
        require(n.health.evaluate(time.monotonic()).overall_healthy, 'unhealthy')
        require(inst.read('vehicle_land_detected').get('landed') == 'True', 'not landed')
        require(inst.read('estimator_aid_src_ev_pos').get('fused') == 'True', 'not fused')

        inst.configure_hover()
        inst.evidence.update(
            gid=gid,
            geometry=report.geometry_audit,
            origin=n.trajectory.px4_local_enu_to_world_enu((0, 0, 0)),
        )
        (out / 'instance.json').write_text(json.dumps(inst.evidence, indent=2))

        guard = SafetyGuard(mode=AdapterMode.SITL_CONTROL, owner_node=n.get_name())
        adapter.attach_sitl(inst, guard)

        def authorize(action: str):
            if action == 'vehicle_command:LAND' and fsm.state == MotionState.ABORT:
                inst.check()
                return (
                    verify_single_dds_participant(n, True) == gid
                    and vs.is_armed
                    and vs.xy_valid
                    and vs.z_valid
                    and time.monotonic() - vs.wall_time_s < 0.5
                    and vs.nav_state in (2, 14)
                ), 'SITL handover only'
            return guard.authorize_action(action)

        adapter.set_authorization_check(authorize)
        n.mode = AdapterMode.SITL_CONTROL
        fsm.start_mission(n._latest_sim_s, time.monotonic())
        fsm.grant_operator_authorization()

        last_ack = int(inst.read('vehicle_command_ack').get('timestamp', 0))
        next_tick = last_poll = last_viz = 0.0
        history = 0
        ev: dict = {}
        ev_ever_active = False
        ev_inactive_since: Optional[float] = None
        target_ever_fresh = False
        target_stale_since: Optional[float] = None
        target_timestamp_us: int | None = None
        target_change_wall: float | None = None

        while time.monotonic() - start < self.wall_timeout_s:
            rclpy.spin_once(n, timeout_sec=0.01)
            now = time.monotonic()
            if now < next_tick:
                continue
            next_tick = now + 0.045
            t = n._latest_sim_s
            stamp = round(t * 1e9)
            approaching = fsm.state == MotionState.LAND and not fsm._land_cmd_sent

            if self.fault_hook is not None:
                hook_rc = self.fault_hook(n, inst, out, t)
                if hook_rc is not None:
                    return int(hook_rc)

            require(verify_single_dds_participant(n, True) == gid, 'DDS participant changed')
            n._poll_tf_and_control_graph(now)
            health = n.health.evaluate(now)
            failures = list(health.active_failures)

            if now - last_poll > 0.2:
                last_poll = now
                land = inst.read('vehicle_land_detected')
                require(abs(int(land['timestamp']) * 1e-6 - t) < 2.0, 'stale land')
                for key in ('landed', 'at_rest', 'ground_contact', 'maybe_landed'):
                    setattr(vs, key, land[key] == 'True')
                if approaching or fsm.state in (
                    MotionState.TAKEOFF,
                    MotionState.HOVER,
                    MotionState.TRANSLATE,
                    MotionState.RETURN,
                ):
                    target_failures, target_timestamp_us, target_change_wall = (
                        evaluate_trajectory_setpoint_freshness(
                            inst,
                            now,
                            previous_timestamp_us=target_timestamp_us,
                            last_change_wall=target_change_wall,
                            max_age_wall_s=1.5,
                        )
                    )
                    uorb_failures = target_failures + evaluate_uorb_feedback_failures(
                        inst, t, max_age_s=1.5, max_lead_s=0.5, check_setpoint_age=False
                    )
                    if 'ev_inactive' not in uorb_failures:
                        ev_ever_active = True
                        ev_inactive_since = None
                    elif ev_ever_active:
                        if ev_inactive_since is None:
                            ev_inactive_since = now
                        if (now - ev_inactive_since) < 1.5:
                            uorb_failures = [f for f in uorb_failures if f != 'ev_inactive']
                    if 'stale_px4_target' not in uorb_failures:
                        target_ever_fresh = True
                        target_stale_since = None
                    elif target_ever_fresh:
                        if target_stale_since is None:
                            target_stale_since = now
                        if (now - target_stale_since) < 1.5:
                            uorb_failures = [f for f in uorb_failures if f != 'stale_px4_target']
                    failures.extend(uorb_failures)
                ev = inst.read('estimator_aid_src_ev_pos')
                rec.record_event(stamp, now, 'uorb', json.dumps([land, ev, attitude]))

            if ev.get('fused') != 'True' or abs(int(ev.get('time_last_fuse', 0)) * 1e-6 - t) > 0.75:
                failures.append('ev_lost')
            if now - attitude.get('wall', 0.0) > 1.0 or attitude['tilt'] > cfg['tilt_max_rad']:
                failures.append('attitude')

            pending = adapter.get_pending_command()
            if pending:
                ack = inst.read('vehicle_command_ack')
                ts = int(ack.get('timestamp', 0))
                if (
                    ts > last_ack
                    and int(ack['command']) == pending.command_id
                    and ts * 1e-6 >= pending.sent_time_s - 0.1
                ):
                    last_ack = ts
                    rec.record_event(stamp, now, 'ack', json.dumps(ack))
                    print('ACK', ack, flush=True)
                    adapter.on_command_ack(pending.command_id, int(ack['result']), t)

            if (
                fsm.state in (MotionState.OFFBOARD_PRESTREAM, MotionState.ARM)
                and not vs.is_armed
                and not vs.pre_flight_checks_pass
            ):
                failures.append('preflight')

            if (
                approaching
                or fsm.state
                in (
                    MotionState.HOVER,
                    MotionState.TRANSLATE,
                    MotionState.RETURN,
                    MotionState.TAKEOFF,
                )
            ) and fsm.current_target_world_enu:
                if math.dist(n._latest_lio_world, fsm.current_target_world_enu) > cfg['tracking_max_m']:
                    failures.append('tracking')

            verdict = guard.evaluate(
                preflight=n.preflight_verdict,
                health=health,
                trajectory_report=report,
                operator_authorized=True,
                coordinate_origin_calibrated=n.trajectory.has_validated_origin,
                current_pos_world_enu=n._latest_lio_world,
                bounds=n.trajectory.bounds,
                sitl_instance=inst,
            )
            fsm.tick(
                t,
                now,
                precheck_ok=verdict.allow_control,
                guard_allowed=verdict.allow_control,
                guard_reasons=tuple(verdict.blocking_reasons),
                health_failures=tuple(failures),
            )

            for item in fsm.history[history:]:
                print(item, flush=True)
                rec.record_fsm_state(stamp, now, item.to_state, item.abort_phase, item.reason)
            history = len(fsm.history)

            if (
                fsm.current_target_world_enu
                and not fsm._land_cmd_sent
                and fsm.state not in (MotionState.DISARM, MotionState.ABORT, MotionState.COMPLETE)
            ):
                rec.record_target_and_setpoint(stamp, now, fsm.current_target_world_enu)

            if now - last_viz > 0.5:
                last_viz = now
                rec.record_health(stamp, now, health.overall_healthy, failures)
                msg = n.get_clock().now().to_msg()
                n.visualizer.publish_target_trajectory(n.trajectory.dense_world_path(), msg)
                n.visualizer.publish_markers(
                    stamp=msg,
                    bounds=n.trajectory.bounds,
                    current_target_world_enu=fsm.current_target_world_enu,
                    fsm_state=fsm.state.value,
                    abort_phase=fsm.abort_phase.value,
                    mode=n.mode.value,
                )
                n.visualizer.publish_diagnostics(msg, health, fsm.state.value, verdict.allow_control)

            if fsm.state == MotionState.COMPLETE or fsm.abort_phase == AbortPhase.SAFE_EXIT_COMPLETE:
                return 0 if fsm.state == MotionState.COMPLETE else 1

        raise RuntimeError('wall timeout')


def run_sitl_session(
    px4_workdir: str,
    test_id: str,
    *,
    output_dir: Optional[Path] = None,
    fault_hook: Optional[Callable[[MotionNode, Instance, Path, float], Optional[int]]] = None,
) -> int:
    """Acquire exclusive SITL lease, initialize MotionNode, and run SITLMissionExecutor."""
    instance = Instance(px4_workdir)
    lock = (BASE / 'm063.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('BLOCKED: another SITL controller holds the lease')
        return 4

    require(re.fullmatch(r'[a-zA-Z0-9_-]+', test_id), 'invalid test id')
    out = Path(output_dir) if output_dir is not None else (ROOT / 'logs/m063' / test_id)
    out.mkdir(parents=True, exist_ok=False)

    rclpy.init(
        args=[
            '--ros-args',
            '-p', 'use_sim_time:=true',
            '-p', f'px4_workdir:={instance.cwd}',
            '-p', f'telemetry_dir:={out}',
            '-p', f'test_id:={test_id}',
        ]
    )
    node = MotionNode()
    node._timer.cancel()
    node.recorder.metadata.mode = 'SITL_CONTROL'
    node.recorder.metadata.config_version = instance.cfg['version']
    node.recorder.metadata_path.write_text(json.dumps(asdict(node.recorder.metadata), indent=2))
    try:
        executor = SITLMissionExecutor(node, instance, out, fault_hook=fault_hook)
        return executor.execute()
    finally:
        if hasattr(instance, 'paused_bridge'):
            pid, started = instance.paused_bridge
            proc = Path('/proc', str(pid), 'stat')
            if proc.exists() and proc.read_text().split()[21] == started:
                os.kill(pid, signal.SIGCONT)
        node.shutdown_and_summarize()
        node.destroy_node()
        rclpy.shutdown()
        lock.close()
