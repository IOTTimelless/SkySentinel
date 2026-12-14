"""Exclusive A-zone SITL experiment. Source scripts/env.sh first."""
import fcntl
import os
from dataclasses import asdict
import json
import math
from pathlib import Path
import re
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleAttitude
from sky_sentinel_motion_test.motion_test_node import MotionTestNode, CONTROL_TOPICS_MONITORED
from sky_sentinel_motion_test.common import AdapterMode
from sky_sentinel_motion_test.motion_state_machine import MotionState, AbortPhase
from sky_sentinel_motion_test.safety_guard import SafetyGuard
from m063_instance import BASE, ROOT, Instance, require


def participant(node, own):
    ids = set()
    for topic in CONTROL_TOPICS_MONITORED:
        pubs = node.get_publishers_info_by_topic(topic)
        subs = node.get_subscriptions_info_by_topic(topic)
        require(len(pubs) == int(own) and all(p.node_name == node.get_name() for p in pubs), 'control conflict '+topic)
        require(len(subs) == 1, 'ambiguous receiver '+topic)
        ids.add(bytes(subs[0].endpoint_gid[:12]))
    for suffix in ('vehicle_status','vehicle_local_position','timesync_status','vehicle_attitude'):
        pubs = node.get_publishers_info_by_topic('/fmu/out/'+suffix)
        require(len(pubs) == 1, 'ambiguous '+suffix)
        ids.add(bytes(pubs[0].endpoint_gid[:12]))
    require(len(ids)==1, 'mixed DDS participants')
    return ids.pop().hex()


def feedback_failures(inst,t):
    failures=[]
    age=t-int(inst.read('trajectory_setpoint').get('timestamp',0))*1e-6
    if not -.3 <= age <= .3:
        failures.append('stale_px4_target')
    if inst.read('estimator_status_flags').get('cs_ev_pos')!='True':
        failures.append('ev_inactive')
    return failures


def run(args):
    instance = Instance(args.px4_workdir)
    lock = (BASE/'m063.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('BLOCKED: another SITL controller holds the lease')
        return 4
    require(re.fullmatch(r'[a-zA-Z0-9_-]+',args.test_id), 'invalid test id')
    out = ROOT/'logs/m063'/args.test_id
    out.mkdir(parents=True,exist_ok=False)
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p',f'px4_workdir:={instance.cwd}',
                      '-p',f'telemetry_dir:={out}','-p',f'test_id:={args.test_id}'])
    node = MotionTestNode()
    node._timer.cancel()
    node.recorder.metadata.mode = 'SITL_CONTROL'
    node.recorder.metadata.config_version=instance.cfg['version']
    node.recorder.metadata_path.write_text(json.dumps(asdict(node.recorder.metadata),indent=2))
    try:
        return experiment(node,instance,out)
    finally:
        if hasattr(instance,'paused_bridge'):
            import signal
            pid,started=instance.paused_bridge
            proc=Path('/proc',str(pid),'stat')
            if proc.exists() and proc.read_text().split()[21]==started:
                os.kill(pid,signal.SIGCONT)
        node.shutdown_and_summarize()
        node.destroy_node()
        rclpy.shutdown()
        lock.close()


def experiment(n, inst, out):
    fsm, adapter, rec = n.fsm, n.adapter, n.recorder
    vs = adapter.state
    cfg = inst.cfg
    report = n.trajectory.validate(world_sdf_path=inst.run/'world.sdf',model_sdf_path=inst.run/'iris_mid360_runtime.sdf')
    require(report.valid and min(s['collision_sphere_clearance_lower_bound_m'] for s in report.geometry_audit['segments'].values()) >= cfg['min_nonfloor_clearance_m'], 'geometry')
    fsm.config.position_tolerance_m = cfg['arrival_xy_m']
    fsm.config.altitude_tolerance_m = cfg['arrival_z_m']
    fsm.config.settle_speed_mps = cfg['settle_speed_mps']
    require(cfg['land_handover_z']==.25,'unverified approach')
    fsm.config.sitl_land_handover_z=cfg['land_handover_z']
    attitude = {}
    def on_attitude(msg):
        q = list(map(float,msg.q))
        attitude.update(wall=time.monotonic(),q=q,tilt=2*math.asin(min(1,math.hypot(q[1],q[2]))))
    n.create_subscription(VehicleAttitude,'/fmu/out/vehicle_attitude',on_attitude,qos_profile_sensor_data)
    start = time.monotonic()
    while time.monotonic()-start < 6:
        rclpy.spin_once(n,timeout_sec=.05)
        n._poll_tf_and_control_graph(time.monotonic())
    gid = participant(n,False)
    require(vs.arming_state==1 and not vs.is_offboard and vs.pre_flight_checks_pass and not vs.failsafe,'PX4 not ready')
    require(n.trajectory.has_validated_origin and math.dist(n._latest_lio_world,(4,14,.075))<.08 and abs(vs.heading_ned-math.pi/2)<.15,'origin')
    require(n.health.evaluate(time.monotonic()).overall_healthy,'unhealthy')
    require(inst.read('vehicle_land_detected').get('landed')=='True','not landed')
    require(inst.read('estimator_aid_src_ev_pos').get('fused')=='True','not fused')
    inst.configure_hover()
    inst.evidence.update(gid=gid, geometry=report.geometry_audit,origin=n.trajectory.px4_local_enu_to_world_enu((0,0,0)))
    (out/'instance.json').write_text(json.dumps(inst.evidence,indent=2))
    guard = SafetyGuard(mode=AdapterMode.SITL_CONTROL,owner_node=n.get_name())
    adapter.attach_sitl(inst,guard)
    def authorize(action):
        if action == 'vehicle_command:LAND' and fsm.state == MotionState.ABORT:
            inst.check()
            return (participant(n,True)==gid and vs.is_armed and vs.xy_valid and vs.z_valid and
                    time.monotonic()-vs.wall_time_s<.5 and vs.nav_state in (2,14)), 'SITL handover only'
        return guard.authorize_action(action)
    adapter.set_authorization_check(authorize)
    n.mode = AdapterMode.SITL_CONTROL
    fsm.start_mission(n._latest_sim_s,time.monotonic())
    fsm.grant_operator_authorization()
    last_ack = int(inst.read('vehicle_command_ack').get('timestamp',0))
    next_tick = last_poll = last_viz = 0
    history = 0
    case = os.getenv('M063_SCENARIO','normal')
    require(case in ('normal','FI1','FI2','FI3','FI4','FI5','SP','LINK','EV_GUARD','SP_GUARD'),'unsupported case')
    injected = False
    while time.monotonic()-start < 160:
        rclpy.spin_once(n,timeout_sec=.01)
        now = time.monotonic()
        if now < next_tick:
            continue
        next_tick = now+.045
        t = n._latest_sim_s
        stamp = round(t*1e9)
        approaching = fsm.state==MotionState.LAND and not fsm._land_cmd_sent
        if case!='normal' and not injected and fsm.state==MotionState.HOVER and t-fsm.history[-1].sim_time_s>=2:
            from m063_fault import inject
            injected=True
            inject(case,n,inst,out)
            if case in ('LINK','FI4','FI1','FI2'):
                # Observe through local uORB even when the ROS participant disappears.
                # Never resume the trajectory or send a command to a reconnected peer.
                deadline=time.monotonic()+30
                with (out/'recovery.jsonl').open('x') as stream:
                    next_sample=0
                    while time.monotonic()<deadline:
                        rclpy.spin_once(n,timeout_sec=.02)
                        if time.monotonic()<next_sample:
                            continue
                        next_sample=time.monotonic()+.15
                        status=inst.read('vehicle_status')
                        land=inst.read('vehicle_land_detected')
                        print(json.dumps(dict(status=status,land=land,wall=time.monotonic())),file=stream,flush=True)
                        if status.get('arming_state')=='1' and land.get('landed')=='True':
                            print('uORB confirmed landed and disarmed',flush=True)
                            return 1
                        if case=='FI4' and n._latest_sim_s>t+.2:
                            break
                    else:
                        raise RuntimeError('recovery unconfirmed')
            continue
        require(participant(n,True)==gid,'DDS participant changed')
        n._poll_tf_and_control_graph(now)
        health = n.health.evaluate(now)
        failures = list(health.active_failures)
        if now-last_poll>.2:
            last_poll=now
            land=inst.read('vehicle_land_detected')
            require(abs(int(land['timestamp'])*1e-6-t)<2,'stale land')
            for key in ('landed','at_rest','ground_contact','maybe_landed'):
                setattr(vs,key,land[key]=='True')
            if approaching or fsm.state in (MotionState.TAKEOFF,MotionState.HOVER,MotionState.TRANSLATE,MotionState.RETURN):
                failures.extend(feedback_failures(inst,t))
            ev=inst.read('estimator_aid_src_ev_pos')
            rec.record_event(stamp,now,'uorb',json.dumps([land,ev,attitude]))
        if ev.get('fused')!='True' or abs(int(ev.get('time_last_fuse',0))*1e-6-t)>.75:
            failures.append('ev_lost')
        if now-attitude.get('wall',0)>1 or attitude['tilt']>cfg['tilt_max_rad']:
            failures.append('attitude')
        pending=adapter.get_pending_command()
        if pending:
            ack=inst.read('vehicle_command_ack')
            ts=int(ack.get('timestamp',0))
            if ts>last_ack and int(ack['command'])==pending.command_id and ts*1e-6>=pending.sent_time_s-.1:
                last_ack=ts
                rec.record_event(stamp,now,'ack',json.dumps(ack))
                print('ACK',ack,flush=True)
                adapter.on_command_ack(pending.command_id,int(ack['result']),t)
        if fsm.state in (MotionState.OFFBOARD_PRESTREAM,MotionState.ARM) and not vs.is_armed and not vs.pre_flight_checks_pass:
            failures.append('preflight')
        if (approaching or fsm.state in (MotionState.HOVER,MotionState.TRANSLATE,MotionState.RETURN,MotionState.TAKEOFF)) and fsm.current_target_world_enu:
            if math.dist(n._latest_lio_world,fsm.current_target_world_enu)>cfg['tracking_max_m']:
                failures.append('tracking')
        verdict=guard.evaluate(preflight=n.preflight_verdict,health=health,trajectory_report=report,operator_authorized=True,
            coordinate_origin_calibrated=n.trajectory.has_validated_origin,current_pos_world_enu=n._latest_lio_world,
            bounds=n.trajectory.bounds,sitl_instance=inst)
        fsm.tick(t,now,precheck_ok=verdict.allow_control,guard_allowed=verdict.allow_control,
                 guard_reasons=tuple(verdict.blocking_reasons),health_failures=tuple(failures))
        for item in fsm.history[history:]:
            print(item,flush=True)
            rec.record_fsm_state(stamp,now,item.to_state,item.abort_phase,item.reason)
        history=len(fsm.history)
        if fsm.current_target_world_enu and not fsm._land_cmd_sent and fsm.state not in (MotionState.DISARM,MotionState.ABORT,MotionState.COMPLETE):
            rec.record_target_and_setpoint(stamp,now,fsm.current_target_world_enu)
        if now-last_viz>.5:
            last_viz=now
            rec.record_health(stamp,now,health.overall_healthy,failures)
            msg=n.get_clock().now().to_msg()
            n.visualizer.publish_target_trajectory(n.trajectory.dense_world_path(),msg)
            n.visualizer.publish_markers(stamp=msg,bounds=n.trajectory.bounds,current_target_world_enu=fsm.current_target_world_enu,
                fsm_state=fsm.state.value,abort_phase=fsm.abort_phase.value,mode=n.mode.value)
            n.visualizer.publish_diagnostics(msg,health,fsm.state.value,verdict.allow_control)
        if fsm.state==MotionState.COMPLETE or fsm.abort_phase==AbortPhase.SAFE_EXIT_COMPLETE:
            return 0 if fsm.state==MotionState.COMPLETE else 1
    raise RuntimeError('wall timeout')
