"""L1 unit tests for GatewayContext, error envelope, and watchdog evaluator (P2 & P4)."""
from __future__ import annotations

from apps.ground_station.gateway.context import GatewayContext, error_envelope
from apps.ground_station.gateway.diagnostics_service import evaluate_watchdog


def test_gateway_context_reset_and_error_envelope():
    ctx = GatewayContext(mode='KINEMATIC', role='bridge', session_id='s-1')
    ctx.state['motion'] = {'motion_state': 'READY_HOVER'}
    ctx.camera_frame = b'abc'
    ctx.reset_live('s-2')
    assert ctx.session_id == 's-2'
    assert ctx.state['motion'] is None
    assert ctx.camera_frame is None
    assert ctx.state['gateway']['session_id'] == 's-2'

    err = error_envelope('SERVICE_UNAVAILABLE', 'mission service offline', accepted=False)
    assert err == {
        'error': 'mission service offline',
        'error_code': 'SERVICE_UNAVAILABLE',
        'accepted': False,
    }


def test_watchdog_fail_closed_states_and_recorder_alerts():
    now = 100.0
    # All offline -> OFFLINE, motion not permitted
    res_off = evaluate_watchdog({}, now_monotonic=now)
    assert res_off['overall_state'] == 'OFFLINE'
    assert res_off['motion_permitted'] is False

    # All healthy -> HEALTHY, motion permitted
    fresh = {k: {'received_monotonic': now - 0.2} for k in ('clock', 'motion', 'odom', 'imu', 'pointcloud', 'camera')}
    res_ok = evaluate_watchdog(fresh, now_monotonic=now, flight_recorder_stats={'drop_rate': 0.0, 'low_disk_warning': False})
    assert res_ok['overall_state'] == 'HEALTHY'
    assert res_ok['motion_permitted'] is True

    # Optional sensor stale + low disk -> DEGRADED, motion still permitted
    degraded = dict(fresh)
    degraded['camera'] = {'received_monotonic': now - 5.0}
    res_deg = evaluate_watchdog(degraded, now_monotonic=now, flight_recorder_stats={'low_disk_warning': True, 'drop_rate': 0.02})
    assert res_deg['overall_state'] == 'DEGRADED'
    assert res_deg['motion_permitted'] is True
    assert 'flight_recorder_low_disk' in res_deg['alerts']

    # Critical sensor stale -> DEGRADED, motion NOT permitted (fail-closed)
    crit = dict(fresh)
    crit['imu'] = {'received_monotonic': now - 4.0}
    res_crit = evaluate_watchdog(crit, now_monotonic=now)
    assert res_crit['overall_state'] == 'DEGRADED'
    assert res_crit['motion_permitted'] is False
    assert 'imu' in res_crit['critical_faults']
