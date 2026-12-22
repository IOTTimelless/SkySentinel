"""Comprehensive M5 unit tests covering scheduling, lifecycle, all 8 failure modes, recovery, and reports."""
import json
from pathlib import Path

from sky_sentinel_mission.application.inspection_executor import (
    DeviceInspectionExecutor,
    InspectionMissionEngine,
)
from sky_sentinel_mission.core.inspection_models import (
    DeviceLifecycleState,
    InspectionTargetSpec,
    PerceptionSnapshot,
)
from sky_sentinel_mission.core.inspection_scheduler import InspectionScheduler
from sky_sentinel_mission.core.observation_planner import ObservationPlanner


def _make_targets():
    return [
        InspectionTargetSpec('T1', 'valve', (12.0, 23.0, 1.35), (14.9, 22.22, 2.1, 2.88), priority=2, retry_limit=2),
        InspectionTargetSpec('T3', 'gauge', (9.8, 6.5, 1.6), (13.05, 6.5, 2.4, 3.14), priority=1, retry_limit=2),
        InspectionTargetSpec('T4', 'gauge', (15.2, 7.5, 1.8), (15.2, 4.0, 2.6, 1.57), priority=1, retry_limit=2),
        InspectionTargetSpec('T5', 'cabinet', (25.5, 6.5, 1.5), (29.25, 6.5, 2.9, 3.14), priority=3, retry_limit=2),
        InspectionTargetSpec('T6', 'cabinet', (32.5, 7.5, 1.5), (29.67, 10.33, 2.9, -0.785), priority=3, retry_limit=1),
    ]


def test_scheduler_priority_dedup_pause_and_cancel_target(tmp_path: Path):
    targets = _make_targets() + [_make_targets()[0]]  # duplicate T1
    sched = InspectionScheduler('m5_sched', targets, start_xy=(4.0, 14.0), checkpoint_path=tmp_path / 'cp.json')
    # Priority 1 (T3, T4) must come before Priority 2 (T1), before Priority 3 (T5, T6)
    first = sched.next_target()
    assert first is not None and first.device_id == 'T3'
    sched.pause()
    assert sched.next_target() is None
    sched.resume()
    assert sched.next_target().device_id == 'T3'
    assert sched.cancel_target('T5', reason='operator_skip')
    assert len([t for t in sched.remaining_targets() if t.device_id == 'T1']) == 1
    assert all(t.device_id != 'T5' for t in sched.remaining_targets())


def test_all_eight_failure_and_recovery_scenarios(tmp_path: Path):
    targets = [
        InspectionTargetSpec('T_NORM', 'valve', (12.0, 23.0, 1.35), (14.9, 22.22, 2.1, 2.88), priority=1, retry_limit=2),
        InspectionTargetSpec('T_ANOM', 'gauge', (15.2, 7.5, 1.8), (15.2, 4.0, 2.6, 1.57), priority=1, retry_limit=2),
        InspectionTargetSpec('T_NAV_FAIL', 'valve', (15.5, 23.5, 1.75), (15.5, 20.0, 2.6, 1.57), priority=2, retry_limit=2),
        InspectionTargetSpec('T_CAP_FAIL', 'cabinet', (25.5, 6.5, 1.5), (29.25, 6.5, 2.9, 3.14), priority=2, retry_limit=1),
        InspectionTargetSpec('T_LOW_Q_RETRY', 'gauge', (9.8, 6.5, 1.6), (13.05, 6.5, 2.4, 3.14), priority=3, retry_limit=2),
        InspectionTargetSpec('T_UNKNOWN', 'unknown', (32.5, 7.5, 1.5), (29.67, 10.33, 2.9, -0.785), priority=4, retry_limit=1),
    ]
    attempts = {}

    def nav_fn(target, _pose):
        if target.device_id == 'T_NAV_FAIL':
            return False, 'corridor_blocked'
        return True, 'ok'

    def align_fn(_target, _pose):
        return True, 'aligned'

    def perc_fn(insp_id, target, _pose):
        n = attempts.get(target.device_id, 0)
        attempts[target.device_id] = n + 1
        if target.device_id == 'T_NORM':
            return PerceptionSnapshot(True, insp_id, 'valve', 'DETECTED', 'NORMAL', 'NONE', 'NORMAL', 0.94,
                                      quality_acceptable=True, image_path='/tmp/norm.jpg', annotated_image_path='/tmp/norm_ann.jpg')
        if target.device_id == 'T_ANOM':
            return PerceptionSnapshot(True, insp_id, 'gauge', 'DETECTED', 'ABNORMAL', 'GAUGE_OVERPRESSURE', 'ANOMALY_SUSPECTED', 0.96,
                                      estimated_reading=8.52, quality_acceptable=True, image_path='/tmp/anom.jpg', annotated_image_path='/tmp/anom_ann.jpg')
        if target.device_id == 'T_CAP_FAIL':
            return PerceptionSnapshot(False, insp_id, diagnostic_message='camera_timeout')
        if target.device_id == 'T_LOW_Q_RETRY':
            if n == 0:
                return PerceptionSnapshot(True, insp_id, 'unknown', 'IMAGE_QUALITY_LOW', 'UNKNOWN', 'UNKNOWN', 'IMAGE_QUALITY_LOW', 0.0,
                                          quality_acceptable=False, quality_reason='blurry')
            return PerceptionSnapshot(True, insp_id, 'gauge', 'DETECTED', 'NORMAL', 'NONE', 'NORMAL', 0.92,
                                      estimated_reading=3.33, quality_acceptable=True, image_path='/tmp/retry.jpg', annotated_image_path='/tmp/retry_ann.jpg')
        return PerceptionSnapshot(True, insp_id, 'unknown', 'NOT_DETECTED', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN', 0.0,
                                  quality_acceptable=True, diagnostic_message='no_device_found')

    sched = InspectionScheduler('m5_matrix', targets, checkpoint_path=tmp_path / 'cp.json')
    executor = DeviceInspectionExecutor(ObservationPlanner(), nav_fn, align_fn, perc_fn)
    engine = InspectionMissionEngine(sched, executor, lambda _h: (True, 'home_ok'), report_dir=tmp_path / 'reports')
    report, paths = engine.run(resume_checkpoint=False)

    assert report.mission_state == 'COMPLETED'
    assert report.returned_home is True
    assert report.total_devices == 6
    assert report.completed_devices == 3  # T_NORM, T_ANOM, T_LOW_Q_RETRY
    assert report.abnormal_devices == 1   # T_ANOM
    assert report.failed_devices == 3     # T_NAV_FAIL, T_CAP_FAIL, T_UNKNOWN
    assert report.total_devices == report.completed_devices + report.failed_devices + report.skipped_devices

    by_id = {r.device_id: r for r in report.records}
    assert by_id['T_NORM'].lifecycle_state == DeviceLifecycleState.COMPLETED
    assert by_id['T_ANOM'].lifecycle_state == DeviceLifecycleState.ANOMALY_DETECTED
    assert by_id['T_NAV_FAIL'].lifecycle_state == DeviceLifecycleState.NAVIGATION_FAILED
    assert by_id['T_CAP_FAIL'].lifecycle_state == DeviceLifecycleState.CAPTURE_FAILED
    assert by_id['T_CAP_FAIL'].retry_count == 1
    assert by_id['T_LOW_Q_RETRY'].lifecycle_state == DeviceLifecycleState.COMPLETED
    assert by_id['T_LOW_Q_RETRY'].retry_count == 1
    assert 'RETRYING' in by_id['T_LOW_Q_RETRY'].state_history
    assert by_id['T_UNKNOWN'].lifecycle_state == DeviceLifecycleState.PERCEPTION_FAILED
    assert by_id['T_UNKNOWN'].device_state == 'UNKNOWN'
    assert by_id['T_UNKNOWN'].retry_count == 1

    # Verify JSON, Markdown, HTML reports
    assert paths is not None
    json_path, md_path, html_path = paths
    assert json_path.is_file() and md_path.is_file() and html_path.is_file()
    parsed = json.loads(json_path.read_text(encoding='utf-8'))
    assert parsed['total_devices'] == 6 and parsed['abnormal_devices'] == 1


def test_mission_cancel_and_checkpoint_resume(tmp_path: Path):
    targets = _make_targets()[:3]
    cp = tmp_path / 'resume_cp.json'
    sched1 = InspectionScheduler('m5_resume', targets, checkpoint_path=cp)
    calls = []

    def ok_nav(t, _p):
        return True, 'ok'

    def ok_align(t, _p):
        return True, 'ok'

    def cancel_after_first(insp_id, t, _p):
        calls.append(t.device_id)
        if len(calls) == 1:
            sched1.cancel()
        return PerceptionSnapshot(True, insp_id, t.device_type, 'DETECTED', 'NORMAL', 'NONE', 'NORMAL', 0.9, quality_acceptable=True)

    exec1 = DeviceInspectionExecutor(ObservationPlanner(), ok_nav, ok_align, cancel_after_first, is_cancelled_fn=lambda: sched1.cancelled)
    eng1 = InspectionMissionEngine(sched1, exec1, lambda _h: (True, 'home'))
    rep1, _ = eng1.run(resume_checkpoint=False)
    assert rep1.mission_state == 'ABORTED'
    assert rep1.returned_home is False
    assert rep1.completed_devices == 1

    # Resume from checkpoint in a fresh scheduler/engine instance: first device must NOT be re-executed
    calls_resumed = []
    sched2 = InspectionScheduler('m5_resume', targets, checkpoint_path=cp)

    def resume_perc(insp_id, t, _p):
        calls_resumed.append(t.device_id)
        return PerceptionSnapshot(True, insp_id, t.device_type, 'DETECTED', 'NORMAL', 'NONE', 'NORMAL', 0.91, quality_acceptable=True)

    exec2 = DeviceInspectionExecutor(ObservationPlanner(), ok_nav, ok_align, resume_perc)
    eng2 = InspectionMissionEngine(sched2, exec2, lambda _h: (True, 'home'))
    rep2, _ = eng2.run(resume_checkpoint=True)
    assert rep2.mission_state == 'COMPLETED'
    assert rep2.returned_home is True
    assert rep2.completed_devices == 3
    assert len(calls_resumed) == 2
    assert calls[0] not in calls_resumed


def test_engine_pause_waits_and_resumes_without_early_return_home():
    import threading
    import time as _time

    targets = _make_targets()[:2]
    sched = InspectionScheduler('m5_pause_resume', targets)
    visited = []
    home_calls = []

    def ok_nav(t, _p):
        return True, 'ok'

    def ok_align(t, _p):
        return True, 'ok'

    def pause_after_first(insp_id, t, _p):
        visited.append(t.device_id)
        if len(visited) == 1:
            sched.pause()

            def _resume_later():
                _time.sleep(0.15)
                sched.resume()

            threading.Thread(target=_resume_later, daemon=True).start()
        return PerceptionSnapshot(True, insp_id, t.device_type, 'DETECTED', 'NORMAL', 'NONE', 'NORMAL', 0.9, quality_acceptable=True)

    def return_home(_h):
        home_calls.append(len(visited))
        return True, 'home'

    exec_ = DeviceInspectionExecutor(ObservationPlanner(), ok_nav, ok_align, pause_after_first)
    eng = InspectionMissionEngine(sched, exec_, return_home)
    rep, _ = eng.run(resume_checkpoint=False)
    assert rep.mission_state == 'COMPLETED'
    assert rep.completed_devices == 2
    assert len(visited) == 2
    # Must NOT return home early during pause; home is only called after both targets finish.
    assert home_calls == [2]


def test_navigation_only_records_arrival_without_inspection():
    def unexpected(*_args):
        raise AssertionError('device navigation must not call perception or alignment')

    target = _make_targets()[0]
    scheduler = InspectionScheduler('gcs_zone_c', [target])
    executor = DeviceInspectionExecutor(
        ObservationPlanner(), lambda *_: (True, 'arrived_verified'),
        unexpected, unexpected, navigation_only=True,
    )
    engine = InspectionMissionEngine(scheduler, executor, lambda _: (True, 'returned'))
    report, _ = engine.run(resume_checkpoint=False, strict_outcomes=True)
    assert report.mission_state == 'COMPLETED'
    assert report.returned_home
    assert report.records[0].lifecycle_state == DeviceLifecycleState.ARRIVED
    assert report.records[0].detection_status == 'NOT_RUN'
    assert report.to_dict()['arrived_devices'] == 1
    assert report.completed_devices == 0
