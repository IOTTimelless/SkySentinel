import io
import json
import math
import os
import threading
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from apps.ground_station.gateway.archive_store import ArchiveStore
from apps.ground_station.gateway.flight_log import (
    MAX_BYTES,
    FlightLogs,
    TelemetryRecorder,
    compare_series,
    csv_bytes,
)
from apps.ground_station.gateway.ulog_io import (
    ULOG_MAGIC,
    ULogWriter,
    read_ulog,
    write_telemetry_record,
)


def test_record_and_read_ulog_direct(tmp_path):
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    recorder = TelemetryRecorder(logs, 'run-1', 'zone_c_inspection', 'KINEMATIC')
    # Record multi-rate streams independently without resampling.
    for i in range(20):
        recorder.record(
            'imu',
            {'topic': '/drone/imu/data', 'frame_id': 'ros_imu_link', 'ros_time': i * 0.005, 'received_monotonic': 10.0 + i * 0.005},
            {'linear_acceleration': {'x': 0.0, 'y': 0.0, 'z': 9.81}, 'angular_velocity': {'x': 0.1, 'y': 0.0, 'z': 0.0}, 'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}},
            'mission-1',
        )
    recorder.record(
        'motion',
        {'topic': '/motion', 'frame_id': 'world', 'ros_time': 1.0, 'received_monotonic': 10.0},
        {'world_pose': {'x': 1.123456789, 'y': 2.0, 'z': 3.0}, 'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}, 'velocity': {'x': 0.5, 'y': 0.0, 'z': 0.0}, 'motion_state': 'EXECUTING'},
        'mission-1',
    )
    recorder.record(
        'motion',
        {'topic': '/motion', 'frame_id': 'world', 'ros_time': 2.0, 'received_monotonic': 11.0},
        {'world_pose': {'x': 2.987654321, 'y': 2.0, 'z': 3.0}, 'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}, 'velocity': {'x': 0.5, 'y': 0.0, 'z': 0.0}, 'motion_state': 'READY_HOVER'},
        'mission-1',
    )
    recorder.record(
        'odom',
        {'topic': '/Odometry', 'frame_id': 'camera_init', 'ros_time': 1.0, 'received_monotonic': 10.5},
        {'position': {'x': 1.0, 'y': 2.0, 'z': 3.0}, 'velocity': {'x': 0.25, 'y': 0.0, 'z': 0.0}, 'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}, 'speed': 0.25},
        'mission-1',
    )
    recorder.close()

    row, = logs.list()
    assert row['format'] == 'ULOG'
    assert row['filename'].endswith('.ulg')
    assert row['source'] == 'SKYSENTINEL_ULOG'
    assert row['run_id'] == 'run-1'
    assert row['mission_ids'] == ['mission-1']
    assert row['sha256'] and logs.verify(row['id'])

    # Raw file starts with exact PX4 ULog v1 magic header.
    raw_path = logs.raw(row['id'])
    assert raw_path.read_bytes()[:7] == ULOG_MAGIC

    # Verify independent sample counts preserved (no resampling/dropping).
    parsed = read_ulog(raw_path)
    ds_map = {ds.name: ds for ds in parsed.datasets}
    assert len(ds_map['ss_imu'].data['timestamp']) == 20
    assert len(ds_map['ss_motion'].data['timestamp']) == 2
    assert len(ds_map['ss_odom'].data['timestamp']) == 1
    assert 'vehicle_local_position' in ds_map
    assert 'vehicle_attitude' in ds_map
    assert 'sensor_combined' in ds_map
    assert 'actuator_motors' not in ds_map
    assert 'battery_status' not in ds_map
    assert parsed.info.get('ss_synthetic_px4_topics') == 1

    # Full double precision preserved in ss_motion.
    result = logs.series(row['id'], ['ss_motion[0].x', 'ss_odom[0].vx'], 0, 10, limit=0)
    pos, vel = result['channels']
    assert pos['points'] == [[0.0, 1.123456789], [1.0, 2.987654321]]
    assert pos['frame_id'] == 'world'
    assert pos['unit'] == 'm'
    assert vel['frame_id'] == 'body'
    assert vel['unit'] == 'm/s'
    assert not pos['downsampled']
    archive.close()


def test_jsonl_import_rejected_and_invalid_ulg_preserved(tmp_path):
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    with pytest.raises(ValueError, match=r'\.ulg'):
        logs.import_stream(io.BytesIO(b'{"source":"motion","time_s":1,"payload":{}}\n'), 'legacy.jsonl', 42)
    row = logs.import_stream(io.BytesIO(b'broken'), 'test.ulg', 6)
    assert row['status'] == 'FAILED'
    assert logs.raw(row['id']).read_bytes() == b'broken'
    assert logs.verify(row['id'])
    with pytest.raises(ValueError):
        logs.import_stream(io.BytesIO(b'bad'), '../outside.ulg', 3)
    archive.close()


def test_empty_truncated_and_size_limits(tmp_path):
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    for name, data in [('empty.ulg', b''), ('truncated.ulg', ULOG_MAGIC)]:
        row = logs.import_stream(io.BytesIO(data), name, len(data))
        assert row['status'] == 'FAILED'
        assert logs.verify(row['id'])
    with pytest.raises(ValueError, match='128 MiB'):
        logs.import_stream(io.BytesIO(b''), 'large.ulg', MAX_BYTES + 1)
    with pytest.raises(ValueError, match='truncated upload'):
        logs.import_stream(io.BytesIO(b'partial'), 'short.ulg', 100)
    archive.close()


def test_rmse_requires_compatible_frames_and_matches_time():
    channels = {
        'actual': ([0.0, 1.0, 2.0], [math.pi - 0.1, 1.0, 10.0], 'world', 'rad'),
        'reference': ([0.01, 1.02], [-math.pi + 0.1, 1.2], 'world', 'rad'),
        'other_frame': ([0.0], [1.0], 'body', 'rad'),
    }
    result = compare_series(channels, ['actual', 'reference'], 0, 3, 0.05)
    assert result['matched_samples'] == 2
    assert result['rmse'] == pytest.approx(0.2)
    assert result['max_time_offset_s'] == pytest.approx(0.02)
    with pytest.raises(ValueError, match='matching known frame'):
        compare_series(channels, ['actual', 'other_frame'], 0, 3, 0.05)


def test_csv_json_ulog_gateway_export_headers(tmp_path):
    from apps.ground_station.gateway import gateway

    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    recorder = TelemetryRecorder(logs, 'export-run-1', 'zone_c_inspection', 'KINEMATIC')
    recorder.record('motion', {'topic': '/motion', 'frame_id': 'world', 'ros_time': 1.0}, {'world_pose': {'x': 1.25}}, 'm-1')
    recorder.record('motion', {'topic': '/motion', 'frame_id': 'world', 'ros_time': 2.0}, {'world_pose': {'x': 2.5}}, 'm-1')
    recorder.close()
    row, = logs.list()

    result = logs.series(row['id'], ['ss_motion[0].x'], 0, 5, limit=0)
    csv_text = csv_bytes(result).decode('utf-8')
    lines = csv_text.strip().splitlines()
    assert lines[0] == 'channel,time_s,value,unit,frame_id,time_domain'
    assert lines[1].startswith('ss_motion[0].x,0.0,1.25,m,world,')

    prev_archive, prev_logs = gateway.archive, gateway.flight_logs
    gateway.archive, gateway.flight_logs = archive, logs
    server = ThreadingHTTPServer(('127.0.0.1', 0), gateway.Handler)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        base = f'http://127.0.0.1:{port}/api/flight-logs/{row["id"]}'
        with urllib.request.urlopen(f'{base}/raw', timeout=5) as resp:
            assert 'attachment;' in resp.headers.get('Content-Disposition', '')
            assert 'export-run-1.ulg' in resp.headers.get('Content-Disposition', '')
            assert resp.read() == logs.raw(row['id']).read_bytes()
        with urllib.request.urlopen(f'{base}/series?field=ss_motion%5B0%5D.x&limit=0&format=csv', timeout=5) as resp:
            assert 'attachment;' in resp.headers.get('Content-Disposition', '')
            assert 'export-run-1.csv' in resp.headers.get('Content-Disposition', '')
            assert 'text/csv' in resp.headers.get('Content-Type', '')
            assert resp.read().decode('utf-8') == csv_text
        with urllib.request.urlopen(f'{base}/series?field=ss_motion%5B0%5D.x&limit=0&format=json', timeout=5) as resp:
            assert 'attachment;' in resp.headers.get('Content-Disposition', '')
            assert 'export-run-1.json' in resp.headers.get('Content-Disposition', '')
            assert json.loads(resp.read().decode('utf-8'))['id'] == row['id']
        with urllib.request.urlopen(f'{base}/series?field=ss_motion%5B0%5D.x&format=ulg', timeout=5) as resp:
            assert 'attachment;' in resp.headers.get('Content-Disposition', '')
            assert 'export-run-1.ulg' in resp.headers.get('Content-Disposition', '')
            assert resp.read()[:7] == ULOG_MAGIC
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=5)
        gateway.archive, gateway.flight_logs = prev_archive, prev_logs
        archive.close()


def test_orphan_ulog_recovery_skips_active_and_handles_truncated_tail(tmp_path):
    archive = ArchiveStore(tmp_path)
    log_dir = tmp_path / 'flight_logs'
    log_dir.mkdir(exist_ok=True)

    # 1. Crashed writer orphan: dead PID lock + truncated trailing DATA message.
    orphan_path = log_dir / 'orphan01.ulg'
    orphan_lock = log_dir / 'orphan01.ulg.lock'
    writer = ULogWriter(orphan_path, info={'ss_source': 'SKYSENTINEL_ULOG', 'ss_run_id': 'orphan-run'})
    write_telemetry_record(writer, 'motion', 0, {'world_pose': {'x': 1.0, 'y': 0.0, 'z': 1.0}})
    write_telemetry_record(writer, 'motion', 1_000_000, {'world_pose': {'x': 2.0, 'y': 0.0, 'z': 1.0}})
    writer.close()
    # Append incomplete trailing message header+bytes to simulate mid-write crash.
    with orphan_path.open('ab') as f:
        f.write(b'\x10\x00D\x01\x02')
    orphan_lock.write_text('99999999', encoding='utf-8')

    # 2. Active writer: current PID lock must NOT be prematurely registered.
    active_path = log_dir / 'active01.ulg'
    active_lock = log_dir / 'active01.ulg.lock'
    w2 = ULogWriter(active_path, info={'ss_source': 'SKYSENTINEL_ULOG'})
    write_telemetry_record(w2, 'motion', 0, {'world_pose': {'x': 0.5, 'y': 0.0, 'z': 1.0}})
    w2.close()
    active_lock.write_text(str(os.getpid()), encoding='utf-8')

    logs = FlightLogs(archive)
    ids = {r['id']: r for r in logs.list()}
    assert 'orphan01' in ids
    assert ids['orphan01']['status'] == 'READY'
    assert ids['orphan01']['recovered'] is True
    assert ids['orphan01']['truncated'] is True
    assert not orphan_lock.exists()
    series = logs.series('orphan01', ['ss_motion[0].x'], 0, 5)
    assert series['channels'][0]['points'] == [[0.0, 1.0], [1.0, 2.0]]

    assert 'active01' not in ids
    assert active_lock.exists()
    active_lock.unlink(missing_ok=True)
    archive.close()


def test_live_mission_and_route_segmentation_without_sim_stop(tmp_path):
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    notified = []
    recorder = TelemetryRecorder(
        logs, 'sess-live', 'aws_warehouse', 'KINEMATIC',
        on_segment_registered=lambda row: notified.append(row['id']),
    )

    # 1. Idle hover preamble (>= 3s) before any task starts -> should not pollute mission segment.
    for i in range(5):
        recorder.record(
            'motion',
            {'received_monotonic': 100.0 + i * 1.0, 'ros_time': float(i)},
            {'world_pose': {'x': 0.0, 'y': 0.0, 'z': 2.0}, 'motion_state': 'READY_HOVER'},
        )

    # 2. Start an inspection mission -> immediately opens dedicated mission segment.
    mid = 'gcs2_test_mission_01'
    archive.upsert_mission(mid, status='RUNNING', source_mode='KINEMATIC', metadata={'target_ids': ['PT1', 'PT2']})
    recorder.begin_activity(
        'inspection', mid, '自动巡检 · PT1, PT2',
        mission_id=mid, summary='巡检任务启动 · PT1, PT2',
    )
    # Periodic identical mission_state heartbeats should collapse into 1 event while keeping all numeric samples.
    for i in range(6):
        t = 110.0 + i * 0.5
        recorder.record(
            'motion',
            {'received_monotonic': t, 'ros_time': 10.0 + i * 0.5},
            {'world_pose': {'x': float(i), 'y': 1.0, 'z': 2.0}, 'motion_state': 'EXECUTING_PATH'},
            mid,
        )
        recorder.record(
            'mission_state',
            {'received_monotonic': t, 'ros_time': 10.0 + i * 0.5},
            {'mission_id': mid, 'state': 'INSPECTING', 'active': True, 'outcomes': {'PT1': {'state': 'PENDING'}}},
            mid,
        )
    recorder.record(
        'mission_state',
        {'received_monotonic': 113.5, 'ros_time': 13.5},
        {'mission_id': mid, 'state': 'COMPLETED', 'active': False, 'returned_home': True, 'outcomes': {'PT1': {'state': 'ARRIVED'}, 'PT2': {'state': 'ARRIVED'}}},
        mid,
    )
    archive.finish_mission(mid, 'COMPLETED', ros_time=13.5)
    recorder.end_activity(mid, status='COMPLETED', mission_id=mid, summary='巡检任务结束 · COMPLETED')
    assert recorder.flush_segments()

    # Without stopping simulation (recorder.close() NOT called yet!), the mission log is already READY in SQLite!
    listed = logs.list()
    assert len(listed) == 1
    m_row = listed[0]
    assert m_row['status'] == 'READY'
    assert m_row['mission_ids'] == [mid]
    assert m_row['missions_detail'][0]['target_ids'] == ['PT1', 'PT2']
    assert m_row['missions_detail'][0]['status'] == 'COMPLETED'
    assert m_row['started_utc'] and m_row['ended_utc']
    assert '自动巡检' in m_row['display_title']
    assert len(notified) == 1

    series = logs.series(m_row['id'], ['ss_mission[0].active', 'ss_motion[0].x'], 0, 20, limit=0)
    # All 7 ss_mission numeric samples preserved without dropping, while duplicate event logs collapsed!
    assert series['channels'][0]['samples'] == 7
    assert series['channels'][1]['samples'] == 6
    summaries = [e['summary'] for e in series['events']]
    assert any('巡检任务启动' in s for s in summaries)
    assert any('巡检任务结束' in s for s in summaries)
    assert len(series['events']) <= 6

    # 3. Trailing static hover + residual terminal mission_state broadcasts after mission completion
    # must NOT pollute the idle segment or create an empty duplicate log on close().
    recorder.record(
        'mission_state',
        {'received_monotonic': 118.0, 'ros_time': 18.0},
        {'mission_id': mid, 'state': 'COMPLETED', 'active': False},
        mid,
    )
    recorder.record(
        'motion',
        {'received_monotonic': 120.0, 'ros_time': 20.0},
        {'world_pose': {'x': 5.0, 'y': 1.0, 'z': 2.0}, 'motion_state': 'READY_HOVER'},
    )
    recorder.close()
    assert len(logs.list()) == 1
    archive.close()


def test_topic_filter_health_stats_and_bounded_close(tmp_path):
    from apps.ground_station.gateway.flight_log import extract_with_meta

    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    recorder = TelemetryRecorder(logs, 'health-run', 'zone_c_inspection', 'KINEMATIC')
    for i in range(5):
        recorder.record(
            'imu',
            {'received_monotonic': 1.0 + i * 0.01, 'ros_time': i * 0.01},
            {'linear_acceleration': {'x': 0.0, 'y': 0.0, 'z': 9.81}},
        )
    recorder.record(
        'motion',
        {'received_monotonic': 1.05, 'ros_time': 0.05},
        {'world_pose': {'x': 3.5, 'y': 1.0, 'z': 2.0}, 'motion_state': 'READY_HOVER'},
    )
    stats = recorder.health_stats()
    assert stats['alive'] is True
    assert stats['queue_maxsize'] == 8192
    assert stats['enqueued_samples'] == 6
    assert stats['drop_rate'] == 0.0
    assert stats['disk_free_bytes'] is not None and stats['disk_free_bytes'] > 0
    recorder.close(timeout=3.0)

    row = logs.list()[0]
    channels, _, _, _, _, _ = extract_with_meta(logs.raw(row['id']), topic_filter={'ss_motion'})
    assert any(k.startswith('ss_motion[0].') for k in channels)
    assert not any(k.startswith('ss_imu[0].') for k in channels)

    series = logs.series(row['id'], ['ss_motion[0].x'], 0, 5, limit=0)
    assert series['channels'][0]['points'] == [[0.05, 3.5]]
    archive.close()
