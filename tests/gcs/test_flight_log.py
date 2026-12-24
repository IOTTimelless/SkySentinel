import io

import pytest

from apps.ground_station.gateway.archive_store import ArchiveStore
from apps.ground_station.gateway.flight_log import MAX_BYTES, FlightLogs, TelemetryRecorder


def test_import_and_record(tmp_path):
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    recorder = TelemetryRecorder(logs, 'run-1', 'zone_c_inspection', 'KINEMATIC')
    recorder.record('motion', {'topic': '/motion', 'frame_id': 'world', 'ros_time': 2.0}, {'world_pose': {'x': 1.0, 'y': 2.0, 'z': 3.0}}, 'mission-1')
    recorder.record('motion', {'topic': '/motion', 'frame_id': 'world', 'ros_time': 3.0}, {'world_pose': {'x': 2.0, 'y': 2.0, 'z': 3.0}}, 'mission-1')
    recorder.close()
    row, = logs.list()
    assert row['run_id'] == 'run-1'
    assert row['mission_ids'] == ['mission-1']
    assert row['sha256'] and logs.verify(row['id'])
    result = logs.series(row['id'], ['motion.world_pose.x'], 0, 10)
    assert result['channels'][0]['points'] == [[0.0, 1.0], [1.0, 2.0]]
    assert result['channels'][0]['frame_id'] == 'world'
    assert logs.raw(row['id']).is_file()
    archive.close()


def test_invalid_log_preserved(tmp_path):
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    row = logs.import_stream(io.BytesIO(b'broken'), 'test.ulg', 6)
    assert row['status'] == 'FAILED'
    assert logs.raw(row['id']).read_bytes() == b'broken'
    assert logs.verify(row['id'])
    with pytest.raises(ValueError):
        logs.import_stream(io.BytesIO(b'bad'), '../outside.ulg', 3)
    archive.close()


def test_empty_truncated_and_missing_fields(tmp_path):
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    for name, data in [('empty.jsonl', b''), ('truncated.ulg', bytes.fromhex('554c6f67011235')),
                       ('missing.jsonl', b'{"source":"motion","time_s":1,"payload":{}}\n')]:
        row = logs.import_stream(io.BytesIO(data), name, len(data))
        assert row['status'] == 'FAILED'
        assert logs.verify(row['id'])
    with pytest.raises(ValueError, match='128 MiB'):
        logs.import_stream(io.BytesIO(b''), 'large.ulg', MAX_BYTES + 1)
    with pytest.raises(ValueError, match='truncated upload'):
        logs.import_stream(io.BytesIO(b'partial'), 'short.ulg', 100)
    archive.close()


def test_odom_velocity_frame_and_time_range(tmp_path):
    import json
    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    rows = [dict(source='odom', time_s=i, frame_id='camera_init',
                 payload={'position': {'x': i}, 'velocity': {'x': i*2}, 'child_frame_id': 'body'})
            for i in range(5)]
    data = ('\n'.join(map(json.dumps, rows))+'\n').encode()
    row = logs.import_stream(io.BytesIO(data), 'odom.jsonl', len(data))
    result = logs.series(row['id'], ['odom.position.x', 'odom.velocity.x'], 1, 4, 2)
    pos, vel = result['channels']
    assert pos['frame_id'] == 'camera_init' and vel['frame_id'] == 'body'
    assert pos['samples'] == 4 and pos['downsampled']
    assert vel['statistics']['mean'] == 5
    with pytest.raises(ValueError, match='unknown field'):
        logs.series(row['id'], ['absent'])
    archive.close()


def test_rmse_requires_compatible_frames_and_matches_time():
    import math
    from apps.ground_station.gateway.flight_log import compare_series

    channels = {
        'actual': ([0., 1., 2.], [math.pi - 0.1, 1., 10.], 'world', 'rad'),
        'reference': ([0.01, 1.02], [-math.pi + 0.1, 1.2], 'world', 'rad'),
        'other_frame': ([0.], [1.], 'body', 'rad'),
    }
    result = compare_series(channels, ['actual', 'reference'], 0, 3, 0.05)
    assert result['matched_samples'] == 2
    assert result['rmse'] == pytest.approx(0.2)
    assert result['max_time_offset_s'] == pytest.approx(0.02)
    with pytest.raises(ValueError, match='matching known frame'):
        compare_series(channels, ['actual', 'other_frame'], 0, 3, 0.05)


def test_csv_and_gateway_export_headers(tmp_path):
    from http.server import ThreadingHTTPServer
    import json
    import threading
    import urllib.request

    from apps.ground_station.gateway import gateway
    from apps.ground_station.gateway.flight_log import csv_bytes

    archive = ArchiveStore(tmp_path)
    logs = FlightLogs(archive)
    recorder = TelemetryRecorder(logs, 'export-run-1', 'zone_c_inspection', 'KINEMATIC')
    recorder.record('motion', {'topic': '/motion', 'frame_id': 'world', 'ros_time': 1.0}, {'world_pose': {'x': 1.25}}, 'm-1')
    recorder.record('motion', {'topic': '/motion', 'frame_id': 'world', 'ros_time': 2.0}, {'world_pose': {'x': 2.5}}, 'm-1')
    recorder.close()
    row, = logs.list()

    result = logs.series(row['id'], ['motion.world_pose.x'], 0, 5)
    csv_text = csv_bytes(result).decode('utf-8')
    lines = csv_text.strip().splitlines()
    assert lines[0] == 'channel,time_s,value,unit,frame_id,time_domain'
    assert lines[1].startswith('motion.world_pose.x,0.0,1.25,m,world,')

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
            assert 'export-run-1.jsonl' in resp.headers.get('Content-Disposition', '')
            assert resp.read() == logs.raw(row['id']).read_bytes()
        with urllib.request.urlopen(f'{base}/series?field=motion.world_pose.x&format=csv', timeout=5) as resp:
            assert 'attachment;' in resp.headers.get('Content-Disposition', '')
            assert 'export-run-1.csv' in resp.headers.get('Content-Disposition', '')
            assert 'text/csv' in resp.headers.get('Content-Type', '')
            assert resp.read().decode('utf-8') == csv_text
        with urllib.request.urlopen(f'{base}/series?field=motion.world_pose.x&format=json', timeout=5) as resp:
            assert 'attachment;' in resp.headers.get('Content-Disposition', '')
            assert 'export-run-1.json' in resp.headers.get('Content-Disposition', '')
            assert json.loads(resp.read().decode('utf-8'))['id'] == row['id']
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=5)
        gateway.archive, gateway.flight_logs = prev_archive, prev_logs
        archive.close()


def test_orphan_recovery_skips_active_and_handles_truncated_tail(tmp_path):
    import json
    import os

    archive = ArchiveStore(tmp_path)
    log_dir = tmp_path / 'flight_logs'
    log_dir.mkdir(exist_ok=True)

    # 1. Crashed writer orphan: dead PID lock + truncated JSONL tail line.
    orphan_path = log_dir / 'orphan01.jsonl'
    orphan_lock = log_dir / 'orphan01.jsonl.lock'
    orphan_path.write_text(
        json.dumps({'source': 'motion', 'time_s': 10.0, 'frame_id': 'world', 'payload': {'world_pose': {'x': 1.0}}}) + '\n'
        + json.dumps({'source': 'motion', 'time_s': 11.0, 'frame_id': 'world', 'payload': {'world_pose': {'x': 2.0}}}) + '\n'
        + '{"source":"motion","time_s":12.0,"payl',
        encoding='utf-8',
    )
    orphan_lock.write_text('99999999', encoding='utf-8')

    # 2. Active writer: current PID lock must NOT be prematurely registered.
    active_path = log_dir / 'active01.jsonl'
    active_lock = log_dir / 'active01.jsonl.lock'
    active_path.write_text(
        json.dumps({'source': 'motion', 'time_s': 1.0, 'frame_id': 'world', 'payload': {'world_pose': {'x': 0.5}}}) + '\n',
        encoding='utf-8',
    )
    active_lock.write_text(str(os.getpid()), encoding='utf-8')

    logs = FlightLogs(archive)
    ids = {r['id']: r for r in logs.list()}
    assert 'orphan01' in ids
    assert ids['orphan01']['status'] == 'READY'
    assert ids['orphan01']['recovered'] is True
    assert not orphan_lock.exists()
    series = logs.series('orphan01', ['motion.world_pose.x'], 0, 5)
    assert series['channels'][0]['points'] == [[0.0, 1.0], [1.0, 2.0]]

    assert 'active01' not in ids
    assert active_lock.exists()
    active_lock.unlink(missing_ok=True)
    archive.close()
