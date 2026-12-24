"""Read-only flight log analysis and archive integration."""
from __future__ import annotations

import argparse
from array import array
from bisect import bisect_left
import csv
import hashlib
import io
import json
import math
import os
import queue
import threading
import uuid
from pathlib import Path

MAX_BYTES = 128 * 1024 * 1024
TOPICS = ['vehicle_attitude', 'vehicle_angular_velocity', 'vehicle_local_position',
          'vehicle_global_position', 'vehicle_attitude_setpoint', 'vehicle_rates_setpoint',
          'trajectory_setpoint', 'vehicle_local_position_setpoint', 'actuator_motors',
          'actuator_outputs', 'sensor_combined', 'vehicle_imu', 'vehicle_air_data',
          'vehicle_magnetometer', 'vehicle_gps_position', 'distance_sensor',
          'vehicle_visual_odometry', 'estimator_status', 'estimator_status_flags',
          'vehicle_status', 'actuator_armed', 'battery_status', 'cpuload', 'event',
          'vehicle_odometry', 'vehicle_local_position_groundtruth']


def angles(q):
    x, y, z, w = q
    norm = math.sqrt(sum(v*v for v in q))
    if not math.isfinite(norm) or norm < 1e-9:
        return {}
    x, y, z, w = (v / norm for v in q)
    return {'roll': math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            'pitch': math.asin(max(-1., min(1., 2*(w*y-z*x)))),
            'yaw': math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))}


def flatten(payload, prefix):
    for key, value in payload.items():
        name = f'{prefix}.{key}'
        if isinstance(value, dict):
            yield from flatten(value, name)
        elif isinstance(value, list) and len(value) <= 16:
            for i, item in enumerate(value):
                if isinstance(item, (int, float)) and math.isfinite(item):
                    yield f'{name}[{i}]', float(item)
        elif isinstance(value, (int, float)) and math.isfinite(value):
            yield name, float(value)


def unit(field):
    tail = field.rsplit('.', 1)[-1]
    if tail.startswith('timestamp') or tail.endswith('_integral_dt'):
        return 'µs' if field.startswith('vehicle_') or field.startswith('sensor_combined') else None
    if field.startswith('vehicle_angular_velocity.xyz_derivative'):
        return 'rad/s²'
    if field.startswith('vehicle_rates_setpoint.') and tail in ('roll', 'pitch', 'yaw'):
        return 'rad/s'
    if 'angular_velocity' in field or 'gyro_rad' in field or tail in ('rollspeed', 'pitchspeed', 'yawspeed', 'yaw_sp_move_rate'):
        return 'rad/s'
    if 'linear_acceleration' in field or 'accelerometer_m_s2' in field:
        return 'm/s²'
    if field.startswith(('trajectory_setpoint.acceleration[', 'vehicle_local_position_setpoint.acceleration[')):
        return 'm/s²'
    if field.startswith('trajectory_setpoint.jerk['):
        return 'm/s³'
    if field.startswith('trajectory_setpoint.position['):
        return 'm'
    if field.startswith('trajectory_setpoint.velocity[') or '.velocity.' in field or tail in ('vx', 'vy', 'vz', 'speed', 'horizontal_speed'):
        return 'm/s'
    if tail in ('roll', 'pitch', 'yaw', 'derived_roll', 'derived_pitch', 'derived_yaw', 'roll_body', 'pitch_body', 'yaw_body'):
        return 'rad'
    if tail in ('x', 'y', 'z') and field.startswith(('motion.world_pose', 'odom.position', 'vehicle_local_position', 'trajectory_setpoint')):
        return 'm'
    if any(key in field for key in ('.xyz[', '.xyz_ned[', '.xyz_world_enu[', '.target_world_enu[', '.setpoint_ned[')):
        return 'm'
    if field.startswith('vehicle_global_position.'):
        if tail in ('lat', 'lon'):
            return 'deg'
        if tail in ('alt', 'alt_ellipsoid', 'terrain_alt', 'eph', 'epv', 'delta_alt'):
            return 'm'
    if field.startswith('actuator_motors.control[') or 'thrust_body[' in field or field.startswith('vehicle_local_position_setpoint.thrust['):
        return 'normalized'
    if tail in ('voltage_v', 'voltage_filtered_v'):
        return 'V'
    return None


def _pid_alive(pid):
    try:
        os.kill(int(pid), 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except (ValueError, TypeError, OSError):
        return False


def extract(path, *, allow_truncated_tail=False):
    if path.stat().st_size > MAX_BYTES:
        raise ValueError('log exceeds 128 MiB processing limit')
    channels, events = {}, []
    if path.suffix == '.ulg':
        from pyulog import ULog
        with path.open('rb') as stream:
            if stream.read(7) != bytes.fromhex('554c6f67011235'):
                raise ValueError('invalid ULog header')
        log = ULog(str(path), message_name_filter_list=TOPICS)
        if log.file_corruption or not log.data_list:
            raise ValueError('corrupt or empty ULog')
        start = log.start_timestamp / 1e6
        for ds in log.data_list:
            name = f'{ds.name}[{ds.multi_id}]'
            data = ds.data
            if 'timestamp' not in data:
                continue
            times = data['timestamp'] / 1e6 - start
            frame = ('PX4 local NED' if ds.name.startswith(('vehicle_local_position', 'trajectory_setpoint')) else
                     'PX4 body FRD to local NED' if ds.name.startswith('vehicle_attitude') else
                     'PX4 body FRD' if ds.name.startswith(('vehicle_angular_velocity', 'vehicle_rates_setpoint', 'sensor_combined')) else None)
            if ds.name == 'event':
                for i, timestamp in enumerate(times):
                    payload = {k: int(data[k][i]) for k in ('id', 'event_sequence', 'log_levels') if k in data}
                    events.append({'source': 'px4_event', 'time_s': float(timestamp), 'payload': payload})
            for field, values in data.items():
                if field != 'timestamp' and '_padding' not in field and values.dtype.kind in 'biuf':
                    field_frame = 'PX4 body FRD' if field.startswith('thrust_body[') else frame
                    if ds.name == 'vehicle_global_position':
                        field_frame = 'WGS84'
                    channels[name+'.'+field] = (times, values, field_frame, unit(ds.name+'.'+field))
            q = 'q_d' if ds.name == 'vehicle_attitude_setpoint' else 'q'
            if all(f'{q}[{i}]' in data for i in range(4)):
                rows = [angles((float(x),float(y),float(z),float(w))) for w,x,y,z in zip(*(data[f'{q}[{i}]'] for i in range(4)))]
                for field in ('roll', 'pitch', 'yaw'):
                    channels[name+'.derived_'+field] = (times, [r.get(field) for r in rows], frame, 'rad')
        return channels, events, start, 'px4_boot_seconds', log.last_timestamp / 1e6 - start
    start = None
    duration = 0.
    prior_events = {}
    domain = None
    with path.open(encoding='utf-8', errors='replace' if allow_truncated_tail else 'strict') as stream:
        while True:
            line = stream.readline()
            if not line:
                break
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                if allow_truncated_tail and not stream.readline():
                    break
                raise
            # Historical M0.6 Motion evaluation records use receipt-wall monotonic
            # time and retain the original simulation stamp and reference point.
            if 'stream' in row and 'wall_time_s' in row:
                row = dict(source=row['stream'], time_s=row['wall_time_s'],
                           frame_id=row['frame_id'], ros_time=row['sim_stamp_ns']/1e9,
                           payload=row['payload'])
                row_domain = 'm062_wall_monotonic_seconds'
            else:
                row_domain = 'monotonic_receipt_seconds'
            if domain is not None and domain != row_domain:
                raise ValueError('mixed time domains in telemetry log')
            domain = row_domain
            stamp = float(row['time_s'])
            if not math.isfinite(stamp):
                raise ValueError('invalid timestamp')
            if start is None:
                start = stamp
            t = stamp - start
            duration = max(duration, t)
            source = row['source']
            if source in ('mission', 'mission_state', 'map_handover', 'exploration', 'perception_result', 'system_event', 'event', 'fsm_state', 'health', 'px4_status', 'plan'):
                payload = row['payload']
                signature = tuple(payload.get(k) for k in ('state', 'status', 'termination_reason', 'current_target', 'mission_id', 'reason', 'active_failures', 'nav_state', 'arming_state', 'failsafe'))
                if source in ('perception_result', 'event', 'plan', 'system_event') or signature != prior_events.get(source):
                    events.append(dict(row, time_s=t))
                    prior_events[source] = signature
            for field, value in flatten(row['payload'], source):
                frame = (row['payload'].get('child_frame_id') if field.startswith('odom.velocity.') else row.get('frame_id')) or None
                if field.startswith(('px4_local_position.xyz_world_enu', 'target_setpoint.target_world_enu')):
                    frame = 'world_enu'
                elif field.startswith('target_setpoint.setpoint_ned'):
                    frame = 'px4_local_ned'
                if source in ('gt_pose', 'lio_world') and row['payload'].get('ref_point'):
                    frame = f"{frame}:{row['payload']['ref_point']}"
                name = field if field not in channels or channels[field][2] == frame else f'{field}@{frame}'
                if name not in channels:
                    channels[name] = (array('d'), array('d'), frame, unit(field))
                times, values, _, _ = channels[name]
                times.append(t)
                values.append(value)
    if start is None:
        raise ValueError('empty telemetry log')
    events.sort(key=lambda item: item['time_s'])
    return channels, events, start, domain, duration


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


class FlightLogs:
    def __init__(self, archive, *, auto_recover=True):
        self.archive = archive
        self.directory = archive.root / 'flight_logs'
        self.directory.mkdir(exist_ok=True)
        self.work = threading.BoundedSemaphore(1)
        if auto_recover:
            self.recover_orphans()

    def recover_orphans(self):
        """Register unindexed telemetry JSONL files left behind by crashed writers."""
        known = {row.get('filename') for row in self.archive.list_flight_logs()}
        recovered = []
        for path in sorted(self.directory.glob('*.jsonl')):
            if path.name in known:
                continue
            lock_path = path.with_suffix('.jsonl.lock')
            if lock_path.is_file():
                try:
                    pid = lock_path.read_text(encoding='utf-8').strip()
                except OSError:
                    continue
                if _pid_alive(pid):
                    continue
                lock_path.unlink(missing_ok=True)
            log_id = path.stem
            row = self.register(path, log_id, f'recovered-{path.name}', 'ROS_TELEMETRY',
                                recovered=True, allow_truncated_tail=True)
            recovered.append(row['id'])
        return recovered

    def list(self):
        return self.archive.list_flight_logs()

    def raw(self, log_id):
        row = self.archive.flight_log(log_id)
        path = self.directory / row['filename']
        if path.resolve().parent != self.directory.resolve():
            raise ValueError('invalid archive path')
        return path

    def verify(self, log_id):
        path = self.raw(log_id)
        row = self.archive.flight_log(log_id)
        return path.is_file() and path.stat().st_size == row['size_bytes'] and digest(path) == row['sha256']

    def import_stream(self, stream, name, size):
        if name != Path(name).name or Path(name).suffix.lower() not in ('.ulg', '.jsonl') or not 0 <= size <= MAX_BYTES:
            raise ValueError('expected .ulg or .jsonl file up to 128 MiB')
        if not self.work.acquire(blocking=False):
            raise ValueError('flight log processor busy')
        log_id = uuid.uuid4().hex
        path = self.directory / (log_id + Path(name).suffix.lower())
        partial = path.with_suffix(path.suffix + '.partial')
        try:
            with partial.open('xb') as out:
                remaining = size
                while remaining:
                    block = stream.read(min(remaining, 1024*1024))
                    if not block:
                        raise ValueError('truncated upload')
                    out.write(block)
                    remaining -= len(block)
                out.flush()
                os.fsync(out.fileno())
            partial.replace(path)
            return self.register(path, log_id, name, 'PX4_ULOG' if path.suffix == '.ulg' else 'ROS_TELEMETRY')
        finally:
            partial.unlink(missing_ok=True)
            self.work.release()

    def register(self, path, log_id, name, source, allow_truncated_tail=False, **metadata):
        row = dict(id=log_id, filename=path.name, name=name, source=source,
                   size_bytes=path.stat().st_size, sha256=digest(path), status='READY',
                   run_id=None, profile=None, motion_backend=None, mission_ids=[])
        row.update(metadata)
        try:
            channels, events, start, domain, duration = extract(path, allow_truncated_tail=allow_truncated_tail)
            if not channels:
                raise ValueError('log has no supported numeric fields')
            row.update(start_time_s=start, time_domain=domain, duration_s=duration,
                       fields=[dict(name=k, frame_id=v[2], unit=v[3], samples=len(v[0])) for k,v in sorted(channels.items())], event_count=len(events))
        except Exception as exc:
            row.update(status='FAILED', error=f'{type(exc).__name__}: {exc}', fields=[])
        self.archive.save_flight_log(row)
        return row

    def series(self, log_id, fields, start=0., end=None, limit=2000, compare_tolerance=None):
        if not 1 <= len(fields) <= 16 or not 2 <= limit <= 20000 or not math.isfinite(start) or end is not None and (not math.isfinite(end) or end < start):
            raise ValueError('invalid field count, point limit or time range')
        if not self.work.acquire(blocking=False):
            raise ValueError('flight log processor busy')
        try:
            row = self.archive.flight_log(log_id)
            if row['status'] != 'READY' or not self.verify(log_id):
                raise ValueError('log failed parsing or integrity check')
            channels, events, _, domain, duration = extract(
                self.raw(log_id), allow_truncated_tail=bool(row.get('recovered'))
            )
            end = duration if end is None else end
            result = select_series(channels, fields, start, end, limit)
            comparison = compare_series(channels, fields, start, end, compare_tolerance) if compare_tolerance is not None else None
            return dict(id=log_id, time_domain=domain, duration_s=duration, channels=result, comparison=comparison, events=[e for e in events if start <= e['time_s'] <= end][:2000])
        finally:
            self.work.release()


def select_series(channels, fields, start, end, limit):
    result = []
    for name in fields:
        if name not in channels:
            raise ValueError(f'unknown field: {name}')
        times, values, frame, units = channels[name]
        timestamps, samples = array('d'), array('d')
        for t, v in zip(times, values):
            if start <= t <= end and v is not None and math.isfinite(float(v)):
                timestamps.append(float(t))
                samples.append(float(v))
        if any(timestamps[i] < timestamps[i-1] for i in range(1, len(timestamps))):
            ordered = sorted(zip(timestamps, samples))
            timestamps, samples = array('d', (p[0] for p in ordered)), array('d', (p[1] for p in ordered))
        stats = None
        if samples:
            stats = dict(min=min(samples), max=max(samples), mean=math.fsum(samples)/len(samples),
                         rms=math.sqrt(math.fsum(v*v for v in samples)/len(samples)))
        step = max(1, math.ceil(len(samples)/limit))
        points = [[timestamps[i], samples[i]] for i in range(0, len(samples), step)]
        result.append(dict(name=name, frame_id=frame, unit=units, samples=len(samples), points=points,
                           statistics=stats, downsampled=step > 1))
    return result


def compare_series(channels, fields, start, end, tolerance):
    """Compare two explicitly selected channels in the same known frame/unit."""
    if len(fields) != 2 or not math.isfinite(tolerance) or not 0 < tolerance <= 0.5:
        raise ValueError('RMSE requires two channels and a tolerance in (0, 0.5] seconds')
    actual, reference = (channels[name] for name in fields)
    if not actual[2] or not actual[3] or actual[2:] != reference[2:]:
        raise ValueError('RMSE requires matching known frame and unit')
    def samples(channel):
        return sorted((float(t), float(v)) for t, v in zip(channel[0], channel[1])
                      if start <= t <= end and v is not None and math.isfinite(float(v)))
    references = samples(reference)
    ref_times = [t for t, _ in references]
    squared, count, max_offset = 0., 0, 0.
    for timestamp, value in samples(actual):
        index = bisect_left(ref_times, timestamp)
        candidates = [i for i in (index - 1, index) if 0 <= i < len(references)]
        if not candidates:
            continue
        i = min(candidates, key=lambda j: abs(ref_times[j] - timestamp))
        offset = abs(ref_times[i] - timestamp)
        if offset > tolerance:
            continue
        difference = value - references[i][1]
        if actual[3] == 'rad':
            difference = math.atan2(math.sin(difference), math.cos(difference))
        squared += difference * difference
        count += 1
        max_offset = max(max_offset, offset)
    return dict(actual=fields[0], reference=fields[1], rmse=math.sqrt(squared/count) if count else None,
                matched_samples=count, max_time_offset_s=max_offset if count else None, tolerance_s=tolerance,
                frame_id=actual[2], unit=actual[3])


class TelemetryRecorder:
    def __init__(self, logs, run_id, profile, motion_backend):
        self.logs = logs
        self.log_id = uuid.uuid4().hex
        self.path = logs.directory / (self.log_id + '.jsonl')
        self.lock_path = self.path.with_suffix('.jsonl.lock')
        self.lock_path.write_text(str(os.getpid()), encoding='utf-8')
        self.metadata = dict(run_id=run_id, profile=profile, motion_backend=motion_backend)
        self.queue = queue.Queue(maxsize=4096)
        self.missions = set()
        self.dropped = 0
        self.failure = None
        self.thread = threading.Thread(target=self._write, name='flight-log-writer', daemon=True)
        self.thread.start()

    def record(self, source, metadata, payload, mission_id=None):
        row = dict(source=source, time_s=metadata.get('received_monotonic', metadata.get('ros_time')), payload=payload,
                   topic=metadata.get('topic'), frame_id=metadata.get('frame_id'), ros_time=metadata.get('ros_time'), mission_id=mission_id)
        try:
            self.queue.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _write(self):
        try:
            with self.path.open('x', encoding='utf-8', buffering=1) as out:
                while True:
                    row = self.queue.get()
                    if row is None:
                        break
                    if row['mission_id']:
                        self.missions.add(row['mission_id'])
                    if out.tell() >= MAX_BYTES - 65536:
                        self.dropped += 1
                        continue
                    out.write(json.dumps(row, ensure_ascii=False) + '\n')
                out.flush()
                os.fsync(out.fileno())
        except Exception as exc:
            self.failure = str(exc)

    def close(self):
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=.1)
                break
            except queue.Full:
                continue
        self.thread.join()
        try:
            if self.path.is_file():
                with self.logs.work:
                    self.logs.register(self.path, self.log_id, f'{self.metadata["run_id"]}.jsonl', 'ROS_TELEMETRY',
                                       mission_ids=sorted(self.missions), dropped_samples=self.dropped, writer_error=self.failure, **self.metadata)
        finally:
            self.lock_path.unlink(missing_ok=True)


def csv_bytes(result):
    out = io.StringIO()
    writer = csv.writer(out)
    writer.writerow(['channel','time_s','value','unit','frame_id','time_domain'])
    for channel in result['channels']:
        for timestamp, value in channel['points']:
            writer.writerow([channel['name'], timestamp, value, channel['unit'], channel['frame_id'], result['time_domain']])
    return out.getvalue().encode()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('--field', action='append', default=[])
    parser.add_argument('--start', type=float, default=0.)
    parser.add_argument('--end', type=float)
    parser.add_argument('--limit', type=int, default=20000)
    parser.add_argument('--format', choices=('json', 'csv'), default='json')
    args = parser.parse_args()
    if args.path.stat().st_size > MAX_BYTES:
        parser.error('log exceeds 128 MiB limit')
    channels, events, start, domain, duration = extract(args.path)
    if args.field:
        end = duration if args.end is None else args.end
        if not 1 <= len(args.field) <= 16 or not 2 <= args.limit <= 20000 or not all(map(math.isfinite, (args.start, end))) or end < args.start:
            parser.error('invalid field count, point limit or time range')
        result = dict(time_domain=domain, duration_s=duration, channels=select_series(channels, args.field, args.start, end, args.limit),
                      events=[event for event in events if args.start <= event['time_s'] <= end][:2000])
        print(csv_bytes(result).decode(), end='') if args.format == 'csv' else print(json.dumps(result, indent=2))
    else:
        print(json.dumps(dict(start_time_s=start, time_domain=domain, duration_s=duration,
                              fields=[dict(name=k,samples=len(v[0]),frame_id=v[2],unit=v[3]) for k,v in channels.items()]), indent=2))
