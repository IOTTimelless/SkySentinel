"""ULog-standardized flight log recording, analysis, and archive integration.

All SkySentinel flight logs are recorded, stored, imported, and analyzed directly
in PX4 ULog v1 binary format (`.ulg`). JSONL is completely retired from the online
Flight Log pipeline.
"""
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
from pathlib import Path
import queue
import threading
import uuid
from typing import Any

try:
    from .ulog_io import (
        PX4_TOPICS,
        TOPIC_FRAMES,
        ULOG_MAGIC,
        ULogWriter,
        read_ulog,
        write_telemetry_record,
    )
except ImportError:  # pragma: no cover - direct script execution
    from ulog_io import (
        PX4_TOPICS,
        TOPIC_FRAMES,
        ULOG_MAGIC,
        ULogWriter,
        read_ulog,
        write_telemetry_record,
    )

MAX_BYTES = 128 * 1024 * 1024
DEFAULT_SERIES_LIMIT = 2000
MAX_SERIES_LIMIT = 200000
TOPICS = list(PX4_TOPICS)


def angles(q):
    """Derive roll/pitch/yaw (rad) from quaternion (x, y, z, w)."""
    x, y, z, w = q
    norm = math.sqrt(sum(v * v for v in q))
    if not math.isfinite(norm) or norm < 1e-9:
        return {}
    x, y, z, w = (v / norm for v in q)
    return {
        'roll': math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        'pitch': math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
        'yaw': math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    }


def unit(field: str) -> str | None:
    tail = field.rsplit('.', 1)[-1]
    if tail.startswith('timestamp') or tail.endswith('_integral_dt'):
        return 'µs' if field.startswith(('vehicle_', 'sensor_combined')) else None
    if tail.endswith('_s') or tail.endswith('_sec'):
        return 's'
    if field.startswith('vehicle_angular_velocity.xyz_derivative'):
        return 'rad/s²'
    if field.startswith('vehicle_rates_setpoint.') and tail in ('roll', 'pitch', 'yaw'):
        return 'rad/s'
    if (
        'angular_velocity' in field
        or 'gyro_rad' in field
        or tail in ('gx', 'gy', 'gz', 'rollspeed', 'pitchspeed', 'yawspeed', 'yaw_sp_move_rate')
    ):
        return 'rad/s'
    if (
        'linear_acceleration' in field
        or 'accelerometer_m_s2' in field
        or tail in ('ax', 'ay', 'az')
    ):
        return 'm/s²'
    if field.startswith(('trajectory_setpoint.acceleration[', 'vehicle_local_position_setpoint.acceleration[')):
        return 'm/s²'
    if field.startswith('trajectory_setpoint.jerk['):
        return 'm/s³'
    if field.startswith('trajectory_setpoint.position['):
        return 'm'
    if (
        field.startswith('trajectory_setpoint.velocity[')
        or tail in ('vx', 'vy', 'vz', 'speed', 'horizontal_speed', 'last_pos_cmd_speed_mps')
    ):
        return 'm/s'
    if tail in ('roll', 'pitch', 'yaw', 'heading', 'derived_roll', 'derived_pitch', 'derived_yaw', 'roll_body', 'pitch_body', 'yaw_body', 'yaw_error_rad'):
        return 'rad'
    if tail in (
        'x', 'y', 'z', 'distance_to_goal_m', 'clearance_m', 'probe_clearance_m',
        'best_probe_clearance_m', 'length_m', 'min_clearance_m',
        'start_x', 'start_y', 'start_z', 'hover_x', 'hover_y', 'hover_z',
        'probe_x', 'probe_y', 'probe_z',
    ):
        return 'm'
    if field.startswith(('vehicle_odometry.position[',)):
        return 'm'
    if field.startswith(('vehicle_odometry.velocity[',)):
        return 'm/s'
    if field.startswith('vehicle_global_position.'):
        if tail in ('lat', 'lon'):
            return 'deg'
        if tail in ('alt', 'alt_ellipsoid', 'terrain_alt', 'eph', 'epv', 'delta_alt'):
            return 'm'
    if field.startswith('actuator_motors.control[') or 'thrust_body[' in field or field.startswith('vehicle_local_position_setpoint.thrust['):
        return 'normalized'
    if tail in ('voltage_v', 'voltage_filtered_v'):
        return 'V'
    if tail in ('coverage', 'confidence'):
        return 'ratio'
    return None


def _estimate_rate_hz(times) -> float | None:
    if len(times) < 2:
        return None
    span = float(times[-1]) - float(times[0])
    if not math.isfinite(span) or span <= 1e-6:
        return None
    return round((len(times) - 1) / span, 2)


def _pid_alive(pid) -> bool:
    try:
        os.kill(int(pid), 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except (ValueError, TypeError, OSError):
        return False


def _topic_frame(name: str, is_ss_log: bool) -> str | None:
    if name in TOPIC_FRAMES:
        return TOPIC_FRAMES[name]
    if name.startswith(('vehicle_local_position', 'trajectory_setpoint', 'vehicle_odometry')):
        return 'PX4 local NED'
    if name.startswith('vehicle_attitude'):
        return 'PX4 body FRD to local NED'
    if name.startswith(('vehicle_angular_velocity', 'vehicle_rates_setpoint', 'sensor_combined')):
        return 'PX4 body FRD'
    if name == 'vehicle_global_position':
        return 'WGS84'
    if is_ss_log:
        return 'world'
    return None


def _is_skysentinel_ulog(info: dict[str, Any]) -> bool:
    return (
        info.get('sys_name') == 'SkySentinel'
        or bool(info.get('ss_source'))
        or bool(info.get('ss_run_id'))
    )


def extract_with_meta(path: Path, *, allow_truncated_tail: bool = False):
    """Parse a `.ulg` file and return channels, events, timing, and ULog metadata."""
    path = Path(path)
    if path.stat().st_size > MAX_BYTES:
        raise ValueError('log exceeds 128 MiB processing limit')
    if path.suffix.lower() != '.ulg':
        raise ValueError(f'only .ulg format is supported (got {path.suffix or "none"})')

    parsed = read_ulog(path, allow_truncated_tail=allow_truncated_tail)
    is_ss = _is_skysentinel_ulog(parsed.info)
    if not parsed.datasets and not parsed.logged_messages:
        raise ValueError('corrupt or empty ULog')

    start_us = parsed.start_timestamp_us
    last_us = parsed.last_timestamp_us
    start_s = start_us / 1e6
    duration_s = max(0.0, (last_us - start_us) / 1e6)

    channels: dict[str, tuple[Any, Any, str | None, str | None]] = {}
    events: list[dict[str, Any]] = []

    for ds in parsed.datasets:
        if 'timestamp' not in ds.data or not ds.data['timestamp']:
            continue
        if not is_ss and ds.name not in PX4_TOPICS:
            continue
        raw_ts = ds.data['timestamp']
        times = array('d', ((float(t) - start_us) / 1e6 for t in raw_ts))
        if times:
            duration_s = max(duration_s, times[-1])
        prefix = f'{ds.name}[{ds.multi_id}]'
        frame = _topic_frame(ds.name, is_ss)

        if ds.name == 'event':
            for i, ts in enumerate(times):
                payload = {k: int(ds.data[k][i]) for k in ('id', 'event_sequence', 'log_levels') if k in ds.data}
                events.append({'source': 'px4_event', 'time_s': float(ts), 'payload': payload})

        for field, values in ds.data.items():
            if field == 'timestamp' or '_padding' in field:
                continue
            field_frame = 'PX4 body FRD' if field.startswith('thrust_body[') else frame
            if ds.name == 'vehicle_global_position':
                field_frame = 'WGS84'
            if ds.name == 'ss_odom' and field in ('vx', 'vy', 'vz', 'speed'):
                field_frame = 'body'
            channels[f'{prefix}.{field}'] = (times, values, field_frame, unit(f'{ds.name}.{field}'))

        q_key = 'q_d' if ds.name == 'vehicle_attitude_setpoint' else 'q'
        if all(f'{q_key}[{i}]' in ds.data for i in range(4)):
            q_cols = [ds.data[f'{q_key}[{i}]'] for i in range(4)]
            rows = [
                angles((float(qx), float(qy), float(qz), float(qw)))
                for qw, qx, qy, qz in zip(*q_cols)
            ]
            for euler_name in ('roll', 'pitch', 'yaw'):
                channels[f'{prefix}.derived_{euler_name}'] = (
                    times,
                    [r.get(euler_name) for r in rows],
                    frame,
                    'rad',
                )

    for level, ts_us, text in parsed.logged_messages:
        rel_t = max(0.0, (ts_us - start_us) / 1e6)
        duration_s = max(duration_s, rel_t)
        ev_source = 'px4_log'
        ev_payload: Any = {'level': int(level), 'message': text}
        mission_id = None
        if text.startswith('{'):
            try:
                obj = json.loads(text)
                if isinstance(obj, dict) and 'source' in obj and 'payload' in obj:
                    ev_source = str(obj['source'])
                    ev_payload = obj['payload']
                    mission_id = obj.get('mission_id')
            except json.JSONDecodeError:
                pass
        entry: dict[str, Any] = {'source': ev_source, 'time_s': rel_t, 'payload': ev_payload}
        if mission_id:
            entry['mission_id'] = mission_id
        events.append(entry)

    events.sort(key=lambda item: item['time_s'])
    domain = str(parsed.info.get('ss_time_domain') or ('skysentinel_monotonic_us' if is_ss else 'px4_boot_seconds'))
    meta = {
        'info': parsed.info,
        'is_skysentinel': is_ss,
        'truncated': parsed.truncated,
        'dropout_count': len(parsed.dropouts),
        'topics': sorted({ds.name for ds in parsed.datasets}),
    }
    return channels, events, start_s, domain, duration_s, meta


def extract(path: Path, *, allow_truncated_tail: bool = False):
    """Backward-compatible wrapper returning (channels, events, start_s, domain, duration_s)."""
    channels, events, start_s, domain, duration_s, _ = extract_with_meta(
        path, allow_truncated_tail=allow_truncated_tail
    )
    return channels, events, start_s, domain, duration_s


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


class FlightLogs:
    def __init__(self, archive, *, auto_recover: bool = True):
        self.archive = archive
        self.directory = archive.root / 'flight_logs'
        self.directory.mkdir(exist_ok=True)
        self.work = threading.BoundedSemaphore(1)
        if auto_recover:
            self.recover_orphans()

    def recover_orphans(self) -> list[str]:
        """Register unindexed `.ulg` files left behind by crashed writers."""
        known = {row.get('filename') for row in self.archive.list_flight_logs()}
        recovered = []
        for path in sorted(self.directory.glob('*.ulg')):
            if path.name in known:
                continue
            lock_path = path.with_suffix('.ulg.lock')
            if lock_path.is_file():
                try:
                    pid = lock_path.read_text(encoding='utf-8').strip()
                except OSError:
                    continue
                if _pid_alive(pid):
                    continue
                lock_path.unlink(missing_ok=True)
            log_id = path.stem
            row = self.register(
                path,
                log_id,
                f'recovered-{path.name}',
                'SKYSENTINEL_ULOG',
                recovered=True,
                allow_truncated_tail=True,
            )
            recovered.append(row['id'])
        return recovered

    def list(self) -> list[dict]:
        return self.archive.list_flight_logs()

    def raw(self, log_id: str) -> Path:
        row = self.archive.flight_log(log_id)
        path = self.directory / row['filename']
        if path.resolve().parent != self.directory.resolve():
            raise ValueError('invalid archive path')
        return path

    def verify(self, log_id: str) -> bool:
        path = self.raw(log_id)
        row = self.archive.flight_log(log_id)
        return (
            path.is_file()
            and path.stat().st_size == row['size_bytes']
            and digest(path) == row['sha256']
        )

    def import_stream(self, stream, name: str, size: int) -> dict:
        if name != Path(name).name or Path(name).suffix.lower() != '.ulg' or not 0 <= size <= MAX_BYTES:
            raise ValueError('expected .ulg file up to 128 MiB')
        if not self.work.acquire(blocking=False):
            raise ValueError('flight log processor busy')
        log_id = uuid.uuid4().hex
        path = self.directory / (log_id + '.ulg')
        partial = path.with_suffix('.ulg.partial')
        try:
            with partial.open('xb') as out:
                remaining = size
                while remaining:
                    block = stream.read(min(remaining, 1024 * 1024))
                    if not block:
                        raise ValueError('truncated upload')
                    out.write(block)
                    remaining -= len(block)
                out.flush()
                os.fsync(out.fileno())
            partial.replace(path)
            return self.register(path, log_id, name, 'PX4_ULOG')
        finally:
            partial.unlink(missing_ok=True)
            self.work.release()

    def register(self, path: Path, log_id: str, name: str, source: str, allow_truncated_tail: bool = False, **metadata) -> dict:
        row: dict[str, Any] = dict(
            id=log_id,
            filename=path.name,
            name=name,
            format='ULOG',
            source=source,
            size_bytes=path.stat().st_size,
            sha256=digest(path),
            status='READY',
            run_id=None,
            profile=None,
            motion_backend=None,
            mission_ids=[],
        )
        row.update(metadata)
        try:
            channels, events, start, domain, duration, meta = extract_with_meta(
                path, allow_truncated_tail=allow_truncated_tail
            )
            if not channels:
                raise ValueError('log has no supported numeric fields')
            info = meta['info']
            if source == 'PX4_ULOG' and meta['is_skysentinel']:
                row['source'] = str(info.get('ss_source') or 'SKYSENTINEL_ULOG')
            if not row.get('run_id') and info.get('ss_run_id'):
                row['run_id'] = str(info['ss_run_id'])
            if not row.get('profile') and info.get('ss_profile'):
                row['profile'] = str(info['ss_profile'])
            if not row.get('motion_backend') and info.get('ss_motion_backend'):
                row['motion_backend'] = str(info['ss_motion_backend'])
            if not row.get('mission_ids') and info.get('ss_mission_ids'):
                try:
                    mids = json.loads(str(info['ss_mission_ids']))
                    if isinstance(mids, list):
                        row['mission_ids'] = [str(m) for m in mids if m]
                except json.JSONDecodeError:
                    pass
            field_entries = []
            for k, v in sorted(channels.items()):
                times, _, frame, f_unit = v
                field_entries.append({
                    'name': k,
                    'frame_id': frame,
                    'unit': f_unit,
                    'samples': len(times),
                    'sample_rate_hz': _estimate_rate_hz(times),
                })
            row.update(
                start_time_s=start,
                time_domain=domain,
                duration_s=duration,
                fields=field_entries,
                event_count=len(events),
                truncated=meta['truncated'],
                dropout_count=meta['dropout_count'],
                topics=meta['topics'],
                frame_convention=str(info.get('ss_frame_convention') or ('PX4 NED/FRD' if not meta['is_skysentinel'] else 'ROS ENU/FLU + PX4 NED/FRD compat')),
            )
        except Exception as exc:
            row.update(status='FAILED', error=f'{type(exc).__name__}: {exc}', fields=[])
        self.archive.save_flight_log(row)
        return row

    def series(self, log_id: str, fields: list[str], start: float = 0.0, end: float | None = None, limit: int = DEFAULT_SERIES_LIMIT, compare_tolerance: float | None = None) -> dict:
        if (
            not 1 <= len(fields) <= 16
            or not 0 <= limit <= MAX_SERIES_LIMIT
            or (limit == 1)
            or not math.isfinite(start)
            or (end is not None and (not math.isfinite(end) or end < start))
        ):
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
            return dict(
                id=log_id,
                format='ULOG',
                source=row.get('source'),
                time_domain=domain,
                duration_s=duration,
                channels=result,
                comparison=comparison,
                events=[e for e in events if start <= e['time_s'] <= end][:2000],
            )
        finally:
            self.work.release()


def select_series(channels, fields, start, end, limit):
    """Select samples in [start, end]; limit=0 exports full precision without downsampling."""
    result = []
    for name in fields:
        if name not in channels:
            raise ValueError(f'unknown field: {name}')
        times, values, frame, units = channels[name]
        timestamps, samples = array('d'), array('d')
        for t, v in zip(times, values):
            if start <= t <= end and v is not None:
                fv = float(v)
                if math.isfinite(fv):
                    timestamps.append(float(t))
                    samples.append(fv)
        if any(timestamps[i] < timestamps[i - 1] for i in range(1, len(timestamps))):
            ordered = sorted(zip(timestamps, samples))
            timestamps = array('d', (p[0] for p in ordered))
            samples = array('d', (p[1] for p in ordered))
        stats = None
        if samples:
            stats = dict(
                min=min(samples),
                max=max(samples),
                mean=math.fsum(samples) / len(samples),
                rms=math.sqrt(math.fsum(v * v for v in samples) / len(samples)),
            )
        if limit == 0 or len(samples) <= limit:
            step = 1
        else:
            step = max(1, math.ceil(len(samples) / limit))
        points = [[timestamps[i], samples[i]] for i in range(0, len(samples), step)]
        result.append(dict(
            name=name,
            frame_id=frame,
            unit=units,
            samples=len(samples),
            sample_rate_hz=_estimate_rate_hz(timestamps),
            points=points,
            statistics=stats,
            downsampled=step > 1,
        ))
    return result


def compare_series(channels, fields, start, end, tolerance):
    """Compare two explicitly selected channels in the same known frame/unit."""
    if len(fields) != 2 or not math.isfinite(tolerance) or not 0 < tolerance <= 0.5:
        raise ValueError('RMSE requires two channels and a tolerance in (0, 0.5] seconds')
    actual, reference = (channels[name] for name in fields)
    if not actual[2] or not actual[3] or actual[2:] != reference[2:]:
        raise ValueError('RMSE requires matching known frame and unit')

    def samples(channel):
        out = []
        for t, v in zip(channel[0], channel[1]):
            if start <= t <= end and v is not None:
                fv = float(v)
                if math.isfinite(fv):
                    out.append((float(t), fv))
        return sorted(out)

    references = samples(reference)
    ref_times = [t for t, _ in references]
    squared, count, max_offset = 0.0, 0, 0.0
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
    return dict(
        actual=fields[0],
        reference=fields[1],
        rmse=math.sqrt(squared / count) if count else None,
        matched_samples=count,
        max_time_offset_s=max_offset if count else None,
        tolerance_s=tolerance,
        frame_id=actual[2],
        unit=actual[3],
    )


class TelemetryRecorder:
    """Asynchronous writer that records SkySentinel telemetry directly to PX4 ULog (.ulg)."""

    def __init__(self, logs: FlightLogs, run_id: str, profile: str | None, motion_backend: str | None):
        self.logs = logs
        self.log_id = uuid.uuid4().hex
        self.path = logs.directory / (self.log_id + '.ulg')
        self.lock_path = self.path.with_suffix('.ulg.lock')
        self.lock_path.write_text(str(os.getpid()), encoding='utf-8')
        self.metadata = dict(run_id=run_id, profile=profile, motion_backend=motion_backend)
        self.queue: queue.Queue = queue.Queue(maxsize=4096)
        self.missions: set[str] = set()
        self.dropped = 0
        self.failure: str | None = None
        self._start_s: float | None = None
        self._last_ts_us = 0
        self._last_ts_by_source: dict[str, int] = {}
        self._dropout_pending = False
        self.thread = threading.Thread(target=self._write, name='flight-log-writer', daemon=True)
        self.thread.start()

    def record(self, source: str, metadata: dict, payload: dict, mission_id: str | None = None) -> None:
        stamp = metadata.get('received_monotonic', metadata.get('ros_time'))
        row = (source, stamp, metadata.get('ros_time'), payload, mission_id)
        try:
            self.queue.put_nowait(row)
        except queue.Full:
            self.dropped += 1
            self._dropout_pending = True

    def _to_us(self, source: str, stamp: Any) -> int:
        prev = self._last_ts_by_source.get(source, 0)
        if stamp is None:
            return prev
        fstamp = float(stamp)
        if not math.isfinite(fstamp):
            return prev
        if self._start_s is None:
            self._start_s = fstamp
        ts_us = max(0, int(round((fstamp - self._start_s) * 1e6)))
        if ts_us < prev:
            ts_us = prev
        self._last_ts_by_source[source] = ts_us
        if ts_us > self._last_ts_us:
            self._last_ts_us = ts_us
        return ts_us

    def _write(self) -> None:
        writer: ULogWriter | None = None
        try:
            info = {
                'ver_hw': f'SIM_{self.metadata.get("motion_backend") or "UNKNOWN"}',
                'ss_source': 'SKYSENTINEL_ULOG',
                'ss_run_id': self.metadata.get('run_id'),
                'ss_profile': self.metadata.get('profile'),
                'ss_motion_backend': self.metadata.get('motion_backend'),
                'ss_frame_convention': 'ROS ENU/FLU (ss_*); PX4 NED/FRD (compat)',
                'ss_time_domain': 'skysentinel_monotonic_us',
                'ss_synthetic_px4_topics': 1,
            }
            writer = ULogWriter(self.path, start_timestamp_us=0, info=info, flush_every=64)
            while True:
                item = self.queue.get()
                if item is None:
                    break
                source, stamp, ros_time, payload, mission_id = item
                if not isinstance(payload, dict):
                    continue
                if mission_id:
                    self.missions.add(str(mission_id))
                if self._dropout_pending:
                    self._dropout_pending = False
                    writer.write_dropout(10)
                if writer.tell() >= MAX_BYTES - 65536:
                    self.dropped += 1
                    continue
                ts_us = self._to_us(source, stamp)
                write_telemetry_record(
                    writer,
                    source,
                    ts_us,
                    payload,
                    ros_time_s=ros_time,
                    mission_id=mission_id,
                    emit_px4_compat=True,
                )
        except Exception as exc:
            self.failure = str(exc)
        finally:
            if writer is not None:
                writer.close()

    def close(self) -> None:
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=0.1)
                break
            except queue.Full:
                continue
        self.thread.join()
        try:
            if self.path.is_file():
                with self.logs.work:
                    self.logs.register(
                        self.path,
                        self.log_id,
                        f'{self.metadata["run_id"]}.ulg',
                        'SKYSENTINEL_ULOG',
                        mission_ids=sorted(self.missions),
                        dropped_samples=self.dropped,
                        writer_error=self.failure,
                        **self.metadata,
                    )
        finally:
            self.lock_path.unlink(missing_ok=True)


def csv_bytes(result: dict) -> bytes:
    out = io.StringIO()
    writer = csv.writer(out)
    writer.writerow(['channel', 'time_s', 'value', 'unit', 'frame_id', 'time_domain'])
    for channel in result['channels']:
        for timestamp, value in channel['points']:
            writer.writerow([
                channel['name'],
                repr(float(timestamp)),
                repr(float(value)),
                channel['unit'],
                channel['frame_id'],
                result['time_domain'],
            ])
    return out.getvalue().encode('utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('--field', action='append', default=[])
    parser.add_argument('--start', type=float, default=0.0)
    parser.add_argument('--end', type=float)
    parser.add_argument('--limit', type=int, default=0, help='0 = full precision (no downsampling)')
    parser.add_argument('--format', choices=('json', 'csv'), default='json')
    args = parser.parse_args()
    if args.path.stat().st_size > MAX_BYTES:
        parser.error('log exceeds 128 MiB limit')
    channels, events, start, domain, duration, meta = extract_with_meta(args.path)
    if args.field:
        end = duration if args.end is None else args.end
        if not 1 <= len(args.field) <= 16 or not 0 <= args.limit <= MAX_SERIES_LIMIT or args.limit == 1 or not all(map(math.isfinite, (args.start, end))) or end < args.start:
            parser.error('invalid field count, point limit or time range')
        result = dict(
            time_domain=domain,
            duration_s=duration,
            channels=select_series(channels, args.field, args.start, end, args.limit),
            events=[event for event in events if args.start <= event['time_s'] <= end][:2000],
        )
        print(csv_bytes(result).decode(), end='') if args.format == 'csv' else print(json.dumps(result, indent=2))
    else:
        print(json.dumps(dict(
            start_time_s=start,
            time_domain=domain,
            duration_s=duration,
            format='ULOG',
            topics=meta['topics'],
            fields=[
                dict(
                    name=k,
                    samples=len(v[0]),
                    sample_rate_hz=_estimate_rate_hz(v[0]),
                    frame_id=v[2],
                    unit=v[3],
                )
                for k, v in sorted(channels.items())
            ],
        ), indent=2))
