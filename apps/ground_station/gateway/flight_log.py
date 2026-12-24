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
from datetime import datetime, timezone
import hashlib
import io
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
import uuid
from typing import Any, Callable

try:
    from .ulog_io import (
        PX4_TOPICS,
        TOPIC_FRAMES,
        ULOG_MAGIC,
        ULogWriter,
        _write_event_log,
        read_ulog,
        write_telemetry_record,
    )
except ImportError:  # pragma: no cover - direct script execution
    from ulog_io import (
        PX4_TOPICS,
        TOPIC_FRAMES,
        ULOG_MAGIC,
        ULogWriter,
        _write_event_log,
        read_ulog,
        write_telemetry_record,
    )

MAX_BYTES = 128 * 1024 * 1024
ROTATE_BYTES = 96 * 1024 * 1024
IDLE_PREAMBLE_ROTATE_S = 3.0
DEFAULT_SERIES_LIMIT = 2000
MAX_SERIES_LIMIT = 200000
TOPICS = list(PX4_TOPICS)

PROFILE_LABELS_ZH = {
    'zone_c_inspection': 'C区工业巡检',
    'zone_a_exploration': 'A区自主探索',
    'aws_warehouse': 'AWS 工业仓储',
    'ltu_cave': 'LTU 复杂洞穴',
}


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def _utc_from_epoch(epoch_s: float) -> str:
    return datetime.fromtimestamp(float(epoch_s), tz=timezone.utc).isoformat(timespec='milliseconds')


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


def _event_state_signature(source: str, payload: Any, mission_id: str | None = None) -> tuple[Any, ...] | None:
    """Return a state signature for periodic status sources so repeated heartbeats collapse,
    or None for discrete one-shot events that must always be kept.
    """
    if not isinstance(payload, dict):
        return None
    if source == 'exploration':
        return (
            'exploration',
            bool(payload.get('triggered')),
            bool(payload.get('terminated')),
            payload.get('termination_reason'),
            bool(payload.get('handover_pending')),
        )
    if source == 'map_handover':
        return (
            'map_handover',
            payload.get('state'),
            payload.get('reason'),
            payload.get('exploration_reason'),
        )
    if source in ('mission', 'mission_state'):
        outcomes = payload.get('outcomes')
        outcome_sig = (
            tuple(sorted((str(k), str((v or {}).get('state', ''))) for k, v in outcomes.items()))
            if isinstance(outcomes, dict)
            else None
        )
        return (
            source,
            mission_id or payload.get('mission_id'),
            payload.get('mission_state') or payload.get('state'),
            payload.get('active'),
            payload.get('completed_devices'),
            payload.get('failed_devices'),
            payload.get('abnormal_devices'),
            outcome_sig,
            payload.get('returned_home'),
        )
    if source == 'motion_event':
        return (
            'motion_event',
            payload.get('motion_state'),
            payload.get('active_goal_id'),
            payload.get('goal_status'),
            payload.get('abort_phase'),
        )
    return None


def _format_event_summary(source: str, payload: Any, mission_id: str | None = None) -> str:
    """Build a concise, human-readable Chinese event summary for timeline display."""
    if not isinstance(payload, dict):
        return f'{source}: {payload}'
    if payload.get('summary'):
        return str(payload['summary'])
    mid = str(mission_id or payload.get('mission_id') or '').strip()
    mid_tag = f' ({mid[:13]}…)' if len(mid) > 14 else (f' ({mid})' if mid else '')

    if source in ('control_event', 'activity_event'):
        action = payload.get('action') or payload.get('event') or source
        detail = payload.get('detail') or ''
        return f'{action}{(" · " + str(detail)) if detail else ""}{mid_tag}'

    if source == 'motion_event':
        m_state = payload.get('motion_state') or 'UNKNOWN'
        goal_id = payload.get('active_goal_id') or ''
        goal_st = payload.get('goal_status') or ''
        extra = [x for x in (f'目标 {goal_id[:12]}' if goal_id else '', goal_st) if x]
        return f'运动状态 → {m_state}' + (f' ({" · ".join(extra)})' if extra else '')

    if source in ('mission', 'mission_state'):
        st = payload.get('mission_state') or payload.get('state') or 'UNKNOWN'
        parts = [f'巡检状态 → {st}']
        if payload.get('completed_devices') is not None and payload.get('total_devices') is not None:
            parts.append(f'{payload["completed_devices"]}/{payload["total_devices"]} 设备')
        outcomes = payload.get('outcomes')
        if isinstance(outcomes, dict) and outcomes:
            done_pts = [f'{k}:{v.get("state")}' for k, v in outcomes.items() if isinstance(v, dict) and v.get('state') and v.get('state') != 'PENDING']
            if done_pts:
                shown = ', '.join(done_pts[:4]) + (f' 等{len(done_pts)}点' if len(done_pts) > 4 else '')
                parts.append(shown)
        if payload.get('returned_home'):
            parts.append('已返航')
        return ' · '.join(parts) + mid_tag

    if source == 'exploration':
        cov = payload.get('coverage')
        cov_str = f'覆盖率 {float(cov) * 100:.1f}%' if isinstance(cov, (int, float)) and math.isfinite(cov) else ''
        if payload.get('terminated'):
            reason = payload.get('termination_reason') or 'TERMINATED'
            return ' · '.join(x for x in ('自主探索结束', str(reason), cov_str) if x)
        if payload.get('handover_pending'):
            return ' · '.join(x for x in ('自主探索收尾 · 等待地图交接', cov_str) if x)
        if payload.get('triggered'):
            return ' · '.join(x for x in ('自主探索运行中', cov_str) if x)
        return '自主探索待机'

    if source == 'map_handover':
        st = payload.get('state') or 'UNKNOWN'
        reason = payload.get('reason') or payload.get('exploration_reason') or ''
        return f'地图交接 → {st}' + (f' ({reason})' if reason else '')

    if source == 'perception_result':
        dev = payload.get('device_id') or '未知设备'
        dtype = payload.get('device_type') or ''
        diag = payload.get('diagnostic_status') or payload.get('device_state') or 'UNKNOWN'
        conf = payload.get('confidence')
        conf_str = f'置信度 {float(conf):.2f}' if isinstance(conf, (int, float)) and math.isfinite(conf) else ''
        return ' · '.join(x for x in (f'视觉识别 {dev}' + (f' ({dtype})' if dtype else ''), str(diag), conf_str) if x) + mid_tag

    if source == 'plan':
        wps = payload.get('waypoints') or []
        length = payload.get('length_m')
        len_str = f'{float(length):.1f} m' if isinstance(length, (int, float)) and math.isfinite(length) else ''
        return ' · '.join(x for x in ('航线规划生成', f'{len(wps)} 路径点' if isinstance(wps, list) else '', len_str) if x)

    if source == 'px4_log':
        msg = str(payload.get('message') or '').strip()
        return f'PX4: {msg[:80]}' if msg else 'PX4 日志'

    if source == 'px4_event':
        return f'PX4 事件 #{payload.get("event_sequence", payload.get("id", ""))}'

    return f'{source}{mid_tag}'


def _collapse_events(raw_events: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Collapse consecutive duplicate status heartbeats while keeping every transition
    and discrete event, attaching a human-readable `summary` to each entry.
    """
    last_sig_by_source: dict[str, tuple[Any, ...]] = {}
    collapsed: list[dict[str, Any]] = []
    for entry in raw_events:
        source = str(entry.get('source') or '')
        payload = entry.get('payload')
        mid = entry.get('mission_id')
        sig = _event_state_signature(source, payload, mid)
        if sig is not None:
            if last_sig_by_source.get(source) == sig:
                continue
            last_sig_by_source[source] = sig
        enriched = dict(entry)
        enriched['summary'] = _format_event_summary(source, payload, mid)
        collapsed.append(enriched)
    return collapsed


def _is_skysentinel_ulog(info: dict[str, Any]) -> bool:
    return (
        info.get('sys_name') == 'SkySentinel'
        or bool(info.get('ss_source'))
        or bool(info.get('ss_run_id'))
    )


def extract_with_meta(
    path: Path,
    *,
    allow_truncated_tail: bool = False,
    topic_filter: set[str] | None = None,
):
    """Parse a `.ulg` file and return channels, events, timing, and ULog metadata."""
    path = Path(path)
    if path.stat().st_size > MAX_BYTES:
        raise ValueError('log exceeds 128 MiB processing limit')
    if path.suffix.lower() != '.ulg':
        raise ValueError(f'only .ulg format is supported (got {path.suffix or "none"})')

    parsed = read_ulog(path, topic_filter=topic_filter, allow_truncated_tail=allow_truncated_tail)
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
    events = _collapse_events(events)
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

    def _missions_map(self) -> dict[str, dict]:
        if not hasattr(self.archive, 'list_missions'):
            return {}
        out: dict[str, dict] = {}
        try:
            for m in self.archive.list_missions():
                mid = m.get('mission_id')
                if not mid:
                    continue
                meta = {}
                if m.get('metadata_json'):
                    try:
                        meta = json.loads(m['metadata_json']) or {}
                    except json.JSONDecodeError:
                        meta = {}
                out[str(mid)] = {
                    'mission_id': str(mid),
                    'status': m.get('status'),
                    'source_mode': m.get('source_mode'),
                    'started_utc': m.get('started_utc'),
                    'ended_utc': m.get('ended_utc'),
                    'ros_start': m.get('ros_start'),
                    'ros_end': m.get('ros_end'),
                    'target_ids': meta.get('target_ids') if isinstance(meta.get('target_ids'), list) else [],
                }
        except Exception:
            return {}
        return out

    def enrich_row(self, row: dict, missions_by_id: dict[str, dict] | None = None) -> dict:
        enriched = dict(row)
        m_map = self._missions_map() if missions_by_id is None else missions_by_id
        mids = [str(m) for m in (enriched.get('mission_ids') or []) if m]
        details = [m_map[m] for m in mids if m in m_map]
        enriched['missions_detail'] = details

        started_utc = enriched.get('started_utc')
        ended_utc = enriched.get('ended_utc')
        duration_s = float(enriched.get('duration_s') or 0.0)
        if not started_utc and details:
            starts = [d['started_utc'] for d in details if d.get('started_utc')]
            ends = [d['ended_utc'] for d in details if d.get('ended_utc')]
            if starts:
                started_utc = min(starts)
            if not ended_utc and ends:
                ended_utc = max(ends)
        if not ended_utc or not started_utc:
            raw_file = self.directory / str(enriched.get('filename') or '')
            backup_jsonl = self.archive.root / 'flight_logs_jsonl_backup' / f'{enriched.get("id")}.jsonl'
            stat_target = backup_jsonl if backup_jsonl.is_file() else (raw_file if raw_file.is_file() else None)
            if stat_target is not None:
                try:
                    mtime = stat_target.stat().st_mtime
                    if not ended_utc:
                        ended_utc = _utc_from_epoch(mtime)
                    if not started_utc:
                        started_utc = _utc_from_epoch(max(0.0, mtime - max(0.0, duration_s)))
                except OSError:
                    pass
        enriched['started_utc'] = started_utc
        enriched['ended_utc'] = ended_utc

        profile_id = enriched.get('profile') or ''
        profile_zh = PROFILE_LABELS_ZH.get(profile_id, profile_id or '未关联场景')
        enriched['profile_label_zh'] = profile_zh

        if enriched.get('activity_label'):
            title = str(enriched['activity_label'])
            if enriched.get('activity_status') and enriched['activity_status'] not in title:
                title = f"{title} ({enriched['activity_status']})"
        elif details:
            d0 = details[0]
            t_ids = d0.get('target_ids') or []
            if len(t_ids) > 4:
                t_desc = f'{t_ids[0]}..{t_ids[-1]} ({len(t_ids)}点)'
            elif t_ids:
                t_desc = ', '.join(str(x) for x in t_ids)
            else:
                t_desc = d0['mission_id'][:12]
            st = d0.get('status') or ''
            extra = f' +{len(details) - 1} 任务' if len(details) > 1 else ''
            title = f'自动巡检 · {t_desc}' + (f' ({st})' if st else '') + extra
        elif mids:
            title = f'巡检任务 · {mids[0][:14]}' + (f' (+{len(mids) - 1})' if len(mids) > 1 else '')
        else:
            topics = set(enriched.get('topics') or [])
            if enriched.get('source') == 'PX4_ULOG':
                title = f'PX4 飞行日志 · {enriched.get("name") or enriched.get("id", "")[:8]}'
            elif 'ss_exploration' in topics:
                title = f'自主探索 · {profile_zh}'
            elif 'ss_plan' in topics:
                title = f'航线飞行 · {profile_zh}'
            else:
                title = f'飞行会话 · {profile_zh} ({enriched.get("name") or enriched.get("id", "")[:8]})'
        enriched['display_title'] = title
        return enriched

    def list(self) -> list[dict]:
        rows = self.archive.list_flight_logs()
        m_map = self._missions_map()
        enriched = [self.enrich_row(r, m_map) for r in rows]
        # Order newest flight logs first by started_utc / ended_utc while preserving insertion tie-break.
        enriched.sort(
            key=lambda item: str(item.get('ended_utc') or item.get('started_utc') or ''),
            reverse=True,
        )
        return enriched

    def get(self, log_id: str) -> dict:
        return self.enrich_row(self.archive.flight_log(log_id))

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
            if not row.get('plan_ids') and info.get('ss_plan_ids'):
                try:
                    pids = json.loads(str(info['ss_plan_ids']))
                    if isinstance(pids, list):
                        row['plan_ids'] = [str(p) for p in pids if p]
                except json.JSONDecodeError:
                    pass
            for info_key, row_key in (
                ('ss_started_utc', 'started_utc'),
                ('ss_ended_utc', 'ended_utc'),
                ('ss_activity_type', 'activity_type'),
                ('ss_activity_label', 'activity_label'),
                ('ss_activity_status', 'activity_status'),
            ):
                if not row.get(row_key) and info.get(info_key):
                    row[row_key] = str(info[info_key])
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
            requested_topics = {f.split('[', 1)[0].split('.', 1)[0] for f in fields if f}
            channels, events, _, domain, duration, _ = extract_with_meta(
                self.raw(log_id),
                allow_truncated_tail=bool(row.get('recovered')),
                topic_filter=requested_topics or None,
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


class _RecorderSegment:
    """Mutable state of one active `.ulg` recording segment owned exclusively by the writer thread."""

    def __init__(
        self,
        directory: Path,
        metadata: dict[str, Any],
        *,
        activity_type: str | None = None,
        activity_id: str | None = None,
        activity_label: str | None = None,
        mission_id: str | None = None,
        plan_id: str | None = None,
    ):
        self.log_id = uuid.uuid4().hex
        self.path = directory / (self.log_id + '.ulg')
        self.lock_path = self.path.with_suffix('.ulg.lock')
        self.lock_path.write_text(str(os.getpid()), encoding='utf-8')
        self.started_utc = _utc_now()
        self.ended_utc: str | None = None
        self.activity_type = activity_type
        self.activity_id = activity_id
        self.activity_label = activity_label
        self.activity_status: str | None = None
        self.missions: set[str] = {str(mission_id)} if mission_id else set()
        self.plan_ids: set[str] = {str(plan_id)} if plan_id else set()
        self.samples_written = 0
        self.events_written = 0
        self.dropped = 0
        self.failure: str | None = None
        self.start_s: float | None = None
        self.last_ts_us = 0
        self.last_ts_by_source: dict[str, int] = {}
        self.event_sigs: dict[str, tuple[Any, ...]] = {}
        self.first_pose: tuple[float, float, float] | None = None
        self.has_motion_activity = bool(activity_type or mission_id or plan_id)
        info = {
            'ver_hw': f'SIM_{metadata.get("motion_backend") or "UNKNOWN"}',
            'ss_source': 'SKYSENTINEL_ULOG',
            'ss_run_id': metadata.get('run_id'),
            'ss_profile': metadata.get('profile'),
            'ss_motion_backend': metadata.get('motion_backend'),
            'ss_frame_convention': 'ROS ENU/FLU (ss_*); PX4 NED/FRD (compat)',
            'ss_time_domain': 'skysentinel_monotonic_us',
            'ss_synthetic_px4_topics': 1,
            'ss_started_utc': self.started_utc,
            'ss_activity_type': activity_type,
            'ss_activity_label': activity_label,
        }
        self.writer = ULogWriter(self.path, start_timestamp_us=0, info=info, flush_every=64)

    @property
    def duration_s(self) -> float:
        return self.last_ts_us / 1e6

    def to_us(self, source: str, stamp: Any) -> int:
        prev = self.last_ts_by_source.get(source, 0)
        if stamp is None:
            return max(prev, self.last_ts_us)
        fstamp = float(stamp)
        if not math.isfinite(fstamp):
            return max(prev, self.last_ts_us)
        if self.start_s is None:
            self.start_s = fstamp
            self.started_utc = _utc_now()
        ts_us = max(0, int(round((fstamp - self.start_s) * 1e6)))
        if ts_us < prev:
            ts_us = prev
        self.last_ts_by_source[source] = ts_us
        if ts_us > self.last_ts_us:
            self.last_ts_us = ts_us
        return ts_us


class TelemetryRecorder:
    """Asynchronous writer that records SkySentinel telemetry directly to PX4 ULog (.ulg).

    Supports automatic per-mission / per-route / per-exploration segmentation and immediate
    SQLite archive registration when a task finishes, so completed missions appear in the
    Flight Log workspace immediately without waiting for simulation stop.
    """

    def __init__(
        self,
        logs: FlightLogs,
        run_id: str,
        profile: str | None,
        motion_backend: str | None,
        *,
        on_segment_registered: Callable[[dict], None] | None = None,
    ):
        self.logs = logs
        self.metadata = dict(run_id=run_id, profile=profile, motion_backend=motion_backend)
        self.on_segment_registered = on_segment_registered
        self.queue: queue.Queue = queue.Queue(maxsize=8192)
        self.dropped = 0
        self._enqueued = 0
        self._written = 0
        self._started_mono = time.monotonic()
        self.failure: str | None = None
        self._dropout_pending = False
        self._completed_segments = 0
        self._closed_missions: set[str] = set()
        self._seg: _RecorderSegment | None = _RecorderSegment(logs.directory, self.metadata)
        # Backward-compatible attributes exposing the active segment
        self.log_id = self._seg.log_id
        self.path = self._seg.path
        self.lock_path = self._seg.lock_path
        self.missions = self._seg.missions
        self.thread = threading.Thread(target=self._write, name='flight-log-writer', daemon=True)
        self.thread.start()

    def _sync_public_attrs(self) -> None:
        if self._seg is not None:
            self.log_id = self._seg.log_id
            self.path = self._seg.path
            self.lock_path = self._seg.lock_path
            self.missions = self._seg.missions

    def record(self, source: str, metadata: dict, payload: dict, mission_id: str | None = None) -> None:
        stamp = metadata.get('received_monotonic', metadata.get('ros_time'))
        row = ('__DATA__', source, stamp, metadata.get('ros_time'), payload, mission_id)
        try:
            self.queue.put_nowait(row)
            self._enqueued += 1
        except queue.Full:
            self.dropped += 1
            self._dropout_pending = True

    def health_stats(self, *, low_disk_bytes: int = 512 * 1024 * 1024) -> dict[str, Any]:
        """Return live telemetry writer health metrics for /api/health diagnostics."""
        elapsed = max(1e-3, time.monotonic() - self._started_mono)
        total = self._enqueued + self.dropped
        disk_free: int | None = None
        try:
            st = os.statvfs(self.logs.directory)
            disk_free = int(st.f_bavail) * int(st.f_frsize)
        except OSError:
            disk_free = None
        return {
            'alive': self.thread.is_alive(),
            'active_log_id': self.log_id,
            'queue_depth': int(self.queue.qsize()),
            'queue_maxsize': int(self.queue.maxsize),
            'enqueued_samples': int(self._enqueued),
            'written_samples': int(self._written),
            'dropped_samples': int(self.dropped),
            'drop_rate': round(self.dropped / total, 6) if total > 0 else 0.0,
            'write_hz': round(self._written / elapsed, 2),
            'completed_segments': int(self._completed_segments),
            'disk_free_bytes': disk_free,
            'low_disk_warning': (disk_free is not None and disk_free < low_disk_bytes),
            'failure': self.failure,
        }

    def record_event(
        self,
        source: str,
        summary: str,
        payload: dict[str, Any] | None = None,
        *,
        mission_id: str | None = None,
        stamp: float | None = None,
    ) -> None:
        body = dict(payload or {})
        body['summary'] = summary
        cmd = ('__EVENT__', source, time.monotonic() if stamp is None else stamp, body, mission_id)
        try:
            self.queue.put(cmd, timeout=1.0)
        except queue.Full:
            self.dropped += 1

    def begin_activity(
        self,
        activity_type: str,
        activity_id: str | None = None,
        label: str | None = None,
        *,
        mission_id: str | None = None,
        plan_id: str | None = None,
        summary: str | None = None,
        payload: dict[str, Any] | None = None,
    ) -> None:
        cmd = (
            '__BEGIN__',
            time.monotonic(),
            activity_type,
            activity_id,
            label,
            mission_id,
            plan_id,
            summary,
            dict(payload or {}),
        )
        try:
            self.queue.put(cmd, timeout=1.5)
        except queue.Full:
            self.dropped += 1

    def end_activity(
        self,
        activity_id: str | None = None,
        *,
        status: str | None = None,
        summary: str | None = None,
        payload: dict[str, Any] | None = None,
        mission_id: str | None = None,
    ) -> None:
        cmd = (
            '__END__',
            time.monotonic(),
            activity_id,
            status,
            summary,
            dict(payload or {}),
            mission_id,
        )
        try:
            self.queue.put(cmd, timeout=1.5)
        except queue.Full:
            self.dropped += 1

    def flush_segments(self, timeout: float = 3.0) -> bool:
        done = threading.Event()
        try:
            self.queue.put(('__FLUSH__', done), timeout=timeout)
        except queue.Full:
            return False
        return done.wait(timeout=timeout)

    def _finalize_segment(self, seg: _RecorderSegment, *, register: bool) -> dict | None:
        seg.ended_utc = _utc_now()
        try:
            if register and seg.samples_written > 0:
                seg.writer.write_info('ss_ended_utc', seg.ended_utc)
                if seg.missions:
                    seg.writer.write_info('ss_mission_ids', json.dumps(sorted(seg.missions), ensure_ascii=False))
                if seg.plan_ids:
                    seg.writer.write_info('ss_plan_ids', json.dumps(sorted(seg.plan_ids), ensure_ascii=False))
                if seg.activity_type:
                    seg.writer.write_info('ss_activity_type', seg.activity_type)
                if seg.activity_label:
                    seg.writer.write_info('ss_activity_label', seg.activity_label)
                if seg.activity_status:
                    seg.writer.write_info('ss_activity_status', seg.activity_status)
        except Exception as exc:
            seg.failure = str(exc)
        finally:
            seg.writer.close()

        registered_row = None
        try:
            if register and seg.samples_written > 0 and seg.path.is_file():
                safe_name = f'{self.metadata["run_id"]}.ulg'
                if seg.missions and len(seg.missions) == 1 and seg.activity_type == 'inspection':
                    safe_name = f'{next(iter(seg.missions))}.ulg'
                elif seg.plan_ids and len(seg.plan_ids) == 1 and seg.activity_type == 'route':
                    safe_name = f'{next(iter(seg.plan_ids))}.ulg'
                elif seg.activity_type == 'exploration':
                    safe_name = f'explore_{self.metadata["run_id"]}.ulg'
                with self.logs.work:
                    registered_row = self.logs.register(
                        seg.path,
                        seg.log_id,
                        safe_name,
                        'SKYSENTINEL_ULOG',
                        mission_ids=sorted(seg.missions),
                        plan_ids=sorted(seg.plan_ids),
                        started_utc=seg.started_utc,
                        ended_utc=seg.ended_utc,
                        activity_type=seg.activity_type,
                        activity_label=seg.activity_label,
                        activity_status=seg.activity_status,
                        dropped_samples=seg.dropped,
                        writer_error=seg.failure or self.failure,
                        **self.metadata,
                    )
                self._completed_segments += 1
            else:
                seg.path.unlink(missing_ok=True)
        finally:
            seg.lock_path.unlink(missing_ok=True)

        if registered_row is not None and self.on_segment_registered is not None:
            try:
                self.on_segment_registered(registered_row)
            except Exception:
                pass
        return registered_row

    def _track_motion_activity(self, seg: _RecorderSegment, ts_us: int, payload: dict[str, Any], mission_id: str | None) -> None:
        m_state = str(payload.get('motion_state') or '')
        if m_state and m_state not in ('READY_HOVER', 'LANDED', 'IDLE'):
            seg.has_motion_activity = True
        pose = payload.get('world_pose')
        if isinstance(pose, dict):
            try:
                xyz = (float(pose['x']), float(pose['y']), float(pose['z']))
                if all(math.isfinite(v) for v in xyz):
                    if seg.first_pose is None:
                        seg.first_pose = xyz
                    elif math.dist(seg.first_pose, xyz) >= 0.15:
                        seg.has_motion_activity = True
            except (KeyError, TypeError, ValueError):
                pass
        motion_ev = {
            'motion_state': m_state,
            'active_goal_id': payload.get('active_goal_id') or '',
            'goal_status': payload.get('goal_status') or '',
            'abort_phase': payload.get('abort_phase') or 'NONE',
        }
        sig = _event_state_signature('motion_event', motion_ev, mission_id)
        if sig is not None and seg.event_sigs.get('motion_event') != sig:
            prev_sig = seg.event_sigs.get('motion_event')
            seg.event_sigs['motion_event'] = sig
            # Skip initial static READY_HOVER noise at t=0 unless a goal or transition occurs.
            if prev_sig is not None or m_state not in ('READY_HOVER', 'LANDED', ''):
                _write_event_log(seg.writer, ts_us, 'motion_event', motion_ev, mission_id)
                seg.events_written += 1

    def _write(self) -> None:
        try:
            while True:
                item = self.queue.get()
                if item is None:
                    break
                kind = item[0]
                if kind == '__FLUSH__':
                    item[1].set()
                    continue

                if self._seg is None:
                    self._seg = _RecorderSegment(self.logs.directory, self.metadata)
                    self._sync_public_attrs()
                seg = self._seg

                if kind == '__BEGIN__':
                    _, stamp, act_type, act_id, label, mission_id, plan_id, summary, extra = item
                    already_active = bool(seg.activity_type or seg.missions or seg.plan_ids)
                    if already_active or seg.duration_s >= IDLE_PREAMBLE_ROTATE_S:
                        should_keep_prev = bool(seg.has_motion_activity or seg.missions or seg.plan_ids)
                        self._finalize_segment(seg, register=should_keep_prev)
                        self._seg = _RecorderSegment(
                            self.logs.directory,
                            self.metadata,
                            activity_type=act_type,
                            activity_id=act_id,
                            activity_label=label,
                            mission_id=mission_id,
                            plan_id=plan_id,
                        )
                        self._sync_public_attrs()
                        seg = self._seg
                    else:
                        seg.activity_type = act_type
                        seg.activity_id = act_id
                        seg.activity_label = label
                        seg.has_motion_activity = True
                        if mission_id:
                            seg.missions.add(str(mission_id))
                        if plan_id:
                            seg.plan_ids.add(str(plan_id))
                    ts_us = seg.to_us('activity_event', stamp)
                    ev_payload = dict(extra, event='activity_started', activity_type=act_type, activity_id=act_id)
                    if summary:
                        ev_payload['summary'] = summary
                    elif label:
                        ev_payload['summary'] = f'任务开始 · {label}'
                    _write_event_log(seg.writer, ts_us, 'activity_event', ev_payload, mission_id)
                    seg.events_written += 1
                    continue

                if kind == '__END__':
                    _, stamp, act_id, status, summary, extra, mission_id = item
                    if act_id and seg.activity_id and act_id != seg.activity_id and mission_id not in seg.missions:
                        continue
                    if mission_id:
                        seg.missions.add(str(mission_id))
                    for done_m in seg.missions:
                        self._closed_missions.add(done_m)
                    if status:
                        seg.activity_status = str(status)
                    ts_us = seg.to_us('activity_event', stamp)
                    ev_payload = dict(extra, event='activity_finished', activity_id=act_id or seg.activity_id, status=status)
                    if summary:
                        ev_payload['summary'] = summary
                    elif seg.activity_label or status:
                        ev_payload['summary'] = ' · '.join(x for x in ('任务结束', seg.activity_label or '', str(status or '')) if x)
                    _write_event_log(seg.writer, ts_us, 'activity_event', ev_payload, mission_id)
                    seg.events_written += 1
                    self._finalize_segment(seg, register=True)
                    self._seg = _RecorderSegment(self.logs.directory, self.metadata)
                    self._sync_public_attrs()
                    continue

                if kind == '__EVENT__':
                    _, source, stamp, ev_payload, mission_id = item
                    if mission_id:
                        seg.missions.add(str(mission_id))
                    seg.has_motion_activity = True
                    ts_us = seg.to_us(source, stamp)
                    _write_event_log(seg.writer, ts_us, source, ev_payload, mission_id)
                    seg.events_written += 1
                    continue

                # kind == '__DATA__'
                _, source, stamp, ros_time, payload, mission_id = item
                if not isinstance(payload, dict):
                    continue
                if mission_id and str(mission_id) in self._closed_missions and source != 'perception_result':
                    if source in ('mission', 'mission_state'):
                        continue
                    mission_id = None
                if mission_id:
                    seg.missions.add(str(mission_id))
                    seg.has_motion_activity = True
                if self._dropout_pending:
                    self._dropout_pending = False
                    seg.dropped += 1
                    seg.writer.write_dropout(10)

                if seg.writer.tell() >= ROTATE_BYTES:
                    carry_type = seg.activity_type
                    carry_id = seg.activity_id
                    carry_label = f'{seg.activity_label} (续)' if seg.activity_label else None
                    carry_mid = next(iter(seg.missions)) if len(seg.missions) == 1 else None
                    self._finalize_segment(seg, register=True)
                    self._seg = _RecorderSegment(
                        self.logs.directory,
                        self.metadata,
                        activity_type=carry_type,
                        activity_id=carry_id,
                        activity_label=carry_label,
                        mission_id=carry_mid,
                    )
                    self._sync_public_attrs()
                    seg = self._seg

                ts_us = seg.to_us(source, stamp)
                emit_ev = True
                sig = _event_state_signature(source, payload, mission_id)
                if sig is not None:
                    if seg.event_sigs.get(source) == sig:
                        emit_ev = False
                    else:
                        seg.event_sigs[source] = sig
                if source in ('exploration', 'map_handover', 'mission', 'mission_state', 'perception_result', 'plan'):
                    if emit_ev:
                        seg.events_written += 1
                        if (
                            source in ('perception_result', 'plan')
                            or (source == 'exploration' and payload.get('triggered'))
                            or (source in ('mission', 'mission_state') and payload.get('active'))
                        ):
                            seg.has_motion_activity = True
                if source == 'motion':
                    self._track_motion_activity(seg, ts_us, payload, mission_id)

                write_telemetry_record(
                    seg.writer,
                    source,
                    ts_us,
                    payload,
                    ros_time_s=ros_time,
                    mission_id=mission_id,
                    emit_px4_compat=True,
                    emit_event_log=emit_ev,
                )
                seg.samples_written += 1
                self._written += 1
        except Exception as exc:
            self.failure = str(exc)
            if self._seg is not None:
                try:
                    self._seg.writer.close()
                except Exception:
                    pass

    def close(self, timeout: float = 5.0) -> None:
        deadline = time.monotonic() + max(0.2, float(timeout))
        while self.thread.is_alive():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self.failure = self.failure or 'writer_shutdown_timeout'
                break
            try:
                self.queue.put(None, timeout=min(0.1, remaining))
                break
            except queue.Full:
                continue
        remaining = max(0.0, deadline - time.monotonic())
        self.thread.join(timeout=remaining)
        if self.thread.is_alive():
            self.failure = self.failure or 'writer_shutdown_timeout'
            return
        seg = self._seg
        if seg is None:
            return
        should_register = seg.samples_written > 0 and (
            self._completed_segments == 0
            or seg.has_motion_activity
            or bool(seg.missions)
            or bool(seg.plan_ids)
        )
        self._finalize_segment(seg, register=should_register)
        self._seg = None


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
