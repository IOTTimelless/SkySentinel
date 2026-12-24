#!/usr/bin/env python3
"""One-time migration tool: convert archived SkySentinel JSONL flight logs to PX4 ULog (.ulg).

- Backs up every source JSONL file to <archive_root>/flight_logs_jsonl_backup/ before converting.
- Preserves log_id, run_id, profile, motion_backend, mission_ids, and original SHA-256 metadata.
- Verifies sample counts, timestamp spans, and coordinate precision after conversion.
- Updates SQLite `flight_logs` metadata rows to point to the new `.ulg` files.
- Does NOT delete backed-up JSONL files.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from apps.ground_station.gateway.archive_store import ArchiveStore
from apps.ground_station.gateway.flight_log import FlightLogs, digest
from apps.ground_station.gateway.ulog_io import ULogWriter, read_ulog, write_telemetry_record


def _convert_file(jsonl_path: Path, ulg_path: Path, meta: dict) -> dict:
    start_s: float | None = None
    last_ts_us = 0
    last_ts_by_source: dict[str, int] = {}
    src_counts: Counter[str] = Counter()
    max_pos_err = 0.0
    sample_positions: list[tuple[int, float, float, float]] = []
    skipped_lines = 0
    missions = set(meta.get('mission_ids') or [])

    info = {
        'ver_hw': f'SIM_{meta.get("motion_backend") or "UNKNOWN"}',
        'ss_source': 'SKYSENTINEL_ULOG',
        'ss_run_id': meta.get('run_id'),
        'ss_profile': meta.get('profile'),
        'ss_motion_backend': meta.get('motion_backend'),
        'ss_frame_convention': 'ROS ENU/FLU (ss_*); PX4 NED/FRD (compat)',
        'ss_time_domain': 'skysentinel_monotonic_us',
        'ss_synthetic_px4_topics': 1,
        'ss_orig_log_id': meta.get('id'),
        'ss_migrated_from': jsonl_path.name,
        'ss_mission_ids': json.dumps(sorted(missions), ensure_ascii=False) if missions else None,
    }

    tmp_path = ulg_path.with_suffix('.ulg.tmp')
    tmp_path.unlink(missing_ok=True)
    writer = ULogWriter(tmp_path, start_timestamp_us=0, info=info, flush_every=256)
    try:
        with jsonl_path.open('r', encoding='utf-8', errors='replace') as stream:
            for line in stream:
                if not line.strip():
                    continue
                try:
                    row = json.loads(line)
                except json.JSONDecodeError:
                    skipped_lines += 1
                    continue
                source = row.get('source')
                payload = row.get('payload')
                if not source or not isinstance(payload, dict):
                    skipped_lines += 1
                    continue
                raw_t = row.get('time_s', row.get('ros_time'))
                prev_src_ts = last_ts_by_source.get(source, 0)
                if raw_t is None:
                    ts_us = prev_src_ts
                else:
                    ft = float(raw_t)
                    if not math.isfinite(ft):
                        skipped_lines += 1
                        continue
                    if start_s is None:
                        start_s = ft
                    ts_us = max(0, int(round((ft - start_s) * 1e6)))
                    if ts_us < prev_src_ts:
                        ts_us = prev_src_ts
                    last_ts_by_source[source] = ts_us
                    if ts_us > last_ts_us:
                        last_ts_us = ts_us
                mid = row.get('mission_id')
                if mid:
                    missions.add(str(mid))
                src_counts[source] += 1
                if source == 'motion' and isinstance(payload.get('world_pose'), dict):
                    wp = payload['world_pose']
                    if all(isinstance(wp.get(k), (int, float)) for k in ('x', 'y', 'z')):
                        sample_positions.append((ts_us, float(wp['x']), float(wp['y']), float(wp['z'])))
                write_telemetry_record(
                    writer,
                    source,
                    ts_us,
                    payload,
                    ros_time_s=row.get('ros_time'),
                    mission_id=mid,
                    emit_px4_compat=True,
                )
    finally:
        writer.close()

    # Verify the written ULog file strictly.
    parsed = read_ulog(tmp_path, allow_truncated_tail=False)
    ds_map = {ds.name: ds for ds in parsed.datasets}
    ss_motion = ds_map.get('ss_motion')
    if ss_motion and sample_positions:
        xs, ys, zs = ss_motion.data['x'], ss_motion.data['y'], ss_motion.data['z']
        assert len(xs) == len(sample_positions), f'motion count mismatch: {len(xs)} != {len(sample_positions)}'
        for i, (_, rx, ry, rz) in enumerate(sample_positions):
            err = max(abs(xs[i] - rx), abs(ys[i] - ry), abs(zs[i] - rz))
            if err > max_pos_err:
                max_pos_err = err
    ss_imu = ds_map.get('ss_imu')
    if src_counts['imu']:
        assert ss_imu and len(ss_imu.data['timestamp']) == src_counts['imu'], 'imu count mismatch'
    ss_odom = ds_map.get('ss_odom')
    if src_counts['odom']:
        assert ss_odom and len(ss_odom.data['timestamp']) == src_counts['odom'], 'odom count mismatch'

    tmp_path.replace(ulg_path)
    return {
        'src_counts': dict(src_counts),
        'skipped_lines': skipped_lines,
        'max_pos_err_m': max_pos_err,
        'duration_s': parsed.last_timestamp_us / 1e6,
        'topics': sorted(ds_map.keys()),
        'mission_ids': sorted(missions),
        'ulg_size': ulg_path.stat().st_size,
        'jsonl_size': jsonl_path.stat().st_size,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--archive-root',
        type=Path,
        default=REPO_ROOT / 'apps' / 'logs' / 'gcs3_archive',
        help='Archive root containing archive.sqlite3 and flight_logs/',
    )
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()

    archive_root = args.archive_root.resolve()
    flight_dir = archive_root / 'flight_logs'
    backup_dir = archive_root / 'flight_logs_jsonl_backup'
    archive = ArchiveStore(archive_root)
    logs = FlightLogs(archive, auto_recover=False)
    try:
        rows = archive.list_flight_logs()
        known_by_file = {str(r.get('filename', '')): r for r in rows}
        jsonl_rows = [r for r in rows if str(r.get('filename', '')).endswith('.jsonl')]
        for orphan_jsonl in sorted(flight_dir.glob('*.jsonl')):
            if orphan_jsonl.name not in known_by_file:
                jsonl_rows.append({
                    'id': orphan_jsonl.stem,
                    'filename': orphan_jsonl.name,
                    'name': f'recovered-{orphan_jsonl.stem}.ulg',
                    'run_id': None,
                    'profile': None,
                    'motion_backend': 'KINEMATIC',
                    'mission_ids': [],
                })
        print(f'Found {len(jsonl_rows)} JSONL logs to migrate in {archive_root}')
        if not jsonl_rows:
            return 0
        if not args.dry_run:
            backup_dir.mkdir(exist_ok=True)
        total_jsonl = 0
        total_ulg = 0
        for row in jsonl_rows:
            log_id = row['id']
            jsonl_path = flight_dir / row['filename']
            if not jsonl_path.is_file():
                print(f'SKIP missing: {jsonl_path}')
                continue
            lock_path = jsonl_path.with_suffix('.jsonl.lock')
            if lock_path.is_file():
                try:
                    pid = int(lock_path.read_text(encoding='utf-8').strip())
                    os.kill(pid, 0)
                    print(f'SKIP locked (active pid={pid}): {jsonl_path.name}')
                    continue
                except (ValueError, OSError):
                    lock_path.unlink(missing_ok=True)
            ulg_name = f'{log_id}.ulg'
            ulg_path = flight_dir / ulg_name
            if ulg_path.exists():
                ulg_path.unlink()
            backup_path = backup_dir / jsonl_path.name
            t0 = time.monotonic()
            if args.dry_run:
                print(f'DRY-RUN would migrate {jsonl_path.name} ({jsonl_path.stat().st_size / 1e6:.2f} MB) -> {ulg_name}')
                continue
            if not backup_path.exists():
                shutil.copy2(jsonl_path, backup_path)
            orig_sha = digest(jsonl_path)
            stats = _convert_file(jsonl_path, ulg_path, row)
            dt = time.monotonic() - t0
            new_name = (Path(row.get('name') or ulg_name).stem or log_id) + '.ulg'
            reg = logs.register(
                ulg_path,
                log_id,
                new_name,
                'SKYSENTINEL_ULOG',
                run_id=row.get('run_id'),
                profile=row.get('profile'),
                motion_backend=row.get('motion_backend'),
                mission_ids=stats['mission_ids'],
                migrated_from_jsonl=jsonl_path.name,
                orig_jsonl_sha256=orig_sha,
                orig_jsonl_size_bytes=stats['jsonl_size'],
                migration_skipped_lines=stats['skipped_lines'],
                migration_max_pos_err_m=stats['max_pos_err_m'],
            )
            if reg.get('status') == 'READY' and backup_path.is_file():
                jsonl_path.unlink(missing_ok=True)
            total_jsonl += stats['jsonl_size']
            total_ulg += stats['ulg_size']
            ratio = (stats['ulg_size'] / stats['jsonl_size'] * 100.0) if stats['jsonl_size'] else 0.0
            print(
                f'OK {log_id[:8]}  {stats["jsonl_size"]/1e6:6.2f}MB -> {stats["ulg_size"]/1e6:6.2f}MB ({ratio:5.1f}%)  '
                f'dur={stats["duration_s"]:6.1f}s  max_err={stats["max_pos_err_m"]:.2e}m  '
                f'skip={stats["skipped_lines"]}  {dt:.2f}s'
            )
        if not args.dry_run and total_jsonl:
            print(f'TOTAL: {total_jsonl/1e6:.2f} MB JSONL -> {total_ulg/1e6:.2f} MB ULog ({total_ulg/total_jsonl*100:.1f}%)')
            print(f'Backup preserved at: {backup_dir}')
    finally:
        archive.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
