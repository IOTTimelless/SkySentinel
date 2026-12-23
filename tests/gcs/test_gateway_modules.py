"""Focused unit tests for gateway health cache and media service helpers."""
from __future__ import annotations

import sqlite3
import tempfile
import threading
import unittest
from pathlib import Path

from apps.ground_station.gateway.archive_store import ArchiveStore
from apps.ground_station.gateway.control_policy import ControlRejection
from apps.ground_station.gateway.health import IntegrityScanCache, module_health
from apps.ground_station.gateway.media_service import (
    MediaRecorder,
    archive_inspection_bundle,
    inspection_status_from_result,
)


class _CountingArchive:
    def __init__(self, issues=None, error=None):
        self.calls = 0
        self._issues = list(issues or [])
        self._error = error

    def integrity_scan(self):
        self.calls += 1
        if self._error is not None:
            raise self._error
        return list(self._issues)


class HealthCacheTests(unittest.TestCase):
    def test_ttl_cache_avoids_rescanning_within_window_and_invalidates(self):
        cache = IntegrityScanCache(ttl_s=30.0)
        store = _CountingArchive(issues=[])
        first = cache.check(store, now=100.0)
        second = cache.check(store, now=110.0)
        self.assertEqual(first, {'status': 'online', 'issues': []})
        self.assertEqual(second, {'status': 'online', 'issues': []})
        self.assertEqual(store.calls, 1)

        # After TTL expires, rescans.
        cache.check(store, now=131.0)
        self.assertEqual(store.calls, 2)

        # Explicit invalidation triggers immediate rescan.
        cache.invalidate()
        cache.check(store, now=132.0)
        self.assertEqual(store.calls, 3)

    def test_cache_keys_on_archive_instance_and_surfaces_sqlite_error(self):
        cache = IntegrityScanCache(ttl_s=30.0)
        ok_store = _CountingArchive(issues=[])
        broken_store = _CountingArchive(error=sqlite3.OperationalError('locked'))
        self.assertEqual(cache.check(ok_store, now=10.0)['status'], 'online')
        res = cache.check(broken_store, now=11.0)
        self.assertEqual(res['status'], 'offline')
        self.assertIn('locked', res['reason'])

    def test_module_health_reuses_integrity_cache(self):
        cache = IntegrityScanCache(ttl_s=30.0)
        store = _CountingArchive(issues=[])
        module_health({'sources': {}}, {}, archive=store, integrity_cache=cache)
        module_health({'sources': {}}, {}, archive=store, integrity_cache=cache)
        self.assertEqual(store.calls, 1)


class MediaServiceTests(unittest.TestCase):
    def test_recorder_rejects_stop_when_inactive_and_shutdown_is_idempotent(self):
        recorder = MediaRecorder()
        self.assertFalse(recorder.is_active)
        with self.assertRaises(ControlRejection):
            recorder.stop(archive=_CountingArchive())
        recorder.shutdown()
        recorder.shutdown()

    def test_concurrent_stop_only_claims_recording_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'rec.mp4'
            path.write_bytes(b'fake-mp4-bytes')
            recorder = MediaRecorder()
            stop_event = threading.Event()
            worker = threading.Thread(target=stop_event.wait)
            worker.start()
            with recorder._lock:
                recorder._recording = {
                    'stop': stop_event,
                    'thread': worker,
                    'path': path,
                    'started': 0.0,
                    'meta': {'width': 4, 'height': 4},
                }
            archive = ArchiveStore(Path(tmp) / 'archive')
            outcomes: list[str] = []
            lock = threading.Lock()

            def call_stop():
                try:
                    recorder.stop(archive=archive)
                    tag = 'ok'
                except ControlRejection:
                    tag = 'rejected'
                with lock:
                    outcomes.append(tag)

            t1 = threading.Thread(target=call_stop)
            t2 = threading.Thread(target=call_stop)
            t1.start()
            t2.start()
            t1.join(timeout=5.0)
            t2.join(timeout=5.0)
            archive.close()
            self.assertEqual(sorted(outcomes), ['ok', 'rejected'])
            self.assertFalse(recorder.is_active)

    def test_inspection_status_and_bundle_archival(self):
        self.assertEqual(
            inspection_status_from_result('DETECTED', 'ABNORMAL', 'ANOMALY_SUSPECTED'),
            'ANOMALY_DETECTED',
        )
        self.assertEqual(
            inspection_status_from_result('DETECTED', 'NORMAL', 'NORMAL'),
            'COMPLETED',
        )
        self.assertEqual(
            inspection_status_from_result('NOT_DETECTED', 'UNKNOWN', 'UNKNOWN'),
            'FAILED',
        )
        with tempfile.TemporaryDirectory() as tmp:
            archive = ArchiveStore(Path(tmp) / 'archive')
            raw = Path(tmp) / 'raw.jpg'
            ann = Path(tmp) / 'ann.jpg'
            raw.write_bytes(b'raw-jpeg')
            ann.write_bytes(b'ann-jpeg')
            writes = []
            archive.upsert_mission('m_test', status='RUNNING', source_mode='KINEMATIC')
            status, ann_asset = archive_inspection_bundle(
                archive,
                inspection_id='insp_1',
                mission_id='m_test',
                device_id='T2',
                device_type='valve',
                payload={
                    'detection_status': 'DETECTED',
                    'device_state': 'ABNORMAL',
                    'diagnostic_status': 'ANOMALY_SUSPECTED',
                    'anomaly_type': 'VALVE_LEAK',
                    'confidence': 0.97,
                    'image_timestamp_sec': 12.5,
                },
                frame_id='camera_link',
                raw_image_path=raw,
                annotated_image_path=ann,
                on_write=lambda: writes.append(1),
            )
            self.assertEqual(status, 'ANOMALY_DETECTED')
            self.assertIsNotNone(ann_asset)
            self.assertEqual(len(writes), 1)
            mission = archive.mission('m_test')
            self.assertEqual(len(mission['inspections']), 1)
            self.assertEqual(len(mission['inspections'][0]['media']), 2)
            self.assertEqual(len(mission['inspections'][0]['detections']), 1)
            archive.close()


if __name__ == '__main__':
    unittest.main()
