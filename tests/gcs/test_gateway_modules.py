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

    def test_recover_requested_missions_and_promote_guards_terminal_state(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'archive'
            store = ArchiveStore(root)
            store.upsert_mission('m_req', status='REQUESTED', source_mode='KINEMATIC')
            store.upsert_mission('m_done', status='REQUESTED', source_mode='KINEMATIC')
            store.finish_mission('m_done', 'COMPLETED', ros_time=10.0)
            self.assertFalse(store.promote_mission_running('m_done'))
            self.assertEqual(store.mission('m_done')['status'], 'COMPLETED')
            self.assertTrue(store.promote_mission_running('m_req'))
            self.assertEqual(store.mission('m_req')['status'], 'RUNNING')

            # Simulate restart with a still-REQUESTED mission left open.
            store.upsert_mission('m_crashed_req', status='REQUESTED', source_mode='KINEMATIC')
            store.close()
            reopened = ArchiveStore(root)
            self.assertEqual(reopened.mission('m_crashed_req')['status'], 'INTERRUPTED')
            self.assertIsNotNone(reopened.mission('m_crashed_req')['ended_utc'])
            self.assertEqual(reopened.mission('m_req')['status'], 'INTERRUPTED')
            self.assertEqual(reopened.mission('m_done')['status'], 'COMPLETED')
            reopened.close()

    def test_recorder_uses_unique_temp_filenames_across_sessions(self):
        class _DummyWriter:
            def isOpened(self):
                return True
            def write(self, _frame):
                pass
            def release(self):
                pass

        class _DummyCv2:
            @staticmethod
            def VideoWriter(*_args, **_kwargs):
                return _DummyWriter()
            @staticmethod
            def VideoWriter_fourcc(*_args):
                return 0

        with tempfile.TemporaryDirectory() as tmp:
            recorder = MediaRecorder()
            base = Path(tmp) / 'recording.tmp.mp4'
            meta = {'available': True, 'width': 4, 'height': 4}
            source = {'sequence': 1}
            r1 = recorder.start(
                meta=meta, source=source, output_path=base,
                get_frame=lambda: (None, meta, source), cv2_mod=_DummyCv2, np_mod=object(),
            )
            recorder.shutdown()
            r2 = recorder.start(
                meta=meta, source=source, output_path=base,
                get_frame=lambda: (None, meta, source), cv2_mod=_DummyCv2, np_mod=object(),
            )
            recorder.shutdown()
            self.assertNotEqual(r1['path'], r2['path'])
            self.assertTrue(r1['path'].endswith('.mp4'))
            self.assertTrue(r2['path'].endswith('.mp4'))

    def test_payload_capture_invalidates_integrity_cache_without_inspect(self):
        from unittest.mock import patch
        import apps.ground_station.gateway.gateway as gw

        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            cache = IntegrityScanCache(ttl_s=60.0)
            counting = _CountingArchive(issues=[])
            # Prime cache via module_health and verify invalidate resets it.
            module_health({'sources': {}}, {}, archive=counting, integrity_cache=cache)
            self.assertEqual(counting.calls, 1)
            cache.check(store, now=100.0)
            node = object.__new__(gw.GatewayNode)
            node._camera_jpeg = lambda: (
                b'fake-jpeg', {'width': 4, 'height': 4},
                {'topic': '/drone/camera/image_raw', 'ros_time': 1.0, 'received_monotonic': 1.0, 'frame_id': 'cam'},
            )
            with patch.object(gw, 'archive', store), patch.object(gw, 'integrity_cache', cache):
                res = node.payload_capture({'device_id': 'T2', 'device_type': 'valve', 'inspect': False})
            self.assertIn('asset', res)
            self.assertIsNone(cache._result)
            store.close()

    def test_finish_mission_is_terminal_immutable_and_busy_timeout_set(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            busy_timeout = store._db.execute('PRAGMA busy_timeout').fetchone()[0]
            self.assertEqual(busy_timeout, 5000)
            store.upsert_mission('m_term', status='RUNNING', source_mode='KINEMATIC')
            store.finish_mission('m_term', 'ABORTED', ros_time=5.0)
            # Subsequent terminal finish must NOT overwrite ABORTED -> COMPLETED.
            store.finish_mission('m_term', 'COMPLETED', ros_time=9.0)
            row = store.mission('m_term')
            self.assertEqual(row['status'], 'ABORTED')
            self.assertEqual(row['ros_end'], 5.0)
            store.close()

    def test_late_perception_result_does_not_misattribute_across_missions(self):
        from types import SimpleNamespace
        from unittest.mock import MagicMock, patch
        import apps.ground_station.gateway.gateway as gw

        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            store.upsert_mission('m_A', status='RUNNING', source_mode='KINEMATIC')
            store.upsert_inspection(
                'insp_A', mission_id='m_A', device_id='T1', device_type='valve',
                status='CAPTURED', result={},
            )
            store.upsert_mission('m_B', status='RUNNING', source_mode='KINEMATIC')
            node = object.__new__(gw.GatewayNode)
            node.get_logger = lambda: MagicMock()

            def _make_msg(insp_id):
                return SimpleNamespace(
                    inspection_id=insp_id,
                    device_id='T1',
                    device_type='valve',
                    detection_status='DETECTED',
                    device_state='NORMAL',
                    anomaly_type='NONE',
                    diagnostic_status='NORMAL',
                    confidence=0.95,
                    diagnostic_message='ok',
                    image_timestamp=SimpleNamespace(sec=1, nanosec=0),
                    image_path='',
                    annotated_image_path='',
                    header=SimpleNamespace(frame_id='cam', stamp=SimpleNamespace(sec=1, nanosec=0)),
                )

            # Case 1: insp_A already belongs to m_A -> must stay bound to m_A even when m_B is active.
            with patch.object(gw, 'archive', store), patch.object(
                gw, 'snapshot', return_value={'mission_state': {'active': True, 'mission_id': 'm_B'}}
            ):
                node.perception_result(_make_msg('insp_A'))
            self.assertEqual(store.inspection_mission_id('insp_A'), 'm_A')

            # Case 2: unknown insp_orphan when mission_state is inactive -> stored with mission_id=None, not stolen.
            with patch.object(gw, 'archive', store), patch.object(
                gw, 'snapshot', return_value={'mission_state': {'active': False, 'mission_id': 'm_B'}}
            ):
                node.perception_result(_make_msg('insp_orphan'))
            self.assertIsNone(store.inspection_mission_id('insp_orphan'))
            store.close()


if __name__ == '__main__':
    unittest.main()
