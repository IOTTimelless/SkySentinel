"""DB-verified regression tests for end-to-end PerceptionResult mission_id correlation."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import apps.ground_station.gateway.gateway as gw
from apps.ground_station.gateway.archive_store import ArchiveStore


def _make_result_msg(inspection_id: str, mission_id: str = '', device_id: str = 'T1'):
    return SimpleNamespace(
        inspection_id=inspection_id,
        mission_id=mission_id,
        device_id=device_id,
        device_type='valve',
        detection_status='DETECTED',
        device_state='NORMAL',
        anomaly_type='NONE',
        diagnostic_status='NORMAL',
        confidence=0.95,
        diagnostic_message='ok',
        image_timestamp=SimpleNamespace(sec=10, nanosec=500000000),
        image_path='',
        annotated_image_path='',
        header=SimpleNamespace(frame_id='camera_link', stamp=SimpleNamespace(sec=10, nanosec=500000000)),
    )


def _make_gateway_stub():
    node = object.__new__(gw.GatewayNode)
    logger = MagicMock()
    node.get_logger = lambda: logger
    return node, logger


class PerceptionCorrelationTests(unittest.TestCase):
    def test_normal_mission_result_archived_with_exact_mission_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            store.upsert_mission('m_normal', status='RUNNING', source_mode='KINEMATIC')
            node, _ = _make_gateway_stub()
            with patch.object(gw, 'archive', store):
                node.perception_result(_make_result_msg('insp_normal', mission_id='m_normal'))
            self.assertEqual(store.inspection_mission_id('insp_normal'), 'm_normal')
            mission = store.mission('m_normal')
            self.assertEqual(len(mission['inspections']), 1)
            self.assertEqual(len(mission['inspections'][0]['detections']), 1)
            store.close()

    def test_manual_capture_without_mission_id_never_binds_to_active_mission(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            store.upsert_mission('m_active', status='RUNNING', source_mode='KINEMATIC')
            node, logger = _make_gateway_stub()
            with patch.object(gw, 'archive', store), patch.object(
                gw, 'snapshot', return_value={'mission_state': {'active': True, 'mission_id': 'm_active'}}
            ):
                node.perception_result(_make_result_msg('insp_manual', mission_id=''))
            self.assertIsNone(store.inspection_mission_id('insp_manual'))
            self.assertEqual(len(store.mission('m_active')['inspections']), 0)
            logger.warning.assert_called()
            store.close()

    def test_cancelled_task_a_late_result_never_attaches_to_task_b(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            store.upsert_mission('m_A', status='RUNNING', source_mode='KINEMATIC')
            store.finish_mission('m_A', 'CANCELLED', ros_time=5.0)
            store.upsert_mission('m_B', status='RUNNING', source_mode='KINEMATIC')
            node, _ = _make_gateway_stub()
            with patch.object(gw, 'archive', store), patch.object(
                gw, 'snapshot', return_value={'mission_state': {'active': True, 'mission_id': 'm_B'}}
            ):
                node.perception_result(_make_result_msg('insp_late_A', mission_id='m_A'))
            self.assertEqual(store.inspection_mission_id('insp_late_A'), 'm_A')
            self.assertEqual(len(store.mission('m_B')['inspections']), 0)
            self.assertEqual(len(store.mission('m_A')['inspections']), 1)
            store.close()

    def test_duplicate_result_for_same_inspection_id_does_not_duplicate_rows(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            store.upsert_mission('m_dup', status='RUNNING', source_mode='KINEMATIC')
            node, _ = _make_gateway_stub()
            msg = _make_result_msg('insp_dup', mission_id='m_dup')
            with patch.object(gw, 'archive', store):
                node.perception_result(msg)
                node.perception_result(msg)
            insp_count = store._db.execute(
                'SELECT COUNT(*) FROM inspection_records WHERE inspection_id=?', ('insp_dup',)
            ).fetchone()[0]
            det_count = store._db.execute(
                'SELECT COUNT(*) FROM detection_results WHERE inspection_id=?', ('insp_dup',)
            ).fetchone()[0]
            self.assertEqual(insp_count, 1)
            self.assertEqual(det_count, 1)
            store.close()

    def test_unknown_mission_id_is_logged_and_recorded_without_crash(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = ArchiveStore(Path(tmp) / 'archive')
            store.upsert_mission('m_real', status='RUNNING', source_mode='KINEMATIC')
            node, logger = _make_gateway_stub()
            with patch.object(gw, 'archive', store):
                node.perception_result(_make_result_msg('insp_unknown', mission_id='m_does_not_exist'))
            self.assertIsNone(store.inspection_mission_id('insp_unknown'))
            self.assertEqual(len(store.mission('m_real')['inspections']), 0)
            event = store._db.execute(
                "SELECT event_type, payload_json FROM event_records WHERE inspection_id=?",
                ('insp_unknown',),
            ).fetchone()
            self.assertIsNotNone(event)
            self.assertEqual(event[0], 'perception_unknown_mission_id')
            self.assertIn('m_does_not_exist', event[1])
            logger.warning.assert_called()
            store.close()

    def test_restart_preserves_historical_mission_and_perception_association(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'archive'
            store = ArchiveStore(root)
            store.upsert_mission('m_hist', status='RUNNING', source_mode='KINEMATIC')
            node, _ = _make_gateway_stub()
            with patch.object(gw, 'archive', store):
                node.perception_result(_make_result_msg('insp_hist', mission_id='m_hist'))
            store.close()

            reopened = ArchiveStore(root)
            self.assertEqual(reopened.mission('m_hist')['status'], 'INTERRUPTED')
            self.assertEqual(reopened.inspection_mission_id('insp_hist'), 'm_hist')
            self.assertEqual(len(reopened.mission('m_hist')['inspections']), 1)
            self.assertEqual(len(reopened.mission('m_hist')['inspections'][0]['detections']), 1)
            reopened.close()


if __name__ == '__main__':
    unittest.main()
