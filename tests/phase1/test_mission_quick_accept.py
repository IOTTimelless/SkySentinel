"""Focused unit tests for InspectionMissionNode quick-accept START and pending-future cleanup."""
from __future__ import annotations

from pathlib import Path
from threading import Event, Lock
import time
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")
from sky_sentinel_mission.ros_interface.inspection_mission_node import InspectionMissionNode


def _make_stub_node(tmp_path: Path):
    cfg = tmp_path / "mission.yaml"
    cfg.write_text("mission_id: test_quick_accept\ntargets: []\n", encoding="utf-8")
    node = object.__new__(InspectionMissionNode)
    node._lock = Lock()
    node._stop_event = Event()
    node._mission_active = False
    node._mission_thread = None
    node._navigation_only = False
    node._require_navigation = False
    node._navigator = None
    node._mission_state = "IDLE"
    node._active_scheduler = None
    node._motion_interface = "unified"
    node._motion_cmd_client = MagicMock()
    node._perc_client = MagicMock()
    node._motion_exec_client = MagicMock()
    node.get_parameter = lambda name: SimpleNamespace(
        value=str(cfg if name == "mission_config" else tmp_path / "out")
    )
    node.get_logger = lambda: MagicMock()
    return node, cfg


class TestMissionQuickAccept(unittest.TestCase):
    def test_start_quick_accepts_and_rejects_duplicate(self):
        import tempfile

        with tempfile.TemporaryDirectory() as td:
            node, cfg = _make_stub_node(Path(td))
            started = Event()
            release = Event()

            def slow_run(_cfg_path, _out_dir):
                started.set()
                release.wait(timeout=3.0)
                return SimpleNamespace(mission_state="COMPLETED"), None

            node.run_mission_from_config = slow_run

            req = SimpleNamespace(command="START", mission_config_path=str(cfg))
            resp1 = SimpleNamespace(accepted=False, message="", current_state="")
            t0 = time.monotonic()
            out1 = InspectionMissionNode._handle_trigger(node, req, resp1)
            elapsed = time.monotonic() - t0

            self.assertTrue(out1.accepted)
            self.assertEqual(out1.current_state, "INSPECTING")
            self.assertEqual(out1.message, "mission_started")
            self.assertLess(elapsed, 0.5, "START must return immediately without blocking")
            self.assertTrue(started.wait(timeout=1.0))

            resp2 = SimpleNamespace(accepted=False, message="", current_state="")
            out2 = InspectionMissionNode._handle_trigger(node, req, resp2)
            self.assertFalse(out2.accepted)
            self.assertEqual(out2.message, "mission_already_running")

            worker = node._mission_thread
            release.set()
            worker.join(timeout=2.0)
            self.assertFalse(worker.is_alive())
            self.assertFalse(node._mission_active)
            self.assertIsNone(node._mission_thread)

    def test_call_motion_command_removes_pending_request_on_timeout(self):
        import tempfile

        with tempfile.TemporaryDirectory() as td:
            node, _ = _make_stub_node(Path(td))
            fut = MagicMock()
            fut.done.return_value = False
            node._motion_cmd_client.wait_for_service.return_value = True
            node._motion_cmd_client.call_async.return_value = fut

            ok, msg = InspectionMissionNode.call_motion_command(node, "HOVER", timeout_s=0.05)
            self.assertFalse(ok)
            self.assertEqual(msg, "motion_command_timeout:HOVER")
            node._motion_cmd_client.remove_pending_request.assert_called_once_with(fut)

    def test_call_perception_removes_pending_request_on_timeout(self):
        import tempfile

        with tempfile.TemporaryDirectory() as td:
            node, _ = _make_stub_node(Path(td))
            fut = MagicMock()
            fut.done.return_value = False
            node._perc_client.wait_for_service.return_value = True
            node._perc_client.call_async.return_value = fut
            target = SimpleNamespace(device_id="T1", device_type="valve")

            snap = InspectionMissionNode.call_perception(
                node, "insp_1", target, (0.0, 0.0, 1.5, 0.0), Path(td)
            )
            self.assertFalse(snap.success)
            self.assertEqual(snap.diagnostic_message, "perception_service_timeout")
            node._perc_client.remove_pending_request.assert_called_once_with(fut)

    def test_pause_resume_rejected_when_terminal_state(self):
        import tempfile

        with tempfile.TemporaryDirectory() as td:
            node, _ = _make_stub_node(Path(td))
            node._mission_active = True
            node._mission_state = "ABORTED"
            node._active_scheduler = MagicMock()
            for cmd in ("PAUSE", "RESUME"):
                req = SimpleNamespace(command=cmd, mission_config_path="")
                resp = SimpleNamespace(accepted=False, message="", current_state="")
                out = InspectionMissionNode._handle_trigger(node, req, resp)
                self.assertFalse(out.accepted)
                self.assertEqual(out.message, "mission_not_pausable_in_ABORTED")
                self.assertEqual(out.current_state, "ABORTED")

    def test_stop_worker_promptly_wakes_perception_wait(self):
        import tempfile
        from threading import Thread

        with tempfile.TemporaryDirectory() as td:
            node, _ = _make_stub_node(Path(td))
            fut = MagicMock()
            fut.done.return_value = False
            node._perc_client.wait_for_service.return_value = True
            node._perc_client.call_async.return_value = fut
            target = SimpleNamespace(device_id="T1", device_type="valve")

            t0 = time.monotonic()
            stopper = Thread(target=lambda: (time.sleep(0.05), InspectionMissionNode.stop_worker(node, timeout=1.0)))
            stopper.start()
            snap = InspectionMissionNode.call_perception(
                node, "insp_stop", target, (0.0, 0.0, 1.5, 0.0), Path(td)
            )
            elapsed = time.monotonic() - t0
            stopper.join(timeout=1.0)
            self.assertFalse(snap.success)
            self.assertLess(elapsed, 1.0, "stop_worker must abort camera/RPC wait promptly")


if __name__ == "__main__":
    unittest.main()
