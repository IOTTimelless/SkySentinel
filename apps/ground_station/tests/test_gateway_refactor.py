"""Unit tests for gateway refactor: FlightLogArchive RLock, wiring, schema, and GCS_CORE_URL delegation."""
from __future__ import annotations

import base64
import json
import os
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch

from apps.ground_station.gateway import gateway as gw
from apps.ground_station.gateway.flightlog.archive import FlightLogArchive

ROOT = Path(__file__).resolve().parents[1]


class GatewayRefactorTest(unittest.TestCase):
    def test_flight_log_archive_thread_safe_concurrent_upsert_and_list(self):
        with tempfile.TemporaryDirectory() as tmp:
            arc = FlightLogArchive(Path(tmp) / "flight_logs.sqlite3")
            errors: list[Exception] = []

            def worker(idx: int) -> None:
                try:
                    for j in range(15):
                        rel = f"2026-12-24/t{idx}_{j}.ulg"
                        arc.upsert(
                            {
                                "relative_path": rel,
                                "filename": f"t{idx}_{j}.ulg",
                                "status": "COMPLETE",
                                "source": "PX4_ULOG",
                                "size_bytes": 128 + j,
                                "fields": ["x"],
                            },
                            session_id="sess-1",
                            mode="SITL_CONTROL",
                        )
                        _ = arc.list()
                except Exception as exc:
                    errors.append(exc)

            threads = [threading.Thread(target=worker, args=(i,)) for i in range(4)]
            for t in threads:
                t.start()
            for t in threads:
                t.join(timeout=10.0)
            rows = arc.list()
            arc.close()
            self.assertEqual(errors, [])
            self.assertEqual(len(rows), 60)

    def test_schema_covers_all_emitted_snapshot_keys(self):
        schema = json.loads((ROOT / "contracts" / "gcs_state.schema.json").read_text(encoding="utf-8"))
        props = set(schema["properties"].keys())
        expected = {
            "schema_version", "gateway", "sources", "motion", "odom", "pointcloud",
            "camera", "mission", "health", "map_slice", "trajectory", "world_trajectory",
            "map_layers_meta", "mission_state", "mission_request", "exploration",
            "map_handover", "perception_result", "clock", "imu", "mission_targets",
            "recording", "runtime", "mode",
        }
        self.assertTrue(expected.issubset(props), f"missing from schema: {sorted(expected - props)}")
        with patch.object(gw, "ROLE", "legacy"), patch.object(gw, "bridge", None):
            snap = gw.snapshot()
        self.assertTrue(set(snap.keys()).issubset(props), f"undocumented snapshot keys: {sorted(set(snap.keys()) - props)}")

    def test_gcs_core_url_delegation_and_fallback(self):
        core_requests: list[tuple[str, str]] = []
        bridge_requests: list[tuple[str, str]] = []

        raw_layer_bytes = bytes([255, 0, 100, 0])  # int8: [-1, 0, 100, 0]
        compressed_layer_b64 = base64.b64encode(zlib.compress(raw_layer_bytes)).decode("ascii")

        class CoreHandler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, obj: dict, code: int = 200):
                b = json.dumps(obj).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                core_requests.append(("GET", self.path))
                if self.path == "/api/state":
                    return self._send({"schema_version": "gcs.state.v1", "gateway": {"mode": "SITL_CONTROL", "source": "sky_sentinel_gcs_core", "session_id": "s-core"}, "sources": {}})
                if self.path == "/api/map/layers":
                    return self._send({
                        "available": True,
                        "source": "core",
                        "map_version": "v-core",
                        "width": 2,
                        "height": 2,
                        "layers": [{
                            "z_world": 1.5,
                            "data_b64": compressed_layer_b64,
                            "free_cells": 2,
                            "occupied_cells": 1,
                            "unknown_cells": 1,
                        }],
                    })
                if self.path == "/api/health":
                    return self._send({"ok": True, "system_state": "READY", "ros": True, "modules": {}})
                self._send({"error": "not found"}, 404)

            def do_POST(self):
                core_requests.append(("POST", self.path))
                size = int(self.headers.get("Content-Length", "0"))
                _ = json.loads(self.rfile.read(size))
                return self._send({"accepted": True, "delegated_to": "gcs_core", "path": self.path})

        class BridgeHandler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                bridge_requests.append(("GET", self.path))
                b = json.dumps({"schema_version": "gcs.state.v1", "gateway": {"mode": "SITL_CONTROL", "source": "python_bridge", "session_id": "s-core"}, "sources": {}}).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)

        core_srv = ThreadingHTTPServer(("127.0.0.1", 0), CoreHandler)
        bridge_srv = ThreadingHTTPServer(("127.0.0.1", 0), BridgeHandler)
        gw_srv = ThreadingHTTPServer(("127.0.0.1", 0), gw.Handler)
        for srv in (core_srv, bridge_srv, gw_srv):
            threading.Thread(target=srv.serve_forever, daemon=True).start()

        core_url = f"http://127.0.0.1:{core_srv.server_address[1]}"
        bridge_url = f"http://127.0.0.1:{bridge_srv.server_address[1]}"
        gw_port = gw_srv.server_address[1]

        class FakeRM:
            ALLOWED_PROFILES = list(gw.DEFAULT_ALLOWED_PROFILES)
            ALLOWED_MODES = list(gw.DEFAULT_ALLOWED_MODES)

            def __init__(self, b_url):
                self.bridge_url = b_url

            def status_dict(self):
                return {"runtime_state": "RUNNING", "session_id": "s-core", "active_mode": "SITL_CONTROL"}

        def req(method: str, path: str, body: dict | None = None):
            data = json.dumps(body).encode("utf-8") if body is not None else None
            headers = {"Host": f"127.0.0.1:{gw_port}"}
            if data is not None:
                headers["Content-Type"] = "application/json"
                headers["Content-Length"] = str(len(data))
            r = urllib.request.Request(f"http://127.0.0.1:{gw_port}{path}", data=data, headers=headers, method=method)
            try:
                with urllib.request.urlopen(r, timeout=3.0) as resp:
                    return resp.status, json.loads(resp.read().decode("utf-8"))
            except urllib.error.HTTPError as exc:
                return exc.code, json.loads(exc.read().decode("utf-8"))

        try:
            rm = FakeRM(bridge_url)
            with patch.object(gw, "ROLE", "resident"), \
                 patch.object(gw, "runtime_manager", rm), \
                 patch.object(gw, "archive", None), \
                 patch.object(gw, "archive_error", "disabled"):
                # 1) With GCS_CORE_URL set -> delegates to core_url
                with patch.dict(os.environ, {"GCS_CORE_URL": core_url}):
                    code, state_resp = req("GET", "/api/state")
                    self.assertEqual(code, 200)
                    self.assertEqual(state_resp["gateway"]["source"], "sky_sentinel_gcs_core")

                    code, layers_resp = req("GET", "/api/map/layers")
                    self.assertEqual(code, 200)
                    self.assertEqual(layers_resp["source"], "core")
                    self.assertTrue(layers_resp["available"])
                    self.assertEqual(len(layers_resp["layers"]), 1)
                    raw_b64 = layers_resp["layers"][0].get("raw_b64")
                    self.assertTrue(isinstance(raw_b64, str) and len(raw_b64) > 0)
                    self.assertEqual(base64.b64decode(raw_b64), raw_layer_bytes)

                    code, health_resp = req("GET", "/api/health")
                    self.assertEqual(code, 200)
                    self.assertTrue(health_resp["ok"])
                    self.assertIn("watchdog", health_resp)

                    code, plan_resp = req("POST", "/api/plan/path", {"waypoints": []})
                    self.assertEqual(code, 200)
                    self.assertEqual(plan_resp["delegated_to"], "gcs_core")

                    code, cmd_resp = req("POST", "/api/control/command", {"command": "HOVER"})
                    self.assertEqual(code, 200)
                    self.assertEqual(cmd_resp["delegated_to"], "gcs_core")

                self.assertEqual(bridge_requests, [])

                # 2) With GCS_CORE_URL unset -> clean fallback to bridge_url
                with patch.dict(os.environ, {"GCS_CORE_URL": ""}):
                    code, fallback_state = req("GET", "/api/state")
                    self.assertEqual(code, 200)
                    self.assertEqual(fallback_state["gateway"]["source"], "python_bridge")

                # 3) Error responses use error_envelope (error_code + error + accepted)
                code, err_resp = req("POST", "/api/unknown", {"x": 1})
                self.assertEqual(code, 404)
                self.assertEqual(err_resp["error_code"], "UNKNOWN_ENDPOINT")
                self.assertFalse(err_resp["accepted"])
        finally:
            for srv in (core_srv, bridge_srv, gw_srv):
                srv.shutdown()
                srv.server_close()


if __name__ == "__main__":
    unittest.main()
