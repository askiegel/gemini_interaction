"""Offline checks: admission hold blocks commands without hiding the UI."""

import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from voice_relay import server


class DashboardAdmissionHoldTests(unittest.TestCase):
    def setUp(self):
        self.handler = object.__new__(server.VoiceRelayHandler)
        self.handler.send_json = Mock()
        self.handler.read_json_body = Mock(side_effect=AssertionError("command body read"))

    def test_hold_and_explicit_read_only_setting(self):
        with tempfile.TemporaryDirectory() as directory:
            hold = Path(directory) / "hold"
            with patch.object(server, "ADMISSION_HOLD_DIR", hold), patch.object(
                server, "DASHBOARD_READ_ONLY", False
            ):
                self.assertFalse(server.dashboard_read_only())
                hold.mkdir()
                self.assertTrue(server.dashboard_read_only())
                (hold / "ALLOW_MISSION_SERVICES").touch()
                self.assertFalse(server.dashboard_read_only())
                with patch.object(server, "DASHBOARD_READ_ONLY", True):
                    self.assertTrue(server.dashboard_read_only())

    def test_commands_rejected_before_any_command_handling(self):
        with patch.object(server, "dashboard_read_only", return_value=True), patch.object(
            server, "request_json", side_effect=AssertionError("outbound request")
        ), patch.object(server.subprocess, "run", side_effect=AssertionError("subprocess")):
            for method, paths in (
                (self.handler.do_POST, (
                    "/command", "/conversation", "/stop", "/dashboard/find-marvin",
                    "/dashboard/navigation-goal", "/dashboard/mapping-control", "/unknown",
                )),
                (self.handler.do_PUT, ("/dashboard/config", "/unknown")),
            ):
                for path in paths:
                    with self.subTest(path=path):
                        self.handler.path = path
                        method()
                        code, payload = self.handler.send_json.call_args.args
                        self.assertEqual(code, 403)
                        self.assertFalse(payload["accepted"])
                        self.assertEqual(payload["mission_admission"], "blocked")
                        self.assertFalse(payload["motion_authorized"])
            self.handler.read_json_body.assert_not_called()

    def test_existing_dashboard_html_served_without_runtime(self):
        self.handler.path = "/"
        self.handler.wfile = io.BytesIO()
        self.handler.send_response = Mock()
        self.handler.send_header = Mock()
        self.handler.end_headers = Mock()
        with patch.object(server, "dashboard_read_only", return_value=True), patch.object(
            server, "request_json", side_effect=AssertionError("runtime request")
        ):
            self.handler.do_GET()
        self.handler.send_response.assert_called_once_with(200)
        self.assertEqual(self.handler.wfile.getvalue(), server.HTML_FILE.read_bytes())

    def test_status_reports_read_only_and_offline_runtime(self):
        offline = {"ok": False, "data": None, "error": "offline", "status_code": None}
        with patch.object(server, "dashboard_read_only", return_value=True), patch.object(
            server, "request_json", return_value=offline
        ):
            payload = self.handler.dashboard_status()
        self.assertTrue(payload["relay"]["read_only"])
        self.assertFalse(payload["runtime"]["connected"])
        self.assertEqual(payload["runtime"]["state"], "OFFLINE")

    def test_held_runtime_does_not_delay_live_camera_status(self):
        def telemetry(method, url, **kwargs):
            self.assertEqual(method, "GET")
            self.assertNotIn(":8770", url)
            if url == server.VISION_SERVER_URL:
                return {"ok": True, "data": {
                    "camera_running": True,
                    "camera_url": "http://robot:8091/camera/latest.jpg",
                    "detections": [],
                }, "error": None}
            return {"ok": True, "data": {"ok": True, "ros_ready": True}, "error": None}

        with patch.object(server, "mission_services_held", return_value=True), patch.object(
            server, "request_json", side_effect=telemetry
        ) as request:
            payload = self.handler.dashboard_status()
        self.assertEqual(request.call_count, 2)
        self.assertTrue(payload["vision"]["camera_running"])
        self.assertEqual(payload["vision"]["camera_url"], "http://robot:8091/camera/latest.jpg")
        self.assertEqual(payload["runtime"]["state"], "OFFLINE")
        self.assertTrue(payload["relay"]["read_only"])

    def test_read_only_polling_does_not_start_ros_probe(self):
        runtime = Mock()
        runtime.status.return_value = {"running": False}
        runtime.live_map_status.return_value = (503, {"runtime_active": False})
        runtime.live_pose_status.return_value = (503, {"runtime_active": False})
        with patch.object(server, "dashboard_read_only", return_value=True), patch.object(
            server, "get_tony2_mapping_runtime", return_value=runtime
        ), patch.object(self.handler, "mayday_mapping_navigation_active", return_value=(False, None)):
            self.handler.tony2_mapping_control_status()
            self.handler.tony2_live_mapping_map_status()
            self.handler.mapping_pose_status()
        runtime.ensure_probe.assert_not_called()
        runtime.start.assert_not_called()


if __name__ == "__main__":
    unittest.main()
