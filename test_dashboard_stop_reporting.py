"""Offline STOP response investigation: fake transports and loopback only."""
import json
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import Mock, patch

import pytest

from voice_command import submit_intent_to_runtime
from voice_relay.server import VoiceRelayHandler


@pytest.mark.parametrize("bridge_ok,runtime_ok", [(True, True), (True, False), (False, True), (False, False)])
def test_stop_still_attempts_both_paths_and_does_not_hide_uncertainty(bridge_ok, runtime_ok):
    handler = object.__new__(VoiceRelayHandler)
    handler.path = "/stop"
    handler.send_json = Mock()
    handler.run_voice_command = Mock(return_value={"ok": runtime_ok, "stderr": "fixture timeout" if not runtime_ok else ""})
    bridge = {"ok": bridge_ok, "data": {"ok": bridge_ok, "stop_result": {"controller_gait_zero": bridge_ok}}}
    with patch("voice_relay.server.request_json", return_value=bridge) as request:
        handler.do_POST()
    request.assert_called_once()
    assert request.call_args.args[0] == "POST" and request.call_args.args[1].endswith("/stop")
    handler.run_voice_command.assert_called_once_with(command="Stop", execute=True)
    code, body = handler.send_json.call_args.args
    assert code == (200 if bridge_ok and runtime_ok else 500)
    assert body["ok"] is (bridge_ok and runtime_ok)
    assert body["robot_bridge"] is bridge


def test_runtime_can_accept_stop_before_submission_ack_times_out():
    accepted = threading.Event()
    release = threading.Event()
    class DelayedAck(BaseHTTPRequestHandler):
        def do_POST(self):
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            assert payload["intent"]["intent"] == "STOP"
            accepted.set()  # Represents completed fake STOP/zero processing.
            assert release.wait(2)
            body = json.dumps({"ok": True, "accepted": True}).encode()
            self.send_response(202)
            self.end_headers()
            try:
                self.wfile.write(body)
            except BrokenPipeError:
                pass  # The original client has already timed out.
        def log_message(self, *args):
            pass
    server = ThreadingHTTPServer(("127.0.0.1", 0), DelayedAck)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with pytest.raises(TimeoutError):
            submit_intent_to_runtime("Stop", {"intent": "STOP"},
                runtime_url=f"http://127.0.0.1:{server.server_address[1]}", timeout=.05)
        assert accepted.is_set()
    finally:
        release.set()
        server.shutdown()
        server.server_close()
        thread.join(2)


def test_nonzero_submission_exit_is_reported_even_after_a_fake_zero():
    handler = object.__new__(VoiceRelayHandler)
    process = subprocess.CompletedProcess([], 1, stdout="STOP accepted (fixture)", stderr="TimeoutError: timed out")
    with patch("voice_relay.server.subprocess.run", return_value=process):
        result = handler.run_voice_command("Stop", True)
    assert result["ok"] is False
    assert result["return_code"] == 1
    assert result["stderr"] == "TimeoutError: timed out"
