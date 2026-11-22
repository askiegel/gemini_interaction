"""Offline telemetry/relay tests. All network dependencies are fakes."""
import copy
import io
from email.message import Message
from unittest.mock import Mock, patch

import pytest

from marvin_tracking_display import display_snapshot
from tracking_state import build_tracking_state
from runtime_reporting import status_summary
from voice_relay.server import VoiceRelayHandler


def observation():
    return {"behavior": "FIND_OBJECT", "state": "ALIGNING", "target": "marvin",
            "source_frame_stamp_ns": 1792189147522410545,
            "opencv_tracker": {"active": True, "matched": True, "quality": .9987,
                "threshold": .8, "bbox": {"x1": 162, "y1": 0, "x2": 442, "y2": 393},
                "image_width": 640, "image_height": 480,
                "source_frame_stamp_ns": 1792189147522410545,
                "received_monotonic_seconds": 100.0}}


def test_original_receipt_ages_without_new_tracking_and_preserves_ns_precision():
    original = observation()
    before = copy.deepcopy(original)
    tracking = build_tracking_state(original)
    assert original == before
    assert display_snapshot(tracking, now=100.1)["age_ms"] == pytest.approx(100)
    assert display_snapshot(tracking, now=100.4)["age_ms"] == pytest.approx(400)
    assert display_snapshot(tracking, now=100.5) is None
    assert display_snapshot(tracking, now=99) is None
    with patch("marvin_tracking_display.time.monotonic", return_value=100.1):
        displayed = status_summary({"tracking": tracking})["tracking"]["marvin_tracker"]
    assert displayed["source_frame_stamp_ns"] == "1792189147522410545"
    assert displayed["bbox"] == original["opencv_tracker"]["bbox"]
    assert "received_monotonic_seconds" not in displayed


@pytest.mark.parametrize("field,value", [
    ("active", False), ("matched", False), ("quality", .79), ("quality", float("nan")),
    ("threshold", None), ("source_frame_stamp_ns", 1), ("received_monotonic_seconds", None),
    ("image_width", 0), ("bbox", {"x1": -1, "y1": 0, "x2": 2, "y2": 3}),
])
def test_invalid_tracker_never_reuses_previous_box(field, value):
    previous = build_tracking_state(observation())
    current = observation()
    current["opencv_tracker"][field] = value
    assert build_tracking_state(current, previous)["marvin_tracker"] is None


@pytest.mark.parametrize("state", ["REACQUIRE", "SEARCHING", "BLOCKED", "STOPPED", "SAFE_APPROACH_COMPLETE"])
def test_nontracking_states_clear_even_if_old_tracker_is_attached(state):
    previous = build_tracking_state(observation())
    current = observation()
    current["state"] = state
    assert build_tracking_state(current, previous)["marvin_tracker"] is None


@pytest.mark.parametrize("flag", ["identity_mismatch", "identity_ambiguous", "identity_reacquisition_pending"])
def test_identity_failure_hides_display(flag):
    current = observation()
    current[flag] = True
    assert build_tracking_state(current)["marvin_tracker"] is None


def test_reacquisition_requires_a_new_valid_opencv_result():
    previous = build_tracking_state(observation())
    lost = build_tracking_state({"behavior": "FIND_OBJECT", "target": "marvin", "state": "REACQUIRE"}, previous)
    assert lost["marvin_tracker"] is None
    semantic_only = build_tracking_state({"behavior": "FIND_OBJECT", "target": "marvin", "state": "ALIGNING"}, lost)
    assert semantic_only["marvin_tracker"] is None
    new = observation()
    new["source_frame_stamp_ns"] += 10
    new["opencv_tracker"]["source_frame_stamp_ns"] += 10
    assert build_tracking_state(new, semantic_only)["marvin_tracker"] is not None


def test_unrelated_yolo_target_is_not_marvin():
    current = observation()
    current["target"] = "teddy bear"
    assert build_tracking_state(current)["marvin_tracker"] is None


def handler(path):
    h = object.__new__(VoiceRelayHandler)
    h.path = path
    h.send_json = Mock()
    return h


@pytest.mark.parametrize("running,active", [(True, True), (True, False), (False, True)])
def test_tracking_endpoint_is_only_one_read_only_runtime_request(running, active):
    h = handler("/dashboard/marvin-tracking")
    t = {"diagnostic_only": True}
    runtime = {"running": running, "tracking": {"marvin_tracker": t},
        "active_mission": {"mission_type": "FIND_OBJECT", "target": "marvin", "status": "ACTIVE"} if active else None}
    with patch("voice_relay.server.request_json", return_value={"ok": True, "data": {
        "robot_id": "mayday", "tracker": t if running and active else None}}) as request:
        h.do_GET()
    request.assert_called_once_with("GET", "http://127.0.0.1:8770/find-marvin/robots/mayday/tracking", timeout=.5)
    assert h.send_json.call_args[0][1] == {"tracker": t if running and active else None}


def test_tracking_endpoint_loss_clears_display():
    h = handler("/dashboard/marvin-tracking")
    with patch("voice_relay.server.request_json", return_value={"ok": False, "data": None}):
        h.do_GET()
    h.send_json.assert_called_once_with(200, {"tracker": None})


def test_camera_proxy_preserves_original_bytes_headers_and_ignores_client_url():
    h = handler("/dashboard/camera-frame?url=http://untrusted.example")
    h.wfile = io.BytesIO()
    h.send_response = Mock(); h.send_header = Mock(); h.end_headers = Mock()
    headers = Message()
    headers["Content-Type"] = "image/jpeg"
    headers["X-Mayday-Source-Stamp-Sec"] = "1792189147"
    headers["X-Mayday-Source-Stamp-Nanosec"] = "522410545"
    response = Mock(headers=headers)
    response.read.return_value = b"original-jpeg-bytes"
    context = Mock()
    context.__enter__ = Mock(return_value=response)
    context.__exit__ = Mock(return_value=False)
    opener = Mock()
    opener.open.return_value = context
    with patch("voice_relay.server.ConfigurationManager") as config, patch("voice_relay.server.urllib.request.build_opener", return_value=opener):
        config.return_value.camera_relay_url = "http://fixture-camera/camera/latest.jpg"
        h.do_GET()
    req = opener.open.call_args[0][0]
    assert req.full_url == "http://fixture-camera/camera/latest.jpg"
    assert req.method == "GET"
    assert h.wfile.getvalue() == b"original-jpeg-bytes"
    h.send_header.assert_any_call("X-Mayday-Source-Stamp-Nanosec", "522410545")
    h.send_header.assert_any_call("Cache-Control", "no-store")
    h.send_json.assert_not_called()


def test_camera_failure_is_a_display_failure_only():
    h = handler("/dashboard/camera-frame")
    with patch("voice_relay.server.urllib.request.build_opener") as opener:
        opener.return_value.open.side_effect = OSError("camera offline")
        h.do_GET()
    h.send_json.assert_called_once_with(503, {"ok": False, "error": "camera_frame_unavailable"})
