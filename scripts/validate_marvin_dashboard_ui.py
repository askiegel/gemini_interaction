#!/usr/bin/env python3
"""Offline browser validation: every HTTP request is intercepted by fixtures.

Run with an isolated Playwright install. No Runtime, robot, mission or service
endpoint is contacted. The recorded image is unchanged; timestamps are fixtures.
"""
import argparse
import copy
import hashlib
import json
import time
from pathlib import Path
from urllib.parse import urlparse

from playwright.sync_api import sync_playwright


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", required=True, type=Path)
    parser.add_argument("--tracking", required=True, type=Path)
    parser.add_argument("--status", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    root = Path(__file__).resolve().parents[1]
    recorded = json.loads(args.tracking.read_text())["observation"]["opencv_tracker"]
    camera = args.camera.read_bytes()
    status = json.loads(args.status.read_text())
    status["vision"]["detections"] = []
    status["vision"]["description"] = "Offline recorded camera / synthetic timing fixture"
    status["missions"]["active"] = None
    status["missions"]["queue_count"] = 0
    calls, errors, dialogs, checks, delayed = [], [], [], [], []
    state = {"mode": "valid", "freeze_stamp": None, "mission_failure": False}
    start = time.monotonic()
    base_stamp = int(recorded["source_frame_stamp_ns"])

    def current_stamp():
        if state["mode"] == "freeze":
            return state["freeze_stamp"]
        # One shared 10 Hz camera publisher, not a new frame for each HTTP read.
        return base_stamp + int((time.monotonic() - start) * 10) * 100000000

    def handle(route):
        req = route.request
        path = urlparse(req.url).path
        calls.append({"path": path, "method": req.method, "body": req.post_data})
        if path in ("/", "/index.html"):
            return route.fulfill(body=(root / "voice_relay/index.html").read_bytes(), content_type="text/html")
        if path in ("/operator_console.js", "/operator_console.css", "/marvin_tracking.js"):
            return route.fulfill(body=(root / "voice_relay" / path[1:]).read_bytes(),
                content_type="text/css" if path.endswith(".css") else "application/javascript")
        if path == "/dashboard/camera-frame":
            stamp = current_stamp()
            return route.fulfill(body=camera, content_type="image/jpeg", headers={
                "X-Mayday-Source-Stamp-Sec": str(stamp // 1000000000),
                "X-Mayday-Source-Stamp-Nanosec": str(stamp % 1000000000), "Cache-Control": "no-store"})
        if path == "/dashboard/marvin-tracking":
            tracker = {"source": "runtime_opencv_marvin", "diagnostic_only": True,
                "source_frame_stamp_ns": str(current_stamp()), "age_ms": 0,
                "max_age_ms": 500, "bbox": recorded["bbox"], "quality": recorded["quality"],
                "image_width": recorded["image_width"], "image_height": recorded["image_height"]}
            if state["mode"] in {"lost", "reacquire", "no_tracking"}:
                tracker = None
            elif state["mode"] == "stale":
                tracker["age_ms"] = 501
            elif state["mode"] == "mismatch":
                tracker["source_frame_stamp_ns"] = str(current_stamp() + 1000000000)
            elif state["mode"] == "delay":
                delayed.append((route, tracker))
                return
            return route.fulfill(json={"tracker": tracker})
        if path == "/dashboard/status":
            return route.fulfill(json=copy.deepcopy(status))
        if path == "/conversation":
            body = json.loads(req.post_data)
            return route.fulfill(json={"ok": True, "reply": "Offline fixture only", "mission_submitted": True,
                "mission_submission": {"mission": {"mission_id": "voice-fixture", "mission_type": "FIND_OBJECT",
                    "target": "marvin", "marvin_open_space_confirmed": body.get("execute") is True}}})
        if path == "/dashboard/find-marvin":
            body = json.loads(req.post_data)
            return route.fulfill(status=503 if state["mission_failure"] else 202,
                json={"ok": not state["mission_failure"], "accepted": not state["mission_failure"],
                    "mission": {"mission_id": "fixture-only", "mission_type": "FIND_OBJECT", "target": "marvin",
                        "marvin_open_space_confirmed": state.get("accepted_override", body.get("execute") is True)},
                    "error": "Fixture rejection"})
        if path == "/stop":
            return route.fulfill(json={"ok": True, "stopped": True})
        return route.fulfill(json={"ok": False, "error": "Offline fixture: subsystem not active"})

    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True)
        page = browser.new_page(viewport={"width": 1440, "height": 1100}, device_scale_factor=1)
        page.set_default_timeout(10000)
        page.add_init_script("""window.SpeechRecognition = class {
            constructor() { window.fixtureRecognition = this; }
            start() { this.onresult({results: [[{transcript: 'Mayday find Marvin', confidence: 1}]]}); this.onend(); }
        };""")
        page.route("**/*", handle)
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("dialog", lambda dialog: (dialogs.append(dialog.message), dialog.accept()))
        page.goto("http://mayday-fixture.invalid/", wait_until="domcontentloaded")
        overlay = page.locator("#marvinTrackingOverlay")
        try:
            page.wait_for_function("document.querySelector('#marvinTrackingOverlay')?.dataset.tracking === 'current'")
        except Exception:
            print(json.dumps({"errors": errors, "calls": calls[-25:],
                "image": page.locator("#cameraImage").evaluate("e => ({src:e.src, complete:e.complete,w:e.naturalWidth,css:e.style.cssText})")}, indent=2))
            page.screenshot(path=str(args.out / "failure.png"), full_page=True)
            raise
        checks.append("Current OpenCV tracking renders on the unchanged recorded camera image")
        stage = page.locator("#cameraImage").locator("..")
        stage.scroll_into_view_if_needed()
        stage.screenshot(path=str(args.out / "marvin-green-dashed.png"))
        page.screenshot(path=str(args.out / "dashboard-desktop.png"), full_page=True)

        for mode in ("lost", "stale", "mismatch", "reacquire", "no_tracking"):
            state["mode"] = mode
            page.wait_for_function("document.querySelector('#marvinTrackingOverlay').dataset.tracking === 'hidden'")
            page.wait_for_timeout(300)
            assert overlay.get_attribute("data-tracking") == "hidden", mode
            assert page.locator("#cameraImage").evaluate("img => img.complete && img.naturalWidth === 640")
            checks.append(mode + " hides box while ordinary camera remains operational")
            state["mode"] = "valid"
            page.wait_for_function("document.querySelector('#marvinTrackingOverlay').dataset.tracking === 'current'")
        checks.append("Reacquisition requires valid tracker telemetry before redisplaying")

        state["mode"] = "delay"
        page.wait_for_timeout(1000)
        assert overlay.get_attribute("data-tracking") == "hidden", overlay.evaluate("e => ({...e.dataset})")
        assert delayed
        checks.append("Delayed tracking response cannot keep previous box visible")
        # Release only the expired request. A later UI poll may already be
        # waiting; releasing that genuinely fresh response would be recovery.
        route, tracker = delayed.pop(0)
        route.fulfill(json={"tracker": tracker})
        page.wait_for_timeout(100)
        assert overlay.get_attribute("data-tracking") == "hidden", overlay.evaluate("e => ({...e.dataset})")
        checks.append("Late tracking response cannot revive expired evidence")
        state["mode"] = "valid"
        held = delayed[:]
        delayed.clear()
        for route, tracker in held:
            route.fulfill(json={"tracker": tracker})
        page.wait_for_function("document.querySelector('#marvinTrackingOverlay').dataset.tracking === 'current'")

        state["freeze_stamp"] = current_stamp()
        state["mode"] = "freeze"
        page.wait_for_timeout(1000)
        assert overlay.get_attribute("data-tracking") == "hidden"
        checks.append("Frozen camera identity expires despite fresh HTTP and tracking polls")
        state["mode"] = "valid"
        page.wait_for_function("document.querySelector('#marvinTrackingOverlay').dataset.tracking === 'current'")
        for width in (390, 900, 1440):
            page.set_viewport_size({"width": width, "height": 1100})
            page.wait_for_function("document.querySelector('#marvinTrackingOverlay').dataset.tracking === 'current'")
            metrics = page.evaluate("""() => {
                const image = document.querySelector('#cameraImage').getBoundingClientRect();
                const canvas = document.querySelector('#marvinTrackingOverlay').getBoundingClientRect();
                return {image: {x:image.x,y:image.y,width:image.width,height:image.height},
                    canvas: {x:canvas.x,y:canvas.y,width:canvas.width,height:canvas.height}};
            }""")
            for key in ("x", "y", "width", "height"):
                assert abs(metrics["image"][key] - metrics["canvas"][key]) < 1, metrics
            checks.append(f"Image and overlay align after resize to {width}px")
        stage.screenshot(path=str(args.out / "marvin-resized.png"))

        page.locator("#liveMode").check()
        assert dialogs == [], dialogs
        checks.append("Live-mode opt-in remains, without stable-surface popup")
        page.locator("#liveMode").uncheck()
        page.evaluate("sendCommand('Mayday, find Marvin.')")
        voice = [c for c in calls if c["path"] == "/conversation" and c["method"] == "POST"]
        assert len(voice) == 1 and json.loads(voice[0]["body"])["execute"] is False
        checks.append("Dry-run remains the default and does not silently authorize execution")
        page.locator("#liveMode").check()
        page.evaluate("sendCommand('Mayday, find Marvin.')")
        voice = [c for c in calls if c["path"] == "/conversation" and c["method"] == "POST"]
        assert len(voice) == 2 and json.loads(voice[-1]["body"])["execute"] is True
        checks.append("Existing text/voice submission path sends exactly one opted-in request")
        assert page.locator("#marvinOpenSpaceConfirmed").count() == 0
        checks.append("Separate open-space checkbox and authorization state removed")
        for channel in ("button", "text", "voice"):
            if channel == "button":
                page.locator("#findMarvinButton").click()
            elif channel == "text":
                page.locator("#manualCommand").fill("Mayday find Marvin")
                page.locator("#sendButton").click()
            else:
                page.locator("#listenButton").click()
            page.wait_for_timeout(350)
            submission = [c for c in calls if c["path"] == ("/dashboard/find-marvin" if channel == "button" else "/conversation")][-1]
            body = json.loads(submission["body"])
            assert body["execute"] is True and "marvin_open_space_confirmed" not in body
            assert "enabled" in page.locator("#findMarvinConfirmation").inner_text()
            checks.append(channel + " uses Live Motion command authorization and shows accepted setting")
        state["accepted_override"] = False
        page.locator("#findMarvinButton").click()
        page.wait_for_timeout(350)
        assert "disabled" in page.locator("#findMarvinConfirmation").inner_text()
        checks.append("Dashboard displays actual Runtime setting")
        state.pop("accepted_override")
        page.locator("#liveMode").uncheck()
        page.evaluate("sendCommand('Mayday find Marvin')")
        assert "disabled" in page.locator("#findMarvinConfirmation").inner_text()
        checks.append("No Live Motion means no open-space authorization")
        page.locator("#liveMode").check()
        state["mission_failure"] = True
        before = len([c for c in calls if c["path"] == "/dashboard/find-marvin"])
        page.locator("#findMarvinButton").click()
        page.wait_for_timeout(1000)
        assert len([c for c in calls if c["path"] == "/dashboard/find-marvin"]) == before + 1
        checks.append("Rejected mission is not retried")
        page.locator("#findMarvinButton").locator("..").locator("..").screenshot(path=str(args.out / "simplified-find-marvin.png"))
        page.reload(wait_until="domcontentloaded")
        assert not page.locator("#liveMode").is_checked()
        checks.append("Reload preserves Live Motion opt-in")
        page.locator("#stopButton").click()
        page.wait_for_timeout(300)
        assert len([c for c in calls if c["path"] == "/stop" and c["method"] == "POST"]) == 1
        assert dialogs == ["Send an immediate stop request to the robot?"]
        checks.append("Existing STOP confirmation and exactly-one STOP request remain functional")
        assert not errors, errors
        browser.close()

    result = {"passed": len(checks), "checks": checks, "browser_errors": errors,
        "all_network_requests_intercepted": True, "physical_motion": False,
        "camera_fixture": str(args.camera), "camera_sha256": hashlib.sha256(camera).hexdigest(),
        "tracker_fixture": str(args.tracking), "bbox": recorded["bbox"],
        "timing": "Synthetic advancing source timestamps; not a new live tracking observation",
        "requests": calls}
    (args.out / "browser-validation.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({"passed": len(checks), "browser_errors": errors, "output": str(args.out)}))


if __name__ == "__main__":
    main()
