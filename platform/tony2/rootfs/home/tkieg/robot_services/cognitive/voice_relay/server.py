#!/usr/bin/env python3

import json
import http.client
import math
import logging
import uuid
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from urllib.parse import parse_qs, quote, urlparse, urlencode


PROJECT_DIR = Path(__file__).resolve().parents[1]

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))


from config.config_manager import ConfigurationManager
from conversation_manager import ConversationError
from conversation_service import create_conversation_service
from voice_relay.lidar_sectors import lidar_sector_payload
from voice_relay.passive_camera_display import PassiveCameraDisplay
from voice_relay.robot_sensors import (
    CameraJpegBodyTimeout, RobotSensors, camera_failure_record, FAILURES as SENSOR_FAILURES,
)

_ROBOT_SENSORS = RobotSensors()
_PASSIVE_CAMERA_DISPLAY = PassiveCameraDisplay()
_CAMERA_LOG = logging.getLogger(__name__)


def log_camera_failure(exc, robot, diagnostics, request_id):
    # Logging must never replace the existing camera failure response.
    try:
        record = camera_failure_record(exc, robot, diagnostics, request_id)
    except Exception:
        record = dict(event="camera_proxy_failure", robot_id=robot, request_id=request_id,
                      exception_type=type(exc).__name__, diagnostic_unavailable=True)
    _CAMERA_LOG.warning("camera_proxy_failure %s", json.dumps(record, sort_keys=True, default=str))



HOST = "0.0.0.0"
PORT = 8765

DASHBOARD_READ_ONLY = os.getenv("MAYDAY_DASHBOARD_READ_ONLY") == "1"
ADMISSION_HOLD_DIR = Path("/var/lib/mayday/admission-hold")


def mission_services_held():
    return (
        ADMISSION_HOLD_DIR.exists()
        and not (ADMISSION_HOLD_DIR / "ALLOW_MISSION_SERVICES").exists()
    )


def dashboard_read_only():
    """Keep the operator interface available while mission admission is held."""
    return DASHBOARD_READ_ONLY or mission_services_held()

HTML_FILE = Path(__file__).resolve().parent / "index.html"
OPERATOR_CSS_FILE = (
    Path(__file__).resolve().parent
    / "operator_console.css"
)
OPERATOR_JS_FILE = (
    Path(__file__).resolve().parent
    / "operator_console.js"
)
MARVIN_TRACKING_JS_FILE = Path(__file__).resolve().parent / "marvin_tracking.js"
SOUND_DIRECTION_JS_FILE = Path(__file__).resolve().parent / "sound_direction.js"
SOUND_DIRECTION_CSS_FILE = Path(__file__).resolve().parent / "sound_direction.css"
SPOKEN_EXCHANGE_JS_FILE = Path(__file__).resolve().parent / 'spoken_exchange.js'

COGNITIVE_RUNTIME_URL = os.getenv(
    "COGNITIVE_RUNTIME_URL",
    "http://127.0.0.1:8770",
).rstrip("/")

VISION_SERVER_URL = os.getenv(
    "VISION_SERVER_URL",
    "http://127.0.0.1:8000/detections/latest",
)
FIND_OBJECT_PREVIEW_TIMEOUT_SECONDS = 25.0

ROBOT_BRIDGE_URL = (
    ConfigurationManager()
    .robot_bridge_url
    .rstrip("/")
)


_CONVERSATION_SERVICE = None
_CONVERSATION_SERVICE_LOCK = Lock()
_CONVERSATION_VIEWS = {}
_CONVERSATION_VIEWS_LOCK = Lock()
_ROBOT_SPEECH_SUBMITTER = None
_ONBOARD_VOICE = None
_ONBOARD_VOICE_LOCK = Lock()
_ONBOARD_SPEAKER = None
_ONBOARD_SPEAKER_LOCK = Lock()
_DIRECTION_DISPLAY = None
_DIRECTION_DISPLAY_LOCK = Lock()
_JACKIE_DIRECTION_DISPLAY = None
_JACKIE_DIRECTION_DISPLAY_LOCK = Lock()
_LEGACY_PLAYBACK_LOCK = Lock()
_LEGACY_PLAYBACK_GENERATION = 0
_LEGACY_PLAYBACK_ACTIVE = 0
_SPOKEN_EXCHANGE = None
_SPOKEN_EXCHANGE_LOCK = Lock()
_DUAL_CONTROLS = None
_DUAL_CONTROLS_LOCK = Lock()
_JACKIE_SPEAKER = None
_JACKIE_SPEAKER_LOCK = Lock()


def get_spoken_exchange():
    global _SPOKEN_EXCHANGE
    with _SPOKEN_EXCHANGE_LOCK:
        if _SPOKEN_EXCHANGE is None:
            from robot_spoken_exchange import SpokenExchange
            from onboard_speech import OnboardSpeechChannel
            provider = get_conversation_service().conversation_manager.provider
            jackie = get_jackie_speaker()
            _SPOKEN_EXCHANGE = SpokenExchange(provider,
                {'mayday': get_onboard_speaker(), 'jackie': jackie},
                {'mayday': get_direction_display(), 'jackie': get_jackie_direction_display()},
                Path.home() / 'mayday_acceptance_runs' / 'spoken-communication')
        return _SPOKEN_EXCHANGE


def get_onboard_speaker():
    global _ONBOARD_SPEAKER
    with _ONBOARD_SPEAKER_LOCK:
        if _ONBOARD_SPEAKER is None:
            from onboard_speech import OnboardSpeechChannel
            _ONBOARD_SPEAKER = OnboardSpeechChannel(
                "/home/ubuntu/mayday_voice_releases/onboard-voice-20261024T014901Z/onboard_speech.py",
                "/home/ubuntu/mayday_voice_releases/onboard-voice-20261024T014901Z/tts-root")
        return _ONBOARD_SPEAKER


def get_direction_display():
    global _DIRECTION_DISPLAY
    from respeaker_direction import DirectionDisplay
    def playback():
        current = get_onboard_speaker().playback_snapshot()
        with _LEGACY_PLAYBACK_LOCK:
            return dict(generation=current['generation'] + _LEGACY_PLAYBACK_GENERATION,
                        active=current['active'] or _LEGACY_PLAYBACK_ACTIVE > 0)
    with _DIRECTION_DISPLAY_LOCK:
        if _DIRECTION_DISPLAY is None:
            _DIRECTION_DISPLAY = DirectionDisplay(playback)
        return _DIRECTION_DISPLAY


def get_jackie_direction_display():
    global _JACKIE_DIRECTION_DISPLAY
    with _JACKIE_DIRECTION_DISPLAY_LOCK:
        from jackie_direction import make_display, update_calibration
        if _JACKIE_DIRECTION_DISPLAY is None:
            _JACKIE_DIRECTION_DISPLAY = make_display()
        _JACKIE_DIRECTION_DISPLAY.playback = get_jackie_speaker().playback_snapshot
        update_calibration(_JACKIE_DIRECTION_DISPLAY)
        return _JACKIE_DIRECTION_DISPLAY


def get_onboard_voice():
    global _ONBOARD_VOICE
    with _ONBOARD_VOICE_LOCK:
        if _ONBOARD_VOICE is None:
            from onboard_voice_control import OnboardVoiceControl
            _ONBOARD_VOICE = OnboardVoiceControl(get_conversation_service(),
                speaker=get_onboard_speaker(), known_identities=dashboard_robot_identities())
        return _ONBOARD_VOICE



def get_jackie_speaker():
    global _JACKIE_SPEAKER
    with _JACKIE_SPEAKER_LOCK:
        if _JACKIE_SPEAKER is None:
            from onboard_speech import OnboardSpeechChannel
            _JACKIE_SPEAKER = OnboardSpeechChannel(
                "/home/ubuntu/jackie_audio/spoken-exchange-v1/onboard_speech.py",
                "/home/ubuntu/jackie_audio/spoken-exchange-v1/tts-root", ssh_host="jackie")
        return _JACKIE_SPEAKER


def dashboard_robot_identities():
    from robot_identity import RobotIdentity, get_robot_identity
    mayday = get_robot_identity()
    if mayday.id != "mayday":
        raise ValueError("Mayday relay identity mismatch")
    jackie = RobotIdentity("jackie", "Jackie", ("jackie",), "Mini Pupper 2",
                           "secondary", "jackie.local", mayday.platform_version)
    return mayday, jackie


def make_dual_voice(robot):
    from onboard_voice_control import OnboardVoiceControl
    from robot_identity import RobotIdentity, get_robot_identity
    from robot_addressing import RobotAddressParser
    from conversation_service import ConversationService
    mayday, jackie = dashboard_robot_identities()
    identity = mayday if robot == "mayday" else jackie
    service = get_conversation_service()
    if robot == "jackie":
        # An identity view over the existing interpreter; no second Runtime,
        # mission manager, world model or command submitter is created.
        def no_mission(**kwargs):
            raise RuntimeError("Listening cannot submit a Jackie mission")
        service = ConversationService(service.conversation_manager,
            local_identity=identity, address_parser=RobotAddressParser(identity, (mayday, jackie)),
            mission_submitter=no_mission)
    return OnboardVoiceControl(service, identity=identity,
        known_identities=(mayday, jackie), require_explicit_address=True,
        speaker=get_onboard_speaker() if robot == "mayday" else get_jackie_speaker())


def get_dual_controls():
    global _DUAL_CONTROLS
    with _DUAL_CONTROLS_LOCK:
        if _DUAL_CONTROLS is None:
            from voice_relay.dual_robot_controls import DualRobotControls
            _DUAL_CONTROLS = DualRobotControls(request_json, _ROBOT_SENSORS.sources,
                                               COGNITIVE_RUNTIME_URL, make_dual_voice)
        return _DUAL_CONTROLS


def get_conversation_service():
    """
    Return the persistent browser ConversationService.

    The service is created only when the first conversational request arrives.
    Keeping one instance alive preserves ConversationManager history across
    browser requests while the Voice Relay process is running.
    """
    global _CONVERSATION_SERVICE

    if _CONVERSATION_SERVICE is not None:
        return _CONVERSATION_SERVICE

    with _CONVERSATION_SERVICE_LOCK:
        if _CONVERSATION_SERVICE is None:
            _CONVERSATION_SERVICE = create_conversation_service(
                runtime_url=COGNITIVE_RUNTIME_URL,
                localized_pose_status_reader=(
                    lambda: get_tony2_navigation_runtime().live_pose_status()
                ),
            )
            from robot_addressing import RobotAddressParser
            parser = getattr(_CONVERSATION_SERVICE, "address_parser", None)
            if isinstance(parser, RobotAddressParser):
                _CONVERSATION_SERVICE.address_parser = RobotAddressParser(
                    parser.local_identity,
                    (*parser.known_identities, dashboard_robot_identities()[1]))

    return _CONVERSATION_SERVICE


def select_conversation_service(payload):
    """Select a cached provider/identity view over the existing conversation path."""
    provider_name = payload.get("provider")
    robot_id = payload.get("robot_id", "mayday")
    if provider_name is not None and provider_name not in ("gemini", "ollama"):
        raise ValueError("provider must be gemini or ollama.")
    if robot_id not in ("mayday", "jackie"):
        raise ValueError("robot_id must be mayday or jackie.")
    if provider_name is None and robot_id == "mayday":
        return get_conversation_service()
    with _CONVERSATION_VIEWS_LOCK:
        key = (provider_name, robot_id)
        if key not in _CONVERSATION_VIEWS:
            if provider_name is None:
                base = get_conversation_service()
            else:
                base_key = (provider_name, "mayday")
                if base_key not in _CONVERSATION_VIEWS:
                    base = create_conversation_service(
                        runtime_url=COGNITIVE_RUNTIME_URL,
                        provider_name=provider_name,
                        localized_pose_status_reader=(
                            lambda: get_tony2_navigation_runtime().live_pose_status()),
                    )
                    from robot_addressing import RobotAddressParser
                    _, jackie = dashboard_robot_identities()
                    parser = base.address_parser
                    base.address_parser = RobotAddressParser(
                        parser.local_identity, (*parser.known_identities, jackie))
                    _CONVERSATION_VIEWS[base_key] = base
                base = _CONVERSATION_VIEWS[base_key]
            if robot_id == "jackie":
                # Match the existing make_dual_voice identity view. No new World
                # Query source or robot mission submission path is introduced.
                from conversation_service import ConversationService
                from robot_addressing import RobotAddressParser
                mayday, jackie = dashboard_robot_identities()
                def no_mission(**kwargs):
                    raise RuntimeError("Listening cannot submit a Jackie mission")
                base = ConversationService(base.conversation_manager,
                    local_identity=jackie, address_parser=RobotAddressParser(jackie, (mayday, jackie)),
                    mission_submitter=no_mission)
            _CONVERSATION_VIEWS[key] = base
        return _CONVERSATION_VIEWS[key]


def set_conversation_service_for_testing(service):
    """
    Replace the persistent service for an offline test.

    Production code does not call this function.
    """
    global _CONVERSATION_SERVICE

    with _CONVERSATION_SERVICE_LOCK:
        _CONVERSATION_SERVICE = service


def set_robot_speech_submitter_for_testing(
    submitter,
):
    """
    Replace Pupper speech delivery for an offline test.

    Production code does not call this function.
    """
    global _ROBOT_SPEECH_SUBMITTER
    _ROBOT_SPEECH_SUBMITTER = submitter


def submit_robot_speech(reply):
    global _LEGACY_PLAYBACK_GENERATION, _LEGACY_PLAYBACK_ACTIVE
    normalized_reply = (
        str(reply or "").strip()
    )

    if not normalized_reply:
        return {
            "ok": False,
            "destination": "mini_pupper",
            "fallback_required": False,
            "skipped": True,
            "error": "The conversational reply was empty.",
        }

    try:
        with _LEGACY_PLAYBACK_LOCK:
            _LEGACY_PLAYBACK_GENERATION += 1
            _LEGACY_PLAYBACK_ACTIVE += 1
        try:
            if _ROBOT_SPEECH_SUBMITTER is not None:
                raw_result = _ROBOT_SPEECH_SUBMITTER(
                    normalized_reply
                )
            else:
                raw_result = request_json(
                    "POST",
                    f"{ROBOT_BRIDGE_URL}/speak",
                    payload={
                        "text": normalized_reply,
                    },
                    timeout=35.0,
                )
        finally:
            with _LEGACY_PLAYBACK_LOCK:
                _LEGACY_PLAYBACK_GENERATION += 1
                _LEGACY_PLAYBACK_ACTIVE -= 1
    except Exception as exc:
        return {
            "ok": False,
            "destination": "mini_pupper",
            "fallback_required": True,
            "skipped": False,
            "error": str(exc),
        }

    if not isinstance(raw_result, dict):
        return {
            "ok": False,
            "destination": "mini_pupper",
            "fallback_required": True,
            "skipped": False,
            "error": (
                "Robot speech submitter returned "
                "an invalid response."
            ),
        }

    if "status_code" in raw_result:
        bridge_response = raw_result.get("data")
        request_ok = bool(raw_result.get("ok"))
        request_error = raw_result.get("error")
    else:
        bridge_response = raw_result
        request_ok = bool(raw_result.get("ok"))
        request_error = raw_result.get("error")

    bridge_ok = bool(
        isinstance(bridge_response, dict)
        and bridge_response.get("ok")
    )
    delivered = request_ok and bridge_ok

    return {
        "ok": delivered,
        "destination": "mini_pupper",
        "fallback_required": not delivered,
        "skipped": False,
        "error": (
            None
            if delivered
            else (
                request_error
                or (
                    bridge_response.get("error")
                    if isinstance(
                        bridge_response,
                        dict,
                    )
                    else None
                )
                or "Mini Pupper speech delivery failed."
            )
        ),
        "bridge_response": bridge_response,
    }


def request_json(
    method,
    url,
    payload=None,
    timeout=5.0,
):
    data = None
    headers = {}

    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"

    request = urllib.request.Request(
        url,
        data=data,
        headers=headers,
        method=method,
    )

    try:
        from voice_relay.robot_sensors import source_http_opener
        with source_http_opener().open(
            request,
            timeout=timeout,
        ) as response:
            raw_body = response.read().decode("utf-8")

            return {
                "ok": 200 <= response.status < 300,
                "status_code": response.status,
                "data": (
                    json.loads(raw_body)
                    if raw_body
                    else {}
                ),
                "error": None,
            }

    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8")

        try:
            response_data = json.loads(body)
        except json.JSONDecodeError:
            response_data = {
                "error": body or f"HTTP {exc.code}",
            }

        return {
            "ok": False,
            "status_code": exc.code,
            "data": response_data,
            "error": response_data.get(
                "error",
                f"HTTP {exc.code}",
            ),
        }

    except (
        urllib.error.URLError,
        TimeoutError,
    ) as exc:
        return {
            "ok": False,
            "status_code": None,
            "data": None,
            "error": str(exc),
        }

    except json.JSONDecodeError:
        return {
            "ok": False,
            "status_code": None,
            "data": None,
            "error": "Service returned invalid JSON.",
        }


_TONY2_MAPPING_RUNTIME = None


def get_tony2_mapping_runtime():
    """Return the single local Tony2 mapping owner."""

    global _TONY2_MAPPING_RUNTIME

    if _TONY2_MAPPING_RUNTIME is None:
        from tony2_mapping_runtime import (
            Tony2MappingRuntime,
        )

        _TONY2_MAPPING_RUNTIME = (
            Tony2MappingRuntime()
        )

    return _TONY2_MAPPING_RUNTIME


_TONY2_NAVIGATION_RUNTIME = None
_TONY2_NAVIGATION_RUNTIME_LOCK = Lock()


def get_tony2_navigation_runtime():
    """Return the single local Tony2 guarded navigation owner."""

    global _TONY2_NAVIGATION_RUNTIME

    if _TONY2_NAVIGATION_RUNTIME is not None:
        return _TONY2_NAVIGATION_RUNTIME

    with _TONY2_NAVIGATION_RUNTIME_LOCK:
        if _TONY2_NAVIGATION_RUNTIME is None:
            from tony2_navigation_runtime import (
                Tony2NavigationRuntime,
            )

            _TONY2_NAVIGATION_RUNTIME = (
                Tony2NavigationRuntime(
                    robot_bridge_url=ROBOT_BRIDGE_URL,
                )
            )

    return _TONY2_NAVIGATION_RUNTIME


class VoiceRelayHandler(BaseHTTPRequestHandler):
    server_version = "MiniPupperOperatorDashboard/1.0"

    def stop_robot(self, *, runtime_timeout=5.0):
        """Existing native STOP + Runtime cancellation, with no cloud parsing.

        Audio cancellation is nonblocking. Always attempt Runtime cancellation,
        even when Bridge acknowledgement is unavailable.
        """
        audio_stop = None
        if _DUAL_CONTROLS is not None:
            try:
                _DUAL_CONTROLS.cancel_voice("mayday")
            except Exception as exc:
                audio_stop = dict(ok=False, error_type=type(exc).__name__)
        if _ONBOARD_VOICE is not None:
            try:
                audio_stop = _ONBOARD_VOICE.cancel()
            except Exception as exc:
                audio_stop = dict(ok=False, error_type=type(exc).__name__)
        def attempt(url, payload, timeout=5.0):
            try:
                return request_json("POST", url, payload=payload, timeout=timeout)
            except Exception as exc:
                return {"ok": False, "error_type": type(exc).__name__, "data": None}
        bridge_stop = attempt(f"{ROBOT_BRIDGE_URL}/stop", {})
        runtime_stop = attempt(f"{COGNITIVE_RUNTIME_URL}/missions", {
            "source_text": "Stop", "intent": {"intent": "STOP", "speech": "Stopping."}}, timeout=runtime_timeout)
        bridge_data, runtime_data = bridge_stop.get("data"), runtime_stop.get("data")
        success = bool(bridge_stop.get("ok") is True and isinstance(bridge_data, dict)
            and bridge_data.get("ok") is True
            and runtime_stop.get("ok") is True
            and isinstance(runtime_data, dict) and runtime_data.get("ok") is True
            and runtime_data.get("accepted") is True)
        return dict(ok=success, action="stop", robot_bridge=bridge_stop, runtime=runtime_stop,
                    audio_stop=audio_stop)

    def reject_read_only_command(self):
        if not dashboard_read_only():
            return False
        self.send_json(403, {
            "ok": False,
            "accepted": False,
            "read_only": True,
            "mission_admission": "blocked",
            "motion_authorized": False,
            "error": "Dashboard is read-only; mission admission remains blocked.",
        })
        return True

    def send_cors_headers(self):
        self.send_header(
            "Access-Control-Allow-Origin",
            "*",
        )

        self.send_header(
            "Access-Control-Allow-Methods",
            "GET, OPTIONS" if dashboard_read_only() else "GET, POST, PUT, OPTIONS",
        )

        self.send_header(
            "Access-Control-Allow-Headers",
            "Content-Type",
        )

    def send_json(self, status_code, payload):
        body = json.dumps(
            payload,
            indent=2,
            default=str,
        ).encode("utf-8")

        self.send_response(status_code)
        self.send_cors_headers()

        self.send_header(
            "Content-Type",
            "application/json; charset=utf-8",
        )

        self.send_header(
            "Content-Length",
            str(len(body)),
        )
        self.send_header("Cache-Control", "no-store")

        self.end_headers()
        self.wfile.write(body)

    def read_json_body(self):
        content_length = int(
            self.headers.get(
                "Content-Length",
                "0",
            )
        )

        if content_length <= 0:
            return {}

        raw_body = self.rfile.read(content_length)

        try:
            return json.loads(
                raw_body.decode("utf-8")
            )
        except json.JSONDecodeError as exc:
            raise ValueError(
                "The request body must contain valid JSON."
            ) from exc

    def run_voice_command(
        self,
        command,
        execute,
    ):
        command_args = [
            sys.executable,
            "voice_command.py",
            "--text",
            command,
        ]

        if execute:
            command_args.extend(
                [
                    "--runtime",
                    "--runtime-url",
                    COGNITIVE_RUNTIME_URL,
                ]
            )

        process = subprocess.run(
            command_args,
            cwd=PROJECT_DIR,
            text=True,
            capture_output=True,
            timeout=30,
            check=False,
        )

        return {
            "ok": process.returncode == 0,
            "mode": (
                "persistent-runtime"
                if execute
                else "dry-run"
            ),
            "executed": execute,
            "submitted_to_runtime": execute,
            "command": command,
            "return_code": process.returncode,
            "stdout": process.stdout,
            "stderr": process.stderr,
        }

    def lidar_status(self):
        """
        Proxy transient LiDAR telemetry without making it authoritative.

        The browser remains isolated from ROS 2 and from direct robot network
        discovery. The World Model remains the cognitive source of truth.
        """
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/telemetry/lidar",
            timeout=3.0,
        )

        if response["ok"] and isinstance(
            response["data"],
            dict,
        ):
            return 200, response["data"]

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "service": "mini_pupper_operator_dashboard",
                "error": (
                    response["error"]
                    or "Mayday LiDAR telemetry is unavailable."
                ),
            },
        )

    def lidar_sectors_status(self):
        """Derive local geometry using only the existing read-only LiDAR GET."""
        status_code, source = self.lidar_status()
        payload = lidar_sector_payload(source)
        if status_code != 200:
            return status_code, payload
        return (200 if payload["ok"] else 503), payload

    def localization_control_status(self):
        """Proxy Robot Bridge localization ownership state."""
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/localization/status",
            timeout=5.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or "Localization control is unavailable."
                ),
            },
        )

    def localization_control_action(self, action):
        """Forward only fixed guarded start or stop actions."""
        if action not in ("start", "stop"):
            return 400, {
                "ok": False,
                "error": "Unsupported localization action.",
            }

        response = request_json(
            "POST",
            f"{ROBOT_BRIDGE_URL}/localization/{action}",
            timeout=20.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or f"Localization {action} failed."
                ),
            },
        )

    def mapping_control_status(self):
        """Proxy guarded mapping ownership and safety state."""
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/mapping/status",
            timeout=5.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or "Mapping control is unavailable."
                ),
            },
        )

    def mapping_control_action(self, action):
        """
        Forward one fixed guarded mapping action.

        No browser-provided command, map path, launch parameter, motion
        value, or candidate name is accepted.
        """
        routes = {
            "start": ("start", 20.0),
            "stop": ("stop", 20.0),
            "save-candidate": (
                "save-candidate",
                180.0,
            ),
        }

        if action not in routes:
            return 400, {
                "ok": False,
                "error": "Unsupported mapping action.",
            }

        route, timeout = routes[action]
        response = request_json(
            "POST",
            f"{ROBOT_BRIDGE_URL}/mapping/{route}",
            timeout=timeout,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or f"Mapping {action} failed."
                ),
            },
        )

    def mayday_mapping_navigation_active(self):
        """
        Fail closed if legacy mapping-navigation state
        cannot be verified before changing live mapping.
        """

        response = request_json(
            "GET",
            (
                f"{ROBOT_BRIDGE_URL}"
                "/mapping-navigation/status"
            ),
            timeout=5.0,
        )

        data = response.get("data")

        if (
            not response.get("ok")
            or not isinstance(data, dict)
        ):
            return (
                True,
                "Mayday mapping-navigation state "
                "is unavailable.",
            )

        navigation = data.get(
            "mapping_navigation",
            data,
        )

        if not isinstance(navigation, dict):
            return (
                True,
                "Mayday mapping-navigation state "
                "is invalid.",
            )

        active = any(
            navigation.get(field) is True
            for field in (
                "running",
                "execution_enabled",
                "navigation_enabled",
                "controller_enabled",
                "navigator_enabled",
                "goal_submission_enabled",
            )
        )

        return active, None

    def ensure_mayday_stationary(self):
        """
        Publish safety zero and verify Mayday reports
        zero commanded motion before a mapping action.
        """

        stop_response = request_json(
            "POST",
            f"{ROBOT_BRIDGE_URL}/stop",
            timeout=10.0,
        )

        stop_data = stop_response.get("data")

        if (
            not stop_response.get("ok")
            or not isinstance(stop_data, dict)
            or stop_data.get("ok") is False
        ):
            return (
                "Mayday safety STOP could not "
                "be confirmed."
            )

        status_response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/status",
            timeout=5.0,
        )

        status = status_response.get("data")

        if (
            not status_response.get("ok")
            or not isinstance(status, dict)
        ):
            return (
                "Mayday stationary state "
                "could not be verified."
            )

        motion = status.get("motion")

        if not isinstance(motion, dict):
            return (
                "Mayday motion telemetry "
                "is unavailable."
            )

        try:
            linear_x = float(
                motion.get("linear_x")
            )
            linear_y = float(motion.get("linear_y", 0.0))
            angular_z = float(
                motion.get("angular_z")
            )
        except (
            TypeError,
            ValueError,
        ):
            return (
                "Mayday motion telemetry "
                "is invalid."
            )

        if (
            linear_x != 0.0
            or linear_y != 0.0
            or angular_z != 0.0
            or motion.get("streaming") is not False
        ):
            return (
                "Mayday is not in a verified "
                "stopped state."
            )

        return None

    def tony2_mapping_control_status(self):
        """Return Tony2 local Cartographer ownership."""

        runtime = get_tony2_mapping_runtime()

        try:
            if not dashboard_read_only():
                runtime.ensure_probe()
            mapping = runtime.status()
        except Exception as exc:
            return 503, {
                "ok": False,
                "service": (
                    "mini_pupper_operator_dashboard"
                ),
                "error": str(exc),
            }

        navigation_active, navigation_error = (
            self.mayday_mapping_navigation_active()
        )

        mapping["navigation_active"] = (
            navigation_active
        )

        mapping[
            "navigation_status_available"
        ] = navigation_error is None

        if navigation_error is not None:
            mapping[
                "navigation_status_error"
            ] = navigation_error

        healthy = (
            mapping.get("state") != "ERROR"
        )

        return (
            200 if healthy else 503,
            {
                "ok": healthy,
                "service": (
                    "mini_pupper_operator_dashboard"
                ),
                "mapping": mapping,
            },
        )

    def tony2_mapping_control_action(self, action):
        """
        Start, stop, or reset Tony2 mapping only.

        Browser requests cannot supply a ROS command,
        launch path, map path, velocity, or parameter.
        """

        if action not in {
            "start",
            "stop",
            "reset",
        }:
            return 400, {
                "ok": False,
                "error": (
                    "Unsupported Tony2 "
                    "mapping action."
                ),
            }

        navigation_active, navigation_error = (
            self.mayday_mapping_navigation_active()
        )

        if navigation_error is not None:
            return 503, {
                "ok": False,
                "error": navigation_error,
            }

        if navigation_active:
            return 409, {
                "ok": False,
                "error": (
                    "Stop guarded navigation before "
                    "changing the live mapping session."
                ),
            }

        stationary_error = (
            self.ensure_mayday_stationary()
        )

        if stationary_error is not None:
            return 503, {
                "ok": False,
                "error": stationary_error,
            }

        runtime = get_tony2_mapping_runtime()

        try:
            if action == "start":
                result = runtime.start()
            elif action == "stop":
                result = runtime.stop()
            else:
                result = runtime.reset()

        except Exception as exc:
            return 503, {
                "ok": False,
                "error": str(exc),
                "mapping": runtime.status(),
            }

        mapping = result.get(
            "mapping",
            runtime.status(),
        )

        mapping["navigation_active"] = False
        mapping[
            "navigation_status_available"
        ] = True

        return 200, {
            "ok": True,
            "action": result.get(
                "action",
                action.upper(),
            ),
            "mapping": mapping,
        }

    def tony2_live_mapping_map_status(self):
        """Return Tony2's current live /map snapshot."""

        runtime = get_tony2_mapping_runtime()

        try:
            if not dashboard_read_only():
                runtime.ensure_probe()
            return runtime.live_map_status()

        except Exception as exc:
            return 503, {
                "ok": False,
                "runtime_active": False,
                "read_only": True,
                "authoritative": False,
                "service": (
                    "mini_pupper_operator_dashboard"
                ),
                "telemetry": {
                    "available": False,
                    "status": (
                        "MAPPING_MAP_UNAVAILABLE"
                    ),
                    "map": None,
                },
                "error": str(exc),
            }

    def planning_control_status(self):
        """Proxy guarded planning ownership and safety state."""
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/planning/status",
            timeout=5.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or "Planning control is unavailable."
                ),
            },
        )

    def planning_control_action(self, action):
        """Forward only fixed planning start or stop actions."""
        if action not in ("start", "stop"):
            return 400, {
                "ok": False,
                "error": "Unsupported planning action.",
            }

        response = request_json(
            "POST",
            f"{ROBOT_BRIDGE_URL}/planning/{action}",
            timeout=20.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or f"Planning {action} failed."
                ),
            },
        )

    def planning_initialize_localization(self):
        """
        Request only Robot Bridge's fixed stationary AMCL sequence.

        No browser payload, pose, ROS service, topic, frame, planner,
        controller, command, or motion value is accepted.
        """
        response = request_json(
            "POST",
            (
                f"{ROBOT_BRIDGE_URL}"
                "/planning/initialize-localization"
            ),
            payload={},
            timeout=75.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or (
                        "Planning localization "
                        "initialization failed."
                    )
                ),
            },
        )

    def planning_refresh_localization(self):
        """
        Request only Robot Bridge's fixed stationary AMCL refresh.

        No browser payload, pose, ROS service, topic, frame, planner,
        controller, command, or motion value is accepted.
        """
        response = request_json(
            "POST",
            (
                f"{ROBOT_BRIDGE_URL}"
                "/planning/refresh-localization"
            ),
            payload={},
            timeout=20.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or (
                        "Planning localization "
                        "refresh failed."
                    )
                ),
            },
        )

    def planning_compute_path(self, payload):
        """
        Forward one finite map-frame goal for read-only planning.

        The browser cannot choose a ROS action, frame, planner plugin,
        start pose, launch parameter, command, or map path.
        """
        if not isinstance(payload, dict):
            return 400, {
                "ok": False,
                "error": "A JSON request body is required.",
            }

        if set(payload) != {
            "goal_x",
            "goal_y",
            "goal_yaw",
        }:
            return 400, {
                "ok": False,
                "error": (
                    "Exactly goal_x, goal_y, and goal_yaw "
                    "must be supplied."
                ),
            }

        normalized = {}

        for key in (
            "goal_x",
            "goal_y",
            "goal_yaw",
        ):
            value = payload.get(key)

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
            ):
                return 400, {
                    "ok": False,
                    "error": f"{key} must be a finite number.",
                }

            value = float(value)

            if not math.isfinite(value):
                return 400, {
                    "ok": False,
                    "error": f"{key} must be finite.",
                }

            normalized[key] = value

        response = request_json(
            "POST",
            (
                f"{ROBOT_BRIDGE_URL}"
                "/planning/compute-path"
            ),
            payload=normalized,
            timeout=35.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or "Path computation failed."
                ),
            },
        )


    def navigation_control_status(self):
        """
        Return isolated Tony2 fixed-map navigation status.

        The normal navigation dashboard uses Tony2's domain-43
        Zenoh Nav2 graph. Mayday's domain-42 Robot Bridge Nav2
        runtime is not started by this path.
        """
        status_code, payload = self.mapping_navigation_status()

        response = dict(payload)

        navigation = response.pop(
            "mapping_navigation",
            None,
        )

        if isinstance(navigation, dict):
            response["navigation"] = navigation

        return status_code, response



    def navigation_pose_status(self):
        """
        Return the current Tony2 fixed-map AMCL pose.

        The data comes from the existing read-only navigation
        probe. This endpoint cannot initialize localization,
        submit a navigation goal, or authorize motion.
        """

        runtime = get_tony2_navigation_runtime()

        try:
            return runtime.live_pose_status()

        except Exception as exc:
            return 503, {
                "ok": False,
                "runtime_active": False,
                "service":
                    "mini_pupper_operator_dashboard",
                "telemetry": {
                    "available": False,
                    "status":
                        "NAVIGATION_POSE_UNAVAILABLE",
                    "received_at": None,
                    "age_seconds": None,
                    "pose": None,
                },
                "source":
                    "tony2_navigation_amcl",
                "read_only": True,
                "authoritative": True,
                "error": str(exc),
            }


    def navigation_control_action(self, action):
        """
        Start or stop isolated Tony2 fixed-map navigation.

        Nav2 runs on Tony2 using domain 43 / rmw_zenoh_cpp.
        Mayday remains on domain 42 / Fast DDS. Physical motion
        remains behind Tony2's guarded motion-egress lease.
        """
        if action not in ("start", "stop"):
            return 400, {
                "ok": False,
                "error": "Unsupported navigation action.",
            }

        status_code, payload = (
            self.mapping_navigation_control_action(
                action
            )
        )

        response = dict(payload)

        navigation = response.pop(
            "mapping_navigation",
            None,
        )

        if isinstance(navigation, dict):
            response["navigation"] = navigation

        response["action"] = (
            f"navigation_{action}"
        )

        if status_code == 200:
            response["message"] = (
                "Tony2 isolated fixed-map navigation "
                "started without submitting a goal."
                if action == "start"
                else (
                    "Tony2 isolated fixed-map "
                    "navigation stopped."
                )
            )

        return status_code, response



    def navigation_initialize_localization(self):
        """
        Localize Mayday from the known Home pose on the Tony2 saved map.

        No pose, service, topic, frame, velocity, controller,
        or other ROS parameter is accepted from the browser.
        AMCL validates the known Home seed using stationary
        Live LiDAR observations.

        This path does not create a motion lease and does not
        submit a navigation goal.
        """
        runtime = get_tony2_navigation_runtime()

        stationary_error = self.ensure_mayday_stationary()

        if stationary_error is not None:
            return 503, {
                "ok": False,
                "error": stationary_error,
                "navigation": runtime.status(),
            }

        try:
            result = (
                runtime.initialize_home_localization()
            )

        except Exception as exc:
            request_json(
                "POST",
                f"{ROBOT_BRIDGE_URL}/stop",
                timeout=5.0,
            )

            return 503, {
                "ok": False,
                "error": str(exc),
                "navigation": runtime.status(),
            }

        localization = result.get(
            "localization",
            {},
        )

        navigation = result.get(
            "navigation",
            runtime.status(),
        )

        diagnostic = (
            localization.get("diagnostic")
            if isinstance(localization, dict)
            else None
        )

        trusted = (
            result.get("action")
            == "OPERATOR_POSE_VALIDATED"
            and isinstance(localization, dict)
            and localization.get("ok") is True
            and localization.get("trusted") is True
            and isinstance(diagnostic, dict)
            and diagnostic.get("covariance_tight") is True
            and diagnostic.get("alignment_good") is True
            and diagnostic.get("trusted") is True
            and diagnostic.get("global_search_completed") is False
            and diagnostic.get("seed_pose_applied") is True
            and localization.get(
                "initial_pose_supplied"
            ) is True
            and localization.get(
                "global_localization_requested"
            ) is False
            and localization.get(
                "seed_pose_used"
            ) is True
            and localization.get("nomotion_updates_requested") == 40
            and localization.get(
                "localization_method"
            ) == "amcl_seeded"
            and localization.get(
                "search_scope"
            ) == "known_home_pose"
            and localization.get(
                "stationary_required"
            ) is True
            and localization.get(
                "navigation_goal_executed"
            ) is False
            and localization.get(
                "motion_enabled"
            ) is False
        )

        if not trusted:
            request_json(
                "POST",
                f"{ROBOT_BRIDGE_URL}/stop",
                timeout=5.0,
            )

            return 503, {
                "ok": False,
                "action":
                    "navigation_initialize_localization",
                "error": (
                    localization.get("error")
                    if isinstance(localization, dict)
                    else None
                ) or (
                    "Tony2 Home localization "
                    "was not trusted."
                ),
                "initialization": localization,
                "navigation": navigation,
            }

        # A successful normal Start Planning localization
        # is the same authoritative Home-seeded AMCL attestation
        # used by Startup. Record it for the independent
        # Startup proof without changing navigation behavior.
        try:
            from startup_proof import (
                set_startup_localization_evidence,
            )

            set_startup_localization_evidence(
                result
            )

        except Exception:
            # Startup reporting must never make a valid
            # navigation localization fail.
            pass

        return 200, {
            "ok": True,
            "action":
                "navigation_initialize_localization",
            "message": (
                "Tony2 AMCL localized Mayday from Home "
                "on the saved map."
            ),
            "initialization": localization,
            "navigation": navigation,
        }

    def navigation_compute_path(
        self,
        payload,
    ):
        """
        Compute one read-only Tony2 Nav2 path.

        Browser input is restricted to one finite map-frame
        goal. Tony2 supplies the authoritative current start
        pose from its trusted AMCL transform.

        This route is planning-only and cannot create guarded
        execution ownership or enable physical motion output.
        """
        runtime = (
            get_tony2_navigation_runtime()
        )

        if not isinstance(
            payload,
            dict,
        ):
            return 400, {
                "ok": False,
                "error":
                    "A JSON request body is required.",
                "navigation":
                    runtime.status(),
            }

        expected = {
            "goal_x",
            "goal_y",
            "goal_yaw",
        }

        if set(payload) != expected:
            return 400, {
                "ok": False,
                "error": (
                    "Read-only planning accepts exactly "
                    "goal_x, goal_y, and goal_yaw."
                ),
                "navigation":
                    runtime.status(),
            }

        normalized = {}

        for key in (
            "goal_x",
            "goal_y",
            "goal_yaw",
        ):
            value = payload.get(key)

            if isinstance(
                value,
                bool,
            ):
                return 400, {
                    "ok": False,
                    "error":
                        f"{key} must be numeric.",
                    "navigation":
                        runtime.status(),
                }

            try:
                value = float(value)

            except (
                TypeError,
                ValueError,
            ):
                return 400, {
                    "ok": False,
                    "error":
                        f"{key} must be numeric.",
                    "navigation":
                        runtime.status(),
                }

            if not math.isfinite(value):
                return 400, {
                    "ok": False,
                    "error":
                        f"{key} must be finite.",
                    "navigation":
                        runtime.status(),
                }

            normalized[key] = value

        stationary_error = (
            self.ensure_mayday_stationary()
        )

        if stationary_error is not None:
            return 503, {
                "ok": False,
                "error":
                    stationary_error,
                "navigation":
                    runtime.status(),
            }

        status = runtime.status()

        if (
            status.get("state")
            != "READY"
            or status.get(
                "planner_enabled"
            )
            is not True
            or status.get(
                "transform_ready"
            )
            is not True
            or status.get(
                "motion_output_connected"
            )
            is not False
            or status.get(
                "goal_active"
            )
            is not False
        ):
            return 409, {
                "ok": False,
                "error": (
                    "Tony2 isolated Nav2 must be "
                    "localized, READY, idle, and "
                    "physically disconnected before "
                    "read-only path computation."
                ),
                "navigation":
                    status,
            }

        try:
            result = runtime.compute_path(
                normalized[
                    "goal_x"
                ],
                normalized[
                    "goal_y"
                ],
                normalized[
                    "goal_yaw"
                ],
            )

        except (
            ValueError,
            RuntimeError,
        ) as exc:
            return 422, {
                "ok": False,
                "action":
                    "navigation_compute_path",
                "error":
                    str(exc),
                "navigation":
                    runtime.status(),
            }

        return 200, {
            "ok": True,
            "action":
                "navigation_compute_path",
            "message": (
                "Tony2 isolated Nav2 computed "
                "a read-only path. "
                "The path was not executed."
            ),
            "path":
                result,
            "navigation":
                runtime.status(),
        }


    def navigation_goal(self, payload):
        """
        Execute one guarded goal through isolated Tony2 Nav2.

        Tony2NavigationRuntime owns readiness, localization,
        the fixed 0.50-meter bound, the execution timeout,
        transient motion authorization, cancellation, and
        goal execution. Robot Bridge remains the final
        physical motion egress and STOP authority.
        """
        status_code, payload = (
            self.mapping_navigation_goal(payload)
        )

        response = dict(payload)

        navigation = response.pop(
            "mapping_navigation",
            None,
        )

        if isinstance(navigation, dict):
            response["navigation"] = navigation

        response["action"] = "navigation_goal"

        return status_code, response

    def navigation_initialize_global_localization(self):
        """Attempt stationary AMCL global localization without a Home seed."""
        runtime = get_tony2_navigation_runtime()
        bridge = request_json(
            "GET", f"{ROBOT_BRIDGE_URL}/status", timeout=3.0,
        )
        motion = ((bridge.get("data") or {}).get("motion") or {})
        if not (
            bridge.get("ok")
            and (bridge.get("data") or {}).get("ros_ready") is True
            and motion.get("linear_x") == 0
            and motion.get("linear_y", 0.0) == 0
            and motion.get("angular_z") == 0
            and motion.get("streaming") is False
        ):
            return 503, {
                "ok": False, "reason": "BRIDGE_NOT_STOPPED",
                "navigation": runtime.status(),
            }
        vision = request_json("GET", VISION_SERVER_URL, timeout=3.0)
        vision_data = vision.get("data") or {}
        if not (
            vision.get("ok")
            and vision_data.get("camera_running") is True
            and vision_data.get("last_error") is None
        ):
            return 503, {
                "ok": False, "reason": "CAMERA_NOT_READY",
                "navigation": runtime.status(),
            }
        status = runtime.status()
        if status.get("goal_active") is True:
            return 503, {"ok": False, "reason": "NAVIGATION_GOAL_ACTIVE", "navigation": status}
        if not (
            status.get("running") is True
            and status.get("map_server_enabled") is True
            and status.get("localization_enabled") is True
        ):
            return 503, {"ok": False, "reason": "LOCALIZATION_STACK_NOT_READY", "navigation": status}
        try:
            result = runtime.initialize_global_localization()
        except Exception as exc:
            return 503, {"ok": False, "reason": "GLOBAL_LOCALIZATION_FAILED", "error": str(exc), "navigation": runtime.status()}
        localization = result.get("localization") if isinstance(result, dict) else None
        # The runtime publishes localization_validated immediately before it
        # returns.  Do not reuse its pre-publication diagnostic snapshot when
        # selecting this endpoint's HTTP result.
        navigation = runtime.status()
        trusted = bool(
            result.get("action") == "OPERATOR_POSE_VALIDATED"
            and isinstance(localization, dict)
            and localization.get("trusted") is True
            and localization.get("global_localization_requested") is True
            and localization.get("initial_pose_supplied") is False
            and localization.get("seed_pose_used") is False
            and localization.get("stationary_required") is True
            and localization.get("navigation_goal_executed") is False
            and localization.get("motion_enabled") is False
            and navigation.get("localization_validated") is True
            and navigation.get("transform_ready") is True
        )
        if result.get("action") == "ACTIVE_LOCALIZATION_REQUIRED":
            return 503, {"ok": False, "reason": "ACTIVE_LOCALIZATION_REQUIRED", "initialization": localization, "navigation": navigation}
        if not trusted:
            return 503, {"ok": False, "reason": "GLOBAL_LOCALIZATION_FAILED", "initialization": localization, "navigation": navigation}
        return 200, {"ok": True, "action": "navigation_initialize_global_localization", "initialization": localization, "navigation": navigation}


    def mapping_pose_status(self):
        """
        Return Tony2's current Cartographer map-frame
        base_link pose.

        This endpoint is read-only and cannot initialize
        localization, publish transforms, start navigation,
        or command motion.
        """

        runtime = get_tony2_mapping_runtime()

        try:
            if not dashboard_read_only():
                runtime.ensure_probe()
            return runtime.live_pose_status()

        except Exception as exc:
            return 503, {
                "ok": False,
                "runtime_active": False,
                "service": (
                    "mini_pupper_operator_dashboard"
                ),
                "telemetry": {
                    "available": False,
                    "status":
                        "MAPPING_POSE_UNAVAILABLE",
                    "pose": None,
                },
                "error": str(exc),
            }

    def mapping_navigation_status(self):
        """Return Tony2 guarded live-map navigation status."""

        runtime = get_tony2_navigation_runtime()

        try:
            navigation = runtime.status()
        except Exception as exc:
            return 503, {
                "ok": False,
                "service": "mini_pupper_operator_dashboard",
                "error": str(exc),
            }

        healthy = navigation.get("state") != "ERROR"

        return (
            200 if healthy else 503,
            {
                "ok": healthy,
                "service": "mini_pupper_operator_dashboard",
                "mapping_navigation": navigation,
            },
        )

    def mapping_navigation_control_action(self, action):
        """
        Start or stop only Tony2 guarded live-map navigation.

        Browser requests cannot select a launch file, ROS node,
        controller, velocity, behavior tree, timeout, or distance.
        """

        if action not in {"start", "stop"}:
            return 400, {
                "ok": False,
                "error": "Unsupported mapping-navigation action.",
            }

        runtime = get_tony2_navigation_runtime()

        if action == "start":
            stationary_error = self.ensure_mayday_stationary()

            if stationary_error is not None:
                return 503, {
                    "ok": False,
                    "error": stationary_error,
                    "mapping_navigation": runtime.status(),
                }

        try:
            if action == "start":
                result = runtime.start()
            else:
                result = runtime.stop()

                request_json(
                    "POST",
                    f"{ROBOT_BRIDGE_URL}/stop",
                    timeout=5.0,
                )

        except Exception as exc:
            request_json(
                "POST",
                f"{ROBOT_BRIDGE_URL}/stop",
                timeout=5.0,
            )

            return 503, {
                "ok": False,
                "error": str(exc),
                "mapping_navigation": runtime.status(),
            }

        navigation = result.get(
            "navigation",
            runtime.status(),
        )

        return 200, {
            "ok": True,
            "action": f"mapping_navigation_{action}",
            "mapping_navigation": navigation,
            "message": (
                "Tony2 guarded live-map navigation started "
                "without submitting a goal."
                if action == "start"
                else "Tony2 guarded live-map navigation stopped."
            ),
        }

    def mapping_navigation_goal(self, payload):
        """
        Execute one finite guarded goal through Tony2 Nav2.

        Tony2NavigationRuntime owns readiness, the 0.50-meter
        bound, the 25-second timeout, cancellation, and goal
        execution. Robot Bridge remains the final motion STOP.
        """

        if not isinstance(payload, dict):
            return 400, {
                "ok": False,
                "error": "A JSON request body is required.",
            }

        required = {
            "goal_x",
            "goal_y",
            "goal_yaw",
        }

        if set(payload) != required:
            return 400, {
                "ok": False,
                "error": (
                    "Exactly goal_x, goal_y, and goal_yaw "
                    "must be supplied."
                ),
            }

        normalized = {}

        for key in sorted(required):
            value = payload.get(key)

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
            ):
                return 400, {
                    "ok": False,
                    "error": f"{key} must be a finite number.",
                }

            value = float(value)

            if not math.isfinite(value):
                return 400, {
                    "ok": False,
                    "error": f"{key} must be finite.",
                }

            normalized[key] = value

        runtime = get_tony2_navigation_runtime()

        stationary_error = self.ensure_mayday_stationary()

        if stationary_error is not None:
            return 503, {
                "ok": False,
                "error": stationary_error,
                "mapping_navigation": runtime.status(),
            }

        try:
            result = runtime.submit_goal(
                normalized["goal_x"],
                normalized["goal_y"],
                normalized["goal_yaw"],
            )
        except Exception as exc:
            request_json(
                "POST",
                f"{ROBOT_BRIDGE_URL}/stop",
                timeout=5.0,
            )

            return 503, {
                "ok": False,
                "error": str(exc),
                "mapping_navigation": runtime.status(),
            }

        goal = result.get("goal", {})
        distance = goal.get("distance_meters")
        maximum = goal.get(
            "maximum_distance_meters",
            runtime.MAXIMUM_GOAL_DISTANCE_METERS,
        )

        bounded = (
            isinstance(distance, (int, float))
            and isinstance(maximum, (int, float))
            and math.isfinite(float(distance))
            and math.isfinite(float(maximum))
            and float(distance) <= float(maximum)
        )

        browser_result = {
            "status": "NAVIGATION_SUCCEEDED",
            "executed": True,
            "bounded": bounded,
            "requested_distance_meters": distance,
            "maximum_goal_distance_meters": maximum,
            "maximum_execution_seconds": goal.get(
                "timeout_seconds",
                runtime.EXECUTION_TIMEOUT_SECONDS,
            ),
            "frame": goal.get("frame", "map"),
            "requested": goal.get("requested"),
            "start": goal.get("start"),
        }

        return 200, {
            "ok": True,
            "action": "mapping_navigation_goal",
            "result": browser_result,
            "goal": goal,
            "mapping_navigation": result.get(
                "navigation",
                runtime.status(),
            ),
        }

    def localization_status(self):
        """
        Proxy guarded localization pose as read-only presentation data.

        Robot Bridge remains responsible for determining whether AMCL is
        active. A stopped localization runtime cannot expose a cached pose.
        This proxy cannot start localization, publish an initial pose,
        execute a navigation goal, or command robot motion.
        """
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/telemetry/localization",
            timeout=5.0,
        )

        if isinstance(response["data"], dict):
            return (
                response["status_code"] or 503,
                response["data"],
            )

        return (
            response["status_code"] or 503,
            {
                "ok": False,
                "runtime_active": False,
                "service": "mini_pupper_operator_dashboard",
                "telemetry": {
                    "available": False,
                    "pose": None,
                    "status": "LOCALIZATION_UNAVAILABLE",
                },
                "error": (
                    response["error"]
                    or "Mayday localization telemetry is unavailable."
                ),
            },
        )

    def map_status(self):
        """
        Proxy the validated saved map as read-only presentation data.

        The browser remains isolated from ROS 2 and direct robot discovery.
        This proxy cannot start localization, planning, or robot motion.
        """
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/telemetry/map",
            timeout=5.0,
        )

        if response["ok"] and isinstance(
            response["data"],
            dict,
        ):
            return 200, response["data"]

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "service": "mini_pupper_operator_dashboard",
                "error": (
                    response["error"]
                    or "Mayday saved-map telemetry is unavailable."
                ),
            },
        )

    def live_mapping_map_status(self):
        """
        Proxy the current Cartographer grid as read-only data.

        Robot Bridge owns mapping runtime state and stale-grid clearing.
        This proxy cannot start, stop, save, promote, navigate, or move.
        """
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/telemetry/mapping-map",
            timeout=10.0,
        )

        if isinstance(response["data"], dict):
            return (
                response["status_code"] or 503,
                response["data"],
            )

        return (
            response["status_code"] or 503,
            {
                "ok": False,
                "runtime_active": False,
                "read_only": True,
                "authoritative": False,
                "service": "mini_pupper_operator_dashboard",
                "telemetry": {
                    "available": False,
                    "status": "MAPPING_MAP_UNAVAILABLE",
                    "map": None,
                },
                "error": (
                    response["error"]
                    or "Mayday live mapping telemetry is unavailable."
                ),
            },
        )

    def candidate_map_status(self):
        """
        Proxy candidate maps as read-only review data.

        Candidate classification and occupancy parsing remain owned by the
        Robot Bridge. This proxy cannot promote, delete, save, or modify a
        candidate or the validated map.
        """
        response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/telemetry/map-candidates",
            timeout=10.0,
        )

        if response["ok"] and isinstance(
            response["data"],
            dict,
        ):
            return 200, response["data"]

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "service": "mini_pupper_operator_dashboard",
                "error": (
                    response["error"]
                    or "Mayday candidate-map review is unavailable."
                ),
            },
        )

    def candidate_map_promote(self, payload):
        """
        Promote one explicitly selected review-ready candidate.

        The Robot Bridge remains responsible for candidate validation,
        runtime exclusion, backup creation, replacement, verification,
        telemetry reload, and rollback.
        """
        confirmation = "PROMOTE REVIEWED CANDIDATE"

        if not isinstance(payload, dict):
            return 400, {
                "ok": False,
                "error": "A JSON request body is required.",
            }

        if set(payload) != {
            "candidate_name",
            "confirmation",
        }:
            return 400, {
                "ok": False,
                "error": (
                    "Exactly candidate_name and confirmation "
                    "must be supplied."
                ),
            }

        candidate_name = payload.get("candidate_name")
        supplied_confirmation = payload.get(
            "confirmation"
        )

        if (
            not isinstance(candidate_name, str)
            or not candidate_name.startswith(
                "mayday_map_candidate_"
            )
        ):
            return 400, {
                "ok": False,
                "error": "Candidate name is invalid.",
            }

        if supplied_confirmation != confirmation:
            return 400, {
                "ok": False,
                "error": (
                    "Explicit promotion confirmation is "
                    "required."
                ),
            }

        response = request_json(
            "POST",
            f"{ROBOT_BRIDGE_URL}/map/promote-candidate",
            payload={
                "candidate_name": candidate_name,
                "confirmation": supplied_confirmation,
            },
            timeout=180.0,
        )

        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "error": (
                    response["error"]
                    or "Candidate promotion failed."
                ),
            },
        )


    def dashboard_status(self):
        # The browser cancels status polling after three seconds. A held
        # Runtime cannot start; waiting for it hides otherwise live camera data.
        if mission_services_held():
            runtime_response = {
                "ok": False,
                "status_code": None,
                "data": None,
                "error": "Cognitive Runtime offline: mission admission is held.",
            }
        else:
            runtime_response = request_json(
                "GET",
                f"{COGNITIVE_RUNTIME_URL}/status",
                timeout=3.0,
            )

        vision_response = request_json(
            "GET",
            VISION_SERVER_URL,
            timeout=3.0,
        )

        robot_response = request_json(
            "GET",
            f"{ROBOT_BRIDGE_URL}/status",
            timeout=3.0,
        )

        runtime = (
            runtime_response["data"]
            if runtime_response["ok"]
            else None
        )

        vision = (
            vision_response["data"]
            if vision_response["ok"]
            else None
        )

        robot = (
            robot_response["data"]
            if robot_response["ok"]
            else None
        )

        active_mission = None
        queue = []
        last_result = None
        history_count = 0

        if runtime:
            active_mission = runtime.get(
                "active_mission"
            )

            queue = runtime.get(
                "queue",
                [],
            )

            last_result = runtime.get(
                "last_result"
            )

            history_count = runtime.get(
                "history_count",
                0,
            )

        detections = (
            vision.get("detections", [])
            if vision
            else []
        )

        return {
            "ok": True,
            "service": (
                "mini_pupper_operator_dashboard"
            ),
            "relay": {
                "connected": True,
                "read_only": dashboard_read_only(),
                "submission_mode": (
                    "read_only" if dashboard_read_only() else "persistent_runtime"
                ),
            },
            "runtime": {
                "connected": runtime_response["ok"],
                "running": (
                    runtime.get("running")
                    if runtime
                    else False
                ),
                "state": (
                    runtime.get("runtime_state")
                    if runtime
                    else "OFFLINE"
                ),
                "uptime_seconds": (
                    runtime.get("uptime_seconds")
                    if runtime
                    else None
                ),
                "tracking": (
                    runtime.get("tracking", {})
                    if runtime
                    else {}
                ),
                "last_error": (
                    runtime.get("last_error")
                    if runtime
                    else runtime_response["error"]
                ),
                "lidar": (
                    runtime.get("lidar_perception", {})
                    if runtime
                    else {}
                ),
                "forward_interlock": (
                    runtime.get("forward_interlock", {})
                    if runtime
                    else {}
                ),
            },
            "missions": {
                "active": active_mission,
                "queue": queue,
                "queue_count": runtime.get("queue_count", len(queue)) if runtime else 0,
                "history_count": history_count,
                "last_result": last_result,
                "last_mission_result": runtime.get("last_mission_result") if runtime else None,
            },
            "vision": {
                "connected": vision_response["ok"],
                "camera_running": (
                    vision.get("camera_running")
                    if vision
                    else False
                ),
                "description": (
                    vision.get("description")
                    if vision
                    else "Vision server offline."
                ),
                "detection_count": len(detections),
                "detections": detections,
                "camera_url": (
                    vision.get("camera_url")
                    if vision
                    else None
                ),
                "timestamp": (
                    vision.get("timestamp")
                    if vision
                    else None
                ),
                "last_error": (
                    vision.get("last_error")
                    if vision
                    else vision_response["error"]
                ),
            },
            "robot": {
                "guarded_controller": robot.get("guarded_controller", {}) if robot else {},
                "connected": robot_response["ok"],
                "ready": bool(
                    robot
                    and robot.get("ok")
                    and robot.get("ros_ready")
                ),
                "status": (
                    robot.get("status")
                    if robot
                    else "OFFLINE"
                ),
                "ros_ready": (
                    robot.get("ros_ready")
                    if robot
                    else False
                ),
                "motion": (
                    robot.get("motion", {})
                    if robot
                    else {}
                ),
                "last_error": (
                    robot.get("ros_error")
                    if robot
                    else robot_response["error"]
                ),
            },
        }

    def submit_find_marvin(self, *, execute=False, marvin_open_space_confirmed=False, marvin_target_mode="gemini", admission_guard=None):
        """Fail closed, then submit the one fixed FIND_OBJECT shortcut."""
        if marvin_target_mode not in ("gemini", "apriltag"):
            return 400, {"ok": False, "accepted": False, "error": "marvin_target_mode_invalid"}
        if execute is not True:
            return 200, {
                "ok": True,
                "accepted": False,
                "executed": False,
                "dry_run": True,
                "target": "marvin",
                "mission": None,
                "reason": (
                    "Dry-run mode: Find Marvin mission was not submitted."
                ),
            }

        snapshot_response = request_json(
            "GET",
            f"{COGNITIVE_RUNTIME_URL}/find-marvin/admission-snapshot",
            timeout=5.0,
        )
        snapshot = (
            snapshot_response.get("data")
            if snapshot_response.get("ok") is True
            else None
        )
        if not isinstance(snapshot, dict):
            return 503, {
                "ok": False,
                "accepted": False,
                "error": "Find Marvin admission snapshot unavailable.",
                "reasons": [
                    snapshot_response.get("error")
                    or "find_marvin_admission_snapshot_unavailable"
                ],
            }

        snapshot_shape_valid = bool(
            snapshot.get("ok") is True
            and isinstance(snapshot.get("evaluation_timestamp"), str)
            and isinstance(snapshot.get("runtime"), dict)
            and isinstance(snapshot.get("lidar"), dict)
            and isinstance(snapshot.get("forward_interlock"), dict)
            and isinstance(snapshot.get("bridge"), dict)
            and isinstance(snapshot.get("reasons"), list)
            and type(snapshot.get("admission_ready")) is bool
        )
        if not snapshot_shape_valid:
            return 503, {
                "ok": False,
                "accepted": False,
                "error": "Find Marvin admission snapshot malformed.",
                "reasons": ["find_marvin_admission_snapshot_malformed"],
                "admission_snapshot": snapshot,
            }

        admission = snapshot.get("apriltag_admission") if marvin_target_mode == "apriltag" else snapshot
        if (not isinstance(admission, dict) or admission.get("admission_ready") is not True
                or not isinstance(admission.get("reasons"), list)):
            return 409, {
                "ok": False,
                "accepted": False,
                "error": "Find Marvin preflight failed.",
                "reasons": admission.get("reasons", ["apriltag admission unavailable"]) if isinstance(admission, dict)
                    else ["apriltag admission unavailable"],
                "admission_snapshot": snapshot,
            }

        payload = {
            "source_text": "Find Marvin.",
            "intent": {
                "intent": "FIND_OBJECT",
                "speech": "Find Marvin.",
                "target": "marvin",
                "marvin_open_space_confirmed": marvin_open_space_confirmed,
                **({"marvin_target_mode": "apriltag"} if marvin_target_mode == "apriltag" else {}),
            },
        }
        if admission_guard is not None and admission_guard() is not True:
            return 409, {"ok": False, "accepted": False, "error": "Onboard voice request was cancelled."}
        response = request_json(
            "POST",
            f"{COGNITIVE_RUNTIME_URL}/missions",
            payload=payload,
            timeout=15.0,
        )
        return (
            response["status_code"] or 503,
            response["data"] or {
                "ok": False,
                "accepted": False,
                "error": response["error"] or "Runtime mission submission failed.",
            },
        )

    def submit_marvin_one_step_test(self, *, execute=False):
        """Submit the isolated Marvin-only one-forward validation mission."""
        if execute is not True:
            return 200, {
                "ok": True, "accepted": False, "executed": False,
                "dry_run": True, "target": "marvin", "mission": None,
                "reason": "Dry-run mode: Marvin one-step test was not submitted.",
            }

        status = self.dashboard_status()
        runtime = status.get("runtime", {})
        missions = status.get("missions", {})
        lidar = runtime.get("lidar", {})
        lidar = lidar if isinstance(lidar, dict) else {}
        interlock = runtime.get("forward_interlock", {})
        interlock = interlock if isinstance(interlock, dict) else {}
        robot = status.get("robot", {})
        motion_value = robot.get("motion", {})
        motion = motion_value if isinstance(motion_value, dict) else {}

        def stopped_number(value):
            return bool(isinstance(value, (int, float)) and not isinstance(value, bool)
                        and math.isfinite(value) and value == 0)

        requirements = (
            (runtime.get("connected") is True, "runtime status unavailable"),
            (runtime.get("running") is True, "runtime is not running"),
            (runtime.get("state") == "IDLE", "runtime is not IDLE"),
            (runtime.get("last_error") is None, "runtime reports an error"),
            (missions.get("active") is None, "another mission is active"),
            (missions.get("queue_count") == 0, "mission queue is not empty"),
            (robot.get("connected") is True, "Robot Bridge status unavailable"),
            (robot.get("status") == "READY", "Robot Bridge is not READY"),
            (robot.get("ros_ready") is True, "Robot Bridge ROS is not ready"),
            (isinstance(motion_value, dict), "Robot Bridge motion telemetry is unavailable"),
            (stopped_number(motion.get("linear_x")), "Robot Bridge linear motion is not zero"),
            (stopped_number(motion.get("linear_y", 0.0)), "Robot Bridge lateral motion is not zero"),
            (stopped_number(motion.get("angular_z")), "Robot Bridge angular motion is not zero"),
            (motion.get("streaming") is False, "Robot Bridge streaming motion is active"),
            (lidar.get("running") is True, "LiDAR worker is not running"),
            (lidar.get("available") is True, "LiDAR is unavailable"),
            (lidar.get("valid") is True, "LiDAR is invalid"),
            (lidar.get("reason") == "fresh", "LiDAR is not fresh"),
            (lidar.get("front_state") == "CLEAR", "LiDAR front is not clear"),
            (interlock.get("configured") is True, "forward interlock is not configured"),
            (interlock.get("monitor_running") is True, "forward interlock monitor is not running"),
            (interlock.get("forward_permitted") is True, "forward motion is not permitted"),
            (interlock.get("reason") == "fresh_clear", "forward interlock is not fresh_clear"),
            (interlock.get("active_forward") is False, "forward motion is active"),
            (interlock.get("pending_forward") is False, "forward motion is pending"),
        )
        failures = [reason for safe, reason in requirements if not safe]
        if failures:
            return 409, {"ok": False, "accepted": False,
                         "error": "Marvin one-step test preflight failed.", "reasons": failures}

        response = request_json(
            "POST", f"{COGNITIVE_RUNTIME_URL}/missions",
            payload={
                "source_text": "Marvin One-Step Test.",
                "intent": {
                    "intent": "FIND_OBJECT", "speech": "Marvin One-Step Test.",
                    "target": "marvin", "marvin_one_step_test": True,
                },
            }, timeout=15.0,
        )
        return response["status_code"] or 503, response["data"] or {
            "ok": False, "accepted": False,
            "error": response["error"] or "Runtime mission submission failed.",
        }

    def submit_marvin_centering_step(self, *, execute=False):
        """Submit the explicit one-turn Marvin centering test."""
        if execute is not True:
            return 200, {
                "ok": True, "accepted": False, "executed": False,
                "dry_run": True, "target": "marvin", "mission": None,
                "reason": "Dry-run mode: Marvin centering step was not submitted.",
            }
        status = self.dashboard_status()
        runtime = status.get("runtime", {})
        missions = status.get("missions", {})
        lidar = runtime.get("lidar", {}) if isinstance(runtime.get("lidar", {}), dict) else {}
        interlock = runtime.get("forward_interlock", {}) if isinstance(runtime.get("forward_interlock", {}), dict) else {}
        robot = status.get("robot", {})
        motion = robot.get("motion", {}) if isinstance(robot.get("motion", {}), dict) else {}

        def stopped(value):
            return (isinstance(value, (int, float)) and not isinstance(value, bool)
                    and math.isfinite(value) and value == 0)

        requirements = (
            (runtime.get("connected") is True, "runtime status unavailable"),
            (runtime.get("running") is True, "runtime is not running"),
            (runtime.get("state") == "IDLE", "runtime is not IDLE"),
            (runtime.get("last_error") is None, "runtime reports an error"),
            (missions.get("active") is None, "another mission is active"),
            (missions.get("queue_count") == 0, "mission queue is not empty"),
            (robot.get("connected") is True, "Robot Bridge status unavailable"),
            (robot.get("status") == "READY", "Robot Bridge is not READY"),
            (robot.get("ros_ready") is True, "Robot Bridge ROS is not ready"),
            (stopped(motion.get("linear_x")), "Robot Bridge linear motion is not zero"),
            (stopped(motion.get("linear_y", 0.0)), "Robot Bridge lateral motion is not zero"),
            (stopped(motion.get("angular_z")), "Robot Bridge angular motion is not zero"),
            (motion.get("streaming") is False, "Robot Bridge streaming motion is active"),
            (lidar.get("running") is True, "LiDAR worker is not running"),
            (lidar.get("available") is True, "LiDAR is unavailable"),
            (lidar.get("valid") is True, "LiDAR is invalid"),
            (lidar.get("reason") == "fresh", "LiDAR is not fresh"),
        )
        failures = [reason for safe, reason in requirements if not safe]
        if failures:
            return 409, {"ok": False, "accepted": False,
                         "error": "Marvin centering preflight failed.", "reasons": failures}
        response = request_json(
            "POST", f"{COGNITIVE_RUNTIME_URL}/missions",
            payload={"source_text": "Marvin Centering Step.", "intent": {
                "intent": "FIND_OBJECT", "speech": "Marvin Centering Step.",
                "target": "marvin", "marvin_centering_test": True,
            }}, timeout=15.0,
        )
        return response["status_code"] or 503, response["data"] or {
            "ok": False, "accepted": False,
            "error": response["error"] or "Runtime mission submission failed.",
        }

    def submit_marvin_guarded_approach(self, *, execute=False):
        """Submit the bounded Marvin align-and-approach test."""
        if execute is not True:
            return 200, {
                "ok": True, "accepted": False, "executed": False,
                "dry_run": True, "target": "marvin", "mission": None,
                "reason": "Dry-run mode: Marvin guarded approach was not submitted.",
            }
        status = self.dashboard_status()
        runtime = status.get("runtime", {})
        missions = status.get("missions", {})
        lidar = runtime.get("lidar", {}) if isinstance(runtime.get("lidar", {}), dict) else {}
        robot = status.get("robot", {})
        motion = robot.get("motion", {}) if isinstance(robot.get("motion", {}), dict) else {}

        def stopped(value):
            return (isinstance(value, (int, float)) and not isinstance(value, bool)
                    and math.isfinite(value) and value == 0)

        requirements = (
            (runtime.get("connected") is True, "runtime status unavailable"),
            (runtime.get("running") is True, "runtime is not running"),
            (runtime.get("state") == "IDLE", "runtime is not IDLE"),
            (runtime.get("last_error") is None, "runtime reports an error"),
            (missions.get("active") is None, "another mission is active"),
            (missions.get("queue_count") == 0, "mission queue is not empty"),
            (robot.get("connected") is True, "Robot Bridge status unavailable"),
            (robot.get("status") == "READY", "Robot Bridge is not READY"),
            (robot.get("ros_ready") is True, "Robot Bridge ROS is not ready"),
            (stopped(motion.get("linear_x")), "Robot Bridge linear motion is not zero"),
            (stopped(motion.get("linear_y", 0.0)), "Robot Bridge lateral motion is not zero"),
            (stopped(motion.get("angular_z")), "Robot Bridge angular motion is not zero"),
            (motion.get("streaming") is False, "Robot Bridge streaming motion is active"),
            (lidar.get("running") is True, "LiDAR worker is not running"),
            (lidar.get("available") is True, "LiDAR is unavailable"),
            (lidar.get("valid") is True, "LiDAR is invalid"),
            (lidar.get("reason") == "fresh", "LiDAR is not fresh"),
        )
        failures = [reason for safe, reason in requirements if not safe]
        if failures:
            return 409, {"ok": False, "accepted": False,
                         "error": "Marvin guarded approach preflight failed.", "reasons": failures}
        response = request_json(
            "POST", f"{COGNITIVE_RUNTIME_URL}/missions",
            payload={"source_text": "Marvin Guarded Approach.", "intent": {
                "intent": "FIND_OBJECT", "speech": "Marvin Guarded Approach.",
                "target": "marvin", "marvin_guarded_approach_test": True,
            }}, timeout=15.0,
        )
        return response["status_code"] or 503, response["data"] or {
            "ok": False, "accepted": False,
            "error": response["error"] or "Runtime mission submission failed.",
        }

    def relay_runtime_json(
        self,
        method,
        runtime_path,
        payload=None,
        timeout=15.0,
    ):
        """
        Forward a JSON request to the Cognitive Runtime API.

        The browser communicates only with the Voice Relay. The relay
        preserves the Runtime API status code and response body so the
        Operator Console receives the authoritative backend result.
        """
        response = request_json(
            method,
            f"{COGNITIVE_RUNTIME_URL}{runtime_path}",
            payload=payload,
            timeout=timeout,
        )

        status_code = response["status_code"] or 503

        response_payload = response["data"]

        if not isinstance(response_payload, dict):
            response_payload = {
                "ok": False,
                "error": (
                    response["error"]
                    or "Cognitive Runtime API is unavailable."
                ),
            }

        self.send_json(
            status_code,
            response_payload,
        )

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_cors_headers()
        self.end_headers()


    def persistent_map_runtime(self):
        try:
            from persistent_map_refresh_runtime import (
                get_persistent_map_refresh_runtime,
            )

        except ImportError:
            from voice_relay.persistent_map_refresh_runtime import (
                get_persistent_map_refresh_runtime,
            )

        return get_persistent_map_refresh_runtime()


    def persistent_map_refresh_status(self):
        runtime = self.persistent_map_runtime()

        return 200, {
            "ok": True,
            "persistent_map_refresh":
                runtime.status(),
        }


    def prepare_persistent_map_refresh(self):
        """
        Establish a fail-closed stationary state before
        persistent-map capture or promotion.

        This never starts navigation, starts mapping, creates a
        motion lease, submits a goal, or publishes cmd_vel.
        """
        stationary_error = (
            self.ensure_mayday_stationary()
        )

        if stationary_error is not None:
            return stationary_error

        navigation_runtime = (
            get_tony2_navigation_runtime()
        )

        mapping_runtime = (
            get_tony2_mapping_runtime()
        )

        try:
            navigation_runtime.stop()
            mapping_runtime.stop()

        except Exception as exc:
            return (
                "Unable to establish persistent-map "
                f"refresh stop state: {exc}"
            )

        stationary_error = (
            self.ensure_mayday_stationary()
        )

        if stationary_error is not None:
            return stationary_error

        navigation = (
            navigation_runtime.status()
        )

        mapping = (
            mapping_runtime.status()
        )

        if navigation.get(
            "running"
        ) is True:
            return (
                "Tony2 navigation must be stopped "
                "before persistent-map refresh."
            )

        if navigation.get(
            "motion_output_connected"
        ) is True:
            return (
                "Motion output must be disconnected "
                "before persistent-map refresh."
            )

        if navigation.get(
            "goal_active"
        ) is True:
            return (
                "A navigation goal is still active."
            )

        if mapping.get(
            "running"
        ) is True:
            return (
                "Tony2 mapping must be stopped "
                "before persistent-map refresh."
            )

        return None


    def persistent_map_refresh_start(self):
        runtime = (
            self.persistent_map_runtime()
        )

        if runtime.busy():
            return 409, {
                "ok": False,
                "error": (
                    "Persistent map refresh "
                    "is already running."
                ),
                "persistent_map_refresh":
                    runtime.status(),
            }

        error = (
            self.prepare_persistent_map_refresh()
        )

        if error is not None:
            return 503, {
                "ok": False,
                "error": error,
                "persistent_map_refresh":
                    runtime.status(),
            }

        try:
            status = runtime.start_refresh()

        except Exception as exc:
            return 503, {
                "ok": False,
                "error": str(exc),
                "persistent_map_refresh":
                    runtime.status(),
            }

        return 202, {
            "ok": True,
            "action":
                "persistent_map_refresh_started",
            "message": (
                "Stationary persistent-map "
                "capture started. "
                "Mayday must remain stationary."
            ),
            "persistent_map_refresh":
                status,
        }


    def persistent_map_refresh_cancel(self):
        runtime = (
            self.persistent_map_runtime()
        )

        try:
            status = runtime.cancel()

        except Exception as exc:
            return 503, {
                "ok": False,
                "error": str(exc),
                "persistent_map_refresh":
                    runtime.status(),
            }

        return 200, {
            "ok": True,
            "action":
                "persistent_map_refresh_cancelled",
            "persistent_map_refresh":
                status,
        }


    def persistent_map_refresh_discard(self):
        runtime = (
            self.persistent_map_runtime()
        )

        try:
            status = runtime.discard()

        except Exception as exc:
            return 503, {
                "ok": False,
                "error": str(exc),
                "persistent_map_refresh":
                    runtime.status(),
            }

        return 200, {
            "ok": True,
            "action":
                "persistent_map_candidate_discarded",
            "persistent_map_refresh":
                status,
        }


    def persistent_map_refresh_promote(self):
        runtime = (
            self.persistent_map_runtime()
        )

        error = (
            self.prepare_persistent_map_refresh()
        )

        if error is not None:
            return 503, {
                "ok": False,
                "error": error,
                "persistent_map_refresh":
                    runtime.status(),
            }

        try:
            status = runtime.promote()

        except Exception as exc:
            return 503, {
                "ok": False,
                "error": str(exc),
                "persistent_map_refresh":
                    runtime.status(),
            }

        return 200, {
            "ok": True,
            "action":
                "persistent_map_candidate_promoted",
            "message": (
                "New stationary persistent map is active. "
                "Fixed-map navigation will use it "
                "on its next start."
            ),
            "persistent_map_refresh":
                status,
        }


    def camera_frame(self):
        """Proxy the configured JPEG unchanged, retaining its own frame identity.

        Same-origin delivery lets the browser read source headers; the native
        camera endpoint does not expose CORS headers. No client URL is accepted.
        """
        camera_request_id = uuid.uuid4().hex
        camera_diagnostics = {"operation": "camera_jpeg_get", "request_path": "/dashboard/camera-frame"}
        try:
            camera_url = ConfigurationManager().camera_relay_url
            camera_diagnostics["upstream_url"] = camera_url
            request = urllib.request.Request(
                camera_url,
                headers={"Cache-Control": "no-cache"}, method="GET")
            # A redirect must not silently change the camera/source identity.
            class NoRedirect(urllib.request.HTTPRedirectHandler):
                def redirect_request(self, *args, **kwargs):
                    return None
            with urllib.request.build_opener(NoRedirect).open(request, timeout=1.0) as response:
                camera_diagnostics["upstream_http_status"] = response.status
                if response.headers.get_content_type() != "image/jpeg":
                    raise ValueError("camera_frame_not_jpeg")
                body = response.read(2 * 1024 * 1024 + 1)
                if not body or len(body) > 2 * 1024 * 1024:
                    raise ValueError("camera_frame_size_invalid")
                headers = {k: response.headers.get(k) for k in (
                    "X-Mayday-Source-Stamp-Sec", "X-Mayday-Source-Stamp-Nanosec")}
            camera_diagnostics["operation"] = "downstream_write"
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            for key, value in headers.items():
                if value is not None:
                    self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)
        except (OSError, ValueError, http.client.HTTPException) as exc:
            log_camera_failure(exc, "mayday", camera_diagnostics, camera_request_id)
            self.send_json(503, {"ok": False, "error": "camera_frame_unavailable"})

    def do_GET(self):
        path = urlparse(self.path).path

        if path == '/dashboard/safety/recovery-permit':
            query=parse_qs(urlparse(self.path).query)
            if set(query)!={'robot_id','controller_session','bridge_epoch','request_id'} or any(len(v)!=1 for v in query.values()):
                self.send_json(400,dict(ok=False,reason='recovery_query_invalid'));return
            response=request_json('GET',COGNITIVE_RUNTIME_URL+'/safety/recovery-permit?'+urlencode(
                {k:v[0]for k,v in query.items()}),timeout=.1)
            self.send_json(response.get('status_code')or 503,response.get('data')or dict(ok=False,reason='recovery_permit_unavailable'));return

        if path == '/dashboard/find-marvin/cooperative/guidance':
            query=parse_qs(urlparse(self.path).query)
            if set(query)!={'robot_id','child_mission_id','request_id'} or any(len(v)!=1 for v in query.values()):
                self.send_json(400,dict(ok=False,error='guided_permit_query_invalid'));return
            response=request_json('GET',COGNITIVE_RUNTIME_URL+'/find-marvin/cooperative/guidance?'+urlencode(
                {k:v[0]for k,v in query.items()}),timeout=1.)
            self.send_json(response.get('status_code') or 503,response.get('data')or dict(ok=False,error='guided_permit_unavailable'));return

        if path == '/dashboard/find-marvin/cooperative/initial-stop':
            query=parse_qs(urlparse(self.path).query)
            if set(query)!={'robot_id','child_mission_id','request_id'} or any(len(v)!=1 for v in query.values()):
                self.send_json(400,dict(ok=False,error='initial_stop_permit_query_invalid'));return
            response=request_json('GET',COGNITIVE_RUNTIME_URL+'/find-marvin/cooperative/initial-stop?'+urlencode(
                {key:value[0]for key,value in query.items()}),timeout=.5)
            self.send_json(response.get('status_code') or 503,response.get('data')or dict(ok=False,error='initial_stop_permit_unavailable'));return

        if path == "/dashboard/controls/status":
            result = get_dual_controls().readiness()
            if _SPOKEN_EXCHANGE is not None:
                beacon=_SPOKEN_EXCHANGE.snapshot().get('cooperative_beacon') or {}
                mission=(result.get('both') or {}).get('mission') or {}
                acoustic=mission.get('acoustic') or {}
                if (beacon.get('parent_mission_id')==mission.get('parent_mission_id')
                        and beacon.get('request_id') and beacon.get('request_id')==acoustic.get('request_id')):
                    acoustic['beacon']=beacon
                    mission['acoustic']=acoustic
            result["read_only"] = dashboard_read_only()
            if result["read_only"]:
                for robot in result["robots"].values():
                    robot["find_marvin"]["available"] = False
                    robot["find_marvin"]["reasons"].append("Dashboard mission admission is read-only")
                    robot["listening"]["available"] = False
                result["both"]["listening"]["available"] = False
            self.send_json(200, result)
            return

        if path == '/onboard-voice/exchange':
            self.send_json(200, _SPOKEN_EXCHANGE.snapshot() if _SPOKEN_EXCHANGE is not None else
                           dict(state='IDLE', robots={}, mission_submitted=False))
            return

        if path == "/onboard-voice/direction":
            started = time.monotonic()
            from respeaker_direction import DirectionDisplay, offline_robot
            try:
                mayday = get_direction_display().snapshot()
            except Exception:
                mayday = DirectionDisplay.empty("unavailable")
            try:
                jackie = get_jackie_direction_display().snapshot()
            except Exception:
                jackie = DirectionDisplay.empty("unavailable", robot_id="jackie", calibration=None)
            result = {"robots": {"mayday": mayday, "jackie": jackie}}
            result["response_elapsed_ms"] = (time.monotonic() - started) * 1000
            self.send_json(200, result)
            return

        if path == "/dashboard/robots/jackie/marvin-tracking":
            response = request_json("GET", f"{COGNITIVE_RUNTIME_URL}/find-marvin/robots/jackie/tracking", timeout=0.5)
            data = response.get("data") if response.get("ok") is True else None
            valid = (isinstance(data, dict) and data.get("robot_id") == "jackie"
                     and (data.get("tracker") is None or isinstance(data.get("tracker"), dict)
                          and data["tracker"].get("robot_id") == "jackie"))
            output = dict(data) if valid else {"robot_id": "jackie", "tracker": None}
            request_id = uuid.uuid4().hex
            output["overlay_request_id"] = request_id
            if not valid:
                output["overlay_diagnostics"] = {"reason": "runtime_transport_failed" if response.get("ok") is not True else "runtime_payload_rejected"}
            # Metadata only: never log JPEG bytes, authentication or request headers.
            diagnostic = output.get("overlay_diagnostics") or {}
            record = {
                "request_id": request_id, "robot_id": "jackie",
                "mission_id": output.get("mission_id") or diagnostic.get("mission_id"),
                "upstream_status": response.get("status_code"),
                "reason": diagnostic.get("reason", "runtime_diagnostics_missing"),
                "source_frame_stamp_ns": diagnostic.get("source_frame_stamp_ns"),
                "effective_age_ms": diagnostic.get("effective_age_ms"),
                "tracking_age_ms": diagnostic.get("tracking_age_ms"),
                "jpeg_saved": diagnostic.get("jpeg_saved"), "jpeg_bytes": diagnostic.get("jpeg_bytes"),
                "has_tracker": output.get("tracker") is not None, "has_frame": output.get("frame") is not None,
                "has_negative": output.get("detection") is not None}
            if record["mission_id"] or not valid:
                print("[jackie-overlay] " + json.dumps(record, separators=(",", ":")), flush=True)
            self.send_json(200, output)
            return

        if path == "/dashboard/robots/jackie/arrival-frame":
            try:
                query=parse_qs(urlparse(self.path).query)
                if set(query)!={'parent_mission_id','follower_mission_id'} or any(len(v)!=1 for v in query.values()):
                    raise ValueError('operator_arrival.current_mission_scope_required')
                started=time.monotonic()
                request=urllib.request.Request(COGNITIVE_RUNTIME_URL+'/find-marvin/robots/jackie/arrival-frame?'+urlencode({k:v[0]for k,v in query.items()}))
                with urllib.request.urlopen(request,timeout=2.)as response:
                    if response.headers.get('Content-Type')!='image/jpeg':raise ValueError('operator_arrival.invalid_frame_response')
                    metadata=json.loads(response.headers['X-Operator-Arrival-View'])
                    body=response.read(2*1024*1024+1)
                    if not 0<len(body)<=2*1024*1024:raise ValueError('operator_arrival.invalid_frame_size')
                # Both processes use this same TONY2 kernel monotonic clock.
                # Keep camera acquisition/HTTP time once, not once per proxy.
                frame=metadata['frame'];now=time.monotonic()
                received=frame['received_monotonic_seconds'];source_age=frame['source_age_at_receipt_bound_seconds']
                if not all(type(x)in(int,float)and math.isfinite(x)for x in(received,source_age))or not 0<=received<=now or source_age<0:
                    raise ValueError('operator_arrival.invalid_local_camera_clock')
                metadata['age_seconds']=source_age+now-received
                metadata['pre_response_seconds']=now-started
                self.send_response(200)
                self.send_header('Content-Type','image/jpeg');self.send_header('Cache-Control','no-store')
                self.send_header('Content-Length',str(len(body)))
                self.send_header('X-Operator-Arrival-View',json.dumps(metadata,separators=(',',':')))
                self.end_headers();self.wfile.write(body)
            except Exception:
                self.send_json(409,dict(ok=False,error='operator_arrival.fresh_stopped_view_unavailable'))
            return

        if path.startswith("/dashboard/robots/"):
            parts = path.split("/")
            if len(parts) != 5 or parts[3] not in ("mayday", "jackie") or parts[4] not in ("camera-frame", "lidar", "status"):
                self.send_json(404, {"ok": False, "error": "unknown_robot_sensor"})
                return
            robot, sensor = parts[3:]
            camera_diagnostics = {"request_path": path}
            camera_request_id = uuid.uuid4().hex if sensor == "camera-frame" else None
            try:
                if sensor == "camera-frame":
                    started = time.monotonic()
                    display_request=parse_qs(urlparse(self.path).query).get('detections')==['1']
                    body, headers = _ROBOT_SENSORS.camera(robot, diagnostics=camera_diagnostics,
                        **({'share_inflight':True}if display_request else{}))
                    # UI-only opt-in; Runtime's raw camera path is unchanged.
                    if parse_qs(urlparse(self.path).query).get("detections") == ["1"]:
                        body, headers, evidence = _PASSIVE_CAMERA_DISPLAY.attach(robot, body, headers,
                            started=started, yolo_url=VISION_SERVER_URL.rsplit("/detections/", 1)[0] + "/detections/frame/latest")
                        headers["X-Camera-Detections"] = json.dumps(evidence, separators=(",", ":"), ensure_ascii=True)
                    camera_diagnostics["operation"] = "downstream_write"
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(body)))
                    for key, value in headers.items():
                        self.send_header(key, value)
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    payload = getattr(_ROBOT_SENSORS, sensor)(robot)
                    if sensor == "status":
                        result = request_json("GET", f"{COGNITIVE_RUNTIME_URL}/status", timeout=0.5)
                        runtime = result.get("data") if result.get("ok") else None
                        if isinstance(runtime, dict) and runtime.get("running") is True:
                            mission = runtime.get("active_mission") or {}
                            owns_mission = (mission.get("robot_id") or "mayday") in (robot, "both")
                            payload.update(mission_available=True,
                                           mission_state=(mission.get("status") or runtime.get("runtime_state") or runtime.get("state") or "UNKNOWN") if owns_mission else "IDLE",
                                           mission_id=mission.get("mission_id") if owns_mission else None)
                    self.send_json(200, payload)
            except SENSOR_FAILURES as exc:
                if sensor == "camera-frame":
                    log_camera_failure(exc, robot, camera_diagnostics, camera_request_id)
                error = str(exc) if isinstance(exc, ValueError) else "sensor_unavailable"
                if (sensor == "camera-frame" and isinstance(exc, CameraJpegBodyTimeout)
                        and camera_diagnostics.get("operation") == "camera_jpeg_get"):
                    error = "upstream_jpeg_body_timeout"
                failure = {"robot_id": robot, "status": "OFFLINE", "ok": False, "error": error}
                if sensor != "camera-frame" and getattr(exc, "sensor_failure_stage", None) == "camera_status_get":
                    # No new sensor evidence: a shared verification outage cannot
                    # establish that the Bridge or LiDAR publisher is offline.
                    failure.update(status="UNVERIFIED", failure_stage="camera_status_get")
                self.send_json(503, failure)
            return

        if path == "/dashboard/camera-frame":
            self.camera_frame()
            return

        if path == "/dashboard/marvin-tracking":
            response = request_json("GET", f"{COGNITIVE_RUNTIME_URL}/find-marvin/robots/mayday/tracking", timeout=0.5)
            data = response.get("data") if response.get("ok") is True else None
            # Keep the public Mayday response exactly {"tracker": ...}; robot
            # selection and mission/freshness checks live in the shared accessor.
            self.send_json(200, {"tracker": data.get("tracker")
                if isinstance(data, dict) and data.get("robot_id") == "mayday" else None})
            return

        static_files = {
            "/dual_robot_controls.js": (Path(__file__).with_name("dual_robot_controls.js"), "application/javascript; charset=utf-8"),
            "/dual_robot_controls.css": (Path(__file__).with_name("dual_robot_controls.css"), "text/css; charset=utf-8"),
            "/dual_robot_sensors.js": (Path(__file__).with_name("dual_robot_sensors.js"), "application/javascript; charset=utf-8"),
            "/dual_robot_sensors.css": (Path(__file__).with_name("dual_robot_sensors.css"), "text/css; charset=utf-8"),
            '/spoken_exchange.js': (SPOKEN_EXCHANGE_JS_FILE, 'application/javascript; charset=utf-8'),
            "/sound_direction.js": (SOUND_DIRECTION_JS_FILE, "application/javascript; charset=utf-8"),
            "/sound_direction.css": (SOUND_DIRECTION_CSS_FILE, "text/css; charset=utf-8"),
            "/marvin_tracking.js": (MARVIN_TRACKING_JS_FILE, "application/javascript; charset=utf-8"),
            "/operator_console.css": (
                OPERATOR_CSS_FILE,
                "text/css; charset=utf-8",
            ),
            "/operator_console.js": (
                OPERATOR_JS_FILE,
                "application/javascript; charset=utf-8",
            ),
        }

        if path in static_files:
            static_path, content_type = (
                static_files[path]
            )

            if not static_path.exists():
                self.send_json(
                    404,
                    {
                        "ok": False,
                        "error": (
                            f"{static_path.name} "
                            "was not found."
                        ),
                    },
                )
                return

            body = static_path.read_bytes()

            self.send_response(200)
            self.send_cors_headers()
            self.send_header(
                "Content-Type",
                content_type,
            )
            self.send_header(
                "Cache-Control",
                "no-store",
            )
            self.send_header(
                "Content-Length",
                str(len(body)),
            )
            self.end_headers()
            self.wfile.write(body)
            return

        if path in ("/", "/index.html"):
            if not HTML_FILE.exists():
                self.send_json(
                    500,
                    {
                        "ok": False,
                        "error": (
                            "index.html was not found"
                        ),
                    },
                )
                return

            body = HTML_FILE.read_bytes()

            self.send_response(200)
            self.send_cors_headers()

            self.send_header(
                "Content-Type",
                "text/html; charset=utf-8",
            )
            self.send_header("Cache-Control", "no-store")

            self.send_header(
                "Content-Length",
                str(len(body)),
            )

            self.end_headers()
            self.wfile.write(body)
            return

        if path == "/status":
            self.send_json(
                200,
                {
                    "ok": True,
                    "service": (
                        "mini_pupper_browser_voice_relay"
                    ),
                    "submission_mode": (
                        "read_only" if dashboard_read_only() else "persistent_runtime"
                    ),
                    "read_only": dashboard_read_only(),
                    "runtime_url": (
                        COGNITIVE_RUNTIME_URL
                    ),
                    "vision_url": VISION_SERVER_URL,
                    "robot_bridge_url": (
                        ROBOT_BRIDGE_URL
                    ),
                    "project_directory": (
                        str(PROJECT_DIR)
                    ),
                },
            )
            return

        if path == "/dashboard/find-object-preview":
            target_values = parse_qs(urlparse(self.path).query).get(
                "target",
                [],
            )
            target = target_values[0].strip() if target_values else ""
            if not target:
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "preview": True,
                        "error": "A non-empty target is required.",
                    },
                )
                return

            response = request_json(
                "GET",
                f"{COGNITIVE_RUNTIME_URL}/find-object/preview"
                f"?target={quote(target)}",
                timeout=FIND_OBJECT_PREVIEW_TIMEOUT_SECONDS,
            )
            self.send_json(
                response["status_code"] or 503,
                response["data"] or {
                    "ok": False,
                    "preview": True,
                    "target": target.lower(),
                    "error": response["error"] or "Preview unavailable.",
                },
            )
            return

        if path == "/dashboard/lidar":
            status_code, payload = self.lidar_status()
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/lidar-sectors":
            status_code, payload = self.lidar_sectors_status()
            self.send_json(status_code, payload)
            return


        if path == "/dashboard/persistent-map/refresh-status":
            status_code, payload = (
                self.persistent_map_refresh_status()
            )

            self.send_json(
                status_code,
                payload,
            )
            return

        if path == "/dashboard/persistent-map/refresh-candidate":
            runtime = (
                self.persistent_map_runtime()
            )

            try:
                payload = (
                    runtime.candidate_map_payload()
                )

            except Exception as exc:
                self.send_json(
                    503,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )
                return

            if payload is None:
                self.send_json(
                    404,
                    {
                        "ok": False,
                        "error": (
                            "No stationary map "
                            "candidate is ready."
                        ),
                    },
                )
                return

            self.send_json(
                200,
                payload,
            )
            return

        if path == "/dashboard/map":
            runtime = (
                self.persistent_map_runtime()
            )

            try:
                active_map = (
                    runtime.active_map_payload()
                )

            except Exception as exc:
                self.send_json(
                    503,
                    {
                        "ok": False,
                        "error": (
                            "Dashboard-promoted "
                            "persistent map could "
                            f"not be loaded: {exc}"
                        ),
                    },
                )
                return

            if active_map is not None:
                self.send_json(
                    200,
                    active_map,
                )
                return

        if path == "/dashboard/startup-proof-stream":
            try:
                from startup_proof import (
                    STARTUP_CHECK_PLAN,
                    prove_ready,
                )

                navigation = (
                    get_tony2_navigation_runtime()
                    .status()
                )

            except Exception as exc:
                self.send_json(
                    503,
                    {
                        "ok": False,
                        "ready": False,
                        "verdict": "NOT_READY",
                        "error": str(exc),
                    },
                )
                return

            self.send_response(
                200
            )

            self.send_header(
                "Content-Type",
                (
                    "application/x-ndjson; "
                    "charset=utf-8"
                ),
            )

            self.send_header(
                "Cache-Control",
                "no-store",
            )

            self.send_header(
                "Connection",
                "close",
            )

            self.end_headers()

            self.close_connection = True

            def send_stream_event(
                payload,
            ):
                wire = (
                    json.dumps(
                        payload,
                        separators=(",", ":"),
                    )
                    + "\n"
                ).encode(
                    "utf-8"
                )

                self.wfile.write(
                    wire
                )

                self.wfile.flush()

            try:
                send_stream_event(
                    {
                        "type": "plan",
                        "checks": list(
                            STARTUP_CHECK_PLAN
                        ),
                    }
                )

                def progress_callback(
                    check,
                ):
                    send_stream_event(
                        {
                            "type": "check",
                            "check": check,
                        }
                    )

                proof = prove_ready(
                    navigation,
                    progress_callback=(
                        progress_callback
                    ),
                )

                send_stream_event(
                    {
                        "type": "complete",
                        "proof": proof,
                    }
                )

            except (
                BrokenPipeError,
                ConnectionResetError,
            ):
                pass

            except Exception as exc:
                try:
                    send_stream_event(
                        {
                            "type": "error",
                            "error": str(exc),
                        }
                    )
                except OSError:
                    pass

            return

        if path == "/dashboard/startup-proof":
            try:
                from startup_proof import prove_ready

                navigation = (
                    get_tony2_navigation_runtime()
                    .status()
                )

                payload = prove_ready(
                    navigation
                )

                self.send_json(
                    200,
                    payload,
                )

            except Exception as exc:
                self.send_json(
                    503,
                    {
                        "ok": False,
                        "ready": False,
                        "verdict": "NOT_READY",
                        "error": str(exc),
                    },
                )

            return

        if path == "/dashboard/navigation-control":
            status_code, payload = (
                self.navigation_control_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/navigation-pose":
            status_code, payload = (
                self.navigation_pose_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/planning-control":
            status_code, payload = (
                self.planning_control_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/localization-control":
            status_code, payload = (
                self.localization_control_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/localization":
            status_code, payload = self.localization_status()
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/map":
            status_code, payload = self.map_status()
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/mapping-pose":
            status_code, payload = self.mapping_pose_status()
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/mapping-map":
            status_code, payload = (
                self.tony2_live_mapping_map_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/mapping-control":
            status_code, payload = (
                self.tony2_mapping_control_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/mapping-navigation-status":
            status_code, payload = (
                self.mapping_navigation_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/map-candidates":
            status_code, payload = (
                self.candidate_map_status()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/status":
            self.send_json(
                200,
                self.dashboard_status(),
            )
            return

        if path == "/dashboard/runtime-details":
            # Large retained evidence is explicitly requested, never polled.
            response = request_json(
                "GET", f"{COGNITIVE_RUNTIME_URL}/status?details=1", timeout=8.0,
            )
            self.send_json(response["status_code"] or 503, response["data"] or {
                "ok": False, "error": response["error"] or "Runtime details unavailable.",
            })
            return

        if path == "/dashboard/config":
            response = request_json(
                "GET",
                f"{COGNITIVE_RUNTIME_URL}/config",
                timeout=5.0,
            )

            self.send_json(
                response["status_code"] or 503,
                response["data"] or {
                    "ok": False,
                    "error": response["error"] or "Runtime configuration service unavailable.",
                },
            )
            return

        if path == "/dashboard/world-model":
            response = request_json(
                "GET",
                f"{COGNITIVE_RUNTIME_URL}/world-model",
                timeout=8.0,
            )
            self.send_json(
                response["status_code"] or 503,
                response["data"] or {
                    "ok": False,
                    "error": response["error"] or "World Model service unavailable.",
                },
            )
            return

        if path in (
            "/dashboard/network-status",
            "/dashboard/network",
        ):
            query = urlparse(self.path).query
            target_url = f"{COGNITIVE_RUNTIME_URL}/network-status"
            if query:
                target_url = f"{target_url}?{query}"
            response = request_json(
                "GET",
                target_url,
                timeout=12.0,
            )
            self.send_json(
                response["status_code"] or 503,
                response["data"] or {
                    "ok": False,
                    "read_only": True,
                    "error": response["error"] or "Network visibility service unavailable.",
                },
            )
            return

        if path == "/dashboard/mission-history":
            response = request_json(
                "GET",
                f"{COGNITIVE_RUNTIME_URL}/mission-history",
                timeout=5.0,
            )
            self.send_json(
                response["status_code"] or 503,
                response["data"] or {
                    "ok": False,
                    "error": response["error"] or "Mission history service unavailable.",
                },
            )
            return

        if path == "/dashboard/diagnostics":
            response = request_json(
                "GET",
                f"{COGNITIVE_RUNTIME_URL}/diagnostics",
                timeout=8.0,
            )
            self.send_json(
                response["status_code"] or 503,
                response["data"] or {
                    "ok": False,
                    "error": response["error"] or "Runtime diagnostics service unavailable.",
                },
            )
            return

        self.send_json(
            404,
            {
                "ok": False,
                "error": "Not found",
            },
        )

    def do_PUT(self):
        if self.reject_read_only_command():
            return
        path = urlparse(self.path).path

        if path != "/dashboard/config":
            self.send_json(
                404,
                {
                    "ok": False,
                    "error": "Not found",
                },
            )
            return

        try:
            payload = self.read_json_body()

            if not isinstance(payload, dict):
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": "The request body must be a JSON object.",
                    },
                )
                return

            response = request_json(
                "PUT",
                f"{COGNITIVE_RUNTIME_URL}/config",
                payload=payload,
                timeout=5.0,
            )

            self.send_json(
                response["status_code"] or 503,
                response["data"] or {
                    "ok": False,
                    "error": response["error"] or "Runtime configuration service unavailable.",
                },
            )

        except ValueError as exc:
            self.send_json(
                400,
                {
                    "ok": False,
                    "error": str(exc),
                },
            )

    def do_POST(self):
        path = urlparse(self.path).path
        if path == "/dashboard/find-marvin/cooperative/acoustic":
            # Internal Runtime-to-existing-relay audio call, never a browser
            # motion/admission endpoint. Reject non-loopback callers.
            if self.client_address[0] not in ('127.0.0.1', '::1'):
                self.send_json(403, dict(ok=False, error='local_runtime_only'))
                return
            if self.reject_read_only_command():
                return
            try:
                payload = self.read_json_body()
                from voice_relay.cooperative_acoustic import run_beacons, beacon_response_summary
                if isinstance(payload,dict)and payload.get('action')=='prepare':
                    if set(payload)!={'action','request_id','parent_mission_id'}:raise ValueError('preparation_identity_only')
                    runtime=request_json('GET',COGNITIVE_RUNTIME_URL+'/status',timeout=3).get('data')or{}
                    active=runtime.get('active_mission')or{}
                    if (not runtime.get('running')or active.get('mission_id')!=payload['parent_mission_id']
                            or active.get('robot_id')!='both'or active.get('mission_type')!='FIND_MARVIN_FLEET'):
                        raise ValueError('current_cooperative_parent_required_for_preparation')
                    from voice_relay.cooperative_acoustic import prepare_beacon_audio
                    result=prepare_beacon_audio(get_spoken_exchange(),request_id=payload['request_id'])
                    result['parent_mission_id']=payload['parent_mission_id'];self.send_json(200,result);return
                def permit():
                    response = request_json('GET', f'{COGNITIVE_RUNTIME_URL}/find-marvin/cooperative/acoustic?nonmotion_contract=1')
                    detail = response.get('data') if isinstance(response.get('data'), dict) else {}
                    return detail if response.get('ok') else dict(ok=False,
                        reason=detail.get('reason') or detail.get('error') or 'acoustic_monitor_transport_failed', transport=response)
                def control():
                    response = request_json('GET', f'{COGNITIVE_RUNTIME_URL}/find-marvin/cooperative/acoustic?nonmotion_contract=1&control_only=1', timeout=.5)
                    detail = response.get('data') if isinstance(response.get('data'), dict) else {}
                    return detail if response.get('ok') else dict(ok=False,
                        reason=detail.get('reason') or detail.get('error') or 'acoustic_control_transport_failed', transport=response)
                permit.control = control
                result = run_beacons(get_spoken_exchange(), payload, permit)
                self.send_json(200, beacon_response_summary(result))
            except Exception as exc:
                self.send_json(409, dict(ok=False, error=type(exc).__name__))
            return

        if path.startswith("/dashboard/controls/"):
            parts = path.split("/")
            if len(parts) != 5 or parts[3] not in ("mayday", "jackie", "both") or parts[4] not in ("stop", "listen", "find-marvin", "commissioning", "prepare", "authorize-turn", "confirm-arrival"):
                self.send_json(404, dict(ok=False, error="unknown_robot_control"))
                return
            robot, action = parts[3:]
            # Native STOP remains available even when mission admission is held.
            if action != "stop" and self.reject_read_only_command():
                return
            try:
                payload = self.read_json_body()
                if not isinstance(payload, dict):
                    raise ValueError("Control request must be an object")
                controls = get_dual_controls()
                if action in ("stop", "listen"):
                    if payload != {}:
                        raise ValueError("STOP/listen accepts only an empty request; target is fixed by route")
                    # Native STOP is first. Existing Runtime cancellation can use
                    # its15s robot-client timeout; do not falsely expire at5s.
                    stop_mayday = lambda: self.stop_robot(runtime_timeout=20.0)
                    result = (controls.stop(robot, stop_mayday) if action == "stop"
                              else controls.listen(robot, stop_mayday))
                    self.send_json(200 if result.get("ok") else 503, result)
                    return
                if action == 'confirm-arrival':
                    if robot!='jackie':raise ValueError('operator_arrival.Jackie_only')
                    response=request_json('POST',f'{COGNITIVE_RUNTIME_URL}/find-marvin/robots/jackie/confirm-arrival',payload=payload,timeout=3.)
                    self.send_json(response.get('status_code')or 503,response.get('data')or dict(ok=False,accepted=False,error='operator_arrival.Runtime_unavailable'))
                    return
                if action == 'authorize-turn':
                    if robot=='both':raise ValueError('one follower robot required')
                    response=request_json('POST',f'{COGNITIVE_RUNTIME_URL}/find-marvin/robots/{robot}/authorize-turn',payload=payload,timeout=5.)
                    self.send_json(response.get('status_code') or 503,response.get('data')or dict(ok=False,error='Angular authorization unavailable'))
                    return
                if action == 'prepare':
                    if robot != 'mayday' or payload != {}:
                        raise ValueError('Only existing Mayday zero-only ownership preparation is supported')
                    response = request_json('POST', f'{COGNITIVE_RUNTIME_URL}/find-marvin/robots/mayday/prepare', payload={}, timeout=8.0)
                    self.send_json(response.get('status_code') or 503, response.get('data') or dict(ok=False,error='Native ownership preparation unavailable'))
                    return
                if action == 'commissioning':
                    if robot != 'jackie':
                        raise ValueError('Commissioning is Jackie-only')
                    response = request_json('POST', f'{COGNITIVE_RUNTIME_URL}/find-marvin/robots/jackie/commissioning', payload=payload, timeout=8.0)
                    self.send_json(response.get('status_code') or 503, response.get('data') or dict(ok=False, error='Commissioning Runtime unavailable'))
                    return
                if set(payload) - {"execute", "onboard_voice_capture", "control_token", "commissioning_authorization","motion_authorization"} or type(payload.get("execute", False)) is not bool:
                    raise ValueError("Find Marvin accepts only boolean execute and an optional single-use voice receipt")
                voice = None
                if "commissioning_authorization" in payload and (robot != 'jackie' or 'onboard_voice_capture' in payload):
                    raise ValueError('First commissioning requires the explicit Jackie button, not voice/cooperative routing')
                if "motion_authorization" in payload and (robot not in ('jackie','both') or 'onboard_voice_capture' in payload):
                    raise ValueError('Jackie guarded authorization requires the explicit robot command')
                if "onboard_voice_capture" in payload:
                    if not controls.consume_find(robot, payload["onboard_voice_capture"]):
                        self.send_json(409, dict(ok=False, accepted=False, error="Fresh unused recipient-bound utterance required"))
                        return
                    voice = controls.voice(robot)
                    generation = voice.generation
                if voice is not None and voice.generation != generation:
                    self.send_json(409, dict(ok=False, accepted=False, error="Voice request cancelled"))
                    return
                request_payload = {"execute": payload.get("execute", False), "control_token": payload.get("control_token")}
                if "commissioning_authorization" in payload:
                    request_payload['commissioning_authorization'] = payload['commissioning_authorization']
                if "motion_authorization" in payload:
                    request_payload['motion_authorization'] = payload['motion_authorization']
                response = request_json("POST",
                    f"{COGNITIVE_RUNTIME_URL}/find-marvin/robots/{robot}/submit",
                    payload=request_payload, timeout=20.0)
                code = response.get("status_code") or 503
                result = response.get("data") or dict(ok=False, accepted=False,
                    mission_submitted=False, error="Robot-specific Runtime unavailable")
                self.send_json(code, dict(result, robot_id=robot))
            except ValueError as exc:
                self.send_json(400, dict(ok=False, accepted=False, error=str(exc)))
            except Exception as exc:
                self.send_json(503, dict(ok=False, accepted=False, mission_submitted=False,
                                         error_type=type(exc).__name__))
            return
        if self.reject_read_only_command():
            return

        if path == '/onboard-voice/exchange':
            try:
                payload=self.read_json_body()
                if payload in ({'mode':'prepare_stationary_mayday_to_jackie'},{'mode':'prepare_chirp_mayday_to_jackie'}):
                    if self.client_address[0]not in ('127.0.0.1','::1'):
                        self.send_json(403,dict(ok=False,error='local_operator_test_only'));return
                    if self.reject_read_only_command():return
                    from voice_relay.cooperative_acoustic import prepare_beacon_audio
                    result=prepare_beacon_audio(get_spoken_exchange(),stationary=True,beacon=payload['mode']=='prepare_chirp_mayday_to_jackie')
                elif payload in ({'mode':'stationary_mayday_to_jackie'},{'mode':'stationary_chirp_mayday_to_jackie'}):
                    if self.client_address[0]not in ('127.0.0.1','::1'):
                        self.send_json(403,dict(ok=False,error='local_operator_test_only'));return
                    if self.reject_read_only_command():return
                    from voice_relay.cooperative_acoustic import run_stationary_test
                    result=run_stationary_test(get_spoken_exchange(),get_dual_controls(),beacon=payload['mode']=='stationary_chirp_mayday_to_jackie')
                elif payload == {}:
                    result = get_spoken_exchange().run()
                else:
                    raise ValueError('Only an empty exchange or fixed stationary Mayday-to-Jackie test is accepted.')
                self.send_json(200 if result.get('ok') else 409, result)
            except Exception as exc:
                self.send_json(400, dict(ok=False, error=str(exc), mission_submitted=False))
            return

        if path == "/onboard-voice/listen":
            try:
                payload = self.read_json_body()
                if payload != {}:
                    raise ValueError("Onboard listening accepts only an empty request; it cannot authorize a mission.")
                result = get_onboard_voice().listen(self.stop_robot)
                self.send_json(200 if result.get("ok") else 503, result)
            except Exception as exc:
                self.send_json(400, {"ok": False, "mission_submitted": False,
                                     "error_type": type(exc).__name__})
            return

        if path == "/dashboard/find-marvin":
            try:
                payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(400, {"ok": False, "error": str(exc)})
                return
            allowed_fields = {"execute", "marvin_open_space_confirmed", "marvin_target_mode", "onboard_voice_capture"}
            unexpected_fields = set(payload) - allowed_fields

            if unexpected_fields:
                self.send_json(400, {
                    "ok": False,
                    "accepted": False,
                    "error": (
                        "Find Marvin accepts only execution, open-space authorization and target mode."
                    ),
                })
                return

            execute = payload.get("execute", False)

            if not isinstance(execute, bool):
                self.send_json(400, {
                    "ok": False,
                    "accepted": False,
                    "error": "The execute field must be true or false.",
                })
                return

            open_space = payload.get("marvin_open_space_confirmed", False)
            if type(open_space) is not bool:
                self.send_json(400, {"ok": False, "accepted": False,
                    "error": "marvin_open_space_confirmed must be true or false."})
                return
            onboard = "onboard_voice_capture" in payload
            if onboard:
                voice = _ONBOARD_VOICE
                generation = voice.generation if voice is not None else None
                if (payload.get("marvin_target_mode") != "apriltag"
                        or voice is None
                        or not voice.consume_find(payload["onboard_voice_capture"])):
                    self.send_json(409, {"ok": False, "accepted": False,
                                        "error": "A fresh, unused onboard Find Marvin utterance is required."})
                    return
            status_code, response = self.submit_find_marvin(
                execute=execute, marvin_open_space_confirmed=execute,
                **({"marvin_target_mode": payload["marvin_target_mode"]} if "marvin_target_mode" in payload else {}),
                **({"admission_guard": lambda: voice.generation == generation} if onboard else {})
            )
            if onboard:
                reply = ("Searching." if response.get("accepted") is True
                         else "No mission started." if response.get("dry_run") is True
                         else "Search not started.")
                if voice.generation != generation:
                    response = dict(response, reply="Voice request cancelled.",
                                    speech_output={"ok": False, "skipped": True})
                else:
                    response = dict(response, reply=reply, speech_output=voice.say(reply))
            self.send_json(status_code, response)
            return

        if path == "/dashboard/find-marvin-one-step":
            try:
                payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(400, {"ok": False, "error": str(exc)})
                return
            if set(payload) - {"execute"}:
                self.send_json(400, {"ok": False, "accepted": False,
                                     "error": "Marvin one-step test accepts only execution authorization."})
                return
            execute = payload.get("execute", False)
            if not isinstance(execute, bool):
                self.send_json(400, {"ok": False, "accepted": False,
                                     "error": "The execute field must be true or false."})
                return
            status_code, response = self.submit_marvin_one_step_test(execute=execute)
            self.send_json(status_code, response)
            return

        if path == "/dashboard/find-marvin-centering-step":
            try:
                payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(400, {"ok": False, "error": str(exc)})
                return
            if set(payload) - {"execute"}:
                self.send_json(400, {"ok": False, "accepted": False,
                                     "error": "Marvin centering step accepts only execution authorization."})
                return
            execute = payload.get("execute", False)
            if not isinstance(execute, bool):
                self.send_json(400, {"ok": False, "accepted": False,
                                     "error": "The execute field must be true or false."})
                return
            status_code, response = self.submit_marvin_centering_step(execute=execute)
            self.send_json(status_code, response)
            return

        if path == "/dashboard/find-marvin-guarded-approach":
            try:
                payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(400, {"ok": False, "error": str(exc)})
                return
            if set(payload) - {"execute"}:
                self.send_json(400, {"ok": False, "accepted": False,
                                     "error": "Marvin guarded approach accepts only execution authorization."})
                return
            execute = payload.get("execute", False)
            if not isinstance(execute, bool):
                self.send_json(400, {"ok": False, "accepted": False,
                                     "error": "The execute field must be true or false."})
                return
            status_code, response = self.submit_marvin_guarded_approach(execute=execute)
            self.send_json(status_code, response)
            return

        if path == "/dashboard/lidar-sectors":
            self.send_json(405, {
                "ok": False,
                "read_only": True,
                "error": "LiDAR sectors support GET only.",
            })
            return

        if path == "/dashboard/persistent-map/refresh":
            status_code, payload = (
                self.persistent_map_refresh_start()
            )

            self.send_json(
                status_code,
                payload,
            )
            return

        if path == "/dashboard/persistent-map/cancel":
            status_code, payload = (
                self.persistent_map_refresh_cancel()
            )

            self.send_json(
                status_code,
                payload,
            )
            return

        if path == "/dashboard/persistent-map/discard":
            status_code, payload = (
                self.persistent_map_refresh_discard()
            )

            self.send_json(
                status_code,
                payload,
            )
            return

        if path == "/dashboard/persistent-map/promote":
            status_code, payload = (
                self.persistent_map_refresh_promote()
            )

            self.send_json(
                status_code,
                payload,
            )
            return

        refresh_runtime = (
            self.persistent_map_runtime()
        )

        refresh_conflict_paths = {
            "/dashboard/navigation-start",
            "/dashboard/navigation-goal",
            "/dashboard/navigation-initialize-localization",
            "/dashboard/mapping-navigation-start",
            "/dashboard/mapping-navigation-goal",
            "/dashboard/mapping-start",
        }

        if (
            path in refresh_conflict_paths
            and refresh_runtime.busy()
        ):
            self.send_json(
                409,
                {
                    "ok": False,
                    "error": (
                        "Persistent-map refresh is active. "
                        "Navigation, localization, and mapping "
                        "remain blocked until capture finishes "
                        "or is cancelled."
                    ),
                    "persistent_map_refresh":
                        refresh_runtime.status(),
                },
            )
            return

        if path == "/dashboard/map-promote-candidate":
            try:
                payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )
                return

            status_code, response_payload = (
                self.candidate_map_promote(payload)
            )
            self.send_json(
                status_code,
                response_payload,
            )
            return

\
        if path in (
            "/dashboard/mapping-navigation-start",
            "/dashboard/mapping-navigation-stop",
        ):
            action = (
                "start"
                if path.endswith("-start")
                else "stop"
            )
            status_code, payload = (
                self.mapping_navigation_control_action(action)
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/mapping-navigation-goal":
            try:
                request_payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )
                return

            status_code, payload = (
                self.mapping_navigation_goal(
                    request_payload
                )
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/startup-prepare":
            home_localization_attempted = False
            try:
                import json as _startup_json
                import time as _startup_time
                import urllib.request as _startup_urlrequest

                from startup_proof import (
                    clear_startup_localization_evidence,
                    prepare_session,
                    set_startup_localization_evidence,
                )

                runtime = (
                    get_tony2_navigation_runtime()
                )

                # Any previous localization attestation belongs
                # to the previous navigation runtime.
                clear_startup_localization_evidence()

                # Start from a deterministic stopped navigation
                # state. No destination is submitted.
                try:
                    runtime.stop()
                except Exception:
                    pass

                prepared = prepare_session()

                if prepared.get("ok") is not True:
                    raise RuntimeError(
                        "Base platform preparation failed."
                    )

                start_result = runtime.start()

                def prelocalization_ready(status):
                    pids = (
                        status.get("pids")
                        or {}
                    )

                    # initialize_operator_pose() deliberately
                    # requires transform_ready == False and GO
                    # disabled. map->odom is created by the
                    # localization that follows.
                    return (
                        status.get(
                            "running"
                        )
                        is True
                        and status.get(
                            "owned"
                        )
                        is True
                        and status.get(
                            "map_server_enabled"
                        )
                        is True
                        and status.get(
                            "localization_enabled"
                        )
                        is True
                        and status.get(
                            "action_server_ready"
                        )
                        is True
                        and status.get(
                            "transform_ready"
                        )
                        is False
                        and status.get(
                            "goal_submission_enabled"
                        )
                        is False
                        and status.get(
                            "goal_active"
                        )
                        is False
                        and status.get(
                            "motion_output_connected"
                        )
                        is False
                        and status.get(
                            "motion_egress_ready"
                        )
                        is True
                        and status.get(
                            "motion_egress_idle"
                        )
                        is True
                        and pids.get(
                            "supervisor"
                        )
                        is not None
                        and pids.get(
                            "probe"
                        )
                        is not None
                        and pids.get(
                            "goal"
                        )
                        is None
                    )

                def navigation_ready(status):
                    pids = (
                        status.get("pids")
                        or {}
                    )

                    return (
                        status.get(
                            "state"
                        )
                        == "READY"
                        and status.get("localization_validated") is True
                        and status.get("goal_submission_enabled") is True
                        and status.get(
                            "running"
                        )
                        is True
                        and status.get(
                            "owned"
                        )
                        is True
                        and status.get(
                            "map_server_enabled"
                        )
                        is True
                        and status.get(
                            "localization_enabled"
                        )
                        is True
                        and status.get(
                            "planner_enabled"
                        )
                        is True
                        and status.get(
                            "controller_enabled"
                        )
                        is True
                        and status.get(
                            "navigator_enabled"
                        )
                        is True
                        and status.get(
                            "action_server_ready"
                        )
                        is True
                        and status.get(
                            "transform_ready"
                        )
                        is True
                        and status.get(
                            "goal_active"
                        )
                        is False
                        and status.get(
                            "motion_output_connected"
                        )
                        is False
                        and status.get(
                            "motion_egress_ready"
                        )
                        is True
                        and status.get(
                            "motion_egress_idle"
                        )
                        is True
                        and pids.get(
                            "supervisor"
                        )
                        is not None
                        and pids.get(
                            "probe"
                        )
                        is not None
                        and pids.get(
                            "goal"
                        )
                        is None
                    )

                # Phase 1:
                # Wait for all Nav2 components needed by the
                # stationary localization helper, but explicitly
                # BEFORE map->odom is established.
                deadline = (
                    _startup_time.monotonic()
                    + 60.0
                )

                navigation = runtime.status()

                while (
                    not prelocalization_ready(
                        navigation
                    )
                    and _startup_time.monotonic()
                    < deadline
                ):
                    _startup_time.sleep(
                        0.5
                    )

                    navigation = (
                        runtime.status()
                    )

                if not prelocalization_ready(
                    navigation
                ):
                    raise RuntimeError(
                        "Nav2/AMCL did not reach "
                        "pre-localization readiness."
                    )

                # Phase 2:
                # Seed AMCL at the known Home pose. Each attempt must
                # independently pass covariance and LiDAR alignment
                # validation; the seed alone never establishes trust.
                # Rejected Home hypotheses never trigger global fallback.
                #
                # Preserve every trust threshold and retry only an
                # explicit OPERATOR_POSE_REJECTED result. Each retry
                # starts a fresh isolated Nav2/AMCL runtime and again
                # requires stationary pre-localization readiness.
                HOME_LOCALIZATION_MAX_ATTEMPTS = 3

                localization_result = None
                localization = None
                diagnostic = None
                final_pose = None
                uncertainty = None
                localization_valid = False

                for localization_attempt in range(
                    1,
                    HOME_LOCALIZATION_MAX_ATTEMPTS + 1,
                ):
                    if localization_attempt > 1:
                        runtime.start()

                        deadline = (
                            _startup_time.monotonic()
                            + 60.0
                        )

                        navigation = runtime.status()

                        while (
                            not prelocalization_ready(
                                navigation
                            )
                            and _startup_time.monotonic()
                            < deadline
                        ):
                            _startup_time.sleep(
                                0.5
                            )

                            navigation = (
                                runtime.status()
                            )

                        if not prelocalization_ready(
                            navigation
                        ):
                            raise RuntimeError(
                                "Nav2/AMCL did not reach "
                                "pre-localization readiness."
                            )

                    home_localization_attempted = True
                    localization_result = (
                        runtime
                        .initialize_home_localization()
                    )

                    localization = (
                        localization_result.get(
                            "localization"
                        )
                        if isinstance(
                            localization_result,
                            dict,
                        )
                        else None
                    )

                    diagnostic = (
                        localization.get(
                            "diagnostic"
                        )
                        if isinstance(
                            localization,
                            dict,
                        )
                        else None
                    )

                    final_pose = (
                        localization.get(
                            "final_pose"
                        )
                        if isinstance(
                            localization,
                            dict,
                        )
                        else None
                    )

                    uncertainty = (
                        localization.get(
                            "uncertainty"
                        )
                        if isinstance(
                            localization,
                            dict,
                        )
                        else None
                    )

                    localization_valid = (
                        isinstance(
                            localization_result,
                            dict,
                        )
                        and localization_result.get(
                            "action"
                        )
                        == "OPERATOR_POSE_VALIDATED"
                        and isinstance(
                            localization,
                            dict,
                        )
                        and localization.get(
                            "ok"
                        )
                        is True
                        and localization.get(
                            "trusted"
                        )
                        is True
                        and localization.get(
                            "frame_id"
                        )
                        == "map"
                        and localization.get("nomotion_updates_requested") == 40
                        and localization.get(
                            "localization_method"
                        )
                        == "amcl_seeded"
                        and localization.get(
                            "search_scope"
                        )
                        == "known_home_pose"
                        and localization.get(
                            "seed_pose_used"
                        )
                        is True
                        and localization.get(
                            "global_localization_requested"
                        )
                        is False
                        and localization.get(
                            "initial_pose_supplied"
                        )
                        is True
                        and localization.get(
                            "stationary_required"
                        )
                        is True
                        and localization.get(
                            "navigation_goal_executed"
                        )
                        is False
                        and localization.get(
                            "motion_enabled"
                        )
                        is False
                        and isinstance(
                            diagnostic,
                            dict,
                        )
                        and diagnostic.get(
                            "covariance_tight"
                        )
                        is True
                        and diagnostic.get(
                            "global_search_completed"
                        )
                        is False
                        and diagnostic.get(
                            "seed_pose_applied"
                        )
                        is True
                        and diagnostic.get(
                            "alignment_good"
                        )
                        is True
                        and diagnostic.get(
                            "trusted"
                        )
                        is True
                        and isinstance(
                            final_pose,
                            dict,
                        )
                        and isinstance(
                            uncertainty,
                            dict,
                        )
                    )

                    if localization_valid:
                        break

                    if not (
                        isinstance(
                            localization_result,
                            dict,
                        )
                        and localization_result.get(
                            "action"
                        )
                        == "OPERATOR_POSE_REJECTED"
                    ):
                        break

                if not localization_valid:
                    raise RuntimeError(
                        "Home-seeded AMCL localization was "
                        "not validated and trusted."
                    )

                # The runtime helper already rejects untrusted
                # covariance/alignment and only returns validated
                # after Nav2 itself reaches full READY.
                navigation = runtime.status()

                if not navigation_ready(
                    navigation
                ):
                    raise RuntimeError(
                        "Nav2/AMCL did not reach READY "
                        "after trusted localization."
                    )

                # Bind proof evidence to this exact persistent
                # runtime. The final Startup proof also compares its PIDs.
                set_startup_localization_evidence(
                    localization_result
                )

                # The Home-localization helper is the
                # authoritative attestation for this isolated
                # Tony2 Nav2/AMCL runtime. Robot Bridge does not
                # own or discover this isolated AMCL instance.
                localization_attestation = {
                    "source":
                        "tony2_guarded_navigation",
                    "action":
                        localization_result.get(
                            "action"
                        ),
                    "trusted":
                        localization.get(
                            "trusted"
                        ),
                    "transform_ready":
                        navigation.get(
                            "transform_ready"
                        ),
                    "supervisor_pid":
                        (
                            navigation.get(
                                "pids"
                            )
                            or {}
                        ).get(
                            "supervisor"
                        ),
                    "probe_pid":
                        (
                            navigation.get(
                                "pids"
                            )
                            or {}
                        ).get(
                            "probe"
                        ),
                }

                prepared[
                    "navigation_start"
                ] = start_result

                prepared[
                    "localization"
                ] = localization_result

                prepared[
                    "localization_attestation"
                ] = localization_attestation

                prepared[
                    "localization_mode"
                ] = "known_home_pose"

                prepared[
                    "home_seed_used"
                ] = True

                prepared[
                    "navigation"
                ] = navigation

                prepared["ready"] = False
                prepared[
                    "proof_required"
                ] = True

                self.send_json(
                    200,
                    prepared,
                )

            except Exception as exc:
                try:
                    clear_startup_localization_evidence()
                except Exception:
                    pass

                self.send_json(
                    503,
                    {
                        "ok": False,
                        "ready": False,
                        "proof_required": True,
                        "action":
                            "prepare_session",
                        "localization_mode":
                            "known_home_pose",
                        "home_seed_used":
                            home_localization_attempted,
                        "error": str(exc),
                    },
                )

            return

        if path in (
            "/dashboard/navigation-start",
            "/dashboard/navigation-stop",
        ):
            action = (
                "start"
                if path.endswith("-start")
                else "stop"
            )
            status_code, payload = (
                self.navigation_control_action(action)
            )
            self.send_json(status_code, payload)
            return

        if (
            path
            == "/dashboard/navigation-initialize-localization"
        ):
            status_code, payload = (
                self.navigation_initialize_localization()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/navigation-initialize-global-localization":
            status_code, payload = self.navigation_initialize_global_localization()
            self.send_json(status_code, payload)
            return

        if (
            path
            == "/dashboard/navigation-compute-path"
        ):
            try:
                request_payload = (
                    self.read_json_body()
                )

            except ValueError as exc:
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )
                return

            status_code, payload = (
                self.navigation_compute_path(
                    request_payload
                )
            )

            self.send_json(
                status_code,
                payload,
            )
            return

        if path == "/dashboard/navigation-goal":
            try:
                request_payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )
                return

            status_code, payload = self.navigation_goal(
                request_payload
            )
            self.send_json(status_code, payload)
            return

        if path in (
            "/dashboard/planning-start",
            "/dashboard/planning-stop",
        ):
            action = (
                "start"
                if path.endswith("-start")
                else "stop"
            )
            status_code, payload = (
                self.planning_control_action(action)
            )
            self.send_json(status_code, payload)
            return

        if (
            path
            == "/dashboard/planning-initialize-localization"
        ):
            status_code, payload = (
                self.planning_initialize_localization()
            )
            self.send_json(status_code, payload)
            return

        if (
            path
            == "/dashboard/planning-refresh-localization"
        ):
            status_code, payload = (
                self.planning_refresh_localization()
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/planning-compute-path":
            try:
                request_payload = self.read_json_body()
            except ValueError as exc:
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )
                return

            status_code, payload = (
                self.planning_compute_path(
                    request_payload
                )
            )
            self.send_json(status_code, payload)
            return

        tony2_mapping_actions = {
            "/dashboard/mapping-start": "start",
            "/dashboard/mapping-stop": "stop",
            "/dashboard/mapping-reset": "reset",
        }

        if path in tony2_mapping_actions:
            status_code, payload = (
                self.tony2_mapping_control_action(
                    tony2_mapping_actions[path]
                )
            )
            self.send_json(status_code, payload)
            return

        if path == "/dashboard/mapping-save-candidate":
            status_code, payload = (
                self.mapping_control_action(
                    "save-candidate"
                )
            )
            self.send_json(status_code, payload)
            return

        if path in (
            "/dashboard/localization-start",
            "/dashboard/localization-stop",
        ):
            action = (
                "start"
                if path.endswith("-start")
                else "stop"
            )
            status_code, payload = (
                self.localization_control_action(action)
            )
            self.send_json(status_code, payload)
            return


        if path in (
            "/network/connect",
            "/network/disconnect",
            "/network/forget",
        ):
            try:
                content_type = self.headers.get(
                    "Content-Type",
                    "",
                )

                media_type = content_type.split(
                    ";",
                    1,
                )[0].strip().lower()

                if media_type != "application/json":
                    raise ValueError(
                        "Content-Type must be application/json."
                    )

                request_data = self.read_json_body()

                if not isinstance(request_data, dict):
                    raise ValueError(
                        "The request body must be a JSON object."
                    )

                self.relay_runtime_json(
                    "POST",
                    path,
                    payload=request_data,
                    timeout=20.0,
                )

            except ValueError as exc:
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )

            except Exception as exc:
                self.send_json(
                    500,
                    {
                        "ok": False,
                        "error": str(exc),
                    },
                )

            return


        try:
            if path == "/conversation":
                payload = self.read_json_body()

                if not isinstance(payload, dict):
                    self.send_json(
                        400,
                        {
                            "ok": False,
                            "error": (
                                "The request body must be a JSON object."
                            ),
                        },
                    )
                    return

                user_text = payload.get(
                    "text",
                    payload.get("command"),
                )

                if not isinstance(user_text, str):
                    self.send_json(
                        400,
                        {
                            "ok": False,
                            "error": (
                                "Conversation requests require a "
                                "string field named 'text' or 'command'."
                            ),
                        },
                    )
                    return

                user_text = user_text.strip()

                if not user_text:
                    self.send_json(
                        400,
                        {
                            "ok": False,
                            "error": (
                                "Conversation text cannot be empty."
                            ),
                        },
                    )
                    return

                execute = payload.get("execute", False)

                if not isinstance(execute, bool):
                    self.send_json(
                        400,
                        {
                            "ok": False,
                            "error": (
                                "The execute field must be a boolean."
                            ),
                        },
                    )
                    return

                open_space = payload.get("marvin_open_space_confirmed", False)
                if type(open_space) is not bool:
                    self.send_json(400, {"ok": False,
                        "error": "marvin_open_space_confirmed must be true or false."})
                    return
                if payload.get("marvin_target_mode", "gemini") not in ("gemini", "apriltag"):
                    self.send_json(400, {"ok": False, "error": "marvin_target_mode_invalid"})
                    return
                speak = payload.get("speak", True)
                if type(speak) is not bool:
                    self.send_json(400, {"ok": False, "error": "speak must be a boolean."})
                    return
                if (payload.get("provider") is not None
                        and payload["provider"] not in ("gemini", "ollama")) or payload.get("robot_id", "mayday") not in ("mayday", "jackie"):
                    self.send_json(400, {"ok": False, "error": "Unsupported conversation provider or robot_id."})
                    return
                try:
                    service = select_conversation_service(payload)
                    result = service.process_text(
                        user_text,
                        submit_missions=execute,
                        marvin_operator_workflow=True,
                        **({"marvin_target_mode": payload["marvin_target_mode"]} if "marvin_target_mode" in payload else {}),
                    )

                except ConversationError as exc:
                    self.send_json(
                        400,
                        {
                            "ok": False,
                            "error_type": "conversation_error",
                            "error": str(exc),
                        },
                    )
                    return

                except RuntimeError as exc:
                    self.send_json(
                        503,
                        {
                            "ok": False,
                            "error_type": "runtime_error",
                            "error": str(exc),
                        },
                    )
                    return

                except Exception as exc:
                    self.send_json(
                        500,
                        {
                            "ok": False,
                            "error_type": "internal_error",
                            "error": str(exc),
                        },
                    )
                    return

                result_data = result.to_dict()

                if not speak:
                    speech_output = {"ok": True, "skipped": True,
                                     "fallback_required": False, "destination": None}
                elif (
                    result_data.get("accepted", True)
                    and not result_data.get(
                        "ignored",
                        False,
                    )
                ):
                    if payload.get("robot_id") == "jackie":
                        speech_output = get_jackie_speaker().say(result.reply)
                    else:
                        speech_output = submit_robot_speech(result.reply)
                else:
                    speech_output = {
                        "ok": False,
                        "destination": "mini_pupper",
                        "fallback_required": False,
                        "skipped": True,
                        "error": (
                            "Reply was not addressed "
                            "to this robot."
                        ),
                    }

                response = {
                    "ok": True,
                    "mode": (
                        "live"
                        if execute
                        else "dry-run"
                    ),
                    "executed": execute,
                    **result_data,
                    "speech_output": speech_output,
                }

                self.send_json(200, response)
                return

            if path == "/conversation/history":
                service = get_conversation_service()

                self.send_json(
                    200,
                    {
                        "ok": True,
                        "history": service.get_history(),
                    },
                )
                return

            if path == "/conversation/clear":
                service = get_conversation_service()
                service.clear_history()

                self.send_json(
                    200,
                    {
                        "ok": True,
                        "history_cleared": True,
                    },
                )
                return

            if path == "/command":
                request_data = self.read_json_body()

                command = str(
                    request_data.get(
                        "command",
                        "",
                    )
                ).strip()

                execute = request_data.get(
                    "execute",
                    False,
                )

                if not isinstance(execute, bool):
                    raise ValueError(
                        "The execute field must be "
                        "true or false."
                    )

                if not command:
                    raise ValueError(
                        "A non-empty command is required."
                    )

                result = self.run_voice_command(
                    command=command,
                    execute=execute,
                )

                self.send_json(
                    200 if result["ok"] else 500,
                    result,
                )
                return

            if path == "/stop":
                result = self.stop_robot()
                self.send_json(200 if result["ok"] else 500, result)
                return

            self.send_json(
                404,
                {
                    "ok": False,
                    "error": "Not found",
                },
            )

        except subprocess.TimeoutExpired:
            self.send_json(
                504,
                {
                    "ok": False,
                    "error": (
                        "The cognitive command timed out."
                    ),
                },
            )

        except (TypeError, ValueError) as exc:
            self.send_json(
                400,
                {
                    "ok": False,
                    "error": str(exc),
                },
            )

        except Exception as exc:
            self.send_json(
                500,
                {
                    "ok": False,
                    "error": str(exc),
                },
            )

    def log_message(
        self,
        format_string,
        *args,
    ):
        print(
            f"[voice-relay] "
            f"{self.address_string()} "
            f"{format_string % args}"
        )


def main():
    server = ThreadingHTTPServer(
        (HOST, PORT),
        VoiceRelayHandler,
    )

    print("============================================")
    print(" Mini Pupper 2 Operator Dashboard")
    print("============================================")
    print(f"Project:  {PROJECT_DIR}")
    print(f"URL:      http://localhost:{PORT}")
    print(f"Runtime:  {COGNITIVE_RUNTIME_URL}")
    print(f"Vision:   {VISION_SERVER_URL}")
    print(f"Robot:    {ROBOT_BRIDGE_URL}")
    print()
    print("Leave this terminal running.")
    print()

    try:
        server.serve_forever()

    except KeyboardInterrupt:
        print()
        print("Stopping operator dashboard.")

    finally:
        server.server_close()


if __name__ == "__main__":
    main()
