#!/usr/bin/env python3

import argparse
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict
from urllib.parse import parse_qs, urlparse

from diagnostics import DiagnosticsManager
from network import NetworkManager, NetworkManagerError
from config.config_manager import (
    ConfigurationError,
    ConfigurationManager,
)
from runtime import CognitiveRuntime
from tracking_state import build_tracking_state
from runtime_reporting import status_summary


DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8770


def _precision_safe_source_frame_stamps(value):
    """Return an API payload whose nanosecond frame stamps are JSON strings."""
    if isinstance(value, dict):
        return {
            key: (
                str(item)
                if (
                    key.endswith("source_frame_stamp_ns")
                    and type(item) is int
                    and item >= 0
                )
                else _precision_safe_source_frame_stamps(item)
            )
            for key, item in value.items()
        }
    if isinstance(value, list):
        return [_precision_safe_source_frame_stamps(item) for item in value]
    if isinstance(value, tuple):
        return [_precision_safe_source_frame_stamps(item) for item in value]
    return value


def _parse_source_frame_stamp_ns(value):
    """Parse an exact, nonnegative decimal stamp without numeric coercion."""
    if type(value) is int:
        if value >= 0:
            return value
    elif isinstance(value, str):
        if value and all("0" <= character <= "9" for character in value):
            return int(value)
    raise ValueError(
        "source_frame_stamp_ns must be a nonnegative decimal string or JSON integer."
    )


class RuntimeAPIHandler(BaseHTTPRequestHandler):
    """
    HTTP interface for the persistent cognitive runtime.

    Endpoints:

        GET  /health
        GET  /status
        GET  /missions
        GET  /find-marvin/admission-snapshot
        GET  /config
        GET  /diagnostics
        GET  /world-model
        GET  /network-status
        PUT  /config
        POST /missions

    POST /missions accepts either:

        {"command": "Find my backpack"}

    or a provider-produced intent:

        {
          "intent": {
            "intent": "FIND_OBJECT",
            "speech": "Okay, I'll look for your backpack.",
            "target": "backpack"
          }
        }

    The parsed-intent form prevents voice_command.py and the runtime from
    invoking the AI provider twice for the same spoken command.
    """

    server_version = "MiniPupperRuntimeAPI/1.2"

    def send_cors_headers(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header(
            "Access-Control-Allow-Methods",
            "GET, POST, PUT, OPTIONS",
        )
        self.send_header(
            "Access-Control-Allow-Headers",
            "Content-Type",
        )

    def _runtime_status_summary(self):
        getter = getattr(self.server.runtime, "get_status_summary", None)
        return getter() if callable(getter) else status_summary(self.server.runtime.get_status())

    def send_json(self, status_code: int, payload: Dict[str, Any]):
        body = json.dumps(
            _precision_safe_source_frame_stamps(payload),
            indent=2,
            default=str,
        ).encode("utf-8")

        self.send_response(status_code)
        self.send_cors_headers()
        self.send_header(
            "Content-Type",
            "application/json; charset=utf-8",
        )
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def read_json_body(self):
        content_length_value = self.headers.get(
            "Content-Length",
            "",
        ).strip()

        if not content_length_value:
            raise ValueError(
                "The request body must contain valid JSON."
            )

        try:
            content_length = int(content_length_value)
        except ValueError as exc:
            raise ValueError(
                "Content-Length must be a valid integer."
            ) from exc

        if content_length <= 0:
            raise ValueError(
                "The request body must contain valid JSON."
            )

        raw_body = self.rfile.read(content_length)

        try:
            return json.loads(raw_body.decode("utf-8"))
        except UnicodeDecodeError as exc:
            raise ValueError(
                "The request body must use UTF-8 encoding."
            ) from exc
        except json.JSONDecodeError as exc:
            raise ValueError(
                "The request body must contain valid JSON."
            ) from exc

    def require_json_request(self):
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

        return request_data

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_cors_headers()
        self.end_headers()

    def do_GET(self):
        parsed_url = urlparse(self.path)
        path = parsed_url.path

        if path == "/find-marvin/robots/jackie/arrival-frame":
            try:
                from cooperative_operator_arrival import view
                query=parse_qs(parsed_url.query)
                if set(query)!={'parent_mission_id','follower_mission_id'} or any(len(v)!=1 for v in query.values()):
                    raise ValueError('operator_arrival.current_mission_scope_required')
                body,info=view(self.server.runtime.find_marvin_fleet(),**{k:v[0]for k,v in query.items()})
                info['frame']['source_frame_stamp_ns']=str(info['frame']['source_frame_stamp_ns'])
                self.send_response(200)
                self.send_header('Content-Type','image/jpeg')
                self.send_header('Cache-Control','no-store')
                self.send_header('Content-Length',str(len(body)))
                self.send_header('X-Operator-Arrival-View',json.dumps(info,separators=(',',':')))
                self.end_headers();self.wfile.write(body)
            except (ValueError,TypeError)as exc:
                self.send_json(409,dict(ok=False,accepted=False,error=str(exc)))
            except Exception:
                self.send_json(503,dict(ok=False,accepted=False,error='operator_arrival.camera_unavailable'))
            return

        if path == '/find-marvin/cooperative/guidance':
            query=parse_qs(parsed_url.query)
            if set(query)!={'robot_id','child_mission_id','request_id'} or any(len(v)!=1 for v in query.values()):
                self.send_json(400,dict(ok=False,reason='guided_query_invalid'));return
            fleet=getattr(self.server.runtime,'_find_marvin_fleet',None)
            robot=query['robot_id'][0]
            context=(fleet.context(robot)if fleet is not None and robot in ('mayday','jackie')else None)
            completion=getattr(context,'_cooperative_completion',None)
            result=(completion.guided_permit({k:v[0]for k,v in query.items()})if completion else
                dict(ok=False,reason='guided_no_active_child'))
            self.send_json(200 if result.get('ok')else 409,result);return

        if path == "/health":
            self.send_json(
                200,
                {
                    "ok": True,
                    "service": "mini_pupper_cognitive_runtime_api",
                    "runtime_running": self.server.runtime.running,
                },
            )
            return

        if path == '/find-marvin/cooperative/initial-stop':
            query=parse_qs(parsed_url.query)
            if set(query)!={'robot_id','child_mission_id','request_id'} or any(len(v)!=1 for v in query.values()):
                self.send_json(400,dict(ok=False,error='initial_stop_permit_query_invalid'));return
            fleet=getattr(self.server.runtime,'_find_marvin_fleet',None)
            result=(fleet.initial_child_stop_permit(query['robot_id'][0],query['child_mission_id'][0],query['request_id'][0])
                if fleet is not None else dict(ok=False,reason='initial_stop_no_active_fleet'))
            self.send_json(200 if result.get('ok') else 409,result);return

        if path == "/find-marvin/cooperative/acoustic":
            # Mixed versions fail closed: old relays cannot consume a 500ms
            # permit without enforcing the new evidence lifetime contract.
            acoustic_query = parse_qs(parsed_url.query)
            if acoustic_query not in ({'nonmotion_contract': ['1']}, {'nonmotion_contract': ['1'], 'control_only': ['1']}):
                self.send_json(409, dict(ok=False, reason='nonmotion_contract_version_required',
                                         motion_authority_created=False))
                return
            try:
                result = self.server.runtime.find_marvin_fleet().acoustic_status(
                    control_only=acoustic_query.get('control_only') == ['1'])
                self.send_json(200 if result.get('ok') else 409, result)
            except Exception as exc:
                self.send_json(503, dict(ok=False, error=type(exc).__name__))
            return

        if path == '/safety/recovery-permit':
            query=parse_qs(parsed_url.query)
            if set(query)!={'robot_id','controller_session','bridge_epoch','request_id'} or any(len(v)!=1 for v in query.values()):
                self.send_json(400,dict(ok=False,reason='recovery_query_invalid'));return
            result=self.server.runtime.stationary_recovery_permit({k:v[0]for k,v in query.items()})
            self.send_json(200 if result.get('ok')is True else 409,result);return

        if path == "/status":
            details = parse_qs(parsed_url.query).get("details") == ["1"]
            self.send_json(
                200,
                self.server.runtime.get_status() if details else self._runtime_status_summary(),
            )
            return

        if path.startswith("/find-marvin/robots/") and path.endswith("/tracking"):
            parts = path.split("/")
            if len(parts) != 5 or parts[3] not in ("mayday", "jackie"):
                self.send_json(404, {"ok": False, "error": "unknown_robot"})
                return
            from marvin_tracking_display import get_marvin_tracking
            robot_id = parts[3]
            self.send_json(200, get_marvin_tracking(self.server.runtime, robot_id,
                                                 diagnostics=robot_id == "jackie"))
            return

        if path.startswith("/find-marvin/robots/") and path.endswith("/readiness"):
            parts = path.split("/")
            if len(parts) != 5 or parts[3] not in ("mayday", "jackie", "both"):
                self.send_json(404, {"ok": False, "error": "unknown_robot"})
                return
            try:
                self.send_json(200, _precision_safe_source_frame_stamps(self.server.runtime.find_marvin_fleet().readiness(parts[3])))
            except Exception as exc:
                self.send_json(503, {"ok": False, "error": type(exc).__name__})
            return

        if path == "/find-marvin/robots/jackie/commissioning":
            try:
                self.send_json(200, _precision_safe_source_frame_stamps(self.server.runtime.find_marvin_fleet().commissioning.eligibility(diagnostic=True)))
            except Exception as exc:
                self.send_json(503, dict(ok=False, eligible=False, error=type(exc).__name__))
            return

        if path == "/find-marvin/admission-snapshot":
            try:
                snapshot = (
                    self.server.runtime
                    .get_find_marvin_admission_snapshot()
                )
                self.send_json(200, snapshot)
            except Exception as exc:
                self.send_json(
                    500,
                    {
                        "ok": False,
                        "error": "find_marvin_admission_snapshot_failed",
                        "detail": f"{type(exc).__name__}: {exc}",
                    },
                )
            return

        if path == "/find-marvin/v2/observe":
            try:
                self.send_json(200, self.server.runtime.observe_find_marvin_v2())
            except Exception as exc:
                self.send_json(200, {
                    "ok": False, "read_only": True, "authoritative": False,
                    "executed": False, "fresh_gemini_required": True,
                    "reason": "find_marvin_v2_observation_failed",
                    "error": str(exc),
                })
            return

        if path == "/find-object/preview":
            target_values = parse_qs(parsed_url.query).get("target", [])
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

            try:
                result = self.server.runtime.behavior_manager.preview_find_object(
                    target
                )
                tracking = build_tracking_state(result)
                payload = {
                    "ok": bool(result.get("ok")),
                    "preview": True,
                    "authoritative": bool(result.get("authoritative")),
                    "source": result.get("source"),
                    "target": result.get("target", target.lower()),
                    "reason": result.get("reason"),
                    "tracking": tracking,
                    "confirmation_diagnostics": result.get(
                        "confirmation_diagnostics"
                    ),
                }
                for key in (
                    "detector_target", "detector_confidence", "geometry_source",
                    "identity_source", "identity_confirmed", "yolo_seed_bbox",
                    "proposal_label", "proposal_confidence", "proposal_support",
                    "motion_authorized_marvin_candidate",
                    "tracker_seed_bbox", "tracker_seed_source",
                    "tracker_horizontal_padding_fraction",
                    "tracker_vertical_padding_fraction",
                    "track_id", "tracker_source", "marvin_continuity",
                    "source_timestamp", "vision_timestamp", "detection_age_ms",
                    "entity_id", "identity_id", "identity_status",
                    "identity_ambiguous", "identity_match_score",
                    "source_frame_stamp_ns",
                    "opencv_tracker",
                ):
                    if key in result:
                        payload[key] = result[key]
                if target.lower() == "marvin":
                    payload.setdefault("source_frame_stamp_ns", None)
                self.send_json(200, payload)
            except Exception as exc:
                self.send_json(
                    200,
                    {
                        "ok": False,
                        "preview": True,
                        "target": target.lower(),
                        **(
                            {"source_frame_stamp_ns": None}
                            if target.lower() == "marvin" else {}
                        ),
                        "reason": str(exc),
                        "tracking": build_tracking_state({
                            "behavior": "FIND_OBJECT",
                            "state": "PREVIEW",
                            "target": target.lower(),
                            "target_found": False,
                        }),
                    },
                )
            return

        if path == "/lidar/transient":
            runtime = self.server.runtime
            worker = getattr(runtime, "lidar_worker", None)
            producer_session = (
                worker.session
                if worker is not None
                else None
            )
            worker_running = bool(
                worker is not None
                and worker.running
            )
            acquisition_sequence = (
                worker.sequence
                if worker is not None
                else 0
            )
            try:
                snapshot = runtime.world_model.get_lidar_obstacles(
                    expected_session=producer_session,
                )
                self.send_json(
                    200,
                    {
                        "ok": True,
                        "read_only": True,
                        "worker_running": worker_running,
                        "producer_session": producer_session,
                        "acquisition_sequence": acquisition_sequence,
                        "snapshot": snapshot,
                    },
                )
            except Exception as exc:
                self.send_json(
                    200,
                    {
                        "ok": True,
                        "read_only": True,
                        "worker_running": worker_running,
                        "producer_session": producer_session,
                        "acquisition_sequence": acquisition_sequence,
                        "snapshot": None,
                        "error": str(exc),
                    },
                )
            return

        if path == "/find-marvin/identity-episode":
            try:
                result = (
                    self.server.runtime.behavior_manager
                    .build_marvin_identity_episode_diagnostic()
                )
                self.send_json(200, result)
            except Exception as exc:
                self.send_json(
                    500,
                    {"ok": False, "error": str(exc)},
                )
            return

        if path == "/config":
            self.send_json(
                200,
                {
                    "ok": True,
                    "config": self.server.config_manager.get_config(),
                },
            )
            return

        if path == "/diagnostics":
            try:
                self.send_json(200, self.server.diagnostics_manager.collect())
            except Exception as exc:
                self.send_json(500, {"ok": False, "error": str(exc)})
            return

        if path == "/network-status":
            try:
                query = parse_qs(parsed_url.query)
                rescan = str(query.get("rescan", ["false"])[0]).lower() in {
                    "1", "true", "yes", "on"
                }
                self.send_json(200, self.server.network_manager.collect(rescan=rescan))
            except NetworkManagerError as exc:
                self.send_json(503, {"ok": False, "read_only": True, "error": str(exc)})
            except Exception as exc:
                self.send_json(500, {"ok": False, "read_only": True, "error": str(exc)})
            return

        if path == "/world-model":
            try:
                world_model = self.server.runtime.world_model
                entities = world_model.get_entities()
                entities = sorted(
                    entities,
                    key=lambda item: item.get("last_seen", ""),
                    reverse=True,
                )
                self.send_json(
                    200,
                    {
                        "ok": True,
                        "count": len(entities),
                        "robot_state": dict(world_model.robot_state),
                        "environment": dict(world_model.environment),
                        "recent_events": world_model.get_recent_events(),
                        "entities": entities,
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

        if path == "/mission-history":
            try:
                history = self.server.runtime.mission_manager.get_history()
                history = list(reversed(history))
                self.send_json(
                    200,
                    {
                        "ok": True,
                        "count": len(history),
                        "missions": history,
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

        if path == "/missions":
            runtime_status = self._runtime_status_summary()

            self.send_json(
                200,
                {
                    "ok": True,
                    "active_mission": runtime_status.get(
                        "active_mission"
                    ),
                    "queue": runtime_status.get("queue", []),
                    "queue_count": runtime_status.get("queue_count", 0),
                    "history_count": runtime_status.get(
                        "history_count",
                        0,
                    ),
                    "last_result": runtime_status.get(
                        "last_result"
                    ),
                    "last_error": runtime_status.get(
                        "last_error"
                    ),
                },
            )
            return

        self.send_json(
            404,
            {
                "ok": False,
                "error": "Not found.",
            },
        )

    def do_PUT(self):
        path = urlparse(self.path).path

        if path != "/config":
            self.send_json(
                404,
                {"ok": False, "error": "Not found."},
            )
            return

        try:
            request_data = self.read_json_body()
            if not isinstance(request_data, dict):
                raise ConfigurationError(
                    "The request body must be a JSON object."
                )

            config_payload = request_data.get(
                "config",
                request_data,
            )
            updated = self.server.config_manager.update_config(
                config_payload
            )
            self.send_json(
                200,
                {
                    "ok": True,
                    "saved": True,
                    "config": updated,
                },
            )
        except (ConfigurationError, TypeError, ValueError) as exc:
            self.send_json(
                400,
                {
                    "ok": False,
                    "saved": False,
                    "error": str(exc),
                },
            )
        except Exception as exc:
            self.send_json(
                500,
                {
                    "ok": False,
                    "saved": False,
                    "error": str(exc),
                },
            )

    def do_POST(self):
        path = urlparse(self.path).path

        if path.startswith("/find-marvin/robots/"):
            parts = path.split("/")
            if (len(parts) != 5 or parts[3] not in ("mayday", "jackie", "both")
                    or parts[4] not in ("submit", "stop", "prepare", "commissioning", "authorize-turn", "prepare-audio-turn-test", "confirm-arrival")):
                self.send_json(404, {"ok": False, "error": "unknown_robot_action"})
                return
            try:
                data = self.require_json_request()
                fleet = self.server.runtime.find_marvin_fleet()
                target, action = parts[3:]
                if action == "confirm-arrival":
                    if target!='jackie':raise ValueError('operator_arrival.Jackie_only')
                    from cooperative_operator_arrival import confirm
                    result=confirm(fleet,**data)
                elif action == "prepare-audio-turn-test":
                    if target!='both'or self.client_address[0]not in ('127.0.0.1','::1'):
                        raise ValueError('local_operator_both_test_preparation_required')
                    if set(data)!={'control_token','operator_approval'}:raise ValueError('test_preparation_identity_only')
                    result=fleet.prepare_audio_turn_test(**data)
                elif action == "authorize-turn":
                    if target=="both":raise ValueError("one follower robot required")
                    result=fleet.authorize_follower_turn(target,**data)
                elif action == "submit":
                    if set(data) - {"execute", "control_token", "commissioning_authorization","motion_authorization"} or type(data.get("execute")) is not bool:
                        raise ValueError("submit requires boolean execute and a current control_token for execution")
                    kwargs = dict(execute=data["execute"], control_token=data.get("control_token"))
                    if "commissioning_authorization" in data:
                        kwargs['commissioning_authorization'] = data['commissioning_authorization']
                    if "motion_authorization" in data:
                        kwargs['motion_authorization'] = data['motion_authorization']
                    result = fleet.submit(target, **kwargs)
                elif action == "commissioning":
                    from marvin_progress_diagnostics import cooperative_auth_evidence
                    with cooperative_auth_evidence(fleet, data, path) as retained:
                        data = dict(data)
                        if data.get('action') in ('attest','renew'):
                            data.pop('diagnostic_reason', None)
                        if target != 'jackie':
                            raise ValueError('Commissioning is Jackie-only')
                        if data.get('action') == 'attest' and set(data)-{'mission_scope'} == {'action', 'operator_session', 'live_motion', 'supervised'}:
                            result = fleet.commissioning.attest(data['operator_session'], data['live_motion'], data['supervised'],scope=data.get('mission_scope','jackie'))
                        elif data.get('action') == 'renew' and set(data)-{'mission_scope'} == {'action', 'operator_session', 'authorization', 'live_motion', 'supervised'}:
                            result = fleet.commissioning.renew(data['operator_session'], data['authorization'], data['live_motion'], data['supervised'],scope=data.get('mission_scope','jackie'))
                        elif data.get('action') == 'pause' and set(data) == {'action','operator_session','authorization'}:
                            result = fleet.commissioning.pause_authorization(data['operator_session'],data['authorization'])
                        elif data.get('action') == 'verify' and set(data) == {'action', 'mission_id', 'physical_observed', 'correct_robot_and_target', 'physical_stop_confirmed', 'observation'}:
                            result = fleet.commissioning.verify(**{k: v for k, v in data.items() if k != 'action'})
                        elif data.get('action') == 'prepare_next' and set(data) == {'action', 'previous_attempt_id', 'operator_confirmed'}:
                            result = fleet.commissioning.prepare_next(data['previous_attempt_id'], data['operator_confirmed'])
                        else:
                            raise ValueError('Invalid commissioning action/fields')
                        retained['result'] = result
                else:
                    if data != {}:
                        raise ValueError("stop/prepare requires an empty object")
                    if action == "prepare":
                        if target != "mayday":
                            raise ValueError("only Mayday ownership preparation is commissioned")
                        result = fleet.prepare_mayday()
                    else:
                        from marvin_progress_diagnostics import cooperative_control_origin
                        with cooperative_control_origin('RuntimeAPI.stop', path, 'explicit_stop'):
                            result = fleet.stop(target)
                code=202 if result.get("accepted")and action=="submit"else 200 if result.get("ok")else 409
                if action=='submit':
                    try:
                        # Existing journal, bounded response only; no request tokens
                        # or camera payload. Preserve refusal before a later mission.
                        import json as _json,time as _time
                        body=_json.dumps(result,sort_keys=True,allow_nan=False)
                        if len(body.encode())<=16384:
                            print('cooperative_submission_response '+_json.dumps(dict(route=path,
                                observed_monotonic_seconds=_time.monotonic(),http_status=code,response=result),
                                sort_keys=True,allow_nan=False),flush=True)
                    except Exception:pass  # Diagnostics cannot change admission/response.
                self.send_json(code,result)
            except (ValueError, TypeError) as exc:
                self.send_json(400, {"ok": False, "accepted": False, "error": str(exc)})
            except Exception as exc:
                self.send_json(503, {"ok": False, "accepted": False, "error": type(exc).__name__})
            return

        supported_paths = {
            "/guarded-turn",
            "/active-localization/scan",
            "/local-reactive-step",
            "/local-reactive-avoidance",
            "/find-marvin/alignment-step",
            "/find-marvin/approach-step",
            "/find-marvin/autonomous-run",
            "/find-marvin/live-proof-step",
            "/find-marvin/live-proof-rearm",
            "/find-marvin/controller",
            "/find-marvin/confirm-identity",
            "/missions",
            "/network/connect",
            "/network/disconnect",
            "/network/forget",
        }

        if path not in supported_paths:
            self.send_json(
                404,
                {
                    "ok": False,
                    "error": "Not found.",
                },
            )
            return

        try:
            request_data = self.require_json_request()

            if path == "/guarded-turn":
                required_fields = {
                    "direction",
                    "angular_speed",
                    "duration",
                }
                if set(request_data) != required_fields:
                    raise ValueError(
                        "guarded-turn requires exactly direction, "
                        "angular_speed, and duration."
                    )

                direction = request_data["direction"]
                angular_speed = request_data["angular_speed"]
                duration = request_data["duration"]
                if (
                    not isinstance(direction, str)
                    or direction not in {"LEFT", "RIGHT"}
                ):
                    raise ValueError(
                        "direction must be exactly LEFT or RIGHT."
                    )
                if (
                    isinstance(angular_speed, bool)
                    or not isinstance(angular_speed, (int, float))
                    or not math.isfinite(angular_speed)
                ):
                    raise ValueError(
                        "angular_speed must be a finite number."
                    )
                if (
                    isinstance(duration, bool)
                    or not isinstance(duration, (int, float))
                    or not math.isfinite(duration)
                ):
                    raise ValueError(
                        "duration must be a finite number."
                    )

                runtime = self.server.runtime
                worker = getattr(runtime, "lidar_worker", None)
                producer_session = (
                    worker.session
                    if worker is not None
                    else None
                )
                result = runtime.behavior_manager.execute_guarded_turn(
                    direction,
                    angular_speed,
                    duration,
                    expected_lidar_session=producer_session,
                )
                self.send_json(200, result)
                return

            if path == "/active-localization/scan":
                if request_data:
                    raise ValueError(
                        "active-localization/scan requires an empty JSON object."
                    )
                result = self.server.runtime.run_bounded_active_localization()
                self.send_json(200 if result.get("ok") is True else 409, result)
                return

            if path == "/local-reactive-step":
                if request_data:
                    raise ValueError(
                        "local-reactive-step requires an empty JSON object."
                    )
                result = self.server.runtime.run_local_reactive_step()
                safe_stop = bool(
                    isinstance(result, dict)
                    and result.get("decision") == "STOP_BLOCKED"
                    and result.get("bridge_stopped") is True
                )
                self.send_json(
                    200 if result.get("ok") is True or safe_stop else 409,
                    result,
                )
                return

            if path == "/local-reactive-avoidance":
                if request_data:
                    raise ValueError(
                        "local-reactive-avoidance requires an empty JSON object."
                    )
                result = self.server.runtime.run_bounded_local_reactive_avoidance()
                terminal_state = (
                    result.get("terminal_state")
                    if isinstance(result, dict) else None
                )
                safe_terminal = (
                    terminal_state in {
                        "PATH_CLEAR",
                        "BLOCKED",
                        "MAX_STEPS_REACHED",
                        "SAFETY_VETO",
                    }
                    and result.get("bridge_stopped") is True
                )
                self.send_json(200 if safe_terminal else 409, result)
                return

            if path == "/find-marvin/alignment-step":
                required_fields = {"direction", "angular_speed", "duration", "source_frame_stamp_ns"}
                if set(request_data) != required_fields:
                    raise ValueError(
                        "find-marvin/alignment-step requires exactly direction, "
                        "angular_speed, duration, and source_frame_stamp_ns."
                    )
                result = self.server.runtime.execute_single_marvin_alignment(
                    direction=request_data["direction"],
                    angular_speed=request_data["angular_speed"],
                    duration=request_data["duration"],
                    source_frame_stamp_ns=_parse_source_frame_stamp_ns(
                        request_data["source_frame_stamp_ns"]
                    ),
                )
                self.send_json(200 if result.get("ok") is True else 409, result)
                return

            if path == "/find-marvin/approach-step":
                required_fields = {"linear_speed", "duration", "source_frame_stamp_ns"}
                if set(request_data) != required_fields:
                    raise ValueError(
                        "find-marvin/approach-step requires exactly linear_speed, "
                        "duration, and source_frame_stamp_ns."
                    )
                result = self.server.runtime.execute_single_marvin_approach(
                    linear_speed=request_data["linear_speed"],
                    duration=request_data["duration"],
                    source_frame_stamp_ns=_parse_source_frame_stamp_ns(
                        request_data["source_frame_stamp_ns"]
                    ),
                )
                self.send_json(200 if result.get("ok") is True else 409, result)
                return

            if path == "/find-marvin/live-proof-rearm":
                if set(request_data) == {"rearm", "profile", "execute"}:
                    if (request_data["rearm"] is not True or request_data["execute"] is not True
                            or request_data["profile"] != "apriltag_left_search"):
                        raise ValueError("Invalid AprilTag proof rearm authorization.")
                    result = self.server.runtime.rearm_find_marvin_live_proof(**request_data)
                    self.send_json(200 if result.get("ok") is True else 409, result)
                    return
                if set(request_data) != {"rearm"} or request_data["rearm"] is not True:
                    raise ValueError("live-proof-rearm requires exactly rearm=true.")
                result = self.server.runtime.rearm_find_marvin_live_proof(rearm=True)
                self.send_json(200 if result.get("ok") is True else 409, result)
                return

            if path == "/find-marvin/live-proof-step":
                if set(request_data) == {"max_physical_actions", "profile", "duration", "execute"}:
                    from marvin_apriltag_proof import PROFILE, valid_duration
                    if (type(request_data["max_physical_actions"]) is not int
                            or request_data["max_physical_actions"] != 1
                            or request_data["profile"] != PROFILE or request_data["execute"] is not True
                            or not valid_duration(request_data["duration"])):
                        raise ValueError("Invalid bounded AprilTag proof profile or authorization.")
                    result = self.server.runtime.execute_find_marvin_live_proof_step(**request_data)
                    self.send_json(200 if result.get("ok") is True else 409, result)
                    return
                if (set(request_data) != {"max_physical_actions"}
                        or type(request_data["max_physical_actions"]) is not int
                        or request_data["max_physical_actions"] != 1):
                    raise ValueError("live-proof-step requires exactly max_physical_actions=1.")
                result = self.server.runtime.execute_find_marvin_live_proof_step(
                    max_physical_actions=1)
                self.send_json(200 if result.get("ok") is True else 409, result)
                return

            if path == "/find-marvin/autonomous-run":
                if set(request_data) != {"max_actions"}:
                    raise ValueError("find-marvin/autonomous-run requires exactly max_actions.")
                max_actions = request_data["max_actions"]
                if isinstance(max_actions, bool) or not isinstance(max_actions, int):
                    raise ValueError("max_actions must be an integer.")
                result = self.server.runtime.execute_bounded_find_marvin_autonomous(
                    max_actions=max_actions,
                )
                self.send_json(200 if result.get("ok") is True else 409, result)
                return

            if path == "/find-marvin/controller":
                if set(request_data) != {"execute"} or not isinstance(
                    request_data.get("execute"), bool
                ):
                    raise ValueError(
                        "find-marvin/controller requires exactly boolean execute."
                    )
                if request_data["execute"] is not False:
                    raise ValueError(
                        "find-marvin/controller execution is not authorized."
                    )
                result = self.server.runtime.dry_run_find_marvin_controller(
                    execute=request_data["execute"],
                )
                self.send_json(200, result)
                return

            if path == "/find-marvin/confirm-identity":
                if set(request_data) != {"confirm"} or not isinstance(
                    request_data.get("confirm"), bool
                ):
                    raise ValueError(
                        "find-marvin/confirm-identity requires exactly boolean confirm."
                    )
                if request_data["confirm"] is not True:
                    raise ValueError(
                        "find-marvin/confirm-identity requires explicit confirmation."
                    )
                result = self.server.runtime.confirm_find_marvin_identity(
                    confirm=request_data["confirm"],
                )
                self.send_json(200 if result.get("ok") is True else 409, result)
                return

            if path == "/network/connect":
                ssid = request_data.get("ssid")
                password = request_data.get("password")

                if not isinstance(ssid, str) or not ssid.strip():
                    raise ValueError(
                        "A non-empty ssid is required."
                    )

                if password is not None and not isinstance(
                    password,
                    str,
                ):
                    raise ValueError(
                        "password must be a string when provided."
                    )

                result = self.server.network_manager.connect(
                    ssid=ssid.strip(),
                    password=password,
                )

                self.send_json(
                    200,
                    result,
                )
                return

            if path == "/network/disconnect":
                if request_data:
                    raise ValueError(
                        "The disconnect request body must be an "
                        "empty JSON object."
                    )

                result = (
                    self.server.network_manager.disconnect()
                )

                self.send_json(
                    200,
                    result,
                )
                return

            if path == "/network/forget":
                profile = request_data.get("profile")

                if (
                    not isinstance(profile, str)
                    or not profile.strip()
                ):
                    raise ValueError(
                        "A non-empty profile is required."
                    )

                result = self.server.network_manager.forget(
                    profile=profile.strip(),
                )

                self.send_json(
                    200,
                    result,
                )
                return

            command_value = request_data.get("command")
            intent_value = request_data.get("intent")
            robot_id_value = request_data.get("robot_id")
            addressing_value = request_data.get("addressing")

            local_robot = (
                self.server.config_manager
                .get_config()
                .get("robot", {})
            )

            local_robot_id = str(
                local_robot.get("id", "")
            ).strip().lower()

            if robot_id_value is not None:
                if not isinstance(robot_id_value, str):
                    raise ValueError(
                        "robot_id must be a string when provided."
                    )

                requested_robot_id = (
                    robot_id_value.strip().lower()
                )

                if not requested_robot_id:
                    raise ValueError(
                        "robot_id must not be empty."
                    )

                if requested_robot_id != local_robot_id:
                    raise ValueError(
                        "Mission robot_id does not match this runtime. "
                        f"Requested: {requested_robot_id}; "
                        f"local: {local_robot_id}."
                    )
            else:
                requested_robot_id = local_robot_id or None

            if (
                addressing_value is not None
                and not isinstance(addressing_value, dict)
            ):
                raise ValueError(
                    "addressing must be a JSON object when provided."
                )

            has_command = (
                isinstance(command_value, str)
                and bool(command_value.strip())
            )

            has_intent = isinstance(intent_value, dict)

            if has_command and has_intent:
                raise ValueError(
                    "Provide either command or intent, not both."
                )

            if not has_command and not has_intent:
                raise ValueError(
                    "A non-empty command or parsed intent is required."
                )

            if has_intent:
                parsed_intent = dict(intent_value)

                intent_name = str(
                    parsed_intent.get("intent", "")
                ).strip()

                if not intent_name:
                    raise ValueError(
                        "The parsed intent must include an intent name."
                    )

                mission = self.server.runtime.submit_intent(
                    parsed_intent
                )

                submission_mode = "parsed_intent"

                command = str(
                    request_data.get("source_text", "")
                ).strip()

                submission = {
                    "robot_id": requested_robot_id,
                    "command": command or None,
                    "intent": parsed_intent,
                    "mission": mission.to_dict(),
                    "addressing": (
                        dict(addressing_value)
                        if addressing_value is not None
                        else None
                    ),
                }

            else:
                command = command_value.strip()

                submission = self.server.runtime.submit_text(
                    command
                )

                submission["robot_id"] = requested_robot_id
                submission["addressing"] = (
                    dict(addressing_value)
                    if addressing_value is not None
                    else None
                )

                submission_mode = "command"

            self.send_json(
                202,
                {
                    "ok": True,
                    "accepted": True,
                    "submission_mode": submission_mode,
                    "robot_id": submission.get("robot_id"),
                    "command": submission.get("command"),
                    "intent": submission["intent"],
                    "mission": submission["mission"],
                    "addressing": submission.get("addressing"),
                    "runtime": self._runtime_status_summary(),
                },
            )

        except (TypeError, ValueError) as exc:
            self.send_json(
                400,
                {
                    "ok": False,
                    "accepted": False,
                    "error": str(exc),
                },
            )

        except NetworkManagerError as exc:
            self.send_json(
                503,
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

    def log_message(self, format_string, *args):
        print(
            f"[runtime-api] {self.address_string()} "
            f"{format_string % args}"
        )


class CognitiveRuntimeHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        server_address,
        runtime,
        config_manager=None,
    ):
        super().__init__(
            server_address,
            RuntimeAPIHandler,
        )

        self.runtime = runtime
        self.config_manager = (
            config_manager or ConfigurationManager()
        )
        self.diagnostics_manager = DiagnosticsManager(
            runtime=self.runtime,
            config_manager=self.config_manager,
        )
        self.network_manager = NetworkManager()


def create_server(
    runtime,
    host=DEFAULT_HOST,
    port=DEFAULT_PORT,
    config_manager=None,
):
    """
    Create the runtime API server.

    Passing port=0 allows the operating system to select an available port,
    which is useful for offline tests.
    """
    return CognitiveRuntimeHTTPServer(
        (host, int(port)),
        runtime,
        config_manager=config_manager,
    )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Run the persistent Mini Pupper 2 cognitive runtime "
            "with its HTTP mission-submission API."
        )
    )

    parser.add_argument(
        "--host",
        default=DEFAULT_HOST,
        help=f"HTTP bind address. Default: {DEFAULT_HOST}",
    )

    parser.add_argument(
        "--port",
        type=int,
        default=DEFAULT_PORT,
        help=f"HTTP port. Default: {DEFAULT_PORT}",
    )

    args = parser.parse_args()

    runtime = CognitiveRuntime()

    runtime_thread = threading.Thread(
        target=runtime.run_forever,
        name="cognitive-runtime",
        daemon=True,
    )

    runtime_thread.start()

    server = create_server(
        runtime=runtime,
        host=args.host,
        port=args.port,
    )

    actual_host, actual_port = server.server_address

    print("============================================")
    print(" Mini Pupper 2 Cognitive Runtime API")
    print("============================================")
    print(f"URL:      http://{actual_host}:{actual_port}")
    print("Health:   GET  /health")
    print("Status:   GET  /status")
    print("Missions: GET  /missions")
    print("Config:   GET  /config")
    print("Diag:     GET  /diagnostics")
    print("Update:   PUT  /config")
    print("Submit:   POST /missions")
    print()
    print("Leave this terminal running.")
    print("Press Ctrl+C to stop.")
    print()

    try:
        server.serve_forever()

    except KeyboardInterrupt:
        print()
        print("Stopping Cognitive Runtime API.")

    finally:
        server.server_close()
        runtime.stop()
        runtime_thread.join(timeout=5.0)

        print("Cognitive Runtime API stopped.")


if __name__ == "__main__":
    main()
