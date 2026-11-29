"""Bounded Bridge error certificates; HTTP failures never grant motion authority."""
from marvin_motion_config import MAYDAY_COLLISION_RADIUS_M
from robot_bridge.status_observation import SOURCE_SAMPLE_SECONDS
import errno
import json
import math
import re
import socket

MAX_ERROR_BODY_BYTES = 16_384
_TOKEN = re.compile(r"[A-Za-z0-9_.:-]{1,160}\Z")
_ID = re.compile(r"[A-Za-z0-9_-]{1,64}\Z")
_BOOL_FIELDS = {
    "transport_attempted", "delivery_uncertain", "controller_gait_zero",
    "physical_stop_verified", "completed_progress_credit", "automatic_stop",
    "forwarded", "confirmed_forwarded",
}
_ID_FIELDS = {"controller_session", "bridge_epoch", "command_id", "host_boot_id"}
_INT_FIELDS = {"generation": 2**64 - 1, "sequence": 2**64 - 1,
               "start_ns": 2**63 - 1, "deadline_ns": 2**63 - 1}


RECOVERABLE_ACTIVE_LIDAR_REASONS = frozenset({
    "active_lidar_intrusion", "active_lidar_stale", "active_lidar_unavailable",
    "active_lidar_cache_busy", "active_lidar_coverage_missing",
})


def _scan_identity(value):
    if not isinstance(value, dict):
        raise ValueError("missing scan identity")
    session = value.get("producer_session")
    seq, stamp = value.get("acquisition_sequence"), value.get("source_stamp_ns")
    if (type(session) is not str or not _ID.fullmatch(session)
            or type(seq) is not int or not 0 < seq < 2**64
            or type(stamp) is not int or not 0 <= stamp < 2**64):
        raise ValueError("invalid native scan identity")
    return dict(producer_session=session, acquisition_sequence=seq, source_stamp_ns=stamp)


def _controller_fields(value, *, stopped=False):
    if not isinstance(value, dict):
        raise ValueError("invalid controller certificate")
    out = {}
    for k in ("controller_session", "bridge_epoch"):
        if type(value.get(k)) is not str or not _ID.fullmatch(value[k]):
            raise ValueError("invalid controller identity")
        out[k] = value[k]
    for k in ("evaluated_ns", "last_operation", "last_request_generation",
              "last_request_sequence", "last_request_issued_ns") + (("generation", "sequence") if stopped else ()):
        if type(value.get(k)) is not int or not 0 <= value[k] < 2**64:
            raise ValueError("invalid controller integer")
        out[k] = value[k]
    if value.get("last_request_accepted") is not True:
        raise ValueError("request not acknowledged")
    out["last_request_accepted"] = True
    if stopped:
        if value.get("active") is not False or value.get("gait_zero") is not True:
            raise ValueError("controller not inactive and zero")
        out.update(active=False, gait_zero=True)
        for k in ("linear_x", "linear_y", "angular_z"):
            if type(value.get(k)) not in (int, float) or value[k] != 0:
                raise ValueError("nonzero command")
            out[k] = 0.0
    return out


def certified_active_lidar_interruption(body):
    """Resolved transported interruption, never permission to replay a command."""
    if not isinstance(body, dict) or body.get("evidence_valid") is not True:
        return None
    try:
        if (body.get("state") != "interrupted" or body.get("transport_attempted") is not True
                or body.get("delivery_uncertain") is not False or body.get("ok") is not False
                or body.get("completed_progress_credit") is not False
                or body.get("controller_gait_zero") is not True or body.get("automatic_stop") is not True
                or body.get("physical_stop_verified") is not False
                or body.get("reason") not in RECOVERABLE_ACTIVE_LIDAR_REASONS):
            return None
        stop = _controller_fields(body.get("stop_certificate"), stopped=True)
        accepted = _controller_fields(body.get("controller_acceptance"))
        for cert in (stop, accepted):
            if any(cert[k] != body.get(k) for k in ("controller_session", "bridge_epoch")):
                return None
            if cert["last_request_generation"] != body.get("generation"):
                return None
        if (stop["last_operation"] != 3 or accepted["last_operation"] not in (1, 2, 5)
                or stop["generation"] != body.get("generation")
                or stop["sequence"] != stop["last_request_sequence"]
                or stop["sequence"] <= accepted["last_request_sequence"]
                or not body["start_ns"] <= accepted["last_request_issued_ns"] < body["deadline_ns"]
                or not accepted["last_request_issued_ns"] <= stop["last_request_issued_ns"] <= stop["evaluated_ns"]):
            return None
        gate = body.get("lidar_safety")
        if not isinstance(gate, dict) or gate.get("permitted") is not False or gate.get("reason") != body["reason"]:
            return None
        floor = _scan_identity(body.get("last_verified_lidar"))
        if "producer_session" in gate:
            current = _scan_identity(gate)
            if (current["producer_session"] != floor["producer_session"]
                    or current["acquisition_sequence"] < floor["acquisition_sequence"]
                    or current["source_stamp_ns"] < floor["source_stamp_ns"]
                    or (current["acquisition_sequence"] == floor["acquisition_sequence"]) !=
                       (current["source_stamp_ns"] == floor["source_stamp_ns"])):
                return None
            floor = current
        elif body["reason"] not in {"active_lidar_unavailable", "active_lidar_cache_busy"}:
            return None
        if gate.get("source_fault") is not None:
            return None
        return dict(scan_floor=floor,
                    sequence_floor_source="interrupting_scan" if "producer_session" in gate else "last_verified_lidar",
                    stop_certificate=stop, controller_acceptance=accepted,
                    reason=body["reason"], generation=body["generation"],
                    controller_session=body["controller_session"], bridge_epoch=body["bridge_epoch"],
                    axes=tuple(body[k] for k in ("linear_x", "linear_y", "angular_z")),
                    duration=body["duration"])
    except (KeyError, ValueError, TypeError):
        return None


def navigation_lidar_context(body):
    """Motion context only. Never proximity, range or arrival qualification."""
    if not isinstance(body, dict): return False
    gate = body.get('lidar_safety') or {}
    return bool(gate.get('permitted') is True and gate.get('mode') == 'navigation'
        and gate.get('reason') == 'supervised_both_marvin_navigation'
        and gate.get('navigation_enabled') is True and gate.get('obstacle_enforcement') is False
        and ((gate.get('motion_freshness_required') is False
                and type(gate.get('observation_current')) is bool
                and body.get('last_verified_lidar') is None)
            or isinstance(body.get('last_verified_lidar'), dict)))


def certified_pre_start_stale_refusal(body):
    """Known Bridge sensing refusal before native START, not an HTTP retry grant."""
    return _certified_pre_start_lidar_refusal(body, "active_lidar_stale")


def certified_pre_start_collision_refusal(body):
    """Known fresh collision veto; permits stationary observation only."""
    return _certified_pre_start_lidar_refusal(body, "active_lidar_intrusion")


def certified_pre_start_cache_busy_refusal(body):
    """Known zero-START cache refusal, never authority to replay its demand."""
    return _certified_pre_start_lidar_refusal(body, "active_lidar_cache_busy")


def certified_pre_start_sensing_refusal(body):
    """Resolved no-START sensing outcome; requires a separate current child STOP."""
    return (certified_pre_start_stale_refusal(body)
            or certified_pre_start_cache_busy_refusal(body))


def _certified_pre_start_lidar_refusal(body, reason):
    if not isinstance(body, dict):
        return None
    if (body.get("http_status") != 409 or body.get("response_origin") != "server_error"
            or body.get("http_response_received") is not True or body.get("evidence_valid") is not True
            or body.get("ok") is not False or body.get("state") != "refused"
            or body.get("transport_attempted") is not False or body.get("delivery_uncertain") is not False
            or body.get("completed_progress_credit") is not False or body.get("retry_permitted") is not False
            or body.get("reason") != reason
            or any(body.get(k) not in (None, False) for k in ("forwarded", "confirmed_forwarded", "executed"))
            or any(body.get(k) is not None for k in ("generation", "start_ns", "deadline_ns",
                "controller_acceptance", "stop_certificate", "transport_result"))):
        return None
    try:
        fields = _bounded_fields(body)
        gate = fields.get("lidar_safety") or {}
        age = gate.get("effective_age_seconds")
        if (gate.get("permitted") is not False or gate.get("reason") != body["reason"]
                or gate.get("source_fault") is not None
                or fields.get("controller_gait_zero") is not False or fields.get("automatic_stop") is not False
                or fields.get("physical_stop_verified") is not False):
            return None
        if reason == "active_lidar_cache_busy":
            # No snapshot was acquired; never invent a scan identity or age.
            if gate != {"permitted": False, "reason": reason}:
                return None
        else:
            if (type(age) not in (int, float) or not math.isfinite(age)
                    or (age <= .30 if reason == "active_lidar_stale" else not 0 <= age <= .30)
                    or (reason == "active_lidar_intrusion"
                        and gate.get("protected_radius_m") != MAYDAY_COLLISION_RADIUS_M)):
                return None
            _scan_identity(gate)
        axes = tuple(fields[k] for k in ("linear_x", "linear_y", "angular_z"))
        if (sum(v != 0 for v in axes) != 1
                and not (axes[0] == .15 and axes[1] == 0 and abs(axes[2]) <= .20
                    and fields['duration'] in (.5, 1., 1.5))):
            return None
        return dict(http_status=409, reason=body["reason"], state="refused",
            transport_attempted=False, delivery_uncertain=False, completed_progress_credit=False,
            axes=axes, duration=fields["duration"], lidar_safety=dict(gate))
    except (KeyError, ValueError, TypeError):
        return None


def _pairs(items):
    out = {}
    for key, value in items:
        if key in out:
            raise ValueError("duplicate response key")
        out[key] = value
    return out


def decode_error_body(raw):
    if len(raw) > MAX_ERROR_BODY_BYTES:
        raise ValueError("response too large")
    def invalid_constant(_):
        raise ValueError("nonfinite JSON")
    return json.loads(raw.decode("utf-8"), object_pairs_hook=_pairs,
                      parse_constant=invalid_constant)


def _bounded_fields(body):
    """Only known scalar certificate fields; raw payloads and URLs are excluded."""
    if not isinstance(body, dict):
        raise ValueError("object required")
    out = {}
    for key in _BOOL_FIELDS:
        if key in body:
            if type(body[key]) is not bool:
                raise ValueError("invalid boolean")
            out[key] = body[key]
    for key in _ID_FIELDS:
        if key in body:
            if type(body[key]) is not str or not _ID.fullmatch(body[key]):
                raise ValueError("invalid identity")
            out[key] = body[key]
    for key, maximum in _INT_FIELDS.items():
        if key in body:
            if type(body[key]) is not int or not 0 <= body[key] <= maximum:
                raise ValueError("invalid integer")
            out[key] = body[key]
    for key, maximum in (("linear_x", .5), ("linear_y", .1), ("angular_z", 1.), ("duration", 2.)):
        if key in body:
            value = body[key]
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or abs(value) > maximum or key == "duration" and value <= 0):
                raise ValueError("invalid command scalar")
            out[key] = value
    if all(k in out for k in ("duration", "start_ns", "deadline_ns")):
        if int(out["duration"] * 1e9) != out["deadline_ns"] - out["start_ns"]:
            raise ValueError("contradictory immutable duration")
    for key in ("reason", "stop_reason"):
        if key in body:
            if type(body[key]) is not str or not _TOKEN.fullmatch(body[key]):
                raise ValueError("invalid reason")
            out[key] = body[key]
    if "stop_result" in body:
        stop = body["stop_result"]
        if not isinstance(stop, dict) or type(stop.get("ok")) is not bool:
            raise ValueError("invalid STOP evidence")
        allowed = {"reason", "controller_gait_zero", "physical_stop_verified"}
        out["stop_result"] = _bounded_fields({k: v for k, v in stop.items() if k in allowed})
        out["stop_result"]["ok"] = stop["ok"]
        if not stop["ok"] and stop.get("controller_gait_zero") is True:
            raise ValueError("contradictory STOP evidence")
    if body.get("lidar_safety") is not None:
        gate = body["lidar_safety"]
        if (not isinstance(gate, dict) or type(gate.get("permitted")) is not bool
                or type(gate.get("reason")) is not str or not _TOKEN.fullmatch(gate["reason"])):
            raise ValueError("invalid LiDAR certificate")
        bounded = {"permitted": gate["permitted"], "reason": gate["reason"]}
        if "mode" in gate:
            if gate['mode'] == 'navigation':
                visual_motion = gate.get('motion_freshness_required') is False
                if visual_motion:
                    if (not navigation_lidar_context(body)
                            or not isinstance(gate.get('observation_reason'), str)
                            or not _TOKEN.fullmatch(gate['observation_reason'])):
                        raise ValueError('invalid navigation observation context')
                    bounded.update(mode='navigation', navigation_enabled=True,
                        obstacle_enforcement=False,motion_freshness_required=False,
                        observation_current=gate['observation_current'],
                        observation_reason=gate['observation_reason'])
                else:
                    if ((gate['permitted'] and gate['reason'] != 'supervised_both_marvin_navigation')
                            or (not gate['permitted'] and gate['reason'] not in {
                                'active_lidar_stale', 'active_lidar_session_changed',
                                'active_lidar_source_regressed', 'active_lidar_frozen_rejuvenation'})
                            or gate.get('navigation_enabled') is not True
                            or gate.get('obstacle_enforcement') is not False
                            or (not isinstance(body.get('last_verified_lidar'), dict)
                                and not (body.get('state') == 'refused'
                                    and body.get('transport_attempted') is False
                                    and all(body.get(k) is None for k in
                                        ('generation', 'start_ns', 'deadline_ns',
                                         'controller_acceptance', 'stop_certificate'))))):
                        raise ValueError('invalid navigation LiDAR context')
                    _scan_identity(gate)
                    bounded.update(mode='navigation', navigation_enabled=True, obstacle_enforcement=False)
            elif (gate["mode"] != "display_only" or gate["permitted"] is not True
                    or gate["reason"] != "supervised_apriltag_display_only"
                    or "producer_session" in gate or body.get("last_verified_lidar") is not None):
                raise ValueError("invalid display-only context")
            else:
                bounded["mode"] = "display_only"
        if "producer_session" in gate:
            bounded.update(_scan_identity(gate))
        for k in ("effective_age_seconds", "received_monotonic_seconds", "protected_radius_m"):
            if k in gate:
                if type(gate[k]) not in (int, float) or not math.isfinite(gate[k]) or gate[k] < 0:
                    raise ValueError("invalid LiDAR scalar")
                if k == "protected_radius_m" and gate[k] != MAYDAY_COLLISION_RADIUS_M:
                    raise ValueError("incompatible protected radius")
                bounded[k] = gate[k]
        # Bounded diagnostics from the actual triggering native gate. These
        # optional measurements grant no motion or STOP authority; never replace
        # a missing scan with a later observation.
        for k in ('minimum_swept_clearance_m', 'nearest_x_m', 'nearest_y_m', 'remaining_seconds'):
            v = gate.get(k)
            if type(v) in (int, float) and math.isfinite(v) and abs(v) <= 1000:
                bounded[k] = v
        if all(k in bounded for k in ('nearest_x_m', 'nearest_y_m')):
            bounded['nearest_base_range_m'] = math.hypot(bounded['nearest_x_m'], bounded['nearest_y_m'])
            bounded['nearest_base_bearing_degrees'] = math.degrees(math.atan2(
                bounded['nearest_y_m'], bounded['nearest_x_m']))
        if "source_fault" in gate:
            if type(gate["source_fault"]) is not str or not _TOKEN.fullmatch(gate["source_fault"]):
                raise ValueError("invalid source fault")
            bounded["source_fault"] = gate["source_fault"]
        out["lidar_safety"] = bounded
    for k, parser in (("last_verified_lidar", _scan_identity),
                      ("controller_acceptance", _controller_fields)):
        if body.get(k) is not None:
            out[k] = parser(body[k])
    if body.get("stop_certificate") is not None:
        stop = _controller_fields(body["stop_certificate"], stopped=True)
        if (any(stop[k] != body.get(k) for k in ("controller_session", "bridge_epoch", "generation"))
                or stop["last_operation"] != 3
                or stop["generation"] != stop["last_request_generation"]
                or stop["sequence"] != stop["last_request_sequence"]
                or stop["last_request_issued_ns"] > stop["evaluated_ns"]):
            raise ValueError("contradictory scoped STOP")
        out["stop_certificate"] = stop
    return out


def recovery_diagnostics(body):
    """Bounded diagnostic data only; never a STOP or authority certificate."""
    allowed = {'stage','failed_predicate','expected','observed','recorded_ns',
        'controller_session','bridge_epoch','generation','sequence','deadline_ns',
        'issued_ns','expires_ns','evaluated_ns','last_operation','last_request_generation',
        'last_request_sequence','last_request_issued_ns','last_request_accepted',
        'host_boot_id','active','gait_zero','available','command_pending',
        'admission_quarantined','linear_x','linear_y','angular_z','effective_age_seconds',
        'result_ok','result_reason','stop_request_current','token_current'}
    def safe(value):
        if value is None or type(value) is bool:return value
        if type(value) is int and abs(value)<2**64:return value
        if type(value) is float and math.isfinite(value):return value
        if type(value) is str and _TOKEN.fullmatch(value):return value
        return None
    if not isinstance(body,dict):return None
    out={k:safe(v) for k,v in body.items() if k in allowed}
    for key in ('native','stop','packet'):
        value=body.get(key)
        if isinstance(value,dict):out[key]={k:safe(v) for k,v in value.items() if k in allowed}
    return out


def stationary_recovery_error(status, body, *, robot):
    """Recovery refusal is not a failed bounded movement response."""
    out=dict(ok=False, http_status=status, http_response_received=True,
        response_origin='recovery_refusal', completed_progress_credit=False,
        motion_authority_created=False, retry_permitted=False, evidence_valid=False)
    if (not 400<=status<600 or not isinstance(body,dict) or body.get('ok') is not False
            or not isinstance(body.get('reason'),str) or not _TOKEN.fullmatch(body['reason'])
            or body.get('robot_id',robot)!=robot or body.get('motion_authority_created') not in (None,False)):
        return dict(out,reason='recovery_refusal_payload_invalid')
    out.update(reason=body['reason'],robot_id=robot)
    if body.get('recovery_evidence') is not None:
        out['recovery_evidence']=recovery_diagnostics(body['recovery_evidence'])
    return out  # Neither native acceptance nor zero alone makes this success.


def server_error(status, body=None, endpoint=None):
    result = dict(ok=False, error=f"HTTP {status}", http_status=status,
                  response_origin="server_error", http_response_received=True,
                  transport_attempted=None, delivery_uncertain=True,
                  completed_progress_credit=False, retry_permitted=False,
                  evidence_valid=False)
    try:
        if status < 400:
            raise ValueError("unexpected success status for error outcome")
        fields = _bounded_fields(body)
        if body.get("ok") is not False:
            raise ValueError("error response cannot claim success")
        state = body.get("state")
        if endpoint == "/stop" and state is None:
            stop = fields.get("stop_result")
            if not stop or stop["ok"] or fields.get("physical_stop_verified") is True:
                raise ValueError("invalid failed STOP certificate")
            result.update(fields, state="uncertain", evidence_valid=True)
            return result  # STOP failure never certifies zero or grants motion.
        if state not in ("refused", "interrupted", "uncertain"):
            raise ValueError("missing or invalid command outcome")
        if fields.get("completed_progress_credit") is not False:
            raise ValueError("missing or contradictory progress result")
        attempted = fields.get("transport_attempted")
        if type(attempted) is not bool:
            raise ValueError("missing transport evidence")
        if state == "refused" and (attempted or fields.get("delivery_uncertain") is True
                                   or fields.get("forwarded") is True):
            raise ValueError("contradictory zero-transport refusal")
        if state == "interrupted" and (not attempted
                or fields.get("controller_gait_zero") is not True
                or fields.get("automatic_stop") is not True
                or "stop_reason" not in fields):
            raise ValueError("interruption requires transport and resolved software STOP")
        if fields.get("confirmed_forwarded") is True or fields.get("physical_stop_verified") is True:
            raise ValueError("failed response cannot prove completion or physical stop")
        if state in ("interrupted", "uncertain") and attempted:
            if not all(key in fields for key in ("generation", "start_ns", "deadline_ns",
                                                "controller_session", "bridge_epoch")):
                raise ValueError("missing command identity")
            if fields["generation"] == 0 or not 0 < fields["deadline_ns"] - fields["start_ns"] <= 2_000_000_000:
                raise ValueError("invalid immutable command deadline")
        if "reason" not in fields:
            raise ValueError("missing reason")
        if (fields.get("controller_gait_zero") is True and fields.get("automatic_stop") is False
                or fields.get("stop_result", {}).get("ok") is False and fields.get("controller_gait_zero") is True):
            raise ValueError("contradictory zero evidence")
        if state == "uncertain" and fields.get("delivery_uncertain") is False:
            raise ValueError("uncertain outcome cannot claim certain delivery")
        result.update(fields, state=state, evidence_valid=True,
                      delivery_uncertain=(state == "uncertain" or fields.get("delivery_uncertain", False)))
    except (ValueError, TypeError, RecursionError) as exc:
        result.update(reason="bridge_error_evidence_invalid", state="uncertain",
                      evidence_rejection=str(exc)[:160] if isinstance(exc, ValueError)
                          else type(exc).__name__)
    return result


def transport_error(exc):
    reason = getattr(exc, "reason", exc)
    disconnected = (isinstance(reason, socket.gaierror)
                    or isinstance(reason, OSError) and reason.errno in
                    (errno.ECONNREFUSED, errno.ENETUNREACH, errno.EHOSTUNREACH))
    timeout = isinstance(reason, TimeoutError)
    return dict(ok=False, error=("bridge_connection_failed" if disconnected else
                                "bridge_response_timeout" if timeout else "bridge_delivery_uncertain"),
                response_origin="connection_failure" if disconnected else "transport_uncertain",
                http_status=None, http_response_received=False,
                transport_attempted=False if disconnected else None,
                delivery_uncertain=not disconnected, completed_progress_credit=False,
                retry_permitted=False, evidence_valid=False, state="uncertain")


def completed_response(status, body, expected_payload):
    """A guarded completion is positive only with a coherent bounded certificate."""
    try:
        fields = _bounded_fields(body)
        if (status != 200 or body.get("state") != "completed" or body.get("ok") is not True
                or fields.get("transport_attempted") is not True
                or fields.get("controller_gait_zero") is not True
                or fields.get("completed_progress_credit") is not True
                or fields.get("delivery_uncertain") is True
                or fields.get("physical_stop_verified") is True
                or fields.get("automatic_stop") is False
                or fields.get("forwarded") is False
                or fields.get("confirmed_forwarded") is False
                or fields.get("stop_result", {}).get("ok") is False):
            raise ValueError("contradictory completion")
        if not all(k in fields for k in ("generation", "start_ns", "deadline_ns", "controller_session", "bridge_epoch", "reason", "stop_reason")):
            raise ValueError("missing completion identity")
        if fields["generation"] == 0 or not 0 < fields["deadline_ns"] - fields["start_ns"] <= 2_000_000_000:
            raise ValueError("invalid completion deadline")
        for key in ("linear_x", "linear_y", "angular_z", "duration"):
            if key not in fields or fields[key] != expected_payload.get(key, 0.):
                raise ValueError("completion does not match requested command")
        if (body.get("action") != "motion" or body.get("mode") != "bounded"
                or body.get("returned_immediately") is not False
                or fields.get("automatic_stop") is not True):
            raise ValueError("incomplete bounded completion")
        for key in ("action", "mode"):
            if key in body:
                if type(body[key]) is not str or not _TOKEN.fullmatch(body[key]):
                    raise ValueError("invalid completion label")
                fields[key] = body[key]
        if "returned_immediately" in body:
            if body["returned_immediately"] is not False:
                raise ValueError("completion cannot be immediate")
            fields["returned_immediately"] = False
        # Only fully validated completion establishes known delivery.
        fields.setdefault("delivery_uncertain", False)
        return dict(fields, ok=True, state="completed", http_status=status,
                    response_origin="server_success", http_response_received=True,
                    evidence_valid=True, retry_permitted=False)
    except (ValueError, TypeError, RecursionError):
        result = server_error(status)
        result["error"] = "bridge_completion_evidence_invalid"
        return result


def initial_child_stop_response(status, body, expected):
    """Validate an actual STOP-only receipt, never bounded completion credit."""
    def invalid(reason):
        return dict(ok=False,reason=reason,certificate_kind='initial_child_stop_v1',
            transport_attempted=isinstance(body,dict)and body.get('transport_attempted')is True,
            delivery_uncertain=True,completed_progress_credit=False)
    if (status!=200 or not isinstance(body,dict) or body.get('ok')is not True):
        return invalid((body.get('reason')if isinstance(body,dict)else None)or'initial_stop_http_refusal')
    if (body.get('certificate_kind')!='initial_child_stop_v1' or body.get('scope')!=expected
            or body.get('native_operation')!=3 or type(body.get('native_operation'))is not int
            or body.get('transport_attempted')is not True or body.get('delivery_uncertain')is not False
            or body.get('motion_executed')is not False or body.get('completed_progress_credit')is not False
            or body.get('controller_gait_zero')is not True):
        return invalid('initial_stop_scope_or_kind_mismatch')
    try:
        cert=_controller_fields(body.get('stop_certificate'),stopped=True)
        raw_cert=body['stop_certificate']
        packet=body['stop_packet']
        if (not isinstance(packet,dict) or packet.get('operation')!=3 or type(packet.get('operation'))is not int
                or any(packet.get(k)!=expected[k]for k in('controller_session','bridge_epoch'))
                or not isinstance(body.get('host_boot_id'),str)or not body['host_boot_id']
                or raw_cert.get('host_boot_id')!=body['host_boot_id']
                or type(raw_cert.get('protocol_version'))is not int or raw_cert['protocol_version']!=1
                or packet.get('host_boot_id')!=body['host_boot_id']
                or type(packet.get('generation'))is not int
                or not expected['expected_generation']<packet['generation']<2**64
                or packet.get('sequence')!=1 or type(packet.get('sequence'))is not int
                or type(packet.get('issued_ns'))is not int
                or not expected['expected_last_request_issued_ns']<packet['issued_ns']<2**63
                or packet.get('start_ns')!=0
                or type(packet.get('start_ns'))is not int
                or type(packet.get('deadline_ns'))is not int
                or packet.get('deadline_ns')!=expected['expected_deadline_ns']
                or raw_cert.get('deadline_ns')!=packet['deadline_ns']
                or any(type(packet.get(k))not in(int,float)or packet[k]!=0 for k in('linear_x','linear_y','angular_z'))
                or any(cert[k]!=packet[k]for k in('controller_session','bridge_epoch','generation','sequence'))
                or cert['last_operation']!=3 or cert['last_request_generation']!=packet['generation']
                or cert['last_request_sequence']!=packet['sequence']
                or cert['last_request_issued_ns']!=packet['issued_ns']
                or cert['evaluated_ns']<packet['issued_ns']):
            return invalid('initial_stop_native_ack_identity_invalid')
    except (ValueError,TypeError,KeyError):return invalid('initial_stop_native_certificate_invalid')
    return dict(body,evidence_valid=True,http_status=status)


def stopped_heartbeat_failure(body):
    """A failed action's genuine STOP only; never completion or retry credit."""
    try:
        raw = body.get('transport_result', body)
        if (raw.get('ok') is not False or raw.get('state') not in ('uncertain', 'interrupted')
                or raw.get('evidence_valid') is not True or raw.get('transport_attempted') is not True
                or raw.get('completed_progress_credit') is not False
                or raw.get('reason') not in ('invalid_command_or_deadline', 'controller_ack_timeout')
                or raw.get('controller_gait_zero') is not True or raw.get('stop_reason') != 'scoped_gait_zero'):
            return None
        c = _controller_fields(raw['stop_certificate'], stopped=True)
        start, end, generation = (raw[k] for k in ('start_ns', 'deadline_ns', 'generation'))
        if (type(start) is not int or type(end) is not int or not 0 <= start < end
                or not 0 < end-start <= 2_000_000_000 or type(generation) is not int or generation <= 0
                or c['last_operation'] != 3 or c['last_request_accepted'] is not True
                or c['generation'] != generation or c['last_request_generation'] != generation
                or c['sequence'] != c['last_request_sequence']
                or c['last_request_issued_ns'] < start or c['evaluated_ns'] < c['last_request_issued_ns']
                or any(c[k] != raw[k] for k in ('controller_session', 'bridge_epoch'))):
            return None
        return c
    except (AttributeError, KeyError, TypeError, ValueError):
        return None


def stationary_recovery_response(body, *, robot, evidence_seconds, diagnostics=None):
    """Validate the existing zero-only receipt; diagnostics grant no authority."""
    def require(condition, predicate, expected=None, observed=None):
        if not condition:
            if diagnostics is not None:
                diagnostics.update(failed_predicate=predicate, expected=expected, observed=observed)
            raise ValueError(predicate)
    try:
        require(isinstance(body,dict),'recovery.response_object',True,isinstance(body,dict))
        for key,expected in (('ok',True),('robot_id',robot),('recovered',True),
                ('native_operation',3),('motion_authority_created',False)):
            actual=body.get(key)
            require(actual is expected if type(expected)is bool else actual==expected,
                'recovery.'+key,expected,actual)
        require(type(evidence_seconds)in(int,float) and math.isfinite(evidence_seconds)
            and evidence_seconds>=0,'recovery.receipt_residence', 'finite_nonnegative',evidence_seconds)
        g=body['guarded_controller'];c=body['stop_certificate']
        for name,v in (('guarded_controller',g),('stop_certificate',c)):
            try:_controller_fields(v,stopped=True)
            except (KeyError,TypeError,ValueError):
                require(False,'recovery.'+name+'.native_STOP_fields','valid_scoped_zero',None)
            for key,expected in (('last_operation',3),('last_request_accepted',True)):
                require(v.get(key)==expected,'recovery.'+name+'.'+key,expected,v.get(key))
        age=g['effective_age_seconds']
        require(type(age)in(int,float)and math.isfinite(age)and age>=0
            and age+evidence_seconds<SOURCE_SAMPLE_SECONDS,
            'recovery.source_sample_current',SOURCE_SAMPLE_SECONDS,
            age+evidence_seconds if type(age)in(int,float)else None)
        for key,expected in (('available',True),('command_pending',False),('admission_quarantined',False)):
            require(g.get(key)is expected,'recovery.native.'+key,expected,g.get(key))
        fields=('controller_session','host_boot_id','bridge_epoch','generation','sequence','deadline_ns',
                'last_operation','last_request_generation','last_request_sequence','last_request_issued_ns')
        for key in fields:
            require(g.get(key)==c.get(key),'recovery.STOP_continuity.'+key,c.get(key),g.get(key))
        require(type(g.get('host_boot_id'))is str and bool(_ID.fullmatch(g['host_boot_id'])),
            'recovery.host_boot_id','valid_identity',g.get('host_boot_id'))
        require(type(g.get('deadline_ns'))is int and 0<=g['deadline_ns']<2**63,
            'recovery.native_deadline','uint63',g.get('deadline_ns'))
        for key in ('generation','sequence'):
            require(g[key]>0,'recovery.native.'+key,'positive',g[key])
        require(g['evaluated_ns']>=c['evaluated_ns'],'recovery.source_not_before_STOP',
            c['evaluated_ns'],g['evaluated_ns'])
        for key in ('generation','sequence'):
            require(c[key]==c['last_request_'+key],'recovery.request.'+key,c[key],c['last_request_'+key])
        require(c['last_request_issued_ns']<=c['evaluated_ns'],'recovery.STOP_evaluation',
            c['last_request_issued_ns'],c['evaluated_ns'])
        return True
    except (KeyError,TypeError,ValueError,OverflowError):
        if diagnostics is not None and 'failed_predicate'not in diagnostics:
            diagnostics.update(failed_predicate='recovery.required_field_missing_or_invalid')
        return False


def guided_active_response(status,body,payload):
    """Explicit stream admission receipt; never a bounded-completion certificate."""
    scope=payload.get('guidance')or{}
    def refused(reason):return dict(ok=False,error=reason,reason=reason,http_status=status,
        response_origin='guided_response_unverified',delivery_uncertain=True)
    if status!=200:
        result=refused((body or{}).get('reason',(body or{}).get('error','guided_HTTP_refusal'))if isinstance(body,dict)else'guided_HTTP_refusal')
        if (status==403 and isinstance(body,dict) and body.get('reason')=='guided_runtime_permit_unverified'
                and body.get('native_dispatch_attempted') is False):
            result.update(pre_native_refusal=True,native_dispatch_attempted=False,delivery_uncertain=False,
                permit_reason=('guided_source_not_current' if body.get('permit_reason')=='guided_source_not_current' else None))
        proof=(body.get('refusal_proof')or{})if isinstance(body,dict)else{}
        if (status==409 and isinstance(body,dict) and body.get('ok')is False
                and body.get('reason')=='guided_evidence_expired'
                and body.get('native_dispatch_attempted')is False
                and isinstance(proof,dict) and type(proof.get('version'))is int and proof['version']==1
                and proof.get('stage')=='before_native_publication' and proof.get('scope')==scope
                and all(isinstance(scope.get(k),str)and scope[k]for k in('request_id','episode_id','controller_session','bridge_epoch'))
                and type(scope.get('previous_generation'))is int and scope['previous_generation']>0
                and type(proof.get('deadline_ns'))is int and type(proof.get('evaluated_ns'))is int
                and 0<proof['deadline_ns']<=proof['evaluated_ns']<2**63
                and proof.get('limiting_bound')in('camera','mission','live_motion','ownership','native_command')):
            result.update(pre_native_refusal=True,native_dispatch_attempted=False,delivery_uncertain=False,
                source_reacquisition_required=proof['limiting_bound']=='camera',refusal_proof=proof)
        return result
    if not isinstance(body,dict):return refused('guided_response_invalid')
    ack=body.get('ack')or{};velocity=scope.get('velocity')or{}
    if (body.get('ok')is not True or body.get('state')!='ACTIVE' or body.get('completed')is not False
            or body.get('completed_progress_credit')is not False or body.get('episode_id')!=scope.get('episode_id')
            or type(body.get('remaining_seconds'))not in(int,float)or not 0<body['remaining_seconds']<=.750
            or any(body.get(k)!=scope.get(k)or ack.get(k)!=scope.get(k)for k in('controller_session','bridge_epoch'))
            or type(body.get('generation'))is not int or body['generation']<=scope.get('previous_generation',-1)
            or ack.get('generation')!=body['generation']or ack.get('last_request_generation')!=body['generation']
            or ack.get('last_request_sequence')!=1 or ack.get('last_operation')!=5
            or ack.get('last_request_accepted')is not True or ack.get('active')is not True
            or ack.get('deadline_ns')!=body.get('deadline_ns')
            or not 0<ack.get('deadline_ns',0)-ack.get('last_request_issued_ns',0)<=1_000_000_000
            or any(ack.get(k)!=velocity.get(k)for k in('linear_x','linear_y','angular_z'))):
        return refused('guided_native_acceptance_unverified')
    return dict(body,http_status=status,http_response_received=True,response_origin='guided_active_ACK')


def guided_stop_response(status,body,scope):
    """Episode STOP proof only; never assert bounded-motion completion."""
    import hashlib,json
    def refused(reason):return dict(ok=False,evidence_valid=False,reason=reason)
    if status!=200 or not isinstance(body,dict)or body.get('ok')is not True:return refused('guided_STOP_HTTP_refused')
    try:
        certificate=_controller_fields(body['stop_certificate'],stopped=True)
        packet=body['stop_packet'];episode=scope['episode_id']
        expected=hashlib.sha256(json.dumps([scope['parent_mission_id'],scope['child_mission_id'],episode],sort_keys=True,separators=(',',':')).encode()).hexdigest()
        if (body.get('episode_id')!=episode or body.get('scope_digest')!=expected
                or body.get('native_operation')!='STOP' or body.get('controller_gait_zero')is not True
                or body.get('completed')is not False or body.get('completed_progress_credit')is not False
                or packet.get('operation')!=3 or certificate['last_operation']!=3
                or any(packet.get(k)!=certificate.get(k)for k in ('controller_session','bridge_epoch','generation','sequence'))
                or packet.get('generation')!=certificate['last_request_generation']
                or packet.get('sequence')!=certificate['last_request_sequence']
                or packet.get('issued_ns')!=certificate['last_request_issued_ns']
                or any(packet.get(k)!=0 for k in('linear_x','linear_y','angular_z'))
                or not isinstance(body.get('host_boot_id'),str)or not body['host_boot_id']
                or packet.get('host_boot_id')!=body['host_boot_id']):return refused('guided_STOP_packet_or_scope_mismatch')
    except (KeyError,TypeError,ValueError):return refused('guided_STOP_shape_invalid')
    return dict(body,evidence_valid=True,certificate_kind='guided_episode_stop_v1')
