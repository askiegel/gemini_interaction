"""Post-STOP non-motion evidence only. No command, admission or STOP interface.

New supervised STOP records use current advancing native observations, without
adding HTTP duration to native source age. Legacy schema-1 records retain their
original verification contract. Continuing non-motion permits keep the existing
500ms non-motion budget and require a strictly verified operation-3 receipt.
Schema2 continues the original STOP's advancing-source/finite-GET contract;
legacy schema1 preserves its original transport-inclusive bound.
"""
import json
import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

from robot_bridge.http_response import _controller_fields, completed_response, initial_child_stop_response
from robot_bridge.status_observation import SOURCE_SAMPLE_SECONDS

NONMOTION_EVIDENCE_SECONDS = .5
_STRICT_STOP_SECONDS = SOURCE_SAMPLE_SECONDS  # Evidence age, not a native STOP deadline.
_SEAL = object()
_REQUEST_FIELDS = ('controller_session', 'bridge_epoch', 'generation', 'sequence', 'last_operation',
                   'last_request_generation', 'last_request_sequence', 'last_request_issued_ns')


@lru_cache(maxsize=1)
def local_boot_id():
    value = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    if not value:
        raise ValueError('nonmotion.local_boot_identity_missing')
    return value


def _require(value, predicate):
    if not value:
        raise ValueError(predicate)


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _interlock_clear(state):
    return (isinstance(state, dict)
            and all(state.get(k) is False for k in ('active_forward', 'pending_forward', 'stop_pending'))
            and state.get('last_stop_error') is None)


@dataclass(frozen=True)
class VerifiedStop:
    robot_id: str
    parent_mission_id: str
    child_mission_id: str
    certificate_json: str
    host_boot_id: object
    _seal: object
    boot_binding_basis: str = "resident_manager"
    verification_schema: int = 1

    @property
    def certificate(self):
        return json.loads(self.certificate_json)


def _stationary_fields(bridge, certificate, interlock):
    _require(isinstance(bridge, dict) and bridge.get('ok') is True
             and bridge.get('status') == 'READY' and bridge.get('ros_ready') is True,
             'nonmotion.bridge_ready')
    _require(bridge.get('controller') == '/quadruped_controller_node', 'nonmotion.controller_name')
    native = bridge.get('guarded_controller') or {}
    motion = bridge.get('motion') or {}
    _require(isinstance(native, dict) and isinstance(motion, dict), 'nonmotion.status_shape')
    _require(native.get('available') is True and type(native.get('protocol_version')) is int
             and native['protocol_version'] == 1, 'nonmotion.native_available_protocol')
    _controller_fields(native, stopped=True)  # Genuine current acknowledged native status.
    for key, value in (('active', False), ('gait_zero', True), ('command_pending', False),
                       ('admission_quarantined', False)):
        _require(native.get(key) is value, 'nonmotion.native.'+key)
    _require(motion.get('streaming') is False, 'nonmotion.no_stream')
    _require(all(_number(motion.get(k)) and motion[k] == 0 for k in ('linear_x', 'linear_y', 'angular_z')),
             'nonmotion.bridge_zero')
    _require(_interlock_clear(interlock), 'nonmotion.interlock_clear')
    _require(native['evaluated_ns'] >= certificate['evaluated_ns'], 'nonmotion.source_not_before_stop')
    for key in _REQUEST_FIELDS:
        _require(native.get(key) == certificate[key], 'nonmotion.stop_continuity.'+key)
    age, rtt = native.get('effective_age_seconds'), bridge.get('controller_status_round_trip_seconds')
    _require(_number(age) and 0 <= age < SOURCE_SAMPLE_SECONDS, 'nonmotion.bridge_source_under_500ms')
    _require(_number(rtt) and rtt >= 0, 'nonmotion.request_rtt')
    return native, age+rtt


def _boot_binding(bridge, certificate, boot, robot, *, receipt_bound=False):
    """Mayday has no resident-admission manager; its genuine native receipt is
    bound to a current session/epoch and exact STOP request by _stationary_fields.
    A reported boot identity must always agree; absence is supported only by
    Mayday's explicitly validated initial or guided operation-3 receipt contract.
    """
    manager=bridge.get('ownership_admission')
    native=bridge.get('guarded_controller')or{}
    if manager is not None:
        _require(isinstance(manager,dict)and manager.get('boot_id')==boot,
                 'nonmotion.manager_boot_binding')
    if 'host_boot_id'in native:
        _require(native['host_boot_id']==boot,'nonmotion.native_boot_binding')
    if manager is not None or 'host_boot_id'in native:return 'reported_current_boot'
    _require(robot=='mayday'and receipt_bound,'nonmotion.original_boot_binding')
    _require(all(native.get(k)==certificate[k]for k in _REQUEST_FIELDS),
             'nonmotion.receipt_session_continuity')
    return 'validated_native_STOP_receipt_current_session'


def _record(proof, verification):
    """Replay trusted retained receipt evidence; never trust a lone success flag."""
    _require(isinstance(proof, dict) and proof.get('ok') is True
             and proof.get('native_operation') == 'STOP', 'nonmotion.verified_stop_required')
    robot, parent, child = (proof.get(k) for k in ('robot_id', 'parent_mission_id', 'child_mission_id'))
    _require(robot in ('mayday', 'jackie') and all(type(x) is str and x for x in (parent, child)),
             'nonmotion.stop_scope')
    raw = proof.get('stop_result') or {}
    if proof.get('certificate_kind') == 'initial_child_stop_v1':
        scope = raw.get('scope') or {}
        _require(all(scope.get(k) == v for k, v in (
            ('robot_id', robot), ('parent_mission_id', parent), ('child_mission_id', child))), 'nonmotion.initial_scope')
        checked = initial_child_stop_response(200, raw, scope)
    elif proof.get('certificate_kind')=='guided_episode_stop_v1':
        from robot_bridge.http_response import guided_stop_response
        _require(proof.get('action')=='guided_episode_scoped_STOP','nonmotion.guided_stop_kind')
        checked=guided_stop_response(200,raw,dict(episode_id=proof.get('episode_id'),
            parent_mission_id=parent,child_mission_id=child))
    elif proof.get('certificate_kind') == 'stationary_recovery_stop_v1':
        from robot_bridge.http_response import stationary_recovery_response
        _require(proof.get('action') == 'verified_stationary_recovery_stop', 'nonmotion.recovery_stop_kind')
        checked = dict(ok=stationary_recovery_response(raw, robot=robot, evidence_seconds=0.), evidence_valid=True)
    else:
        _require(proof.get('action') == 'verified_bounded_completion_stop', 'nonmotion.stop_kind')
        checked = completed_response(200, raw, {k: raw.get(k) for k in ('linear_x', 'linear_y', 'angular_z', 'duration')})
    _require(checked.get('ok') is True and checked.get('evidence_valid') is True, 'nonmotion.native_stop_receipt')
    certificate = _controller_fields(proof.get('stop_certificate'), stopped=True)
    _require(certificate == _controller_fields(raw.get('stop_certificate'), stopped=True), 'nonmotion.receipt_matches_certificate')
    _require(certificate['last_operation'] == 3
             and certificate['generation'] == certificate['last_request_generation']
             and certificate['sequence'] == certificate['last_request_sequence'], 'nonmotion.operation3_ack')
    _require(isinstance(verification, dict) and type(verification.get('schema')) is int and verification['schema'] in (1,2)
             and type(verification.get('verifier_host_boot_id')) is str and bool(verification['verifier_host_boot_id']), 'nonmotion.strict_verification_record')
    received, checked_at = verification.get('received_monotonic'), verification.get('checked_monotonic')
    _require(_number(received) and _number(checked_at) and 0 <= received <= checked_at, 'nonmotion.verification_clock')
    _, bound = _stationary_fields(proof.get('bridge_after_stop'), certificate, verification.get('interlock'))
    if verification['schema']==2:
        from robot_bridge.status_observation import validate
        valid,predicate=validate(proof.get('bridge_after_stop'),now=checked_at)
        _require(valid,'nonmotion.original_STOP_observation.'+str(predicate))
    else:
        _require(bound+checked_at-received < _STRICT_STOP_SECONDS, 'nonmotion.original_STOP_under_500ms')
    boot = raw.get('host_boot_id')
    basis='no_boot_in_bounded_receipt'
    if boot is not None:
        _require(type(boot) is str and boot, 'nonmotion.stop_boot_id')
        basis=_boot_binding(proof['bridge_after_stop'],certificate,boot,robot,
            receipt_bound=proof.get('certificate_kind')in('initial_child_stop_v1','guided_episode_stop_v1'))
    return VerifiedStop(robot, parent, child, json.dumps(certificate, sort_keys=True), boot, _SEAL,basis,verification['schema'])


def retain_verified_stop(proof, *, interlock, received_monotonic, checked_monotonic):
    """Called ONLY after the existing completion's strict checks have succeeded.

    Additive provenance can be retained with the existing result. A retention
    failure blocks future non-motion permits, never changes STOP's own outcome.
    """
    verification = dict(schema=2, verifier_host_boot_id=local_boot_id(),
                        interlock={k: interlock.get(k) for k in ('active_forward','pending_forward','stop_pending','last_stop_error')}, received_monotonic=received_monotonic,
                        checked_monotonic=checked_monotonic)
    record = _record(proof, verification)
    proof['nonmotion_verification'] = verification
    return record


def load_retained_stop(proof):
    """Maintenance input must be a trusted captured Runtime result, not user JSON."""
    return _record(proof, proof.get('nonmotion_verification'))


def continuation(record, bridge, *, robot_id, parent_mission_id, child_mission_id,
                 binding, interlock, received_monotonic, decision_monotonic, supervised_audio=False):
    _require(type(record) is VerifiedStop and record._seal is _SEAL, 'nonmotion.stop_record_missing')
    _require((record.robot_id, record.parent_mission_id, record.child_mission_id)
             == (robot_id, parent_mission_id, child_mission_id), 'nonmotion.stop_child_scope')
    certificate = record.certificate
    _require(isinstance(binding, dict) and all(binding.get(k) == certificate[k]
             for k in ('controller_session', 'bridge_epoch')), 'nonmotion.stop_owner_binding')
    _require(_number(received_monotonic) and _number(decision_monotonic)
             and 0 <= received_monotonic <= decision_monotonic, 'nonmotion.decision_clock')
    native, bound = _stationary_fields(bridge, certificate, interlock)
    if record.host_boot_id is not None:
        _boot_binding(bridge,certificate,record.host_boot_id,robot_id,
            receipt_bound=record.boot_binding_basis=='validated_native_STOP_receipt_current_session')
    if supervised_audio is True and record.verification_schema == 2:
        # Use the SAME real GET provenance as the original supervised STOP.
        # Native age is measured at the Bridge snapshot; RTT is diagnostic.
        # Validate source advancement/request bounds at actual receipt, then
        # count ALL local residence to this non-motion decision. No retimestamp.
        from robot_bridge.status_observation import validate
        observed = bridge.get('_find_marvin_status_observation') or {}
        receipt = observed.get('received_monotonic')
        valid, predicate = validate(bridge, now=received_monotonic)
        _require(valid, 'nonmotion.continuing_observation.' + str(predicate))
        _require(_number(receipt) and receipt <= received_monotonic,
                 'nonmotion.continuing_observation.receipt')
        bound = native['effective_age_seconds'] + received_monotonic - receipt
    bound += decision_monotonic-received_monotonic
    _require(bound <= NONMOTION_EVIDENCE_SECONDS, 'nonmotion.evidence_over_500ms')
    return dict(age_bound_seconds=bound, valid_until_monotonic=decision_monotonic
                + NONMOTION_EVIDENCE_SECONDS-bound,
                motion_authority_created=False)
