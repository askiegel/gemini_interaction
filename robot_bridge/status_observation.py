"""Find Marvin status provenance. HTTP duration is diagnostic, not native age.

Application evidence must be younger than 500ms; do not add HTTP RTT to it.
Robot-local command/ACK expiry and watchdogs remain independently enforced.
Only local receipt/residence clocks are compared. Native evaluated_ns is compared
only with earlier samples from the same controller/session/Bridge identity.
No command, STOP, admission, retry or network operation lives in this module.
"""
import hashlib
import json
import math
import threading
import uuid
from collections import OrderedDict

SOURCE_SAMPLE_SECONDS = .5
SUPERVISED_COOPERATIVE_SEARCH_SOURCE_SECONDS = .5
FIELDS = ('protocol_version', 'available', 'controller_session', 'bridge_epoch',
          'host_boot_id', 'evaluated_ns', 'generation', 'sequence', 'deadline_ns',
          'last_operation', 'last_request_generation', 'last_request_sequence',
          'last_request_issued_ns', 'last_request_accepted', 'effective_age_seconds',
          'active', 'command_pending', 'gait_zero', 'admission_quarantined',
          'linear_x', 'linear_y', 'angular_z')

def number(value):
    return type(value) in (int, float) and math.isfinite(value)

def fingerprint(status):
    native = status.get('guarded_controller') or {}
    selected = dict(native={k:native.get(k) for k in FIELDS},
                    motion=status.get('motion'), robot_id=status.get('robot_id'),
                    service=status.get('service'), controller=status.get('controller'))
    return hashlib.sha256(json.dumps(selected,sort_keys=True,allow_nan=False).encode()).hexdigest()

class StatusObservations:
    def __init__(self, *, native_baseline=None):
        self.lock = threading.Lock()
        self.sources = OrderedDict()  # Four identities; no unbounded mission history.
        # A transaction may fence its first observation against its genuine
        # STOP certificate. This is a progression floor, never fresh evidence.
        self.native_baseline = None
        if native_baseline is not None:
            keys = ('controller_session','bridge_epoch','evaluated_ns','generation','sequence')
            if (not isinstance(native_baseline,dict)
                    or any(type(native_baseline.get(k))is not str or not native_baseline[k] for k in keys[:2])
                    or any(type(native_baseline.get(k))is not int or not 0<=native_baseline[k]<2**64 for k in keys[2:])):
                raise ValueError('native_observation_baseline_invalid')
            self.native_baseline = tuple(native_baseline[k] for k in keys)

    def record(self, status, *, started, received, timeout):
        if not isinstance(status, dict): return status
        result = dict(status)
        native = result.get('guarded_controller') or {}
        evidence = dict(version=1, request_id=uuid.uuid4().hex,
                        request_started_monotonic=started, received_monotonic=received,
                        request_duration_seconds=received-started, request_timeout_seconds=timeout,
                        advanced=False, failed_predicate=None)
        result['_find_marvin_status_observation'] = evidence  # Overwrite any remote claim.
        def fail(reason):
            evidence['failed_predicate'] = reason
            return result
        if not all(number(x) for x in (started,received,timeout)) or not 0<=started<=received or timeout<=0:
            return fail('request_clock_or_timeout_invalid')
        if received-started>timeout:return fail('request_deadline_exceeded')
        if result.get('ok') is not True or not isinstance(native,dict):return fail('response_invalid')
        # Both Bridges return this exact bare snapshot when their read-only
        # native observation is unavailable. It is not a protocol-version ACK.
        # Keep it rejected; existing STOP-gated recovery must obtain real proof.
        if (set(native)=={'available'} and native['available'] is False
                and result.get('status')=='MOTION_INHIBITED' and result.get('ros_ready') is True
                and result.get('service')=='mini_pupper_robot_bridge'
                and result.get('robot')=='mini_pupper_2'
                and result.get('controller')=='/quadruped_controller_node'
                and result.get('robot_id') in (None,'mayday','jackie')):
            return fail('native_unavailable')
        if type(native.get('protocol_version'))is not int or native['protocol_version']!=1:
            return fail('native_protocol_invalid')
        if native.get('available')is not True:return fail('native_unavailable')
        key=tuple(native.get(k) for k in ('controller_session','bridge_epoch','host_boot_id'))
        if any(type(x)is not str or not x for x in key[:2]):return fail('identity_missing')
        if key[2] is not None and (type(key[2])is not str or not key[2]):return fail('boot_identity_invalid')
        if any(type(native.get(k))is not int or not 0<=native[k]<2**64 for k in ('evaluated_ns','generation','sequence')):
            return fail('native_progress_fields_invalid')
        age=native.get('effective_age_seconds')
        if not number(age) or not 0<=age<SOURCE_SAMPLE_SECONDS:return fail('source_sample_expired')
        try:evidence['snapshot_sha256']=fingerprint(result)
        except (TypeError,ValueError):return fail('snapshot_invalid')
        with self.lock:
            previous=self.sources.get(key)
            if previous is None and self.native_baseline is not None:
                if key[:2] != self.native_baseline[:2]:return fail('native_baseline_identity_mismatch')
                previous=self.native_baseline[2:]
            current=(native['evaluated_ns'],native['generation'],native['sequence'])
            if previous is not None:
                if current[0]<=previous[0]:
                    evidence['previous_native_progress'] = dict(zip(('evaluated_ns','generation','sequence'),previous))
                    return fail('native_not_advancing')
                if current[1]<previous[1] or current[1]==previous[1] and current[2]<previous[2]:
                    return fail('native_command_identity_regressed')
            self.sources[key]=current;self.sources.move_to_end(key)
            while len(self.sources)>4:self.sources.popitem(last=False)
        evidence['advanced']=True
        return result

def validate(status, *, now, max_age_seconds=SOURCE_SAMPLE_SECONDS):
    """Validate original advancing evidence at decision, strictly under500ms.

    Preparation, stationary checks, alignment and search use the same policy.
    Record() also requires a genuinely advancing sample under500ms at receipt;
    Bridge-local native admission/watchdog requirements are unchanged.
    No response receives a new timestamp or authority from this parameter.
    """
    if (not number(max_age_seconds) or max_age_seconds not in
            (SOURCE_SAMPLE_SECONDS,SUPERVISED_COOPERATIVE_SEARCH_SOURCE_SECONDS)):
        return False,'freshness_policy_invalid'
    if not isinstance(status,dict):return False,'response_invalid'
    e=status.get('_find_marvin_status_observation') or {}
    if type(e.get('version'))is not int or e['version']!=1 or e.get('advanced')is not True:
        return False,e.get('failed_predicate') or 'observation_missing'
    start,received,timeout=(e.get(k)for k in ('request_started_monotonic','received_monotonic','request_timeout_seconds'))
    if not all(number(x)for x in (start,received,timeout,now)) or not 0<=start<=received<=now or timeout<=0:
        return False,'observation_clock_invalid'
    if received-start>timeout:return False,'request_deadline_exceeded'
    try:
        if fingerprint(status)!=e.get('snapshot_sha256'):return False,'snapshot_changed'
    except (TypeError,ValueError):return False,'snapshot_invalid'
    age=(status.get('guarded_controller')or{}).get('effective_age_seconds')
    if not number(age) or not 0<=age+now-received<max_age_seconds:
        return False,'source_sample_expired'
    return True,None
