"""Offline deployment-procedure evidence checker. Never grants motion authority.

No I/O, commands, Runtime imports or automatic fallback. Fixed 500ms applies
only to Runtime software maintenance; application evidence guards use500ms.
Robot-local native command/ACK/STOP deadlines and watchdogs remain unchanged.
The collector must supply authenticated, freshly captured evidence as described
in CORRECTED_PREFLIGHT.md. Historical files cannot become fresh by loading them.
"""
import math
import copy
from stationary_nonmotion import load_retained_stop, continuation

NONMOTION_EVIDENCE_NS = 500_000_000


def evaluate(bundle, expected, *, decision_ns, preconditions, stop_receipt=None,
             service_name="mayday-cognitive-runtime.service", maintenance_kind="runtime_software"):
    result = dict(maintenance_eligible=False, motion_authority_created=False,
                  failed_predicate=None, motion_admission_requires_own_check=True)

    def require(ok, name):
        if not ok:
            raise ValueError(name)

    def integer(v):
        return type(v) is int and v >= 0

    def zero(v):
        return type(v) in (int, float) and math.isfinite(v) and v == 0

    try:
        require(service_name == 'mayday-cognitive-runtime.service' and maintenance_kind == 'runtime_software',
                'maintenance.runtime_software_only')
        require(isinstance(bundle, dict) and isinstance(expected, dict), 'evidence.present')
        for key in ('runtime_idle', 'no_mission_or_queue', 'no_ownership_or_admission',
                    'live_motion_off', 'operator_off_confirmed', 'identity_verified'):
            require(preconditions.get(key) is True, 'maintenance.'+key)
        require(bundle.get('provenance') == 'pinned_robot_ros_and_loopback_bridge', 'evidence.provenance')
        for key in ('robot_id', 'domain_id', 'host_boot_id', 'controller_session', 'bridge_epoch',
                    'controller_pid', 'bridge_pid', 'client_boot_id'):
            require(bundle.get(key) == expected.get(key) and expected.get(key) not in (None, ''),
                    'identity.'+key)
        require((expected['robot_id'], expected['domain_id']) in (('mayday', 42), ('jackie', 43)),
                'identity.robot_domain')
        start, receipt = bundle.get('client_start_ns'), bundle.get('client_receipt_ns')
        remote_start, emit = bundle.get('remote_start_ns'), bundle.get('remote_emit_ns')
        require(all(integer(v) for v in (start, receipt, decision_ns, remote_start, emit)), 'clocks.integer')
        require(start <= receipt <= decision_ns and remote_start <= emit, 'clocks.order')
        # Same-clock durations only. Unknown outbound/inbound/SSH/client delays
        # stay counted. Remote source age and post-receipt residence are added.
        uncredited = (receipt-start) - (emit-remote_start)
        require(uncredited >= 0, 'clocks.remote_interval_exceeds_client_interval')
        tail = uncredited + decision_ns-receipt
        publisher = bundle.get('publisher') or {}
        require(isinstance(publisher, dict), 'native.publisher_record')
        require(publisher.get('node') == 'quadruped_controller_node'
                and publisher.get('type') == 'champ_msgs/msg/GuardedCommandStatus'
                and publisher.get('namespace') == '/'
                and publisher.get('gid') == expected.get('publisher_gid')
                and bool(expected.get('publisher_gid'))
                and bundle.get('qos_compatible') is True, 'native.publisher_identity')
        samples = bundle.get('last_samples')
        require(isinstance(samples, list) and len(samples) == 3, 'native.three_samples_required')
        generations, sequences, evaluated = [], [], []
        bounds = []
        for sample in samples:
            require(isinstance(sample, dict), 'native.sample_record')
            for key in ('host_boot_id', 'controller_session', 'bridge_epoch'):
                require(sample.get(key) == expected[key], 'native.'+key)
            stamp, observed = sample.get('evaluated_ns'), sample.get('observed_monotonic_ns')
            require(integer(stamp) and integer(observed) and 0 < stamp <= observed <= emit,
                    'native.same_host_clock_order')
            require(remote_start <= observed, 'native.from_current_probe')
            bound = emit-stamp+tail
            require(0 <= bound <= NONMOTION_EVIDENCE_NS, 'native.decision_age_within_500ms')
            bounds.append(bound)
            require(sample.get('synchronized') is True and sample.get('active') is False
                    and sample.get('gait_zero') is True, 'native.stationary')
            require(all(zero(sample.get(k)) for k in ('linear_x', 'linear_y', 'angular_z')), 'native.zero')
            require(integer(sample.get('generation')) and integer(sample.get('sequence')), 'native.sequence_type')
            generations.append(sample['generation']); sequences.append(sample['sequence']); evaluated.append(stamp)
        require(evaluated[0] < evaluated[1] < evaluated[2], 'native.advancing_source_times')
        require(len(set(generations)) == len(set(sequences)) == 1, 'native.stable_generation_sequence')
        bridge = bundle.get('bridge') or {}
        require(isinstance(bridge, dict), 'bridge.record')
        require(bridge.get('ok') is True and bridge.get('status') == 'READY'
                and bridge.get('ros_ready') is True
                and bridge.get('controller') == '/quadruped_controller_node', 'bridge.ready')
        state_start = bundle.get('bridge_request_started_ns')
        require(integer(state_start) and remote_start <= state_start <= emit, 'bridge.observation_clock')
        require(emit-state_start+tail <= NONMOTION_EVIDENCE_NS, 'bridge.decision_age_within_500ms')
        native = bridge.get('guarded_controller') or {}
        require(isinstance(native, dict), 'bridge.native_record')
        require(type(native.get('protocol_version')) is int and native['protocol_version'] == 1,
                'bridge.native_protocol_one')
        for key in ('controller_session', 'bridge_epoch'):
            require(native.get(key) == expected[key], 'bridge.'+key)
        require(native.get('generation') == generations[-1] and native.get('sequence') == sequences[-1],
                'bridge.matches_native_generation_sequence')
        stamp = native.get('evaluated_ns')
        require(integer(stamp) and 0 < stamp <= emit and emit-stamp+tail <= NONMOTION_EVIDENCE_NS,
                'bridge.native_decision_age_within_500ms')
        for key, value in (('available', True), ('active', False), ('gait_zero', True),
                           ('command_pending', False), ('admission_quarantined', False)):
            require(native.get(key) is value, 'bridge.'+key)
        motion = bridge.get('motion') or {}
        require(isinstance(motion, dict), 'bridge.motion_record')
        require(motion.get('streaming') is False, 'bridge.no_stream')
        require(all(zero(native.get(k)) and zero(motion.get(k))
                    for k in ('linear_x', 'linear_y', 'angular_z')), 'bridge.zero')
        if expected['robot_id'] == 'jackie':
            require(bridge.get('robot_id') == 'jackie' and bridge.get('motion_admission') == 'DISABLED'
                    and (bridge.get('commissioning_admission') or {}).get('active') is False
                    and (bridge.get('ownership_admission') or {}).get('state') == 'IDLE', 'bridge.jackie_authority_idle')
        record = load_retained_stop(stop_receipt)
        require(record.robot_id == expected['robot_id'], 'maintenance.stop_robot_binding')
        if record.host_boot_id is not None:
            require(record.host_boot_id == expected['host_boot_id'], 'maintenance.stop_boot_binding')
        bridged = copy.deepcopy(bridge)
        ended = bundle.get('bridge_request_ended_ns')
        require(integer(ended) and state_start <= ended <= emit, 'bridge.request_end_clock')
        bridged['controller_status_round_trip_seconds'] = (ended-state_start)/1e9
        continuation(record, bridged, robot_id=expected['robot_id'],
            parent_mission_id=record.parent_mission_id, child_mission_id=record.child_mission_id,
            binding={k: expected[k] for k in ('controller_session','bridge_epoch')},
            interlock=preconditions.get('runtime_interlock'),
            received_monotonic=receipt/1e9, decision_monotonic=decision_ns/1e9)
        certificate = record.certificate
        require(all(sample.get(key) == certificate[key] for sample in samples
                    for key in ('last_operation','last_request_issued_ns')),
                'maintenance.independent_STOP_continuity')
        result.update(maintenance_eligible=True, native_decision_age_bounds_ns=bounds,
                      manager_state_age_bound_ns=emit-state_start+tail)
    except (ValueError, TypeError, KeyError, AttributeError) as exc:
        result['failed_predicate'] = str(exc)
    return result
