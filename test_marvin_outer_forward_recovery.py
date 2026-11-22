"""Exact retained stale decision, fake geometry/clients and rebased host clock.

Raw scan points were not retained. Clear synthetic geometry models the recorded
clear association; native identities/age and completed steering decisions are
retained. No simulated frame or scan is claimed live or physically predictive.
"""
import copy
import json
import socket
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import runtime as runtime_module
from test_find_marvin_closed_loop import Worker, make_runtime, motions
from test_marvin_continuous_lidar_recovery import stationary_status

RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/marvin_778586ef_outer_probe.json').read_text())
REFUSAL = RETAINED['refusal']
ENTRY = 'outer_forward_currentness'


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):
        raise AssertionError('Offline tests forbid network/services')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def episode(tmp_path, monkeypatch, *, full=False, fault=None):
    prefix = RETAINED['completed_prefix'] if full else RETAINED['completed_prefix'][:1]
    monkeypatch.setattr(Worker, 'session', REFUSAL['observed_producer_session'])
    b = make_runtime(tmp_path, monkeypatch,
        [(x['horizontal_error'], .8) for x in prefix] + [(-91.5, .8)] + [(0, .8)] * 60,
        calibrated_arrival=fault != 'boundary')
    rt, behavior, robot, events, clock = b
    state = dict(injected=False, waiting=False, waits=[], prefix=len(prefix), frozen=[],
        reads=[], fresh_frames=[], dispatches=[])
    # Synthetic arrival oracle only after one new guarded forward, never from
    # staleness, visibility or a LiDAR boundary. Conditional boundary mode uses
    # the unmodified real Runtime completion policy instead.
    specs = behavior.specs
    behavior.specs = ((0, .5) if len(motions(events)) > len(prefix) else s for s in specs)
    status = robot.status
    robot.status = lambda: dict(status(), motion=dict(status()['motion'], linear_y=0.),
        guarded_controller=stationary_status())
    rt.forward_interlock = SimpleNamespace(status=lambda: dict(active_forward=False,
        pending_forward=False, stop_pending=False, last_stop_error=None))
    if fault == 'consecutive_budget': rt.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES = 1
    if fault == 'episode_budget': rt.MAX_MARVIN_REACQUISITION_EPISODES = 0

    scan = rt.world_model.get_lidar_obstacles
    def lidar(**kwargs):
        value = scan(**kwargs);seq = value['acquisition_sequence']
        post = state['injected']
        value['acquisition_sequence'] = REFUSAL['acquisition_sequence'] + seq if post else seq
        native_seq = REFUSAL['native_acquisition_sequence'] + seq if post else REFUSAL['native_acquisition_sequence'] - 10000 + seq
        value['bridge_scan_identity'] = dict(producer_session=REFUSAL['native_producer_session'],
            acquisition_sequence=native_seq, source_stamp_ns=REFUSAL['source_timestamp_ns']
            + (native_seq - REFUSAL['native_acquisition_sequence']) * 100_000_000)
        if state['waiting']:
            assert len(motions(events)) == len(prefix)
            if fault == 'cached_worker': value['acquisition_sequence'] = REFUSAL['acquisition_sequence']
            if fault == 'cached_native': value['bridge_scan_identity'] = copy.deepcopy(state['failed']['bridge_scan_identity'])
            if fault == 'native_session': value['bridge_scan_identity']['producer_session'] = 'changed'
            if fault == 'expired': value.update(valid=False, available=False, reason='stale', effective_age_seconds=.301)
            state['reads'].append(copy.deepcopy(value))
        if post and fault == 'boundary':
            value['local_motion_geometry']['points'].extend(
                dict(x_m=.49, y_m=y) for y in (-.004, -.002, 0., .002, .004))
        return value
    rt.world_model.get_lidar_obstacles = lidar

    clearance = rt._marvin_v2_motion_clearance
    def inner(tracker, lidar=None, **kwargs):
        result = clearance(tracker, lidar, **kwargs)
        if (kwargs.get('refusal_evidence') is not None and not state['injected']
                and len(motions(events)) == len(prefix) and result.get('ok') is True):
            assert result['association_forward_probe']['permitted']
            state['injected'] = True
            assert lidar['acquisition_sequence'] < REFUSAL['acquisition_sequence']
            # Shift both original host timestamps by one constant onto the
            # fake clock. Original age, native identity and source stamp stay.
            receipt = time.monotonic()
            lidar.update(producer_session=REFUSAL['observed_producer_session'],
                acquisition_sequence=REFUSAL['acquisition_sequence'],
                age_at_receipt_seconds=REFUSAL['age_at_receipt_seconds'],
                effective_age_seconds=REFUSAL['age_at_receipt_seconds'],
                received_monotonic_seconds=receipt,
                source=dict(stamp_seconds=REFUSAL['source_timestamp_seconds'], received_at=REFUSAL['received_at']),
                bridge_scan_identity=dict(producer_session=REFUSAL['native_producer_session'],
                    acquisition_sequence=REFUSAL['native_acquisition_sequence'], source_stamp_ns=REFUSAL['source_timestamp_ns']))
            clock[0] += round((REFUSAL['effective_age_seconds'] - REFUSAL['age_at_receipt_seconds']) * 1e9)
            state['failed'] = copy.deepcopy(lidar)
            if fault == 'missing_native_floor': lidar.pop('bridge_scan_identity')
            if fault == 'unavailable': lidar.update(available=False, valid=False, reason='sensor_unavailable')
        return result
    rt._marvin_v2_motion_clearance = inner

    evaluate = runtime_module.evaluate_local_motion_safety
    def outer(scan, **kwargs):
        result = evaluate(scan, **kwargs)
        evidence = kwargs.get('decision_evidence')
        if state['injected'] and evidence is not None and result.get('reason') == 'stale':
            if fault == 'label_only': evidence['effective_age_seconds'] = .2
            if fault == 'invalid_age': evidence['effective_age_seconds'] = float('nan')
            state.setdefault('original_decision', copy.deepcopy(evidence))
        return result
    monkeypatch.setattr(runtime_module, 'evaluate_local_motion_safety', outer)

    observe = behavior.observe_find_marvin_v2
    def camera():
        value = observe();preview = value['preview_result'];tracker = preview.get('opencv_tracker') or {}
        count = len(motions(events))
        if count < len(prefix):
            tracker['bbox'] = copy.deepcopy(prefix[count]['bbox'])
            preview['bbox'] = tracker['bbox']
            behavior._marvin_v2_tracker_episode['tracker_bbox'] = tracker['bbox']
        if state['waits']:
            if fault == 'identity': preview['identity_confirmed'] = False
            if fault == 'tracker': tracker['matched'] = False
            if fault == 'obstacle': behavior.unsafe_forward = True
            state['fresh_frames'].append(copy.deepcopy(preview))
        return value
    behavior.observe_find_marvin_v2 = camera
    def reacquire(**kwargs):
        behavior._clear_marvin_v2_tracker_episode()
        return camera()
    behavior.reacquire_find_marvin_v2 = reacquire

    recover = rt._recover_marvin_stationary_lidar
    def recovery(**kwargs):
        state['waiting'] = True
        state['recovery_snapshot'] = copy.deepcopy(kwargs['snapshot'])
        if fault == 'owner': rt._marvin_motion_owner_is_current = lambda: False
        if fault == 'cancel': rt._control_generation += 1
        if fault == 'stop_uncertain': state['stop_uncertain'] = True
        try:
            result = recover(**kwargs);state['waits'].append(copy.deepcopy(result));return result
        finally: state['waiting'] = False
    rt._recover_marvin_stationary_lidar = recovery
    forward = rt._execute_single_marvin_approach
    def dispatch(**kwargs):
        if state['waits']:
            if fault == 'final_jit': behavior.unsafe_forward = True
            state['dispatches'].append(dict(stamp=kwargs['source_frame_stamp_ns']))
        return forward(**kwargs)
    rt._execute_single_marvin_approach = dispatch
    stop = robot.stop
    def stopped():
        snapshot = rt.marvin_progress_diagnostics.snapshot() or {}
        if snapshot.get('clearance_refusals'):
            state['frozen'].append(copy.deepcopy(snapshot['clearance_refusals'][-1]))
        if state.get('stop_uncertain'): return dict(ok=False, delivery_uncertain=True)
        return stop()
    robot.stop = stopped
    execute = rt._execute_normal_marvin_find_mission
    def mission(*args, **kwargs):
        state['result'] = execute(*args, **kwargs);return state['result']
    rt._execute_normal_marvin_find_mission = mission
    def run():
        rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_open_space_confirmed=True))
        returned = rt.run_once()
        return returned if returned is not None else state['result']
    return b, state, run


def assert_original_certificate(result, state):
    row, = result['progress_diagnostics']['clearance_refusals']
    original = state['original_decision']
    for key, value in original.items(): assert row[key] == value
    for key in ['acquisition_sequence', 'source_timestamp_ns', 'native_producer_session',
                'native_acquisition_sequence', 'source_timestamp_seconds', 'age_at_receipt_seconds']:
        assert row[key] == REFUSAL[key]
    assert row['effective_age_seconds'] == pytest.approx(REFUSAL['effective_age_seconds'], abs=1e-12)
    assert row['evaluated_monotonic_seconds'] - REFUSAL['evaluated_monotonic_seconds'] == pytest.approx(
        row['received_monotonic_seconds'] - REFUSAL['received_monotonic_seconds'], abs=1e-9)
    assert row['gate'] == REFUSAL['gate'] and row['reason'] == 'stale'
    assert row['completed_movement_count'] == state['prefix']
    assert row['movement_transport_attempted'] is False
    assert state['frozen'] and row == state['frozen'][0]
    return row


def test_retained_eighty_eight_movements_survive_and_new_action_is_reauthorized(tmp_path, monkeypatch):
    b, state, run = episode(tmp_path, monkeypatch, full=True)
    result = run()
    assert result['state'] == 'ARRIVED', result['reason']  # Synthetic arrival oracle.
    assert result['actions_executed'] == 89 and result['completed_forward_actions'] == 76
    assert len([m for m in motions(b[3]) if m[0] == 'turn']) == 13
    row = assert_original_certificate(result, state)
    assert row['bounded_recovery_entered'] is True
    recovery, = result['stationary_lidar_recovery_history']
    assert recovery['entry_point'] == ENTRY and recovery['stop_ok'] and recovery['bridge_zero']
    assert state['recovery_snapshot']['effective_age_seconds'] == row['effective_age_seconds']
    assert state['recovery_snapshot']['received_monotonic_seconds'] == row['received_monotonic_seconds']
    assert recovery['new_sequence'] > REFUSAL['acquisition_sequence']
    assert recovery['new_native_identity']['acquisition_sequence'] > REFUSAL['native_acquisition_sequence']
    assert recovery['new_native_identity']['source_stamp_ns'] > REFUSAL['source_timestamp_ns']
    assert state['fresh_frames'][0]['identity_source'] == 'gemini_marvin_candidate_selection'
    assert state['dispatches'][0]['stamp'] >= recovery['new_camera_source_stamp_ns'] > recovery['retired_source_stamp_ns']
    assert len(b[0].mission_manager.get_history()) == 1


@pytest.mark.parametrize('fault', ['cached_native', 'cached_worker', 'expired', 'native_session',
    'owner', 'cancel', 'stop_uncertain', 'identity', 'tracker', 'obstacle', 'final_jit',
    'consecutive_budget', 'episode_budget'])
def test_failure_never_replays_stale_authority_or_loses_completed_credit(tmp_path, monkeypatch, fault):
    b, state, run = episode(tmp_path, monkeypatch, full=fault == 'cached_native', fault=fault)
    result = run()
    assert result['state'] != 'ARRIVED' and not result.get('safe_approach_complete')
    assert result['actions_executed'] == len(motions(b[3])) == state['prefix']
    assert result['completed_forward_actions'] == sum(row['state'] == 'ADVANCING'
        for row in RETAINED['completed_prefix'][:state['prefix']])
    row = assert_original_certificate(result, state)
    assert result['reason'] != 'find_marvin_action_delivery_uncertain'
    if fault in ['cached_native', 'cached_worker', 'expired']:
        assert result['reason'] == 'find_marvin_new_lidar_evidence_timeout'
        assert state['waits'][0]['wait_elapsed_seconds'] <= .60000001
    if fault in ['consecutive_budget', 'episode_budget']:
        assert result['reason'] == 'find_marvin_lidar_recovery_exhausted'
        assert not state['waits'] and row['bounded_recovery_entered'] is False


def test_new_stopped_boundary_can_complete_without_another_forward(tmp_path, monkeypatch):
    b, state, run = episode(tmp_path, monkeypatch, full=True, fault='boundary')
    result = run()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    assert not result['arrived_at_marvin'] and result['actions_executed'] == state['prefix']
    assert result['completed_forward_actions'] == 75
    assert len(motions(b[3])) == state['prefix'] and not state['dispatches']
    assert result['safe_approach_evidence']['fresh_identity_verified']
    assert result['completion_conditional_on'] == 'operator_confirmed_open_space'
    assert_original_certificate(result, state)


@pytest.mark.parametrize('fault', ['missing_native_floor', 'unavailable', 'label_only', 'invalid_age'])
def test_only_certified_recoverable_stale_evidence_enters_recovery(tmp_path, monkeypatch, fault):
    b, state, run = episode(tmp_path, monkeypatch, fault=fault)
    result = run()
    assert result['state'] == 'BLOCKED' and not result['safe_approach_complete']
    assert result['actions_executed'] == len(motions(b[3])) == state['prefix']
    assert not state['waits'] and not result['stationary_lidar_recovery_history']
    assert result['progress_diagnostics']['clearance_refusals'][0]['bounded_recovery_entered'] is False
