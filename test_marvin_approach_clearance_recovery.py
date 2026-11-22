"""Retained stale certificate; explicit synthetic scan/age and fake transport only."""
import ast
import copy
import json
import socket
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import runtime as runtime_module
from test_find_marvin_closed_loop import make_runtime, motions
from test_marvin_continuous_lidar_recovery import stationary_status

RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/marvin_a9b9c3d8_approach_refusal.json').read_text())


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*a, **k):
        raise AssertionError('Offline only: no network or services')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def episode(tmp_path, monkeypatch, *, fault=None, baseline_source=None):
    monkeypatch.setattr('test_find_marvin_closed_loop.Worker.session', RETAINED['worker_session'])
    b = make_runtime(tmp_path, monkeypatch,
        [(RETAINED['horizontal_error'], .8)] + [(0, .8)] * 60,
        calibrated_arrival=fault != 'boundary')
    rt, behavior, robot, events, clock = b
    behavior.specs = ((0, .5) if motions(events) else spec for spec in behavior.specs)
    status = robot.status
    robot.status = lambda: dict(status(), motion=dict(status()['motion'], linear_y=0.),
        guarded_controller=stationary_status())
    rt.forward_interlock = SimpleNamespace(status=lambda: dict(active_forward=False,
        pending_forward=False, stop_pending=False, last_stop_error=None))
    state = dict(inside=False, injected=False, waiting=False, seq=0, refusals=[],
        recoveries=[], decisions=[], frozen=[], dispatches=[])
    if fault == 'exhausted': rt.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES = 1
    reader = rt.world_model.get_lidar_obstacles
    def scan(**kwargs):
        value = reader(**kwargs)
        if state['inside'] and not state['injected']:
            state['seq'] = RETAINED['worker_sequence'] - 1
            value.update(received_monotonic_seconds=time.monotonic(),
                age_at_receipt_seconds=.299, effective_age_seconds=.299)
        state['seq'] += 1
        value['acquisition_sequence'] = state['seq']
        value['bridge_scan_identity'] = dict(producer_session='synthetic-native-session',
            acquisition_sequence=100000 + state['seq'], source_stamp_ns=2000000000000 + state['seq'] * 100000000)
        if state['waiting']:
            assert not motions(events)
            if fault == 'cached_native': value['bridge_scan_identity'] = copy.deepcopy(state['failed']['bridge_scan_identity'])
            if fault == 'cached_worker': value['acquisition_sequence'] = RETAINED['worker_sequence']
            if fault == 'expired': value.update(available=False, valid=False, reason='stale', effective_age_seconds=.301)
        if state['injected'] and fault == 'boundary':
            value['local_motion_geometry']['points'].extend(
                dict(x_m=.49, y_m=y) for y in (-.004, -.002, 0., .002, .004))
        return value
    rt.world_model.get_lidar_obstacles = scan
    evaluate = runtime_module.evaluate_local_motion_safety
    def safety(value, **kwargs):
        if state['inside'] and not state['injected']:
            state['injected'] = True
            # Actual validator crosses its deadline at the inner clearance read.
            # These timings are synthetic: no exact historical age was retained.
            clock[0] += 2_000_000
            state['failed'] = copy.deepcopy(value)
        result = evaluate(value, **kwargs)
        if state['inside'] and result.get('reason') == 'stale':
            state['decisions'].append(copy.deepcopy(kwargs.get('decision_evidence')))
        return result
    monkeypatch.setattr(runtime_module, 'evaluate_local_motion_safety', safety)
    action = rt._execute_single_marvin_approach
    if baseline_source:
        tree = ast.parse(Path(baseline_source).read_text())
        node = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)
            and n.name == '_execute_single_marvin_approach')
        ns = dict(vars(runtime_module))
        exec(compile(ast.fix_missing_locations(ast.Module(body=[node], type_ignores=[])), '<unchanged-wrapper>', 'exec'), ns)
        action = ns[node.name].__get__(rt)
    def forward(**kwargs):
        state['inside'] = True
        try:
            if state['recoveries']:
                state['dispatches'].append(kwargs['source_frame_stamp_ns'])
                if fault == 'final_jit': behavior.unsafe_forward = True
            result = action(**kwargs)
            if result.get('ok') is not True: state['refusals'].append(copy.deepcopy(result))
            return result
        finally: state['inside'] = False
    rt._execute_single_marvin_approach = forward
    recovery = rt._recover_marvin_stationary_lidar
    def wait(**kwargs):
        state['waiting'] = True
        if fault == 'owner': rt._marvin_motion_owner_is_current = lambda: False
        if fault == 'cancel': rt._control_generation += 1
        try:
            result = recovery(**kwargs);state['recoveries'].append(copy.deepcopy(result));return result
        finally: state['waiting'] = False
    rt._recover_marvin_stationary_lidar = wait
    stop = robot.stop
    def stopped():
        records = (rt.marvin_progress_diagnostics.snapshot() or {}).get('clearance_refusals') or []
        if records: state['frozen'].append(copy.deepcopy(records[-1]))
        if state['waiting'] and fault == 'stop': return dict(ok=False, delivery_uncertain=True)
        return stop()
    robot.stop = stopped
    observe = behavior.observe_find_marvin_v2
    def camera():
        value = observe();preview = value['preview_result'];tracker = preview.get('opencv_tracker') or {}
        if not state['injected']:
            tracker['bbox'] = copy.deepcopy(RETAINED['bbox']);tracker['quality'] = RETAINED['quality']
            preview['bbox'] = tracker['bbox'];behavior._marvin_v2_tracker_episode['tracker_bbox'] = tracker['bbox']
        if state['recoveries']:
            if fault == 'identity': preview['identity_confirmed'] = False
            if fault == 'tracker': tracker['matched'] = False
            if fault == 'stale_camera':
                preview['received_monotonic_seconds'] = tracker['received_monotonic_seconds'] = time.monotonic() - 1.01
            if fault == 'obstacle': behavior.unsafe_forward = True
        return value
    behavior.observe_find_marvin_v2 = camera
    def reacquire(**kwargs):
        behavior._clear_marvin_v2_tracker_episode();return camera()
    behavior.reacquire_find_marvin_v2 = reacquire
    if fault == 'uncertain':
        def uncertain(**kwargs):
            return dict(ok=False, delivery_uncertain=True, transport_attempted=True)
        robot.move_forward = uncertain
    execute = rt._execute_normal_marvin_find_mission
    def mission(*args, **kwargs):
        state['result'] = execute(*args, **kwargs);return state['result']
    rt._execute_normal_marvin_find_mission = mission
    def run():
        rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_open_space_confirmed=True))
        value = rt.run_once()
        return value if value is not None else state['result']
    return b, state, run


def test_stale_wrapper_reuses_recovery_and_new_authorization(tmp_path, monkeypatch):
    b, state, run = episode(tmp_path, monkeypatch)
    result = run();refused = state['refusals'][0]
    assert refused['reason'] == 'marvin_approach_lidar_not_current'
    assert refused['target_standoff'] == RETAINED['refused_standoff']
    assert refused['transport_attempted'] is False and refused['forwarded'] is False
    assert refused['source_stamp_consumed'] is False and refused['approach_result'] is None
    assert len(state['recoveries']) == 1 and state['recoveries'][0]['ok'] is True
    assert state['recoveries'][0]['entry_point'] == 'late_pre_dispatch_clearance'
    assert len(motions(b[3])) == result['actions_executed'] == result['completed_forward_actions'] == 1
    assert result['history'][0]['motion_executed'] is False
    assert result['history'][0]['result']['lidar_currentness_failure'] == 'STALE_AT_APPROACH_CLEARANCE'
    assert state['dispatches'][0] > refused['source_frame_stamp_ns']
    assert len(b[0].mission_manager.get_history()) == 1
    evidence = refused['pre_dispatch_refusal']
    assert evidence['gate'] == 'marvin_clearance.approach_wrapper.inner_forward_probe'
    assert evidence['effective_age_seconds'] == pytest.approx(.301)
    assert evidence['acquisition_sequence'] == RETAINED['worker_sequence']
    row, = result['progress_diagnostics']['clearance_refusals']
    for key, value in evidence.items(): assert row[key] == value
    assert row['bounded_recovery_entered'] is True and row['movement_transport_attempted'] is False
    assert state['frozen'] and all(x == row for x in state['frozen'])


@pytest.mark.parametrize('fault', ['cached_native', 'cached_worker', 'expired', 'owner',
    'cancel', 'stop', 'identity', 'tracker', 'stale_camera', 'obstacle', 'final_jit', 'exhausted', 'uncertain'])
def test_recovery_does_not_release_invalid_authority(tmp_path, monkeypatch, fault):
    b, state, run = episode(tmp_path, monkeypatch, fault=fault)
    result = run()
    assert result['actions_executed'] == 0 and not motions(b[3])
    assert result['safe_approach_complete'] is False
    if fault == 'exhausted':
        assert result['reason'] == 'find_marvin_lidar_recovery_exhausted'
        assert not state['recoveries']
    if fault == 'uncertain': assert result['reason'] == 'find_marvin_action_delivery_uncertain'
    if fault in {'cached_native', 'cached_worker', 'expired'}:
        assert state['recoveries'][0]['ok'] is False
        assert state['recoveries'][0]['wait_elapsed_seconds'] <= .601


def test_new_boundary_uses_existing_completion_without_extra_motion(tmp_path, monkeypatch):
    b, state, run = episode(tmp_path, monkeypatch, fault='boundary')
    result = run()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE'
    assert result['completion_conditional_on'] == 'operator_confirmed_open_space'
    assert result['actions_executed'] == 0 and not motions(b[3])
    assert result['safe_approach_evidence'] is not None


@pytest.mark.parametrize('fault', ['age', 'reason', 'gate', 'native', 'receipt', 'sequence', 'forwarded', 'uncertain', 'malformed'])
def test_certificate_mismatch_cannot_enter_existing_recovery(tmp_path, monkeypatch, fault):
    b, state, run = episode(tmp_path, monkeypatch)
    run();r = copy.deepcopy(state['refusals'][0]);e = r['pre_dispatch_refusal']
    if fault == 'age': e['effective_age_seconds'] = .2
    if fault == 'reason': e['reason'] = 'obstacle'
    if fault == 'gate': e['gate'] = 'unknown'
    if fault == 'native': r['lidar'].pop('bridge_scan_identity')
    if fault == 'receipt': e['received_monotonic_seconds'] -= 1
    if fault == 'sequence': e['acquisition_sequence'] += 1
    if fault == 'forwarded': r['forwarded'] = True
    if fault == 'uncertain': r['delivery_uncertain'] = True
    if fault == 'malformed': r['pre_dispatch_refusal'] = ['invalid']
    assert b[0]._marvin_initial_approach_stale_lidar(r, stamp=r['source_frame_stamp_ns'],
        expected_session=b[0].lidar_worker.session) is None


@pytest.mark.parametrize('reason', ['invalid_lidar_geometry', 'unsupported_lidar_frame', 'insufficient_lidar_samples'])
def test_actual_geometry_failure_retains_veto_without_recovery(tmp_path, monkeypatch, reason):
    b, state, run = episode(tmp_path, monkeypatch)
    clearance = b[0]._marvin_v2_motion_clearance
    def refusal(*args, **kwargs):
        if state['inside']:
            return dict(ok=False, arrived_at_marvin=False, reason=reason)
        return clearance(*args, **kwargs)
    b[0]._marvin_v2_motion_clearance = refusal
    result = run()
    assert result['reason'] == 'marvin_approach_collision_geometry_veto'
    assert result['history'][0]['result']['target_standoff']['reason'] == reason
    assert not state['recoveries'] and not motions(b[3])


def test_classifier_keeps_original_age_without_rereading_or_restamping(tmp_path, monkeypatch):
    b, state, run = episode(tmp_path, monkeypatch)
    run();r = state['refusals'][0]
    def forbidden(*args, **kwargs):
        pytest.fail('Classification must preserve the original evaluation')
    with monkeypatch.context() as current:
        current.setattr(runtime_module.time, 'monotonic', forbidden)
        current.setattr(b[0].world_model, 'get_lidar_obstacles', forbidden)
        sample = b[0]._marvin_initial_approach_stale_lidar(r,
            stamp=r['source_frame_stamp_ns'], expected_session=b[0].lidar_worker.session)
    assert sample['pre_dispatch_refusal'] == r['pre_dispatch_refusal']
    assert sample['effective_age_seconds'] == r['pre_dispatch_refusal']['effective_age_seconds']
