"""Existing Cognitive proof boundary with decoded images and fake native I/O."""
import copy
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from marvin_apriltag_proof import PROFILE, DURATIONS
from runtime_api import RuntimeAPIHandler
from test_apriltag_display_only_mission import demo_bundle
from test_find_marvin_closed_loop import motions
from test_marvin_apriltag import frame, image, offline


def bundle(tmp_path, monkeypatch, *, visible=False):
    rt, behavior, robot, events, clock = demo_bundle(tmp_path, monkeypatch, absent=not visible)
    rt._set_runtime_state("IDLE")
    rt.forward_interlock._thread = SimpleNamespace(is_alive=lambda: True)
    original = rt.robot_client._request
    requests = []
    revision = [4]
    def request(method, path, payload=None, **kwargs):
        requests.append((method, path, copy.deepcopy(payload)))
        if path == '/motion':
            revision[0] += 1
            start = clock[0]
        out = copy.deepcopy(original(method, path, payload))
        if path == '/status':
            out['guarded_controller'].update(generation=revision[0], evaluated_ns=clock[0]-10_000_000,
                last_request_accepted=True, last_operation=4)
        elif path == '/motion':
            out.update(generation=revision[0], start_ns=start, deadline_ns=start+round(payload['duration']*1e9))
            out['stop_certificate'] = dict(controller_session=out['controller_session'],
                bridge_epoch=out['bridge_epoch'], generation=revision[0], evaluated_ns=clock[0],
                last_request_accepted=True, active=False, gait_zero=True,
                linear_x=0., linear_y=0., angular_z=0.)
        elif path == '/stop':
            out['stop_result'] = dict(ok=True, controller_gait_zero=True)
        return out
    rt.robot_client._request = request
    return rt, behavior, robot, events, clock, requests


def step(rt, duration=.25, **overrides):
    kwargs = dict(max_physical_actions=1, profile=PROFILE, duration=duration, execute=True)
    kwargs.update(overrides)
    return rt.execute_find_marvin_live_proof_step(**kwargs)


@pytest.mark.parametrize('duration', DURATIONS)
def test_real_admission_observation_dispatch_and_complete_one_search(tmp_path, monkeypatch, duration):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    admission = Mock(wraps=rt.get_find_marvin_admission_snapshot)
    rt.get_find_marvin_admission_snapshot = admission
    result = step(rt, duration)
    assert result['ok'], result
    assert result['proof_state'] == 'COMPLETE_DISARMED'
    assert motions(events) == [('turn', 'LEFT', .80, duration)]
    assert admission.call_count == 1 and result['admission']['apriltag_admission']['admission_ready']
    payloads = [body for method, path, body in requests if path == '/motion']
    assert payloads == [dict(linear_x=0., angular_z=.80, duration=duration,
                            motion_context='find_marvin_apriltag_search_supervised')]
    controller = result['controller_result']
    assert controller['proof']['dispatch_opportunities'] == 1
    assert controller['history'][0]['result']['bridge_stop_confirmed']
    assert rt._marvin_live_proof_checkpoint_valid()
    assert b._marvin_target_mode == 'gemini'
    assert rt.get_status()['runtime_state'] == 'IDLE'
    assert rt.mission_manager.get_active_mission() is None and not rt.mission_manager.get_history()
    assert not step(rt)['ok'] and len(motions(events)) == 1
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize('duration', [True, False, None, 0., -.25, .1, .75, 1.01, 2., float('nan'), float('inf'), '.25'])
def test_no_arbitrary_duration_or_implicit_authorization(tmp_path, monkeypatch, duration):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    assert not step(rt, duration)['ok']
    assert not requests and not motions(events)


@pytest.mark.parametrize('execute', [False, None, 1, 'true'])
def test_execution_requires_explicit_live_motion_declaration(tmp_path, monkeypatch, execute):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    assert not step(rt, execute=execute)['ok']
    assert not requests


@pytest.mark.parametrize('profile', ['TURN', 'SEARCH_RIGHT', 'alignment', 'forward', True])
def test_only_fixed_search_profile(tmp_path, monkeypatch, profile):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    assert not step(rt, profile=profile)['ok']
    assert not requests


def test_visible_target_cannot_become_alignment_or_forward_trial(tmp_path, monkeypatch):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch, visible=True)
    result = step(rt)
    assert not result['ok']
    assert result['reason'] == 'apriltag_search_proof_requires_fresh_absence'
    assert not motions(events) and not [r for r in requests if r[1] == '/motion']
    assert rt._marvin_live_proof_state == 'FAILED_LOCKED'


@pytest.mark.parametrize('fault', ['missing', 'frozen', 'stale', 'wrong_tag', 'preempt'])
def test_unusable_camera_cannot_authorize_trial(tmp_path, monkeypatch, fault):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    select = b.set_marvin_target_mode
    def changed(mode):
        select(mode)
        if mode != 'apriltag': return
        def fetch():
            clock[0] += 50_000_000
            if fault == 'missing': raise TimeoutError('camera unavailable')
            if fault == 'preempt': rt.submit_intent(dict(intent='STOP'))
            return frame(image(None if fault != 'wrong_tag' else 1),
                stamp=1 if fault == 'frozen' else clock[0], age=1. if fault == 'stale' else 0.)
        b._marvin_apriltag_observer.fetch_frame = fetch
    b.set_marvin_target_mode = changed
    result = step(rt)
    # A decoded different tag is genuinely ID0 absence and may SEARCH; it must
    # never authorize pursuit of that other tag.
    if fault == 'wrong_tag':
        assert result['ok'] and motions(events) == [('turn', 'LEFT', .8, .25)]
    else:
        assert not result['ok'] and not motions(events)
        if fault == 'preempt': assert rt.get_status()['runtime_state'] == 'STOPPED'


@pytest.mark.parametrize('fault', ['gait', 'velocity', 'pending', 'quarantine', 'freshness', 'interlock'])
def test_actual_admission_fails_closed_without_consuming_motion(tmp_path, monkeypatch, fault):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    read = rt.robot_client._request
    def request(method, path, payload=None, **kwargs):
        out = read(method, path, payload, **kwargs)
        if path == '/status':
            c = out['guarded_controller']
            if fault == 'gait': c['gait_zero'] = False
            elif fault == 'velocity': c['angular_z'] = .1
            elif fault == 'pending': c['command_pending'] = True
            elif fault == 'quarantine': c['admission_quarantined'] = True
            elif fault == 'freshness': c['effective_age_seconds'] = .251
        return out
    rt.robot_client._request = request
    if fault == 'interlock': rt.forward_interlock._last_stop_error = 'uncertain STOP'
    result = step(rt)
    assert not result['ok'] and not motions(events)
    assert result['reason'] == 'apriltag_search_proof_admission_refused'


def test_explicit_rearm_requires_new_admission_and_camera_sources(tmp_path, monkeypatch):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    first = step(rt)
    assert first['ok'], first
    before = len(requests)
    assert not rt.rearm_find_marvin_live_proof(rearm=True)['ok']
    assert len(motions(events)) == 1
    armed = rt.rearm_find_marvin_live_proof(rearm=True, profile=PROFILE, execute=True)
    assert armed['ok'], armed
    assert not rt.rearm_find_marvin_live_proof(rearm=True, profile=PROFILE, execute=True)['ok']
    assert len(motions(events)) == 1
    assert not rt.execute_find_marvin_live_proof_step(max_physical_actions=1)['ok']
    second = step(rt, .5)
    assert second['ok'], second
    a = first['controller_result']['observation']['source_frame_stamp_ns']
    assert second['controller_result']['observation']['apriltag_support'][0]['source_frame_stamp_ns'] > a
    assert len(motions(events)) == 2


def api(body, path='/find-marvin/live-proof-step'):
    method = Mock(return_value={'ok': True})
    handler = object.__new__(RuntimeAPIHandler)
    handler.path = path
    handler.server = SimpleNamespace(runtime=SimpleNamespace(
        execute_find_marvin_live_proof_step=method, rearm_find_marvin_live_proof=method))
    handler.require_json_request = lambda: body
    replies = []
    handler.send_json = lambda code, result: replies.append((code, result))
    handler.do_POST()
    return replies, method


@pytest.mark.parametrize('duration', DURATIONS)
def test_existing_api_accepts_exact_profile(duration):
    body = dict(max_physical_actions=1, profile=PROFILE, duration=duration, execute=True)
    replies, method = api(body)
    assert replies == [(200, {'ok': True})]
    method.assert_called_once_with(**body)


@pytest.mark.parametrize('extra', ['speed', 'angular_z', 'direction', 'linear_x', 'duration_override'])
def test_api_rejects_unrestricted_overrides(extra):
    body = dict(max_physical_actions=1, profile=PROFILE, duration=.25, execute=True)
    body[extra] = 1
    replies, method = api(body)
    assert replies[-1][0] == 400
    method.assert_not_called()


@pytest.mark.parametrize('change', [dict(execute=False), dict(execute=1), dict(max_physical_actions=2),
    dict(max_physical_actions=True), dict(profile='TURN'), dict(profile='SEARCH_RIGHT'),
    dict(duration=True), dict(duration=.75), dict(duration=1.01), dict(duration=float('nan'))])
def test_api_refuses_invalid_exact_shape_before_runtime(change):
    body = dict(max_physical_actions=1, profile=PROFILE, duration=.25, execute=True)
    body.update(change)
    replies, method = api(body)
    assert replies[-1][0] == 400
    method.assert_not_called()


def test_existing_rearm_api_requires_explicit_matching_profile_and_execute():
    body = dict(rearm=True, profile=PROFILE, execute=True)
    replies, method = api(body, '/find-marvin/live-proof-rearm')
    assert replies == [(200, {'ok': True})]
    method.assert_called_once_with(**body)
    for field, value in [('execute', False), ('rearm', False), ('profile', 'TURN')]:
        bad = dict(body, **{field: value})
        replies, method = api(bad, '/find-marvin/live-proof-rearm')
        assert replies[-1][0] == 400
        method.assert_not_called()


@pytest.mark.parametrize('fault', ['recover', 'same_sample', 'epoch', 'stale', 'gait', 'stop'])
def test_harness_uses_existing_one_get_post_stop_rule(tmp_path, monkeypatch, fault):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    read = rt.robot_client._request
    phase = ['initial']
    refreshes = []
    bad_evaluated = [None]
    def request(method, path, payload=None, **kwargs):
        out = read(method, path, payload, **kwargs)
        if path == '/motion': phase[0] = 'motion'
        elif path == '/stop' and phase[0] == 'motion': phase[0] = 'bad_post'
        elif path == '/status' and phase[0] == 'bad_post':
            clock[0] += 183_225_605
            out['guarded_controller'].update(effective_age_seconds=.096657794,
                                            evaluated_ns=clock[0]-96_657_794)
            bad_evaluated[0] = out['guarded_controller']['evaluated_ns']
            phase[0] = 'refresh'
            if fault == 'gait': out['guarded_controller']['gait_zero'] = False
        elif path == '/status' and kwargs:
            assert phase[0] == 'refresh'
            refreshes.append(kwargs)
            assert len(refreshes) == 1
            assert kwargs == {'timeout': .25}
            clock[0] += 50_000_000
            out['guarded_controller']['evaluated_ns'] = clock[0]-10_000_000
            if fault == 'same_sample': out['guarded_controller']['evaluated_ns'] = bad_evaluated[0]
            elif fault == 'epoch': out['guarded_controller']['bridge_epoch'] = 'foreign'
            elif fault == 'stale': out['guarded_controller']['effective_age_seconds'] = .25
            elif fault == 'stop': rt.submit_intent(dict(intent='STOP'))
        return out
    rt.robot_client._request = request
    result = step(rt)
    assert len(motions(events)) == 1
    assert result['ok'] is (fault == 'recover'), result
    # Gait failure is never eligible even though the first reported predicate
    # is freshness; the full eligibility scan still checks every other field.
    assert len(refreshes) == (0 if fault == 'gait' else 1)
    if fault == 'recover':
        evidence = result['controller_result']['history'][0]['result']['post_stop_status_refresh']
        assert evidence['accepted'] and evidence['sample_strictly_newer']
        assert evidence['movement_retried'] is False
    else:
        assert result['proof_state'] == 'FAILED_LOCKED'
    if fault == 'stop': assert rt.get_status()['runtime_state'] == 'STOPPED'


def test_stop_can_preempt_blocked_admission_without_waiting_on_state_lock(tmp_path, monkeypatch):
    import threading
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    read = rt.robot_client._request
    entered, release = threading.Event(), threading.Event()
    def request(method, path, payload=None, **kwargs):
        if path == '/status' and not entered.is_set():
            entered.set()
            assert release.wait(2.)
        return read(method, path, payload, **kwargs)
    rt.robot_client._request = request
    results = []
    worker = threading.Thread(target=lambda: results.append(step(rt)))
    worker.start()
    try:
        assert entered.wait(2.)
        # Use the actual lock here: even while HTTP is blocked STOP can acquire
        # the state lock, invalidate generation and publish its zero request.
        assert rt._state_lock.acquire(timeout=.1)
        rt._state_lock.release()
        assert step(rt)['reason'] == 'marvin_live_proof_owner_busy'
        generation = rt._control_generation
        rt.submit_intent(dict(intent='STOP'))
        assert rt._control_generation > generation
        assert rt.get_status()['runtime_state'] == 'STOPPED'
        assert any(path == '/stop' for _, path, _ in requests)
    finally:
        release.set()
        worker.join(2.)
    assert not worker.is_alive()
    assert results and not results[0]['ok'] and not motions(events)
    assert rt.get_status()['runtime_state'] == 'STOPPED'


@pytest.mark.parametrize('fault', ['epoch', 'generation', 'gait', 'pending', 'tampered'])
def test_rearm_rejects_changed_ownership_or_checkpoint(tmp_path, monkeypatch, fault):
    rt, b, robot, events, clock, requests = bundle(tmp_path, monkeypatch)
    assert step(rt)['ok']
    if fault == 'tampered':
        rt._marvin_live_proof_continuation.result['actions_executed'] = 2
    else:
        read = rt.robot_client._request
        def request(method, path, payload=None, **kwargs):
            out = read(method, path, payload, **kwargs)
            if path == '/status':
                c = out['guarded_controller']
                if fault == 'epoch': c['bridge_epoch'] = 'foreign'
                elif fault == 'generation': c['generation'] += 1
                elif fault == 'gait': c['gait_zero'] = False
                else: c['command_pending'] = True
            return out
        rt.robot_client._request = request
    assert not rt.rearm_find_marvin_live_proof(rearm=True, profile=PROFILE, execute=True)['ok']
    assert len(motions(events)) == 1
