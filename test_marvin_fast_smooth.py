"""Combined speed/continuous identity tests; fake sensing and transport only."""
import copy
import math
import socket
import time
from types import SimpleNamespace

import pytest

from behavior_manager import BehaviorManager
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS
from test_find_marvin_closed_loop import delayed_runtime, motions, run


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):
        raise AssertionError('Offline only: no robot, network, or services')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def stationary_episode(tmp_path, monkeypatch, *, fault=None):
    bundle = delayed_runtime(tmp_path, monkeypatch, [(0, .8)] * 12)
    rt, behavior, robot, events, clock = bundle
    # Arrival is a synthetic oracle after two forwards, never an inference
    # from close pixels or a refusal. Real proximity tests run separately.
    specs = behavior.specs
    behavior.specs = ((0, .5) if len(motions(events)) >= 2 else spec for spec in specs)
    state = dict(injected=False, recovered=False, waiting=False, native_sequences=[])
    execute = rt._execute_normal_marvin_find_mission
    def mission(*args, **kwargs):
        state['result'] = execute(*args, **kwargs)
        return state['result']
    rt._execute_normal_marvin_find_mission = mission
    status = robot.status
    robot.status = lambda: dict(status(), motion=dict(status()['motion'], linear_y=0.))
    rt.forward_interlock = SimpleNamespace(status=lambda: dict(active_forward=False, pending_forward=False))
    read = rt.world_model.get_lidar_obstacles
    def lidar(**kwargs):
        value = read(**kwargs)
        seq = value['acquisition_sequence']
        value['bridge_scan_identity'] = dict(producer_session='offline-native',
            acquisition_sequence=seq, source_stamp_ns=seq * 100_000_000)
        state['native_sequences'].append(seq)
        if state['waiting'] and fault == 'frozen':
            return copy.deepcopy(state['rejected'])
        return value
    rt.world_model.get_lidar_obstacles = lidar
    planning = rt._active_localization_lidar_is_current
    def plan(**kwargs):
        session, value = planning(**kwargs)
        if len(motions(events)) == 1 and not state['injected']:
            state['injected'] = True
            value = copy.deepcopy(value)
            value.update(valid=False, reason='stale', effective_age_seconds=.301,
                age_at_receipt_seconds=.301)
            state['rejected'] = copy.deepcopy(value)
        return session, value
    rt._active_localization_lidar_is_current = plan
    recover = rt._recover_marvin_stationary_lidar
    def recovery(**kwargs):
        state['waiting'] = True
        if fault == 'stop': robot.stop = lambda: dict(ok=False, delivery_uncertain=True)
        try:
            value = recover(**kwargs)
        finally:
            state['waiting'] = False
        state['recovered'] = True
        episode = behavior._marvin_v2_tracker_episode
        if fault == 'expired_lock' and episode:
            episode['last_tracker_received_monotonic_seconds'] -= 1.01
        if fault == 'obstacle':
            read = rt.world_model.get_lidar_obstacles
            def blocked(**kw):
                value=read(**kw);value['local_motion_geometry']['points'].append(dict(x_m=.2,y_m=.1));return value
            rt.world_model.get_lidar_obstacles=blocked
        if fault == 'owner': rt._marvin_motion_owner_is_current = lambda: False
        if fault == 'cancel': rt._control_generation += 1
        return value
    rt._recover_marvin_stationary_lidar = recovery
    # Fake sleep advances only the test clock; waiting remains bounded.
    monkeypatch.setattr('time.sleep', lambda seconds: clock.__setitem__(0, clock[0] + round(seconds * 1e9)))
    factory = behavior.marvin_local_tracker_factory
    def tracker(frame, seed):
        local = factory(frame, seed)
        update = local.update
        def refresh(fresh):
            value = update(fresh)
            if state['recovered'] and fault == 'lost' and behavior.semantic_calls == 1:
                local.last_quality = .79
                return None
            return value
        local.update = refresh
        return local
    behavior.marvin_local_tracker_factory = tracker
    if fault == 'camera':
        behavior.on_refresh = lambda: setattr(behavior, 'refresh_mode', 'repeat_action') if state['recovered'] else None
    return bundle, state


def test_resolved_stationary_wait_keeps_valid_identity_and_reauthorizes(tmp_path, monkeypatch):
    b, state = stationary_episode(tmp_path, monkeypatch)
    result = run(b[0])
    assert result['state'] == 'ARRIVED', result['reason']
    assert result['completed_forward_actions'] == result['actions_executed'] == 2
    assert motions(b[3]) == [('forward', .15, FIND_MARVIN_FORWARD_MAX_SECONDS)] * 2
    assert b[1].semantic_calls == len(b[1].created_trackers) == 1
    recovery, = result['stationary_lidar_recovery_history']
    assert recovery['stop_ok'] and recovery['bridge_zero']
    assert recovery['new_sequence'] > recovery['selected_sequence_floor']
    assert state['native_sequences'][-1] > state['rejected']['bridge_scan_identity']['acquisition_sequence']
    assert recovery['new_camera_source_stamp_ns'] > recovery['retired_source_stamp_ns']
    second = result['history'][1]
    assert second['observation']['identity_source'] == 'marvin_locked_tracker_continuity'
    assert second['observation']['post_action_tracker_continuity'] is True
    assert second['action_lidar_evidence'][1] > recovery['new_sequence']
    assert second['source_frame_stamp_ns'] != result['history'][0]['source_frame_stamp_ns']
    assert not result['reacquisition_attempts'] and b[3][-1] == 'stop'


@pytest.mark.parametrize('fault', ['lost', 'expired_lock'])
def test_genuine_continuity_loss_requires_new_gemini(tmp_path, monkeypatch, fault):
    b, state = stationary_episode(tmp_path, monkeypatch, fault=fault)
    result = run(b[0]) or state['result']
    assert result['state'] == 'ARRIVED', result['reason']
    assert result['completed_forward_actions'] == 2
    assert b[1].semantic_calls == len(b[1].created_trackers) == 2
    assert result['history'][1]['observation']['identity_source'] == 'gemini_marvin_candidate_selection'


@pytest.mark.parametrize('fault', ['frozen', 'camera', 'owner', 'cancel', 'stop', 'obstacle'])
def test_recovery_cannot_bypass_safety_or_duplicate_completed_action(tmp_path, monkeypatch, fault):
    b, state = stationary_episode(tmp_path, monkeypatch, fault=fault)
    result = run(b[0]) or state['result']
    assert len(motions(b[3])) == 1
    assert not result.get('safe_approach_complete') and result['state'] != 'ARRIVED'
    assert result['completed_forward_actions'] == result['actions_executed'] == 1
    assert result['stationary_lidar_recovery_history'][0]['wait_elapsed_seconds'] <= .6 + 1e-8


@pytest.mark.parametrize('offset', [0, -120, 120, -192, 192])
def test_continuous_center_band_has_no_alignment_or_semantic_reset(tmp_path, monkeypatch, offset):
    b = delayed_runtime(tmp_path, monkeypatch, [(offset, .8), (offset, .8), (0, .5)])
    result = run(b[0])
    assert result['state'] == 'ARRIVED'
    assert motions(b[3]) == [('forward', FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS)] * 2
    assert b[1].semantic_calls == len(b[1].created_trackers) == 1
    assert result['search_turns'] == result['reacquisition_attempts'] == 0


@pytest.mark.parametrize('fault', ['missing', 'nonsemantic', 'gap', 'busy', 'future', 'nan', 'old_stamp'])
def test_invalid_episode_never_inherits_stationary_identity(tmp_path, monkeypatch, fault):
    b = delayed_runtime(tmp_path, monkeypatch, [(0, .8)] * 5)
    behavior = b[1]
    first = behavior.observe_find_marvin_v2()['preview_result']
    floor = first['source_frame_stamp_ns']
    episode = behavior._marvin_v2_tracker_episode
    if fault == 'missing': behavior._marvin_v2_tracker_episode = None
    if fault == 'nonsemantic': episode['identity_source'] = 'arbitrary_detection'
    if fault == 'gap': episode['semantic_gap_used'] = True
    if fault == 'busy': episode['post_action_in_progress'] = True
    if fault == 'future': episode['last_tracker_received_monotonic_seconds'] = time.monotonic() + 1
    if fault == 'nan': episode['last_tracker_received_monotonic_seconds'] = math.nan
    if fault == 'old_stamp': episode['last_tracker_source_frame_stamp_ns'] = floor - 1
    value = behavior.reacquire_find_marvin_v2(minimum_source_frame_stamp_ns=floor,
        allow_tracker_continuity=True)['preview_result']
    assert value['identity_source'] == 'gemini_marvin_candidate_selection'
    assert behavior.semantic_calls == 2
    assert not motions(b[3])


@pytest.mark.parametrize('during', ['new_frame', 'new_gemini'])
def test_operator_stop_during_stationary_refresh_prevents_dispatch(tmp_path, monkeypatch, during):
    b, state = stationary_episode(tmp_path, monkeypatch, fault='lost' if during == 'new_gemini' else None)
    rt, behavior = b[:2]
    if during == 'new_frame':
        def cancel():
            if state['recovered']:
                rt.submit_intent(dict(intent='STOP', speech='Offline operator STOP'))
        behavior.on_refresh = cancel
    else:
        behavior.on_semantic = lambda: rt.submit_intent(dict(intent='STOP')) if behavior.semantic_calls == 2 else None
    run(rt)
    assert len(motions(b[3])) == 1
    assert rt.last_result['behavior'] == 'STOP'
    assert rt.mission_manager.get_active_mission() is None
