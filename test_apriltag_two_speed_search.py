"""Commanded-angle policy through real Runtime/decoder, fake camera/native I/O."""
import copy
import math

import pytest

from test_apriltag_display_only_mission import demo_bundle
from test_marvin_apriltag import offline, frame, image

INTENT = dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag')


def scenario(tmp_path, monkeypatch, *, target_after=10, duration=1., fault=None,
             fault_at=9, stop_at=None, initial_alignment=False, view=None):
    rt, behavior, robot, events, clock = demo_bundle(tmp_path, monkeypatch, absent=True)
    requests = []
    target = [target_after, 0]
    select = behavior.set_marvin_target_mode
    pictures = {None: image(None), 'far': image(size=60), 'near': image(size=160),
                'right': image(center=550, size=60)}
    def configure(mode):
        select(mode)
        if mode != 'apriltag':
            return
        def fetch():
            clock[0] += 50_000_000
            behavior.MARVIN_SEARCH_TURN_SECONDS = (duration(len(requests))
                if callable(duration) else duration)
            key = ('right' if initial_alignment and not requests else
                'near' if any(p['linear_x'] for p in requests[target[1]:]) else
                'far' if target[0] is not None and len(requests) >= target[0] else None)
            if view is not None:
                key = view(requests)
            return frame(pictures[key], stamp=clock[0])
        behavior._marvin_apriltag_observer.fetch_frame = fetch
    behavior.set_marvin_target_mode = configure
    request = rt.robot_client._request
    def transport(method, path, payload=None, **kwargs):
        if path != '/motion':
            out = request(method, path, payload, **kwargs)
            if path == '/stop' and fault == 'stop' and len(requests) == fault_at:
                out.update(ok=False, delivery_uncertain=True)
            return out
        if requests:
            assert events[-1] == 'stop'
        requests.append(copy.deepcopy(payload))
        out = request(method, path, payload, **kwargs)
        if len(requests) == fault_at:
            if fault == 'credit': out['completed_progress_credit'] = False
            elif fault == 'evidence': out['evidence_valid'] = False
            elif fault == 'incomplete': out.update(ok=False, state='interrupted', completed_progress_credit=False)
            elif fault == 'refused': out.update(ok=False, state='refused', completed_progress_credit=False, transport_attempted=False)
            elif fault == 'owner': out['generation'] += 1
            elif fault == 'delivery': out.update(ok=False, delivery_uncertain=True)
        if len(requests) == stop_at:
            rt.submit_intent(dict(intent='STOP'))
        return out
    rt.robot_client._request = transport
    # No measurement availability is required or consulted by the speed policy.
    rt._marvin_search_yaw_sample = lambda: None
    return rt, behavior, requests, target


def run(rt):
    rt.submit_intent(INTENT)
    return rt.run_once()


def policy(result):
    return result['apriltag_search']['speed_policy']


@pytest.mark.parametrize('duration,fast_count', [(1., 8), (.5, 16), (.25, 32)])
def test_completed_bounded_durations_switch_only_after_two_pi(tmp_path, monkeypatch, duration, fast_count):
    rt, _, requests, _ = scenario(tmp_path, monkeypatch,
        target_after=fast_count+2, duration=duration)
    result = run(rt)
    assert result['state'] == 'SAFE_APPROACH_COMPLETE'
    searches = [p for p in requests if p['motion_context'] == 'find_marvin_apriltag_search_supervised']
    assert len(searches) == fast_count+2
    assert [p['angular_z'] for p in searches] == [.8]*fast_count + [.6]*2
    assert all(p['duration'] == duration and p['linear_x'] == 0 for p in searches)
    assert (fast_count-1)*.8*duration < math.tau <= fast_count*.8*duration
    assert policy(result)['commanded_left_radians'] == pytest.approx(6.4+2*.6*duration)
    assert policy(result)['slow_search_latched']
    assert policy(result)['basis'] == 'credited_commanded_left_rotation_not_physical_yaw'
    assert result['stop_result']['ok'] and result['completed_forward_actions'] == 1
    assert len(result['safe_approach_evidence']['visual_frames']) == 3


def test_mixed_durations_do_not_round_up_unfinished_nominal_revolution(tmp_path, monkeypatch):
    durations = lambda stage: 1. if stage < 7 else .5 if stage == 7 else .25
    rt, _, requests, _ = scenario(tmp_path, monkeypatch, target_after=12, duration=durations)
    result = run(rt)
    assert result['state'] == 'SAFE_APPROACH_COMPLETE'
    assert [p['angular_z'] for p in requests[:12]] == [.8]*10 + [.6]*2
    assert sum(p['angular_z']*p['duration'] for p in requests[:9]) == pytest.approx(6.2)
    assert policy(result)['commanded_left_radians'] == pytest.approx(6.7)


@pytest.mark.parametrize('target_after', [0, 7, 8, 10])
def test_fresh_acquisition_wins_before_another_search(tmp_path, monkeypatch, target_after):
    rt, _, requests, _ = scenario(tmp_path, monkeypatch, target_after=target_after)
    result = run(rt)
    assert result['state'] == 'SAFE_APPROACH_COMPLETE'
    assert result['search_turns'] == target_after
    assert len(requests) == target_after+1
    assert requests[-1]['linear_x'] == .15 and requests[-1]['angular_z'] == 0.


@pytest.mark.parametrize('fault_at', [1, 8, 9])
@pytest.mark.parametrize('fault', ['credit', 'evidence', 'incomplete', 'refused', 'owner', 'delivery', 'stop'])
def test_unverified_or_uncredited_actions_never_advance_angle_or_retry(tmp_path, monkeypatch, fault_at, fault):
    rt, _, requests, _ = scenario(tmp_path, monkeypatch,
        target_after=None, fault=fault, fault_at=fault_at)
    result = run(rt)
    assert result['state'] == 'BLOCKED'
    assert len(requests) == fault_at
    assert result['search_turns'] == fault_at-1
    assert policy(result)['commanded_left_radians'] == pytest.approx((fault_at-1)*.8)
    assert policy(result)['slow_search_latched'] is (fault_at == 9)


@pytest.mark.parametrize('stop_at', [1, 8, 10])
def test_STOP_preempts_either_phase_without_followup_action(tmp_path, monkeypatch, stop_at):
    rt, _, requests, _ = scenario(tmp_path, monkeypatch, target_after=None, stop_at=stop_at)
    result = run(rt)
    assert result['state'] == 'STOPPED' and len(requests) == stop_at
    assert (result.get('stop_result') or result.get('robot_result'))['ok']
    assert requests[-1]['angular_z'] == (.8 if stop_at <= 8 else .6)


def test_unrelated_alignment_and_pursuit_do_not_count_and_slow_phase_is_mission_local(tmp_path, monkeypatch):
    rt, _, requests, target = scenario(tmp_path, monkeypatch, target_after=11, initial_alignment=True)
    first = run(rt)
    assert first['state'] == 'SAFE_APPROACH_COMPLETE'
    assert requests[0]['motion_context'] == 'find_marvin_apriltag_alignment_supervised'
    assert requests[0]['angular_z'] == -.4 and requests[0]['duration'] == .5
    assert policy(first)['commanded_left_radians'] == pytest.approx(7.6)
    assert [p['angular_z'] for p in requests[1:11]] == [.8]*8 + [.6]*2
    boundary = len(requests)
    target[0] = boundary+2
    target[1] = boundary
    second = run(rt)
    assert second['state'] == 'SAFE_APPROACH_COMPLETE'
    assert [p['angular_z'] for p in requests[boundary:boundary+2]] == [.8, .8]
    assert policy(second)['commanded_left_radians'] == pytest.approx(1.6)
    assert not policy(second)['slow_search_latched']


def test_switch_keeps_original_search_and_absolute_deadlines(tmp_path, monkeypatch):
    rt, _, requests, _ = scenario(tmp_path, monkeypatch, target_after=None)
    result = run(rt)
    timing = result['apriltag_search']
    assert result['state'] == 'SEARCH_TIMEOUT'
    assert timing['search_deadline_monotonic'] == timing['admitted_monotonic_seconds']+360.
    assert timing['absolute_mission_deadline_monotonic'] == timing['admitted_monotonic_seconds']+660.
    assert timing['first_acquired_monotonic_seconds'] is None
    assert [p['angular_z'] for p in requests[:8]] == [.8]*8
    assert all(p['angular_z'] == .6 for p in requests[8:])
    assert result['stop_result']['ok'] and policy(result)['slow_search_latched']


def test_latched_slow_search_survives_alignment_tracker_loss_and_reacquisition(tmp_path, monkeypatch):
    def view(requests):
        if any(p['linear_x'] for p in requests): return 'near'
        if len(requests) < 8 or 9 <= len(requests) < 11: return None
        return 'right' if len(requests) == 8 else 'far'
    rt, _, requests, _ = scenario(tmp_path, monkeypatch, view=view)
    result = run(rt)
    assert result['state'] == 'SAFE_APPROACH_COMPLETE'
    assert [p['angular_z'] for p in requests] == [.8]*8 + [-.4, .6, .6, 0.]
    assert requests[8]['motion_context'] == 'find_marvin_apriltag_alignment_supervised'
    assert all(p['motion_context'] == 'find_marvin_apriltag_search_supervised'
        for p in requests[9:11])
    assert policy(result)['commanded_left_radians'] == pytest.approx(7.6)
    timing = result['apriltag_search']
    assert timing['approach_deadline_monotonic'] == timing['first_acquired_monotonic_seconds']+300.


def test_switch_occurs_only_between_actions_not_during_native_execution(tmp_path, monkeypatch):
    rt, _, requests, _ = scenario(tmp_path, monkeypatch, target_after=10)
    before = rt._execute_apriltag_motion
    seen = []
    def execute(**kwargs):
        speed = kwargs.get('search_speed')
        result = before(**kwargs)
        if kwargs['kind'] == 'SEARCH_LEFT':
            seen.append((speed, result['angular_speed'], result['full_step_completed']))
        return result
    rt._execute_apriltag_motion = execute
    result = run(rt)
    assert result['state'] == 'SAFE_APPROACH_COMPLETE'
    assert seen == [(.8, .8, True)]*8 + [(.6, .6, True)]*2


@pytest.mark.parametrize('kind,speed', [('TURN_LEFT', .6), ('FORWARD', .6),
    ('SEARCH_RIGHT', .6), ('SEARCH_LEFT', .25), ('SEARCH_LEFT', .5),
    ('SEARCH_LEFT', -.6), ('SEARCH_LEFT', .2), ('SEARCH_LEFT', .4),
    ('SEARCH_LEFT', .599), ('SEARCH_LEFT', .601), ('SEARCH_LEFT', True), ('SEARCH_LEFT', float('nan'))])
def test_speed_override_is_only_explicit_supported_LEFT_SEARCH(tmp_path, monkeypatch, kind, speed):
    rt, _, requests, _ = scenario(tmp_path, monkeypatch)
    result = rt._execute_apriltag_motion(kind=kind, search_speed=speed,
        source_frame_stamp_ns=1, dispatch_guard=lambda: True)
    assert result['reason'] == 'apriltag_search_speed_invalid'
    assert not result['motion_executed'] and not requests
