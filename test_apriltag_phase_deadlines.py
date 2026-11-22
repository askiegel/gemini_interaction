"""Offline admission/search/approach deadlines with real detector and fake motion."""
import copy
import json
import math
import time
from pathlib import Path

import pytest

from test_apriltag_display_only_mission import demo_bundle
from test_marvin_apriltag import offline, frame, image
from test_find_marvin_closed_loop import motions

INTENT = dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag')


def timed_mission(tmp_path, monkeypatch, *, pictures=None, jumps=None, stop_at=None,
                  admission_delay=0., duplicate_at=None, approach_seconds=300.):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch)
    monkeypatch.setattr(rt, 'MARVIN_APRILTAG_APPROACH_TIMEOUT_SECONDS', approach_seconds)
    admitted = time.monotonic()
    first_pair = [None]
    payloads, observations = [], []
    jumps = jumps or {}
    jumped = set()
    images = {None: image(None), 1: image(marker=1, size=60),
              0: image(size=60), 160: image(size=160)}
    original_select = b.set_marvin_target_mode
    def select(mode):
        original_select(mode)
        if mode == 'apriltag':
            def fetch():
                clock[0] += 50_000_000
                key = pictures(len(payloads)) if pictures else 0
                return frame(images[key], stamp=clock[0])
            b._marvin_apriltag_observer.fetch_frame = fetch
    b.set_marvin_target_mode = select
    def wrapped(observe):
        def read(**kwargs):
            stage = len(payloads)
            if stage in jumps and stage not in jumped:
                jumped.add(stage)
                target = admitted + jumps[stage]
                assert target >= time.monotonic()
                clock[0] += round((target - time.monotonic()) * 1e9)
            if stage == stop_at:
                rt.submit_intent(dict(intent='STOP'))
            value = observe(**kwargs)
            p = value.get('preview_result') or {}
            if p.get('identity_confirmed') and first_pair[0] is None:
                first_pair[0] = time.monotonic()
            observations.append(dict(at=time.monotonic(), stage=stage,
                identity=p.get('identity_confirmed'), absent=p.get('target_absence_confirmed')))
            return value
        return read
    b.observe_find_marvin_v2 = wrapped(b.observe_find_marvin_v2)
    b.reacquire_find_marvin_v2 = wrapped(b.reacquire_find_marvin_v2)
    request = rt.robot_client._request
    inflight = [False]
    def transport(method, path, payload=None):
        if path != '/motion':
            return request(method, path, payload)
        assert not inflight[0]
        inflight[0] = True
        try:
            applicable = min(admitted+660., first_pair[0]+approach_seconds) if first_pair[0] is not None else admitted+360.
            now = time.monotonic()
            assert now+payload['duration'] <= applicable
            assert payload['duration'] <= 1. and payload['linear_x'] in (0., .15)
            assert payload['angular_z'] in (0., .40, -.40, .80, .60) and payload.get('linear_y', 0.) == 0.
            if payloads:
                assert events[-1] == 'stop'
            payloads.append(dict(request=copy.deepcopy(payload), at=now, applicable_deadline=applicable))
            return request(method, path, payload)
        finally:
            inflight[0] = False
    rt.robot_client._request = transport
    rt._marvin_search_yaw_sample = lambda: None  # Diagnostics never gate the mission.
    mission = rt.submit_intent(INTENT)
    assert mission._marvin_apriltag_admitted_monotonic_seconds == admitted
    if duplicate_at is not None:
        clock[0] += round(duplicate_at*1e9)
        assert rt.submit_intent(INTENT) is mission
        assert mission._marvin_apriltag_admitted_monotonic_seconds == admitted
    clock[0] += round(admission_delay*1e9)
    result = rt.run_once()
    assert rt.get_status()['active_mission'] is None
    return result, payloads, observations, admitted


def timing(result):
    return result['apriltag_search']


def test_immediately_visible_starts_approach_once_and_preserves_arrival(tmp_path, monkeypatch):
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch,
        pictures=lambda stage: 0 if stage == 0 else 160)
    t = timing(r)
    assert r['state'] == 'SAFE_APPROACH_COMPLETE' and r['completed_forward_actions'] == 1
    assert t['admitted_monotonic_seconds'] == start
    assert t['search_deadline_monotonic'] == start+360.
    assert t['absolute_mission_deadline_monotonic'] == start+660.
    assert t['approach_deadline_monotonic'] == t['first_acquired_monotonic_seconds']+300.
    assert t['mission_deadline_monotonic'] == t['approach_deadline_monotonic']
    assert len(r['safe_approach_evidence']['visual_frames']) == 3
    assert r['stop_result']['ok'] and len(commands) == 1


def test_acquisition_near_360_gets_300_seconds_and_can_move_past_search_expiry(tmp_path, monkeypatch):
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch,
        pictures=lambda stage: None if stage == 0 else 0 if stage == 1 else 160,
        jumps={1: 359.5})
    t = timing(r)
    assert r['state'] == 'SAFE_APPROACH_COMPLETE', r['reason']
    assert r['search_turns'] == 1 and r['completed_forward_actions'] == 1
    assert 359.5 < t['first_acquired_monotonic_seconds']-start < 360.
    assert t['mission_deadline_monotonic']-t['first_acquired_monotonic_seconds'] == 300.
    assert commands[1]['request']['linear_x'] == .15
    assert commands[1]['at']+1. > start+360.
    assert t['mission_deadline_monotonic'] <= start+660.


@pytest.mark.parametrize('visible', [False, True])
def test_no_acquisition_by_360_cannot_start_or_renew_approach(tmp_path, monkeypatch, visible):
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch,
        pictures=lambda stage: 0 if stage and visible else None, jumps={1: 360.01})
    assert r['state'] == 'SEARCH_TIMEOUT' and r['reason'] == 'find_marvin_search_timeout'
    assert timing(r)['first_acquired_monotonic_seconds'] is None
    assert timing(r)['approach_deadline_monotonic'] is None
    assert len(commands) == r['search_turns'] == 1 and r['completed_forward_actions'] == 0
    assert r['stop_result']['ok']


@pytest.mark.parametrize('jump', [299.3, 300.2])
def test_approach_expiry_or_full_command_not_fitting_stops_without_extra_action(tmp_path, monkeypatch, jump):
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch, jumps={1: jump})
    assert r['state'] == 'APPROACH_TIMEOUT' and r['reason'] == 'find_marvin_approach_timeout'
    assert timing(r)['approach_deadline_monotonic'] == pytest.approx(start+300.1)
    assert len(commands) == r['actions_executed'] == r['completed_forward_actions'] == 1
    assert r['stop_result']['ok'] and r['target_identified'] and not r['approach_complete']


def test_repeated_loss_and_reacquisition_never_renews_approach(tmp_path, monkeypatch):
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch,
        pictures=lambda stage: None if stage in (1, 3) else 0,
        jumps={1: 50., 2: 60., 3: 100., 4: 120., 5: 300.2})
    t = timing(r)
    assert r['state'] == 'APPROACH_TIMEOUT', r['reason']
    assert t['first_acquired_monotonic_seconds'] == pytest.approx(start+.1)
    assert t['approach_deadline_monotonic'] == pytest.approx(start+300.1)
    assert r['search_turns'] == 2 and r['completed_forward_actions'] == 3
    assert r['actions_executed'] == len(commands) == 5
    assert [c['request']['angular_z'] for c in commands] == [0., .80, 0., .80, 0.]
    assert len(r['reacquisition_history']) >= 2


@pytest.mark.parametrize('approach_seconds', [300., 360.])
def test_absolute_660_ceiling_is_enforced_after_late_acquisition(tmp_path, monkeypatch, approach_seconds):
    # The360s setting is test-only fault injection to exercise the independent
    # absolute ceiling even if a future edit incorrectly lengthens approach.
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch,
        pictures=lambda stage: None if stage == 0 else 0,
        jumps={1: 359.5, 2: 660.01}, approach_seconds=approach_seconds)
    t = timing(r)
    assert r['state'] == 'APPROACH_TIMEOUT'
    assert t['mission_deadline_monotonic'] == min(t['approach_deadline_monotonic'], start+660.)
    assert t['absolute_mission_deadline_monotonic'] == start+660.
    if approach_seconds == 360.:
        assert t['mission_deadline_monotonic'] == start+660. < t['approach_deadline_monotonic']
    assert len(commands) == r['actions_executed'] == 2
    assert r['search_turns'] == r['completed_forward_actions'] == 1
    assert r['stop_result']['ok']


@pytest.mark.parametrize('phase', ['search', 'approach'])
def test_STOP_wins_over_simultaneous_phase_deadline(tmp_path, monkeypatch, phase):
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch,
        pictures=lambda stage: None if phase == 'search' else 0,
        jumps={1: 360.01 if phase == 'search' else 300.2}, stop_at=1)
    assert r['state'] == 'STOPPED' and r['behavior'] == 'STOP'
    assert len(commands) == 1 and r['robot_result']['ok']


@pytest.mark.parametrize('duplicate_at', [None, 200.])
def test_execution_delay_and_duplicate_submission_do_not_restart_admission(tmp_path, monkeypatch, duplicate_at):
    r, commands, observations, start = timed_mission(tmp_path, monkeypatch,
        admission_delay=361. if duplicate_at is None else 161., duplicate_at=duplicate_at)
    assert r['state'] == 'SEARCH_TIMEOUT' and not commands
    assert timing(r)['admitted_monotonic_seconds'] == start
    assert timing(r)['search_deadline_monotonic'] == start+360.
    assert r['actions_executed'] == 0 and r['stop_result']['ok']


def test_queued_mission_keeps_original_admission_time(tmp_path, monkeypatch):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch)
    rt.submit_intent(dict(intent='MOVE_FORWARD'))
    admitted = time.monotonic()
    mission = rt.submit_intent(INTENT)
    assert mission.status == 'QUEUED'
    clock[0] += 361_000_000_000
    rt.mission_manager.cancel_active_mission()
    r = rt.run_once()
    assert r['state'] == 'SEARCH_TIMEOUT' and not motions(events)
    assert timing(r)['admitted_monotonic_seconds'] == admitted
    assert r['actions_executed'] == 0


@pytest.mark.parametrize('invalid', [None, float('nan'), float('inf'), 1e20])
def test_missing_or_invalid_admission_anchor_fails_closed(tmp_path, monkeypatch, invalid):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch)
    mission = rt.submit_intent(INTENT)
    mission._marvin_apriltag_admitted_monotonic_seconds = invalid
    r = rt.run_once()
    assert r['state'] == 'BLOCKED' and r['reason'] == 'find_marvin_admission_time_unverified'
    assert not motions(events) and r['stop_result']['ok']


RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/apriltag/mission-aa8870ba-timing.json').read_text())


def replay_retained_mission(tmp_path, monkeypatch, *, entry_delay=1.552):
    """Replay retained observations at original relative receipt times.

    The exact admission monotonic was not retained. entry_delay brackets its
    second-resolution lifecycle timestamp. No future observation is invented.
    Native transport is fake; original command axes/durations are compared.
    """
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch)
    (tmp_path/'tag-calibration.json').write_text(json.dumps(RETAINED['calibration']))
    original_entry = RETAINED['old_execution_entry_monotonic']
    admission = original_entry-entry_delay
    replay_clock = [admission]
    monkeypatch.setattr('runtime.time.monotonic', lambda: replay_clock[0])
    source_rows = copy.deepcopy(RETAINED['rows'])
    reads, commands = [], []
    credited_search_radians = [0.]
    def restore(value):
        if isinstance(value, dict):
            result = {k:(int(v) if k.endswith('source_frame_stamp_ns') and isinstance(v,str) else restore(v))
                for k,v in value.items()}
            if 'family' in result and 'marker_id' in result:
                result['arrival_reference'] = copy.deepcopy(RETAINED['calibration'])
            return result
        if isinstance(value, list):return [restore(v) for v in value]
        return value
    def read(**kwargs):
        index = len(reads)
        if index >= len(source_rows):
            replay_clock[0] = RETAINED['old_terminal_monotonic']
            reads.append(dict(retained_evidence_ends=True, at=time.monotonic()))
            raise ValueError('retained_mission_observations_end_here')
        observation = restore(source_rows[index]['observation'])
        now = observation['received_monotonic_seconds']
        assert now >= time.monotonic()
        replay_clock[0] = now
        observer = b._marvin_apriltag_observer
        observer.last_stamp = observation['source_frame_stamp_ns']
        observation['reason'] = observation.get('perception_reason')
        reads.append(dict(index=index,at=time.monotonic(),identity=observation['identity_confirmed']))
        return dict(preview_result=observation)
    b.observe_find_marvin_v2 = read
    b.reacquire_find_marvin_v2 = read
    rt._marvin_search_yaw_sample = lambda: None
    request = rt.robot_client._request
    def transport(method,path,payload=None):
        if path == '/motion':
            index = len(commands)
            expected = copy.deepcopy(source_rows[index]['expected_motion'])
            # Retained camera/timing input; proposed SEARCH/ALIGNMENT yaw differs.
            if source_rows[index]['state'] == 'SEARCHING':
                assert expected['linear_x'] == 0. and expected['angular_z'] == .25
                expected['angular_z'] = .80 if credited_search_radians[0] < math.tau else .60
                assert payload['motion_context'] == 'find_marvin_apriltag_search_supervised'
            elif expected['angular_z']:
                expected['angular_z'] = .40 if expected['angular_z'] > 0 else -.40
                assert payload['motion_context'] == 'find_marvin_apriltag_alignment_supervised'
            assert {k:payload.get(k, 0.) for k in expected} == expected
            commands.append(copy.deepcopy(payload))
            result = request(method,path,payload)
            if source_rows[index]['state'] == 'SEARCHING':
                assert result['evidence_valid'] and result['completed_progress_credit']
                credited_search_radians[0] += payload['angular_z']*payload['duration']
            replay_clock[0] += payload['duration']
            return result
        return request(method,path,payload)
    rt.robot_client._request = transport
    rt.submit_intent(INTENT)
    replay_clock[0] = original_entry
    result = rt.run_once()
    return result, commands, reads, admission


@pytest.mark.parametrize('entry_delay', [.552, 1.552])
def test_retained_aa8870ba_gets_full_300_second_approach_without_invented_success(tmp_path, monkeypatch, entry_delay):
    r, commands, reads, start = replay_retained_mission(tmp_path, monkeypatch, entry_delay=entry_delay)
    assert len(commands) == r['actions_executed'] == 75
    assert r['search_turns'] == 64 and r['completed_forward_actions'] == 4
    assert [row['state'] for row in r['history']] == [row['state'] for row in RETAINED['rows']]
    t = timing(r)
    acquired_relative_to_old_entry = t['first_acquired_monotonic_seconds']-start-entry_delay
    assert acquired_relative_to_old_entry == pytest.approx(279.678243767)
    assert t['approach_deadline_monotonic']-t['first_acquired_monotonic_seconds'] == 300.
    assert t['mission_deadline_monotonic'] <= start+660.
    assert reads[-1]['retained_evidence_ends']
    remaining = t['mission_deadline_monotonic']-reads[-1]['at']
    assert remaining == pytest.approx(279.434558639, abs=.001)
    # The finite historical trace stops here; it proves extra available budget,
    # not subsequent physical progress or a successful unrecorded arrival.
    assert r['state'] == 'REVERIFY_REQUIRED' and r['reason'] != 'find_marvin_search_timeout'
    assert r['target_identified'] and not r['approach_complete'] and r['stop_result']['ok']
    (tmp_path/'retained-replay.json').write_text(json.dumps(dict(
        state=r['state'],reason=r['reason'],commands=len(commands),search_turns=r['search_turns'],
        forward_actions=r['completed_forward_actions'],entry_delay_assumption_s=entry_delay,
        first_acquisition_from_old_entry_s=acquired_relative_to_old_entry,
        old_remaining_at_acquisition_s=300.-acquired_relative_to_old_entry,
        new_remaining_at_acquisition_s=300.,remaining_at_retained_trace_end_s=remaining,
        timing=t,arrival_claimed=r['approach_complete'],evidence_limit='No observations beyond historical mission end.'
    ),indent=2)+'\n')
