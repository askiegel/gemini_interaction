"""Native refusal prefix, hypothetical fresh continuations; no network or ROS."""
import copy
import json
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from behavior_manager import BehaviorManager
from marvin_apriltag import AprilTagObserver, tag_identity_valid
from test_marvin_apriltag import offline

RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/apriltag/search-premature-retained.json').read_text())


class Clock:
    def __init__(self): self.now = 100.; self.sleeps = []
    def monotonic(self): return self.now
    def sleep(self, seconds):
        assert 0 < seconds <= .05
        self.sleeps.append(seconds)
        self.now += seconds


def stationary(monkeypatch, specs, *, tail='negative', deadline=None):
    clock = Clock()
    monkeypatch.setattr('time.monotonic', clock.monotonic)
    monkeypatch.setattr('time.sleep', clock.sleep)
    calls, decoded = [], []
    last = [None]
    def fetch():
        i = len(calls); calls.append(clock.now)
        if i < len(specs): spec = specs[i]
        elif tail == 'cached': return last[0]
        else: spec = dict(valid=False)
        clock.now += spec.get('elapsed', .05)
        if spec.get('cached'): return last[0]
        t = copy.deepcopy(RETAINED['initial_positive_pair'][0] if spec.get('valid', True)
            else RETAINED['first_negative_pair'][0])
        stamp = spec.get('stamp', 10+i)
        t.update(source_frame_stamp_ns=stamp,
            received_monotonic_seconds=clock.now-spec.get('age', 0))
        if spec.get('wrong_id'):
            t.update(valid=False, marker_id=None, detected_ids=[1], reason='apriltag_id0_absent')
        last[0] = SimpleNamespace(source_frame_stamp_ns=stamp,
            received_monotonic_seconds=t['received_monotonic_seconds'], tag=t)
        return last[0]
    observer = AprilTagObserver(fetch, calibration={}, poll_seconds=.05)
    observer.last_stamp = 1
    def detect(frame):
        decoded.append(frame.source_frame_stamp_ns)
        return copy.deepcopy(frame.tag)
    observer.detector.detect = detect
    b = BehaviorManager.__new__(BehaviorManager)
    b._marvin_target_mode = 'apriltag'
    b._marvin_apriltag_observer = observer
    b._marvin_v2_tracker_episode_lock = threading.Lock()
    b._marvin_v2_tracker_episode = None
    b._strict_v2_current_execution_guard = lambda: None
    b.mark_strict_v2_action_stopped(1, clock.now)
    def observe(): return b._observe_marvin_apriltag(deadline=deadline)['preview_result']
    return b, observer, clock, calls, decoded, observe


def test_cached_source_is_discarded_and_negative_advanced_seed_cannot_establish_absence(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch,
        [dict(valid=False), dict(valid=False), {}, {}])
    p = read()
    assert p['identity_confirmed'] and tag_identity_valid(p)
    assert decoded == [11, 12, 13]  # Cache excluded; invalid seed cannot support a pair.
    assert p['identity_source_frame_stamp_ns'] == 12 and p['source_frame_stamp_ns'] == 13
    assert b._marvin_apriltag_stopped_at is None and clock.now < 103.


def test_negative_pair_waits_for_later_fresh_pair(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch,
        [{}, {}, dict(valid=False), dict(valid=False), {}, {}])
    p = read()
    assert p['identity_confirmed'] and p['apriltag_pair_reacquired']
    assert not p['target_absence_confirmed'] and len(calls) == 6
    assert p['identity_source_frame_stamp_ns'] == 14
    assert clock.now < 103. and tag_identity_valid(p)


def test_persistent_fresh_absence_uses_full_shared_window(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch,
        [dict(valid=False)]*2)
    p = read()
    assert p['target_absence_confirmed'] and not p['identity_confirmed']
    assert clock.now == pytest.approx(103., abs=.05)
    assert not clock.sleeps and len(calls) < 80  # Only cached sources need polling.


def test_each_completed_action_requires_a_new_baseline_and_pair(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch, [{}]*8)
    first = read(); stopped = clock.now
    b.mark_strict_v2_action_stopped(first['source_frame_stamp_ns'], stopped)
    second = read()
    assert first['identity_confirmed'] and second['identity_confirmed']
    assert decoded == [11, 12, 14, 15]
    assert second['identity_source_frame_stamp_ns'] > first['source_frame_stamp_ns']
    assert clock.now < stopped+3.


@pytest.mark.parametrize('fault', ['stale', 'duplicate', 'wrong_id'])
def test_invalid_evidence_never_authorizes_pursuit(monkeypatch, fault):
    specs = [{}, {}]
    if fault == 'stale': specs += [dict(age=2)]*2
    elif fault == 'duplicate': specs += [dict(stamp=11)]*2
    else: specs += [dict(wrong_id=True)]*2
    b, o, clock, calls, decoded, read = stationary(monkeypatch, specs, tail='cached')
    if fault == 'duplicate':
        with pytest.raises(ValueError, match='apriltag_new_camera_frame_timeout'): read()
    else:
        p = read()
        assert not p['identity_confirmed'] and not p['target_absence_confirmed']
        assert not tag_identity_valid(p)


def test_frozen_camera_cannot_authorize_search_from_expired_negatives(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch,
        [{}, {}, dict(valid=False), dict(valid=False)], tail='cached')
    p = read()
    assert not p['identity_confirmed'] and not p['target_absence_confirmed']
    assert clock.now == pytest.approx(103.)


@pytest.mark.parametrize('at', [0, 1, 3])
@pytest.mark.parametrize('fault', ['stop', 'ownership'])
def test_preemption_checks_cover_baseline_fetch_and_stationary_wait(monkeypatch, at, fault):
    b, o, clock, calls, decoded, read = stationary(monkeypatch,
        [dict(valid=False)]*4)
    def guard():
        if len(calls) >= at: raise RuntimeError(fault)
    b._strict_v2_current_execution_guard = lambda: guard
    with pytest.raises(RuntimeError, match=fault): read()
    assert len(calls) == at and clock.now < 100.3
    assert b._marvin_apriltag_stopped_at == 100.


def test_baseline_and_observation_share_external_deadline(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch,
        [dict(valid=False)]*2, deadline=100.5)
    p = read()
    assert p['target_absence_confirmed']
    assert clock.now == pytest.approx(100.5, abs=.05)


def test_baseline_does_not_extend_deadline_when_camera_never_advances(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch, [{}], tail='cached')
    with pytest.raises(ValueError, match='apriltag_new_camera_frame_timeout'): read()
    assert not decoded and clock.now == pytest.approx(103.)


def test_baseline_rejects_receipt_from_before_recorded_stop(monkeypatch):
    b, o, clock, calls, decoded, read = stationary(monkeypatch, [dict(age=2)])
    with pytest.raises(ValueError, match='camera_local_receipt_invalid'): read()
    assert not decoded and clock.now < 100.1


def test_retained_negative_prefix_is_no_longer_an_immediate_search_decision(monkeypatch):
    # These two negative source identities are historical. New valid suffixes
    # below are explicitly hypothetical: the mission did not retain that interval.
    b, o, clock, calls, decoded, read = stationary(monkeypatch,
        [dict(valid=False, stamp=t['source_frame_stamp_ns'])
         for t in RETAINED['first_negative_pair']] +
        [dict(stamp=RETAINED['first_negative_pair'][-1]['source_frame_stamp_ns']+n)
         for n in (1, 2)])
    p = read()
    assert p['identity_confirmed'] and len(calls) == 4
    assert decoded[0] == RETAINED['first_negative_pair'][-1]['source_frame_stamp_ns']
    assert p['identity_source_frame_stamp_ns'] > decoded[0]


def test_full_mission_reacquisition_prevents_extra_search_and_keeps_credit(tmp_path, monkeypatch):
    from test_marvin_apriltag import tag_mission_bundle, visual_calibration, frame, image
    from test_find_marvin_closed_loop import motions
    rt, b, robot, events, ticks = tag_mission_bundle(tmp_path, monkeypatch, search=True)
    native = b.set_marvin_target_mode
    state = dict(step=-1, frames=0)
    def fetch():
        step = len(motions(events))
        if state['step'] != step: state.update(step=step, frames=0)
        state['frames'] += 1
        # Following the first forward, two cache/baseline frames and two
        # negative observations precede a valid pair within the same window.
        missing = step == 1 and state['frames'] <= 4
        ticks[0] += 50_000_000
        return frame(image(marker=None if missing else 0,
            size=60 if step == 0 else 130), stamp=ticks[0])
    def select(mode):
        native(mode)
        if mode == 'apriltag':
            b._marvin_apriltag_observer = AprilTagObserver(fetch, calibration=visual_calibration())
    b.set_marvin_target_mode = select
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    result = rt.run_once()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    assert result['completed_forward_actions'] == result['actions_executed'] == 1
    assert result['search_turns'] == 0 and len(motions(events)) == 1


def test_reacquisition_after_search_stops_further_turns_and_replans(tmp_path, monkeypatch):
    from test_marvin_apriltag import tag_mission_bundle, visual_calibration, frame, image
    from test_find_marvin_closed_loop import motions
    rt, b, robot, events, ticks = tag_mission_bundle(tmp_path, monkeypatch)
    native = b.set_marvin_target_mode
    state = dict(step=-1, frames=0)
    def fetch():
        step = len(motions(events))
        if state['step'] != step: state.update(step=step, frames=0)
        state['frames'] += 1
        # After SEARCH, ID0 appears before a sufficient negative pair is ready.
        # No minimum SEARCH dwell may be assumed by this reacquisition test.
        missing = step == 1 or step == 2 and state['frames'] <= 2
        ticks[0] += 50_000_000
        return frame(image(marker=None if missing else 0, center=400 if step == 0 else 320,
            size=130 if step >= 3 else 60), stamp=ticks[0])
    def select(mode):
        native(mode)
        if mode == 'apriltag':
            b._marvin_apriltag_observer = AprilTagObserver(fetch, calibration=visual_calibration())
    b.set_marvin_target_mode = select
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    result = rt.run_once()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    assert result['completed_forward_actions'] == 2 and result['search_turns'] == 1
    assert result['actions_executed'] == len(motions(events)) == 3
    assert [m[0] for m in motions(events)] == ['forward', 'turn', 'forward']
    assert motions(events)[1][1] == 'LEFT'
