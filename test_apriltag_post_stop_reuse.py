"""Post-STOP continuity only; fake transport/clock and decoded retained geometry.

The source clock is deliberately unrelated to the local STOP clock. The existing
barrier discards the relay cache sampled after STOP and requires source advance.
Timing assertions are deterministic software examples, not physical measurements.
"""
import copy

import pytest

from marvin_apriltag import tag_identity_valid
from test_apriltag_post_stop_window import stationary
from test_marvin_apriltag import offline


def test_advanced_positive_seed_needs_only_one_new_frame(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch, [{}, {}, {}])
    p = read()
    assert tag_identity_valid(p)
    assert len(calls) == 3 and decoded == [11, 12]
    assert [t['source_frame_stamp_ns'] for t in p['apriltag_support']] == [11, 12]
    assert clock.now == pytest.approx(100.15)
    assert b._marvin_apriltag_stopped_at is None


def test_cache_newer_than_pre_action_is_still_never_identity(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch,
        [dict(stamp=200), dict(stamp=200), dict(stamp=201), dict(stamp=202)])
    p = read()
    assert tag_identity_valid(p) and decoded == [201, 202]
    assert len(calls) == 4


@pytest.mark.parametrize('seed', [dict(valid=False), dict(wrong_id=True)])
def test_invalid_seed_falls_back_to_two_new_valid_frames(monkeypatch, seed):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch,
        [{}, seed, {}, {}])
    p = read()
    assert tag_identity_valid(p) and len(calls) == 4
    assert p['identity_source_frame_stamp_ns'] == 12
    assert [t['source_frame_stamp_ns'] for t in p['apriltag_support']] == [12, 13]
    assert not p['apriltag_pair_reacquired']  # Invalid seed is not an observation.


def test_seed_alone_and_duplicate_successor_cannot_authorize_motion(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch,
        [{}, {}, dict(stamp=11)], tail='cached')
    with pytest.raises(ValueError, match='apriltag_new_camera_frame_timeout'):
        read()
    assert decoded == [11]
    assert b._marvin_apriltag_stopped_at == 100.
    assert clock.now == pytest.approx(103.)


def test_successor_must_advance_beyond_seed_even_if_valid(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch,
        [{}, {}, dict(stamp=10), dict(stamp=11), dict(stamp=12)])
    p = read()
    assert tag_identity_valid(p) and decoded == [11, 12]
    assert len(calls) == 5


def test_seed_expires_while_waiting_for_successor_requires_two_later_frames(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch,
        [{}, {}, dict(elapsed=1.2), {}, {}])
    p = read()
    assert tag_identity_valid(p)
    assert p['identity_source_frame_stamp_ns'] == 12
    assert len(calls) == 4  # The stale seed was replaced, not paired.
    assert all(clock.now-t['received_monotonic_seconds'] < .2 for t in p['apriltag_support'])


def test_slow_seed_decode_does_not_extend_shared_deadline(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch,
        [{}, {}, {}, {}], deadline=100.2)
    native = observer.detector.detect
    def slow(frame):
        result = native(frame)
        clock.now += .11
        return result
    observer.detector.detect = slow
    with pytest.raises(ValueError, match='apriltag_new_camera_frame_timeout'):
        read()
    assert len(calls) == 2 and decoded == [11]
    assert clock.now < 100.3 and b._marvin_apriltag_stopped_at == 100.


@pytest.mark.parametrize('at', [0, 1, 2, 3])
@pytest.mark.parametrize('fault', ['stop', 'ownership'])
def test_stop_and_ownership_checked_through_seed_and_successor(monkeypatch, at, fault):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch, [{}]*4)
    def guard():
        if len(calls) >= at:
            raise RuntimeError(fault)
    b._strict_v2_current_execution_guard = lambda: guard
    with pytest.raises(RuntimeError, match=fault):
        read()
    assert len(calls) == at and b._marvin_apriltag_stopped_at == 100.


def test_direct_observation_without_seed_retains_two_fetches(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch, [{}]*2)
    p = observer.observe()
    assert tag_identity_valid(p) and len(calls) == 2 and decoded == [10, 11]


def test_minimum_source_stamp_cannot_be_bypassed_by_seed(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch, [{}]*4)
    candidate = observer.fetch_frame()
    p = observer.observe(initial_frame=candidate, minimum_stamp=11)
    assert tag_identity_valid(p) and decoded == [12, 13]


def test_stale_seed_falls_back_to_two_fresh_observations(monkeypatch):
    b, observer, clock, calls, decoded, read = stationary(monkeypatch, [{}]*3)
    candidate = observer.fetch_frame()
    candidate.tag = copy.deepcopy(candidate.tag)
    candidate.tag.update(valid=False, reason='apriltag_camera_frame_stale_or_unidentified',
        received_monotonic_seconds=clock.now-2)
    candidate.received_monotonic_seconds = clock.now-2
    p = observer.observe(initial_frame=candidate)
    assert tag_identity_valid(p)
    assert [t['source_frame_stamp_ns'] for t in p['apriltag_support']] == [11, 12]


@pytest.mark.parametrize('center,decision', [(100, 'TURN_LEFT'), (320, 'FORWARD'), (550, 'TURN_RIGHT')])
def test_next_action_uses_newer_observation_geometry(monkeypatch, center, decision):
    from test_find_marvin_runtime import _v2_runtime
    b, observer, clock, calls, decoded, read = stationary(monkeypatch, [{}]*3)
    native = observer.detector.detect
    def detect(frame):
        tag = native(frame)
        new_center = 320 if frame.source_frame_stamp_ns == 11 else center
        dx = new_center-tag['center_x']
        tag['center_x'] += dx
        for corner in tag['corners']:
            corner[0] += dx
        for key in ('x1', 'x2'):
            tag['bbox'][key] += dx
        return tag
    observer.detector.detect = detect
    p = read()
    assert tag_identity_valid(p)
    rt, _ = _v2_runtime(p)
    assert rt.observe_find_marvin_v2()['controller']['decision'] == decision
