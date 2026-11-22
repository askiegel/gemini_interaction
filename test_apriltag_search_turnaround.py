"""Fake monotonic clock/camera only; no physical turnaround claim."""
import pytest
from test_apriltag_post_stop_window import stationary
from marvin_apriltag import tag_identity_valid


def search_window(monkeypatch, specs, **kw):
    values = stationary(monkeypatch, specs, **kw)
    b, _, clock, *_ = values
    b.mark_strict_v2_action_stopped(1, clock.now, search_completed=True)
    return values


def test_only_completed_search_shortens_shared_camera_barrier_budget(monkeypatch):
    b, _, clock, _, _, read = search_window(monkeypatch, [dict(valid=False)]*2)
    result = read()
    assert result['target_absence_confirmed'] and not result['identity_confirmed']
    assert clock.now == pytest.approx(100.2)
    assert b._marvin_apriltag_stopped_at is None and not b._marvin_apriltag_post_search
    # A later forward/alignment STOP still uses its original three seconds.
    b.mark_strict_v2_action_stopped(result['source_frame_stamp_ns'], clock.now)
    started = clock.now
    assert read()['target_absence_confirmed']
    assert clock.now-started == pytest.approx(3., abs=.05)


def test_two_current_id0_observations_leave_search_without_waiting(monkeypatch):
    b, _, clock, calls, decoded, read = search_window(monkeypatch, [{}, {}, {}])
    result = read()
    assert tag_identity_valid(result) and not result['target_absence_confirmed']
    assert clock.now == pytest.approx(100.15)
    assert decoded == [11, 12] and len(calls) == 3


@pytest.mark.parametrize('fault', ['stale', 'frozen', 'mixed'])
def test_shorter_window_does_not_turn_unknown_camera_evidence_into_absence(monkeypatch, fault):
    specs = [{}, {}] + ([dict(age=2)]*2 if fault=='stale' else
        [dict(valid=False), {}] if fault=='mixed' else [dict(stamp=11)]*2)
    b, _, clock, _, _, read = search_window(monkeypatch, specs, tail='cached')
    if fault == 'frozen':
        with pytest.raises(ValueError, match='apriltag_new_camera_frame_timeout'): read()
    else:
        result = read()
        assert not result['target_absence_confirmed'] and not tag_identity_valid(result)
    assert clock.now == pytest.approx(101.5, abs=.05)


@pytest.mark.parametrize('fault', ['STOP', 'ownership_lost'])
@pytest.mark.parametrize('after', [0, 1, 5])
def test_stop_and_ownership_interrupt_shorter_window(monkeypatch, fault, after):
    # Keep evidence insufficient until the requested preemption point, even
    # though sufficient SEARCH evidence can now return before five fetches.
    b, _, clock, calls, _, read = search_window(monkeypatch,
        [dict(valid=False)]*2+[dict(stamp=11)]*4, tail='cached')
    def guard():
        if len(calls) >= after: raise RuntimeError(fault)
    b._strict_v2_current_execution_guard = lambda: guard
    with pytest.raises(RuntimeError, match=fault): read()
    assert len(calls) == after and clock.now < 101.5


def test_mission_deadline_is_not_extended(monkeypatch):
    b, _, clock, _, _, read = search_window(monkeypatch, [dict(valid=False)]*2, deadline=100.5)
    assert read()['target_absence_confirmed']
    assert clock.now <= 100.5


def test_slow_camera_never_extends_deadline_or_authorizes_expired_identity(monkeypatch):
    b, _, clock, _, _, read = search_window(monkeypatch,
        [{}, {}, dict(elapsed=2.)], tail='cached')
    result = read()
    assert not result['identity_confirmed'] and not result['target_absence_confirmed']
    assert not tag_identity_valid(result)


def test_runtime_marks_only_successful_camera_search_for_shorter_window(tmp_path, monkeypatch):
    from test_apriltag_continuous_search import scenario
    from behavior_manager import BehaviorManager
    original = BehaviorManager.mark_strict_v2_action_stopped
    recorded = []
    def mark(self, stamp, stopped_at, **kw):
        recorded.append(kw.get('search_completed', False))
        return original(self, stamp, stopped_at, **kw)
    monkeypatch.setattr(BehaviorManager, 'mark_strict_v2_action_stopped', mark)
    r, out, payloads = scenario(tmp_path, monkeypatch, target=3)
    assert r['state']=='SAFE_APPROACH_COMPLETE' and r['search_turns']==3
    assert recorded == [True, True, True, False]
    assert len(payloads)==4 and out['actions_executed']==4


def test_retained_gap_replay_only_removes_observation_budget():
    import json
    from pathlib import Path
    path=Path(__file__).parent/'test_fixtures/apriltag/search-pause-retained.json'
    data=json.loads(path.read_text())
    assert data['source_mission']=='mission-0bd8fd97'
    assert data['source_search_speed_rad_s']==.4
    gaps=[a['stop_ack_to_next_start_seconds'] for a in data['pairs']]
    assert len(gaps)==36
    # Same observed overhead, counterfactual 1.5s camera window. Not physical evidence.
    predicted=[g-3.+1.5 for g in gaps]
    assert all(1.8 < x < 2.2 for x in predicted)
