"""Offline clock/camera tests; no inference of measured physical improvement."""
import pytest
from test_apriltag_search_turnaround import search_window
from test_apriltag_post_stop_window import stationary
from marvin_apriltag import tag_identity_valid


def test_search_returns_first_sufficient_negative_pair_without_minimum_dwell(monkeypatch):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,[dict(valid=False)]*2)
    result=read()
    assert result['target_absence_confirmed'] and not result['identity_confirmed']
    assert clock.now == pytest.approx(100.2)
    assert len(calls) == 4 and decoded == [11,12,13]
    assert not clock.sleeps
    assert len(result['apriltag_support'])==2
    assert result['apriltag_support'][0]['source_frame_stamp_ns'] < result['source_frame_stamp_ns']


def test_slow_required_frames_can_use_existing_full_deadline(monkeypatch):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,
        [dict(valid=False,elapsed=.2)]*5)
    result=read()
    assert result['target_absence_confirmed']
    assert 100.8 <= clock.now < 101.5
    assert len(calls)==4 and decoded==[11,12,13]
    assert all(clock.now-t['received_monotonic_seconds']<=.3 for t in result['apriltag_support'])


@pytest.mark.parametrize('late', [False,True])
def test_current_id0_pair_interrupts_before_or_after_early_absence_bound(monkeypatch,late):
    specs=([{},dict(valid=False),dict(elapsed=.4),{}] if late else [{},{},{}])
    b,o,clock,calls,decoded,read=search_window(monkeypatch,specs)
    result=read()
    assert result['identity_confirmed'] and tag_identity_valid(result)
    assert not result['target_absence_confirmed']
    assert clock.now < 101.5
    if late: assert clock.now > 100.5
    else: assert clock.now==pytest.approx(100.15)


def test_cached_seed_and_two_new_negatives_remain_required(monkeypatch):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,
        [dict(valid=False,elapsed=.2)]*2+[dict(valid=False,stamp=11)]*2,
        tail='cached')
    # The advanced negative seed remains ineligible to seed an absence pair.
    with pytest.raises(ValueError,match='apriltag_new_camera_frame_timeout'):read()
    assert decoded==[11] and clock.now==pytest.approx(101.5,abs=.05)


def test_stale_negative_pair_at_early_bound_never_authorizes_search(monkeypatch):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,
        [dict(valid=False,age=0)]*2+[dict(valid=False,age=2)]*5,tail='cached')
    result=read()
    assert not result['target_absence_confirmed'] and not result['identity_confirmed']
    assert clock.now==pytest.approx(101.5,abs=.05)


@pytest.mark.parametrize('deadline',[100.35,100.7])
def test_external_deadline_still_caps_observation(monkeypatch,deadline):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,[dict(valid=False)]*2,deadline=deadline)
    assert read()['target_absence_confirmed']
    assert clock.now<=deadline+.05


@pytest.mark.parametrize('fault',['STOP','ownership'])
def test_preemption_after_early_bound_during_slow_fetch(monkeypatch,fault):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,[dict(valid=False,elapsed=.2)]*5)
    def guard():
        if clock.now>=100.5:raise RuntimeError(fault)
    b._strict_v2_current_execution_guard=lambda:guard
    with pytest.raises(RuntimeError,match=fault):read()
    assert len(calls)==3 and not decoded[1:]


def test_forward_and_alignment_reacquisition_keep_three_second_negative_window(monkeypatch):
    b,o,clock,calls,decoded,read=stationary(monkeypatch,[dict(valid=False)]*2)
    assert read()['target_absence_confirmed']
    assert clock.now==pytest.approx(103.,abs=.05)


@pytest.mark.parametrize('bound',[float('nan'),float('inf'),True,'0.5',-.1])
def test_invalid_early_bound_refuses_without_camera_fetch(monkeypatch,bound):
    b,o,clock,calls,decoded,read=stationary(monkeypatch,[{}]*3)
    with pytest.raises(ValueError,match='apriltag_search_observation_bound_invalid'):
        o.observe(wait_before_search=True,absence_after=bound)
    assert not calls


def test_full_mission_acquisition_prevents_any_further_search(tmp_path,monkeypatch):
    from test_apriltag_continuous_search import scenario
    result,out,payloads=scenario(tmp_path,monkeypatch,target=2)
    assert result['state']=='SAFE_APPROACH_COMPLETE' and result['search_turns']==2
    assert [p['angular_z'] for p in payloads]==[.8,.8,0.]
    assert out['actions_executed']==3 and out['stop_result']['ok']


def test_latest_retained_native_gap_counterfactual_is_conditional():
    import json
    from pathlib import Path
    data=json.loads((Path(__file__).parent/'test_fixtures/apriltag/search-one-second-retained.json').read_text())
    assert data['source_mission']=='mission-dae18404' and data['outcome']=='SAFE_APPROACH_COMPLETE'
    assert data['action_counts']==dict(SEARCH_LEFT=9,TURN_LEFT=4,FORWARD=17)
    for row in data['rows']:
        assert row['stop_to_start_s']==pytest.approx((row['next_start_ns']-row['native_stop_ack_ns'])/1e9)
        assert row['predicted_gap_if_one_second_less_negative_processing_s']==pytest.approx(row['stop_to_start_s']-1.)
        assert .79<row['predicted_gap_if_one_second_less_negative_processing_s']<1.02
    assert len(data['rows'])==8 and data['unavailable']
