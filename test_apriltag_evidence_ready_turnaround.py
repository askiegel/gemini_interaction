"""No minimum pause; all source/identity/STOP barriers retained, fake clock only."""
import pytest
from test_apriltag_post_stop_window import stationary
from test_apriltag_search_turnaround import search_window
from marvin_apriltag import tag_identity_valid


def test_forward_already_returns_first_valid_pair_without_waiting(monkeypatch):
    b,o,clock,calls,decoded,read=stationary(monkeypatch,[{}, {}, {}])
    result=read()
    assert tag_identity_valid(result) and clock.now==pytest.approx(100.15)
    assert decoded==[11,12] and len(calls)==3 and not clock.sleeps


@pytest.mark.parametrize('misses',[1,2,4])
def test_forward_reacquisition_does_not_sleep_after_advancing_decoded_misses(monkeypatch,misses):
    b,o,clock,calls,decoded,read=stationary(monkeypatch,
        [{}, {}]+[dict(valid=False)]*misses+[{}, {}])
    result=read()
    assert tag_identity_valid(result) and not result['target_absence_confirmed']
    assert clock.now-100.==pytest.approx(len(calls)*.05)
    assert not clock.sleeps and len(calls)==misses+4
    assert result['identity_source_frame_stamp_ns']==10+len(calls)-2


def test_cached_source_still_polls_and_never_becomes_new_evidence(monkeypatch):
    b,o,clock,calls,decoded,read=stationary(monkeypatch,[{}, {},dict(stamp=11)],tail='cached')
    with pytest.raises(ValueError,match='apriltag_new_camera_frame_timeout'):read()
    assert decoded==[11] and clock.now==pytest.approx(103.)
    assert clock.sleeps and len(calls)<80


def test_search_requires_baseline_and_two_new_negatives_even_without_dwell(monkeypatch):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,[dict(valid=False)]*4)
    result=read()
    assert result['target_absence_confirmed'] and not result['identity_confirmed']
    assert clock.now==pytest.approx(100.2) and decoded==[11,12,13]
    assert [t['source_frame_stamp_ns'] for t in result['apriltag_support']]==[12,13]
    assert not clock.sleeps and len(calls)==4


@pytest.mark.parametrize('fault',['STOP','ownership'])
def test_preemption_between_fresh_miss_and_next_fetch(monkeypatch,fault):
    b,o,clock,calls,decoded,read=stationary(monkeypatch,[{}, {},dict(valid=False),{},{}])
    def guard():
        if len(calls)>=3:raise RuntimeError(fault)
    b._strict_v2_current_execution_guard=lambda:guard
    with pytest.raises(RuntimeError,match=fault):read()
    assert len(calls)==3 and not clock.sleeps
    assert b._marvin_apriltag_stopped_at==100.


def test_invalid_decode_keeps_existing_bounded_polling(monkeypatch):
    b,o,clock,calls,decoded,read=stationary(monkeypatch,[{}, {},dict(valid=False),{},{}])
    detect=o.detector.detect
    def invalid(frame):
        t=detect(frame)
        if t['source_frame_stamp_ns']==12:t.update(decode_completed=False,reason='apriltag_camera_decode_invalid')
        return t
    o.detector.detect=invalid
    assert tag_identity_valid(read()) and clock.sleeps==[.05]


def test_search_maximum_still_available_when_source_never_advances(monkeypatch):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,[dict(valid=False)],tail='cached')
    with pytest.raises(ValueError,match='apriltag_new_camera_frame_timeout'):read()
    assert clock.now==pytest.approx(101.5) and clock.sleeps


def test_short_mission_deadline_does_not_allow_partial_camera_evidence(monkeypatch):
    b,o,clock,calls,decoded,read=search_window(monkeypatch,[dict(valid=False)]*4,deadline=100.11)
    with pytest.raises(ValueError,match='apriltag_new_camera_frame_timeout'):read()
    assert clock.now<=100.11+.05


def test_retained_forward_and_search_statistics_are_not_predicted_speedups():
    import json,statistics
    from pathlib import Path
    data=json.loads((Path(__file__).parent/'test_fixtures/apriltag/evidence-ready-turnaround-retained.json').read_text())
    assert data['mission']=='mission-a0077700'
    for mode,count,median in [('FORWARD',6,1.154334344),('SEARCH',14,.979195846)]:
        rows=data[mode]
        assert len(rows)==count
        gaps=[(r['START_ns']-r['STOP_ack_ns'])/1e9 for r in rows]
        assert statistics.median(gaps)==pytest.approx(median)
        assert all(r['camera_span_seconds']<=gap for r,gap in zip(rows,gaps))
    assert sum(x['camera_span_seconds'] for x in data['FORWARD'])==pytest.approx(5.608483318)
    assert 'unretained' in data['limitations']


def test_late_id0_pair_cannot_retroactively_cancel_an_earlier_authorized_search(tmp_path,monkeypatch):
    from test_marvin_apriltag import tag_mission_bundle,visual_calibration,frame,image
    from test_find_marvin_closed_loop import motions
    from marvin_apriltag import AprilTagObserver
    rt,b,robot,events,ticks=tag_mission_bundle(tmp_path,monkeypatch)
    select=b.set_marvin_target_mode;state=dict(step=-1,frames=0)
    def fetch():
        step=len(motions(events))
        if state['step']!=step:state.update(step=step,frames=0)
        state['frames']+=1
        missing=step==1 or step==2 and state['frames']<=4
        ticks[0]+=50_000_000
        return frame(image(marker=None if missing else 0,size=130 if step>=3 else 60),stamp=ticks[0])
    def mode(value):
        select(value)
        if value=='apriltag':b._marvin_apriltag_observer=AprilTagObserver(fetch,calibration=visual_calibration())
    b.set_marvin_target_mode=mode
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert out['state']=='SAFE_APPROACH_COMPLETE' and out['actions_executed']==3
    assert out['completed_forward_actions']==1 and out['search_turns']==2
    assert [m[0] for m in motions(events)]==['forward','turn','turn']
    for row in out['history'][1:]:
        assert row['observation']['target_absence_confirmed']
        assert not row['observation']['identity_confirmed']
    assert len(out['safe_approach_evidence']['visual_frames'])==3 and out['stop_result']['ok']
