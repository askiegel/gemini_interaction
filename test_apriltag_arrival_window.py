"""Retained native candidate; hypothetical fresh camera continuations, fake STOP."""
import copy
import json
from pathlib import Path

import pytest

from marvin_apriltag import AprilTagObserver
from test_marvin_apriltag import offline, arrival_runtime, frame, image
from test_marvin_apriltag_reacquisition import Clock as ObserverClock
from test_marvin_apriltag_visual_reference import reference

RETAINED=json.loads((Path(__file__).parent/'test_fixtures/apriltag/arrival-consistency-retained.json').read_text())


class Clock(ObserverClock):
    def sleep(self,seconds):
        assert 0<seconds<=.05
        self.sleeps.append(seconds);self.now+=seconds


def window(monkeypatch,specs):
    initial=copy.deepcopy(RETAINED['final_observation'])
    clock=Clock(initial['received_monotonic_seconds']+.01)
    monkeypatch.setattr('time.monotonic',clock.monotonic)
    monkeypatch.setattr('time.sleep',clock.sleep)
    rt,_=arrival_runtime();rt.behavior_manager.preview=initial
    rt.behavior_manager._marvin_target_mode='apriltag'
    first=rt.observe_find_marvin_v2();assert rt._marvin_visual_arrival_evidence(first)['candidate']
    state=dict(calls=0,observations=[],last=None)
    floor=first['source_frame_stamp_ns']
    def fetch():
        i=state['calls'];state['calls']+=1
        if i<len(specs):
            s=specs[i]
            if isinstance(s,int)or s is None:s=dict(id=s)
            clock.now+=s.get('elapsed',.05)
            state['last']=frame(image(marker=s.get('id',0),size=s.get('size',160)),
                stamp=s.get('stamp',floor+(i+1)*50_000_000),age=s.get('age',0.))
        return state['last']
    observer=AprilTagObserver(fetch,calibration=reference())
    def newer(**kwargs):
        p=observer.observe(minimum_stamp=kwargs.get('minimum_source_frame_stamp_ns'),
            **({'deadline':kwargs['camera_deadline']}if kwargs.get('camera_deadline')is not None else {}))
        state['observations'].append(copy.deepcopy(p))
        return dict(preview_result=p)
    rt.behavior_manager.reacquire_find_marvin_v2=newer
    return rt,first,clock,state


def test_retained_initial_pair_is_a_candidate_but_not_historical_three_observation_proof(monkeypatch):
    p=RETAINED['final_observation'];clock=Clock(p['received_monotonic_seconds']+.01)
    monkeypatch.setattr('time.monotonic',clock.monotonic)
    rt,_=arrival_runtime()
    assert rt._marvin_visual_arrival_evidence(p)['candidate']
    assert len(p['apriltag_support'])==2
    assert RETAINED['terminal_monotonic_seconds']-p['received_monotonic_seconds']<.5
    assert RETAINED['completed_forward_actions']==5 and RETAINED['search_turns']==3


@pytest.mark.parametrize('gap',[[None,None],[0,None,0,0],
    [dict(size=100),dict(size=100)],[1,1]])
def test_transient_visual_gap_resets_streak_and_uses_remaining_window(monkeypatch,gap):
    rt,first,clock,state=window(monkeypatch,gap+[0]*6)
    out=rt._confirm_marvin_visual_arrival(first,lambda:True)
    assert out['ok'],out.get('reason')
    assert len(out['visual_frames'])==3
    assert all(p['identity_source_frame_stamp_ns']>first['source_frame_stamp_ns']for p in out['visual_frames'])
    assert all(rt._marvin_visual_arrival_evidence(p)['candidate']for p in out['visual_frames'])
    assert clock.now-first['received_monotonic_seconds']<3.


def test_exhausted_shared_window_never_starts_another_three_seconds(monkeypatch):
    rt,first,clock,state=window(monkeypatch,[None,None])
    started=clock.now
    out=rt._confirm_marvin_visual_arrival(first,lambda:True)
    assert not out['ok']
    assert clock.now==pytest.approx(started+3.)
    assert clock.sleeps and state['calls']<200


@pytest.mark.parametrize('fault', ['slow_mixed','wrong_id','stale','duplicate','far'])
def test_bad_or_delayed_frames_cannot_extend_deadline_or_arrive(monkeypatch,fault):
    if fault=='slow_mixed':specs=[dict(elapsed=2.8),dict(id=None,elapsed=.1)]
    elif fault=='wrong_id':specs=[1,1]
    elif fault=='stale':specs=[dict(age=2),dict(age=2)]
    elif fault=='duplicate':
        stamp=RETAINED['final_observation']['source_frame_stamp_ns'];specs=[dict(stamp=stamp)]*2
    else:specs=[dict(size=100),dict(size=100)]
    rt,first,clock,state=window(monkeypatch,specs);start=clock.now
    out=rt._confirm_marvin_visual_arrival(first,lambda:True)
    assert not out['ok'] and out['reason']=='find_marvin_visual_arrival_confirmation_expired'
    assert clock.now==pytest.approx(start+3.)


@pytest.mark.parametrize('fault',['stop','owner','cancel','mode'])
def test_hard_stop_ownership_and_mode_restrictions_still_end_confirmation(monkeypatch,fault):
    rt,first,clock,state=window(monkeypatch,[0]*6)
    if fault=='stop':rt.robot_client.stop=lambda:dict(ok=False)
    if fault=='owner':
        status=rt._marvin_bridge_ready_and_stopped
        def changed():
            out=status()
            if state['calls']:out['guarded_controller']['generation']+=1
            return out
        rt._marvin_bridge_ready_and_stopped=changed
    if fault=='mode':
        read=rt.behavior_manager.reacquire_find_marvin_v2
        def mixed(**kw):
            out=read(**kw);out['preview_result']['target_mode']='gemini';return out
        rt.behavior_manager.reacquire_find_marvin_v2=mixed
    guard=lambda:fault!='cancel'or not state['calls']
    start=clock.now;out=rt._confirm_marvin_visual_arrival(first,guard)
    assert not out['ok'] and clock.now<start+3.
    assert out['reason']==('find_marvin_visual_arrival_consistency_unverified'if fault=='mode'
        else 'find_marvin_visual_arrival_stop_unverified')


@pytest.mark.parametrize('recover',[True,False])
def test_completed_action_keeps_credit_and_confirmation_gap_never_dispatches_again(tmp_path,monkeypatch,recover):
    from test_marvin_apriltag import tag_mission_bundle,visual_calibration
    from test_find_marvin_closed_loop import motions
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    native=b.set_marvin_target_mode;seen=[0]
    def select(mode):
        native(mode)
        if mode=='apriltag':
            def fetch():
                moved=bool(motions(events))
                if moved:seen[0]+=1
                # Two post-STOP baseline fetches precede the candidate pair.
                absent=moved and seen[0]in(5,6)
                clock[0]+=50_000_000
                marker=None if absent else 1 if moved and seen[0]>4 and not recover else 0
                return frame(image(marker=marker,size=130 if moved else 60),stamp=clock[0])
            b._marvin_apriltag_observer=AprilTagObserver(fetch,calibration=visual_calibration())
    b.set_marvin_target_mode=select
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert out['completed_forward_actions']==out['actions_executed']==1
    assert len(motions(events))==1 and out['search_turns']==0
    if recover:
        assert out['state']=='SAFE_APPROACH_COMPLETE',out['reason']
        assert seen[0]>=10 and len(out['safe_approach_evidence']['visual_frames'])==3
    else:
        assert out['state']=='BLOCKED'and out['reason']=='find_marvin_visual_arrival_confirmation_expired'
        last=out['progress_diagnostics']['last_observation']
        assert not last['identity_confirmed']and last['target_mode']=='apriltag'
