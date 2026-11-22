"""Bounded observer tests: no network/ROS; later replay frames are hypothetical."""
import copy
import json
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from marvin_apriltag import AprilTagObserver, AprilTagDetector, tag_identity_valid
from test_marvin_apriltag import offline, frame, image

class Clock:
    def __init__(self, now=100.):self.now=now;self.sleeps=[]
    def monotonic(self):return self.now
    def sleep(self, seconds):
        assert 0<seconds<=.02
        self.sleeps.append(seconds);self.now+=seconds

def stream(monkeypatch, specs, *, timeout=3.):
    clock=Clock();monkeypatch.setattr('time.monotonic',clock.monotonic);monkeypatch.setattr('time.sleep',clock.sleep)
    calls=[];last=[None]
    def fetch():
        i=len(calls);calls.append(i)
        if i<len(specs):
            spec=specs[i];clock.now=max(clock.now,100.+spec.get('at',.05*(i+1)))
            last[0]=frame(image(marker=spec.get('id',0),center=spec.get('center',320)),stamp=spec.get('stamp',i+1),age=spec.get('age',0.))
        return last[0]
    observer=AprilTagObserver(fetch,calibration={},timeout_seconds=timeout)
    return observer,clock,calls

def test_retained_mixed_pair_then_two_hypothetical_new_detections_recovers(monkeypatch):
    record=json.loads((Path(__file__).parent/'test_fixtures/apriltag/reacquisition-mixed-pair.json').read_text())
    tags=copy.deepcopy(record['pair'])
    for t in tags:t['source_frame_stamp_ns']=int(t['source_frame_stamp_ns'])
    clock=Clock(tags[0]['received_monotonic_seconds']-.01)
    monkeypatch.setattr('time.monotonic',clock.monotonic);monkeypatch.setattr('time.sleep',clock.sleep)
    detector=AprilTagDetector({})
    for i in (1,2):
        clock.now=tags[1]['received_monotonic_seconds']+.1*i
        # Generated JPEGs and later IDs are hypothetical, not historical proof.
        tags.append(detector.detect(frame(image(center=100),stamp=tags[1]['source_frame_stamp_ns']+100_000_000*i)))
    clock.now=tags[0]['received_monotonic_seconds']-.01;calls=[]
    def fetch():
        t=tags[len(calls)];calls.append(t['source_frame_stamp_ns']);clock.now=t['received_monotonic_seconds']
        return SimpleNamespace(source_frame_stamp_ns=t['source_frame_stamp_ns'],tag=t)
    observer=AprilTagObserver(fetch,calibration={});observer.detector.detect=lambda f:copy.deepcopy(f.tag)
    result=observer.observe()
    assert result['identity_confirmed'] and len(calls)==4
    assert result['identity_source_frame_stamp_ns']==tags[2]['source_frame_stamp_ns']
    assert result['source_frame_stamp_ns']==tags[3]['source_frame_stamp_ns']
    assert tag_identity_valid(result)
    from test_find_marvin_runtime import _v2_runtime
    runtime,_=_v2_runtime(result)
    assert runtime.observe_find_marvin_v2()['controller']['decision']=='TURN_LEFT'


def test_real_detector_valid_invalid_valid_valid_uses_only_last_pair(monkeypatch):
    o,clock,calls=stream(monkeypatch,[{},dict(id=None),{},{}]);p=o.observe()
    assert p['identity_confirmed'] and p['identity_source_frame_stamp_ns']==3 and p['source_frame_stamp_ns']==4
    assert tag_identity_valid(p) and len(calls)==4 and clock.now<103.

@pytest.mark.parametrize('tail',[None,1])
def test_mixed_pair_without_further_id0_expires_once(monkeypatch,tail):
    o,clock,calls=stream(monkeypatch,[{},dict(id=None),dict(id=tail)])
    p=o.observe()
    assert not p['identity_confirmed'] and not p['target_absence_confirmed']
    assert p['reason']=='apriltag_detection_unverified' and clock.now==pytest.approx(103.)
    assert not tag_identity_valid(p) and clock.sleeps and len(calls)<160

@pytest.mark.parametrize('specs,expected',[
    ([{},dict(id=None),dict(age=2),{},{}],(4,5)),
    ([{},dict(id=None),dict(stamp=3),dict(stamp=3),dict(stamp=4)],(3,4)),
    ([dict(at=.05),dict(at=1.2),dict(at=1.3)],(2,3)),
])
def test_stale_and_duplicate_frames_cannot_supply_authorizing_pair(monkeypatch,specs,expected):
    o,clock,calls=stream(monkeypatch,specs);p=o.observe()
    assert p['identity_confirmed'] and tag_identity_valid(p)
    assert (p['identity_source_frame_stamp_ns'],p['source_frame_stamp_ns'])==expected

@pytest.mark.parametrize('fault',['stop','ownership'])
def test_guard_preempts_without_waiting_for_window(monkeypatch,fault):
    o,clock,calls=stream(monkeypatch,[{},dict(id=None),{},{}])
    def guard():
        if len(calls)>=2:raise RuntimeError(fault)
    with pytest.raises(RuntimeError,match=fault):o.observe(guard=guard)
    assert len(calls)==2 and clock.now<100.2

@pytest.mark.parametrize('at',[3.,3.1])
def test_pair_arriving_at_or_after_deadline_never_authorizes(monkeypatch,at):
    o,clock,calls=stream(monkeypatch,[dict(at=2.9),dict(at=at)])
    p=o.observe()
    assert not p['identity_confirmed'] and p['reason']=='apriltag_detection_unverified'
    assert len(calls)==2 and clock.now==at+100.


def test_existing_fresh_all_negative_search_result_is_preserved(monkeypatch):
    o,clock,calls=stream(monkeypatch,[dict(id=None),dict(id=None)])
    p=o.observe()
    assert p['target_absence_confirmed'] and not p['identity_confirmed']
    assert len(calls)==2 and clock.now<100.2

@pytest.mark.parametrize('outcome',['recover','no_more_detections','no_new_frames'])
def test_post_search_window_reevaluates_action_or_reverifies_without_losing_credit(tmp_path,monkeypatch,outcome):
    from test_marvin_apriltag import tag_mission_bundle,visual_calibration
    from test_find_marvin_closed_loop import motions
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    native=b.set_marvin_target_mode;seen=[0];cached=[None]
    def fetch():
        steps=len(motions(events))
        if steps==3:
            seen[0]+=1
            if outcome=='no_new_frames':
                # A new HTTP receipt of the same JPEG still has an unchanged
                # source stamp, so the post-STOP baseline cannot advance.
                return replace(cached[0],received_monotonic_seconds=time.monotonic())
            if outcome=='no_more_detections' and seen[0]>2:return cached[0]
            marker=None if seen[0]==2 else 0
            center=292 if seen[0]==1 else 100;size=60
        elif steps in (1,2):marker=None;center=320;size=60
        else:marker=0;center=480 if steps==0 else 320;size=60 if steps==0 else 130
        clock[0]+=50_000_000
        cached[0]=frame(image(marker=marker,center=center,size=size),stamp=clock[0])
        return cached[0]
    def select(mode):
        native(mode)
        if mode=='apriltag':b._marvin_apriltag_observer=AprilTagObserver(fetch,calibration=visual_calibration())
    b.set_marvin_target_mode=select
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag',marvin_open_space_confirmed=True))
    result=rt.run_once()
    assert result['completed_forward_actions']==1 and result['search_turns']==2
    assert len([x for x in motions(events)if x[0]=='forward'])==1
    if outcome=='recover':
        assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
        assert motions(events)[-1][0:2]==('turn','LEFT')
        assert result['actions_executed']==4
    else:
        assert result['state']=='REVERIFY_REQUIRED',result['reason']
        assert result['reason']=='apriltag_detection_unverified'
        assert result['actions_executed']==3 and len(motions(events))==3


def test_non_timeout_observer_fault_keeps_existing_fail_closed_classification():
    from test_find_marvin_runtime import _v2_runtime
    from test_marvin_apriltag import observe
    rt,b=_v2_runtime(observe());b._marvin_target_mode='apriltag'
    def failure():raise RuntimeError('ownership_uncertain')
    b.observe_find_marvin_v2=failure
    result=rt.observe_find_marvin_v2()
    assert result['reason']=='find_marvin_v2_observation_failed'
    assert result['error']=='ownership_uncertain' and not result['identity_confirmed']


def test_recovered_pair_does_not_hide_invalid_frame_inside_arrival_streak():
    from test_marvin_apriltag import arrival_runtime,visual_calibration
    rt,p=arrival_runtime();first=rt.observe_find_marvin_v2()
    frames=[frame(image(marker=marker,size=130),stamp=stamp)
            for stamp,marker in enumerate([0,None,0,0],3)]
    observer=AprilTagObserver(lambda:frames.pop(0),calibration=visual_calibration())
    rt.behavior_manager.reacquire_find_marvin_v2=lambda **kw:dict(preview_result=observer.observe(minimum_stamp=kw.get('minimum_source_frame_stamp_ns')))
    result=rt._confirm_marvin_visual_arrival(first,lambda:True)
    assert not result['ok'] and result['reason']=='find_marvin_visual_arrival_consistency_unverified'
    assert not frames  # It really recovered a new pair, but cannot bridge arrival across the invalid frame.
