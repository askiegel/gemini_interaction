"""Offline continuous LEFT search: synthetic transport, real ID0 decoding; no physical yaw proof."""
import copy
import json
import math

import pytest

from test_apriltag_display_only_mission import demo_bundle
from test_marvin_apriltag import offline, frame, image
from test_find_marvin_closed_loop import motions


def scenario(tmp_path,monkeypatch,*,gain=1.,target=None,imu_fault=True,transport_delay=0.,stop_at=None):
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    import runtime
    assert runtime.FULL_SEARCH_MOTION_ENABLED is False
    assert b.MARVIN_SEARCH_TURN_SPEED==.25 and b.MARVIN_APRILTAG_SEARCH_TURN_SPEED==.80 and b.MARVIN_SEARCH_TURN_SECONDS==1.
    payloads=[];heading=[0.];inflight=[False]
    request=rt.robot_client._request
    def transport(method,path,payload=None,**kw):
        if path!='/motion':return request(method,path,payload,**kw)
        assert not inflight[0];inflight[0]=True
        try:
            if payloads:
                assert events[-1]=='stop'  # Prior command was explicitly stopped.
            assert clock[0]/1e9+payload['duration']<=start/1e9+660.
            payloads.append(copy.deepcopy(payload));out=request(method,path,payload,**kw)
            heading[0]+=payload['angular_z']*payload['duration']*gain
            clock[0]+=round(transport_delay*1e9)
            payloads[-1]['completed_source_ns']=clock[0]
            if stop_at==len(payloads):rt.submit_intent(dict(intent='STOP'))
            return out
        finally:inflight[0]=False
    rt.robot_client._request=transport
    fault=dict(integration_valid=False,fresh=True,fault_reasons=['retained_imu_fault'],source=None)
    rt._marvin_search_yaw_sample=lambda:copy.deepcopy(fault) if imu_fault else None
    original=b.set_marvin_target_mode
    def select(mode):
        original(mode)
        if mode=='apriltag':
            pictures={None:image(None),60:image(size=60),160:image(size=160)}
            def fetch():
                clock[0]+=50_000_000
                found=(target=='visible' or target=='behind' and heading[0]>=math.pi
                    or type(target) is int and len(payloads)>=target)
                forwarded=any(p['linear_x']>0 for p in payloads)
                return frame(pictures[160 if forwarded else 60] if found else pictures[None],stamp=clock[0])
            b._marvin_apriltag_observer.fetch_frame=fetch
    b.set_marvin_target_mode=select
    start=clock[0]
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    turns=[p for p in payloads if p['angular_z']]
    search=out.get('apriltag_search') or {}
    result=dict(state=out['state'],reason=out['reason'],search_turns=out.get('search_turns'),
        completed_actions=out.get('actions_executed'),forward_actions=out.get('completed_forward_actions',0),
        commanded_radians=sum(abs(p['angular_z'])*p['duration'] for p in turns),
        simulated_heading_radians=heading[0],synthetic_response_gain=gain,
        elapsed_simulated_seconds=(clock[0]-start)/1e9,mission_deadline=search.get('mission_deadline_monotonic'),
        full_circle_verified=any(s['full_circle_verified'] for s in search.get('locations',[])),
        relocations=search.get('relocations_completed',0),stop_acknowledged=(out.get('stop_result') or out.get('robot_result'))['ok'],
        target=target,IMU_integration_unavailable=True,motions=motions(events))
    assert result['relocations']==0 and not result['full_circle_verified']
    assert [p['angular_z'] for p in turns] == [.80]*min(8,len(turns))+[.60]*max(0,len(turns)-8)
    assert all(p['linear_x']==0 and p['duration']==1. for p in turns)
    assert all(p['motion_context']==('find_marvin_apriltag_search_supervised' if p['angular_z'] else 'find_marvin_apriltag_supervised') for p in payloads)
    assert all(p['linear_x'] in (0.,.15) and p['duration']<=1. and not p.get('linear_y') for p in payloads)
    history=out.get('history',[])
    assert len({r['source_frame_stamp_ns'] for r in history})==len(history)
    for previous,row in zip(payloads,history[1:]):
        assert all(s['source_frame_stamp_ns']>previous['completed_source_ns'] for s in row['observation']['apriltag_support'])
    assert rt.get_status()['active_mission'] is None
    return result,out,payloads


@pytest.mark.parametrize('imu_fault',[False,True])
def test_absent_search_passes_26_turns_and_two_pi_until_timeout_independent_of_IMU(tmp_path,monkeypatch,imu_fault):
    r,out,p=scenario(tmp_path,monkeypatch,imu_fault=imu_fault)
    assert r['state']=='SEARCH_TIMEOUT' and r['search_turns']>26 and r['forward_actions']==0
    assert r['commanded_radians']>math.tau and r['stop_acknowledged']
    assert 359.<=r['elapsed_simulated_seconds']<=363. and r['mission_deadline'] is not None
    (tmp_path/('replay-absent-'+str(imu_fault)+'.json')).write_text(json.dumps(r,indent=2)+'\n')


@pytest.mark.parametrize('gain,turns',[(1.,4),(135/math.degrees(6.5),12)])
def test_initially_behind_target_depends_on_assumed_physical_response(tmp_path,monkeypatch,gain,turns):
    r,out,p=scenario(tmp_path,monkeypatch,gain=gain,target='behind')
    assert r['state']=='SAFE_APPROACH_COMPLETE' and r['search_turns']==turns and r['forward_actions']==1
    assert len(out['safe_approach_evidence']['visual_frames'])==3
    r['assumption']='Synthetic visibility at model heading >= pi; the low gain is a stress case, not robot calibration.'
    (tmp_path/('replay-behind-'+str(turns)+'.json')).write_text(json.dumps(r,indent=2)+'\n')


@pytest.mark.parametrize('at',[1,26,40])
def test_valid_pair_immediately_enters_pursuit_even_after_old_budget(tmp_path,monkeypatch,at):
    r,out,p=scenario(tmp_path,monkeypatch,target=at)
    assert r['state']=='SAFE_APPROACH_COMPLETE' and r['search_turns']==at and r['forward_actions']==1
    assert len(out['safe_approach_evidence']['visual_frames'])==3


def test_initially_visible_preserves_success_within_overall_mission_deadline(tmp_path,monkeypatch):
    r,out,p=scenario(tmp_path,monkeypatch,target='visible')
    assert r['state']=='SAFE_APPROACH_COMPLETE' and r['search_turns']==0 and r['forward_actions']==1
    assert r['mission_deadline'] is not None and r['elapsed_simulated_seconds']<300.


def test_existing_supervisor_deadline_bounds_slow_transport(tmp_path,monkeypatch):
    r,out,p=scenario(tmp_path,monkeypatch,transport_delay=4.)
    assert r['state']=='SEARCH_TIMEOUT' and r['search_turns']>26
    assert r['forward_actions']==0 and r['stop_acknowledged'] and r['commanded_radians']>math.tau
    (tmp_path/'replay-deadline.json').write_text(json.dumps(r,indent=2)+'\n')


@pytest.mark.parametrize('at',[1,30])
def test_STOP_preempts_without_continuing_the_scan(tmp_path,monkeypatch,at):
    r,out,p=scenario(tmp_path,monkeypatch,stop_at=at)
    assert r['state']=='STOPPED' and len(p)==at and r['forward_actions']==0
    assert r['stop_acknowledged']


def test_single_detection_and_wrong_id_do_not_authorize_pursuit(tmp_path,monkeypatch):
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    original=b.set_marvin_target_mode
    seen={}
    pictures={None:image(None),0:image(size=60),1:image(marker=1,size=60),160:image(size=160)}
    def select(mode):
        original(mode)
        if mode!='apriltag':return
        def fetch():
            clock[0]+=50_000_000
            stage=len(motions(events));seen[stage]=seen.get(stage,0)+1
            # One valid ID0 frame, then wrong ID/misses: no consecutive pair.
            marker=0 if stage==1 and seen[stage]==3 else (1 if stage==2 else None)
            return frame(pictures[160 if stage>=4 else marker],stamp=clock[0])
        b._marvin_apriltag_observer.fetch_frame=fetch
    b.set_marvin_target_mode=select
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert out['state']=='SAFE_APPROACH_COMPLETE',out['reason']
    assert out['search_turns']==4 and out['completed_forward_actions']==0
    assert motions(events)==[('turn','LEFT',.80,1.)]*4
    assert all(r['observation']['target_absence_confirmed'] for r in out['history'])
    assert len(out['safe_approach_evidence']['visual_frames'])==3


def test_loss_after_right_alignment_searches_left_and_reacquires(tmp_path,monkeypatch):
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch)
    original=b.set_marvin_target_mode
    pictures={0:image(center=550,size=60),1:image(None),4:image(size=160)}
    def select(mode):
        original(mode)
        if mode!='apriltag':return
        def fetch():
            clock[0]+=50_000_000
            stage=len(motions(events))
            return frame(pictures[0 if stage==0 else 1 if stage<4 else 4],stamp=clock[0])
        b._marvin_apriltag_observer.fetch_frame=fetch
    b.set_marvin_target_mode=select
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert out['state']=='SAFE_APPROACH_COMPLETE',out['reason']
    assert motions(events)==[('turn','RIGHT',.40,.5)]+[('turn','LEFT',.80,1.)]*3
    assert out['search_turns']==3 and out['actions_executed']==4
    assert out['stop_result']['ok'] and out['completed_forward_actions']==0


@pytest.mark.parametrize('fault',['native_expiry','delivery_unknown','owner','stop'])
def test_native_fault_or_unknown_stop_never_retries_or_credits_turn(tmp_path,monkeypatch,fault):
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    request=rt.robot_client._request
    attempted=[]
    def transport(method,path,payload=None):
        out=request(method,path,payload)
        if path=='/motion':
            attempted.append(payload.copy())
            if fault=='native_expiry':out.update(ok=False,state='interrupted',completed_progress_credit=False,reason='native_command_expired')
            elif fault=='delivery_unknown':out.update(ok=False,delivery_uncertain=True,reason='find_marvin_action_delivery_uncertain')
            elif fault=='owner':out['generation']+=1
        elif path=='/stop' and attempted and fault=='stop':out.update(ok=False,delivery_uncertain=True)
        return out
    rt.robot_client._request=transport
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert len(attempted)==1 and len(motions(events))==1
    assert out['search_turns']==0 and out['completed_forward_actions']==0
    assert out['state']=='BLOCKED',out['reason']
    assert events.count('stop')>=2
    assert rt.get_status()['active_mission'] is None
