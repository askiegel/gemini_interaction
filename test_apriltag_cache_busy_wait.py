"""Retained refusal + fake camera/native sensing. No hardware or motion I/O."""
import copy
import json
from pathlib import Path

import pytest

from test_marvin_apriltag import offline, tag_mission_bundle
from test_find_marvin_closed_loop import motions

RETAINED = json.loads((Path(__file__).parent / 'test_fixtures/apriltag/cache-busy-retained.json').read_text())
REFUSAL = RETAINED['history'][-1]['result']['approach_result']['forward_result']


def busy_mission(tmp_path, monkeypatch, *, fault=None):
    rt,b,robot,events,clock = tag_mission_bundle(tmp_path,monkeypatch)
    request = rt.robot_client._request
    state = dict(attempts=[], refused=False, reads=0)
    def transport(method,path,payload=None):
        if path=='/motion':
            state['attempts'].append(dict(payload, camera_stamp=b._marvin_apriltag_observer.last_stamp))
            if len(state['attempts'])==2 or fault=='persistent' and len(state['attempts'])>2:
                state['refused']=True
                value=copy.deepcopy(REFUSAL)
                # Demand is synthetic; original retained demand tested separately.
                value.update(linear_x=payload['linear_x'],angular_z=payload['angular_z'],duration=payload['duration'])
                if fault=='uncertain':value['delivery_uncertain']=True
                if fault=='active':value['transport_attempted']=True
                if fault=='stop':robot.stop=lambda:dict(ok=False)
                return value
        return request(method,path,payload)
    rt.robot_client._request=transport
    native=b.set_marvin_target_mode
    def select(mode):
        native(mode)
        if mode!='apriltag':return
        fetch=b._marvin_apriltag_observer.fetch_frame
        def camera():
            from test_marvin_apriltag import frame,image
            if not state['refused']:
                clock[0]+=50_000_000
                return frame(image(size=60),stamp=clock[0])
            if fault=='resume' and len(state['attempts'])==2:
                clock[0]+=50_000_000
                return frame(image(center=550,size=60),stamp=clock[0])
            if fault in {'camera_loss','cancel','stop','owner'}:
                clock[0]+=50_000_000
                if fault=='cancel':rt.request_stop()
                return frame(image(None),stamp=clock[0])
            return fetch()
        b._marvin_apriltag_observer.fetch_frame=camera
    b.set_marvin_target_mode=select
    read=rt.world_model.get_lidar_obstacles
    def lidar(**kw):
        s=read(**kw)
        if state['refused']:
            state['reads']+=1
            if fault=='frozen':s['bridge_scan_identity'].update(acquisition_sequence=10,source_stamp_ns=100)
            if fault=='stale':s.update(valid=False,reason='stale',effective_age_seconds=.301)
            if fault=='no_native':s.pop('bridge_scan_identity',None)
            if fault=='owner' and state['reads']>1:robot.ready=False
        return s
    rt.world_model.get_lidar_obstacles=lidar
    return rt,b,robot,events,clock,state


def run(bundle):
    rt=bundle[0]
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    return rt.run_once()


def test_legacy_busy_reply_is_a_context_mismatch_without_wait_or_replay(tmp_path,monkeypatch):
    bundle=busy_mission(tmp_path,monkeypatch)
    out=run(bundle);rt,b,robot,events,clock,state=bundle
    assert out['state']=='BLOCKED' and out['reason']=='apriltag_demo_context_unverified'
    assert out['completed_forward_actions']==out['actions_executed']==1
    assert len(state['attempts'])==2 and len(motions(events))==1
    assert not out['blocked_wait_history'] and not out['blocked_wait_camera_recheck_performed']


def test_old_bridge_cannot_resume_even_if_camera_position_changes(tmp_path,monkeypatch):
    bundle=busy_mission(tmp_path,monkeypatch,fault='resume')
    out=run(bundle);rt,b,robot,events,clock,state=bundle
    assert out['state']=='BLOCKED' and out['reason']=='apriltag_demo_context_unverified'
    assert out['completed_forward_actions']==out['actions_executed']==1
    assert len(state['attempts'])==2 and len(motions(events))==1
    assert not out['blocked_wait_history']


def test_legacy_busy_reply_cannot_authorize_forward_after_missing_tag(tmp_path,monkeypatch):
    bundle=busy_mission(tmp_path,monkeypatch,fault='camera_loss')
    out=run(bundle);rt,b,robot,events,clock,state=bundle
    assert out['state']=='BLOCKED' and out['search_turns']==0
    assert out['completed_forward_actions']==1
    assert len(state['attempts'])==2 and len([m for m in motions(events) if m[0]=='forward'])==1


@pytest.mark.parametrize('fault',['frozen','stale','no_native','owner','stop','cancel','uncertain','active'])
def test_unresolved_sensing_stop_owner_or_delivery_cannot_resume(tmp_path,monkeypatch,fault):
    # Keep camera far so an independently valid visual arrival cannot shortcut a sensing wait.
    bundle=busy_mission(tmp_path,monkeypatch,fault=fault)
    rt,b,robot,events,clock,state=bundle
    native=b.set_marvin_target_mode
    def select(mode):
        native(mode)
        if mode=='apriltag':
            fetch=b._marvin_apriltag_observer.fetch_frame
            def far_frame():
                f=fetch()
                from test_marvin_apriltag import frame,image
                return frame(image(None) if fault in {'stop','cancel','owner'} and state['refused'] else image(size=60),stamp=f.source_frame_stamp_ns)
            b._marvin_apriltag_observer.fetch_frame=far_frame
    b.set_marvin_target_mode=select
    out=run(bundle)
    assert out['state']!='SAFE_APPROACH_COMPLETE',out
    assert len(state['attempts'])==2 and len(motions(events))==1
    assert out['completed_forward_actions']==1 and out['actions_executed']==1


def test_persistent_legacy_busy_reply_cannot_enter_lidar_wait(tmp_path,monkeypatch):
    bundle=busy_mission(tmp_path,monkeypatch,fault='persistent')
    rt,b,robot,events,clock,state=bundle
    native=b.set_marvin_target_mode
    def select(mode):
        native(mode)
        if mode=='apriltag':
            from test_marvin_apriltag import frame,image
            def far():
                clock[0]+=50_000_000
                return frame(image(size=60),stamp=clock[0])
            b._marvin_apriltag_observer.fetch_frame=far
    b.set_marvin_target_mode=select
    out=run(bundle)
    assert out['reason']=='apriltag_demo_context_unverified',out['reason']
    assert out['completed_forward_actions']==1 and len(motions(events))==1
    assert out['blocked_wait_recheck_count']==0 and not out['blocked_wait_history']
    assert out['blocked_wait_total_seconds']<=rt.MARVIN_BLOCKED_WAIT_MAX_SECONDS


@pytest.mark.parametrize('fault',['uncertain','http','origin','received','valid','transport','credit','retry',
    'generation','start','acceptance','zero','auto_stop','physical','gate','axes','duration','invented_scan'])
def test_only_exact_known_pre_start_busy_enters_wait(fault):
    from robot_bridge.http_response import certified_pre_start_cache_busy_refusal
    v=copy.deepcopy(REFUSAL)
    if fault=='uncertain':v['delivery_uncertain']=True
    elif fault=='http':v['http_status']=503
    elif fault=='origin':v['response_origin']='transport_uncertain'
    elif fault=='received':v['http_response_received']=False
    elif fault=='valid':v['evidence_valid']=False
    elif fault=='transport':v['transport_attempted']=True
    elif fault=='credit':v['completed_progress_credit']=True
    elif fault=='retry':v['retry_permitted']=True
    elif fault=='generation':v['generation']=141
    elif fault=='start':v['start_ns']=100
    elif fault=='acceptance':v['controller_acceptance']={}
    elif fault=='zero':v['controller_gait_zero']=True
    elif fault=='auto_stop':v['automatic_stop']=True
    elif fault=='physical':v['physical_stop_verified']=True
    elif fault=='gate':v['lidar_safety']['reason']='active_lidar_intrusion'
    elif fault=='axes':v['linear_x']=.15
    elif fault=='duration':v['duration']=float('nan')
    else:v['lidar_safety']['effective_age_seconds']=.01
    assert certified_pre_start_cache_busy_refusal(v) is None


def test_retained_refusal_is_preserved_without_fabricated_scan_or_http_retry():
    from robot_bridge.http_response import certified_pre_start_cache_busy_refusal
    v=copy.deepcopy(REFUSAL)
    cert=certified_pre_start_cache_busy_refusal(v)
    assert cert and cert['lidar_safety']=={'permitted':False,'reason':'active_lidar_cache_busy'}
    assert cert['axes']==(0.,0.,.25) and cert['duration']==1.
    assert v==REFUSAL and v['retry_permitted'] is False


def test_retained_search_refusal_has_no_tag_or_start_and_four_credited_turns():
    from marvin_tracking_display import tracker_snapshot
    h=RETAINED['history']
    assert len(h)==5 and sum(x['motion_executed'] for x in h)==4
    for x in h:
        assert x['state']=='SEARCHING'
        assert tracker_snapshot(dict(x['observation'],behavior='FIND_OBJECT',target='marvin',state=x['state'])) is None
        assert all(t['decode_completed'] and not t['valid'] and t['detected_ids']==[]
            for t in x['observation']['apriltag_support'])
    assert REFUSAL['http_status']==409 and REFUSAL['transport_attempted'] is False
    assert 'generation' not in REFUSAL and REFUSAL['angular_z']==.25 and REFUSAL['duration']==1.


def test_exact_retained_old_context_stops_without_replaying_historical_prefix(tmp_path,monkeypatch):
    bundle=tag_mission_bundle(tmp_path,monkeypatch)
    rt,b,robot,events,clock=bundle
    rows=copy.deepcopy(RETAINED['history'])
    now=[rows[0]['observation']['received_monotonic_seconds']]
    import time
    monkeypatch.setattr(time,'monotonic',lambda:now[0])
    def sleep(seconds):
        now[0]+=seconds;clock[0]+=int(seconds*1e9)
    monkeypatch.setattr(time,'sleep',sleep)
    state=dict(observations=0,requests=0,generation=136,used=[])
    status=robot.status
    def owner():
        s=status();c=s['guarded_controller']
        c.update(controller_session=RETAINED['bridge_after_stop']['guarded_controller']['controller_session'],
            bridge_epoch=RETAINED['bridge_after_stop']['guarded_controller']['bridge_epoch'],generation=state['generation'])
        return s
    robot.status=owner
    native=b.set_marvin_target_mode
    def select(mode):
        native(mode)
        if mode=='apriltag':
            fetch=b._marvin_apriltag_observer.fetch_frame
            def newer():
                now[0]+=.05
                return fetch()
            b._marvin_apriltag_observer.fetch_frame=newer
    b.set_marvin_target_mode=select
    observe=b.observe_find_marvin_v2
    def retained_observe(**kw):
        i=state['observations']
        if i>=5:return observe()
        state['observations']+=1
        p=copy.deepcopy(rows[i]['observation'])
        now[0]=p['received_monotonic_seconds'];clock[0]=p['source_frame_stamp_ns']
        b._marvin_apriltag_observer.last_stamp=p['source_frame_stamp_ns']
        p['reason']=p['perception_reason']
        return dict(preview_result=p)
    b.observe_find_marvin_v2=retained_observe
    b.reacquire_find_marvin_v2=retained_observe
    request=rt.robot_client._request
    def transport(method,path,payload=None):
        if path!='/motion':return request(method,path,payload)
        i=state['requests'];state['requests']+=1
        assert i<5,'No automatic replay of fifth refused search turn'
        raw=copy.deepcopy(rows[i]['result']['approach_result']['forward_result'])
        assert (payload['linear_x'],payload['angular_z'],payload['duration'])==(0.,.25,1.)
        state['used'].append(raw)
        if i<4:
            events.append(('turn','LEFT',.25,1.));sleep(1.)
            state['generation']=raw['generation']
        return raw
    rt.robot_client._request=transport
    out=run(bundle)
    assert out['state']=='BLOCKED' and out['reason']=='apriltag_demo_context_unverified'
    assert out['actions_executed']==out['completed_forward_actions']==out['search_turns']==0
    assert state['requests']==1 and state['used'][0]==rows[0]['result']['approach_result']['forward_result']
    assert len(motions(events))==1  # An old completed reply cannot authorize a successor.
    assert not out['blocked_wait_history']
