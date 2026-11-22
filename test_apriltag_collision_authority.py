"""Camera pursuit/native admission separation. All transports are fake.

Retained metadata stays at its original clocks; only synthetic mission frames
exercise the new continuation. This is not a physical trajectory replay.
"""
import copy
import json
from pathlib import Path
from unittest.mock import patch

import pytest

from robot_bridge.client import RobotBridgeClient
from robot_bridge.forward_interlock import ForwardMotionInterlock
from test_marvin_apriltag import offline, tag_mission_bundle
from test_find_marvin_closed_loop import motions

RETAINED = json.loads((Path(__file__).parent / 'test_fixtures/apriltag/lidar-independent-retained.json').read_text())


@pytest.mark.parametrize('fault', ['stale', 'missing', 'frozen', 'session', 'geometry', 'obstacle', 'exception'])
@pytest.mark.parametrize('search', [False, True])
def test_local_lidar_cannot_reset_current_tag_or_select_motion(tmp_path, monkeypatch, fault, search):
    rt,b,robot,events,clock = tag_mission_bundle(tmp_path,monkeypatch,search=search)
    read = rt.world_model.get_lidar_obstacles
    def local(**kw):
        if fault=='exception':raise TimeoutError('HTTP telemetry unavailable')
        s=read(**kw)
        if fault=='stale':s.update(valid=False,reason='stale',effective_age_seconds=.3630193909048103)
        elif fault=='missing':s.update(available=False,valid=False,reason='unavailable')
        elif fault=='frozen':s['acquisition_sequence']=10
        elif fault=='session':s['producer_session']='retired-session'
        elif fault=='geometry':s['local_motion_geometry']=None
        else:s['local_motion_geometry']['points'].append(dict(x_m=.20,y_m=0.))
        return s
    rt.world_model.get_lidar_obstacles=local
    # No local freshness/clearance/recovery decision may determine pursuit.
    def forbidden(*a,**k):pytest.fail('Redundant local LiDAR veto/recovery invoked')
    rt._wait_for_new_marvin_lidar_evidence=forbidden
    rt._recover_marvin_stationary_lidar_currentness=forbidden
    rt._marvin_v2_motion_clearance=forbidden
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['completed_forward_actions']==1 and result['search_turns']==int(search)
    assert not result['stationary_lidar_recovery_history']
    assert len(motions(events))==1+int(search)


@pytest.mark.parametrize('center,action',[(100,'turn_left'),(128,'forward'),(192,'forward'),
    (320,'forward'),(448,'forward'),(512,'forward'),(550,'turn_right')])
def test_existing_band_is_rechecked_at_native_dispatch_including_exact_edges(tmp_path,monkeypatch,center,action):
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    observe=b.observe_find_marvin_v2
    def first():
        out=observe();p=out['preview_result']
        if not motions(events):
            # Consistent translated synthetic decoded quad; no new detector claim.
            for tag in p['apriltag_support']:
                dx=center-tag['center_x'];tag['center_x']=center
                tag['bbox']['x1']+=dx;tag['bbox']['x2']+=dx
                for corner in tag['corners']:corner[0]+=dx
            p['opencv_tracker']['center_x']=center
        return out
    b.observe_find_marvin_v2=first
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    motion=motions(events)[0]
    assert action==('forward'if motion[0]=='forward'else 'turn_'+motion[1].lower())


def test_retained_negative_pair_has_no_valid_identity_to_preserve():
    r=RETAINED
    assert r['completed_forward_actions']==5 and r['search_turns']==3
    recovery=r['stationary_lidar_recovery_history'][-1]
    assert recovery['acquisition_sequence']==5008 and recovery['new_sequence']==5011
    assert recovery['effective_age_seconds']==.3208881600294262 and recovery['ok']
    last=r['last_verified_observation']['apriltag']
    assert last['valid'] and last['center_x']==482.5916748046875
    assert .5 < last['center_x']/last['image_width'] <= .80  # Last verified side: right.
    negative=r['final_observation']
    assert negative['target_absence_confirmed'] and not negative['identity_confirmed']
    support=negative['apriltag_support']
    assert [int(s['source_frame_stamp_ns'])for s in support]==[1792458787754752153,1792458787928880488]
    assert all(s['decode_completed'] and not s['valid'] and s['detected_ids']==[] for s in support)
    assert all(int(s['source_frame_stamp_ns'])>recovery['retired_source_stamp_ns']for s in support)


def test_retained_eight_action_prefix_then_negative_pair_selects_consistent_left_search(tmp_path,monkeypatch):
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    def stamps(value):
        if isinstance(value,dict):return {k:int(v) if k.endswith('stamp_ns') and isinstance(v,str)
            else stamps(v) for k,v in value.items()}
        if isinstance(value,list):return [stamps(v)for v in value]
        return value
    inputs=stamps(copy.deepcopy(RETAINED['action_observations']+[RETAINED['final_observation']]))
    replay_clock=[inputs[0]['received_monotonic_seconds']]
    monkeypatch.setattr('time.monotonic',lambda:replay_clock[0])
    def observe(**kw):
        if not inputs:raise ValueError('offline_retained_record_ends_here')
        p=inputs.pop(0)
        # Preserve source/receipt values, evaluate at their original receipt.
        replay_clock[0]=p['received_monotonic_seconds']
        clock[0]=p['source_frame_stamp_ns']
        b._marvin_apriltag_observer.last_stamp=p['source_frame_stamp_ns']
        p['reason']=p['perception_reason']
        return dict(preview_result=p)
    b.observe_find_marvin_v2=observe;b.reacquire_find_marvin_v2=observe
    read=rt.world_model.get_lidar_obstacles
    def local(**kw):
        s=read(**kw);s.update(valid=False,available=False,reason='stale',effective_age_seconds=.3208881600294262)
        return s
    rt.world_model.get_lidar_obstacles=local
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['reason']!='find_marvin_lidar_recovery_fresh_identity_required',result
    assert result['completed_forward_actions']==5 and result['search_turns']==4,result['reason']
    assert result['actions_executed']==9
    assert result['history'][-1]['state']=='SEARCHING'
    assert motions(events)[-1]==('turn','LEFT',.80,1.)
    assert not result['stationary_lidar_recovery_history']


def fence():
    f=ForwardMotionInterlock(lambda **_:dict(available=False,valid=False,reason='stale'),
        expected_session='local',stop_callback=lambda:dict(ok=True),bridge_guarded_bounded=True)
    f.refresh()
    return f


@pytest.mark.parametrize('fault,reason', [('stop_pending','stop_pending'),('stop_failed','stop_unverified'),
    ('shutdown','interlock_stopped'),('pending','bounded_command_pending')])
def test_native_opt_in_does_not_bypass_command_stop_fence(fault,reason):
    f=fence()
    if fault=='stop_pending':f._stops_inflight=1
    elif fault=='stop_failed':f._last_stop_error='STOP unknown'
    elif fault=='shutdown':f.stop()
    else:f.begin_positive_dispatch(streaming=False,native_collision_authority=True)
    with pytest.raises(PermissionError,match=reason):
        f.begin_positive_dispatch(streaming=False,native_collision_authority=True)


@pytest.mark.parametrize('fault',['streaming','no_guard','non_native','no_fence'])
def test_native_opt_in_requires_native_bounded_transport(fault):
    c=RobotBridgeClient(base_url='http://offline.invalid');c.configure_forward_interlock(fence())
    c._request=lambda *a,**k:pytest.fail('Invalid admission reached transport')
    if fault=='no_fence':c.forward_interlock=None
    if fault=='non_native':c.forward_interlock.bridge_guarded_bounded=False
    out=c.motion(linear_x=.15,duration=1.,streaming=fault=='streaming',
        dispatch_guard=None if fault=='no_guard' else lambda:True,native_collision_authority=True)
    assert not out['ok'] and out['forwarded'] is False


@pytest.mark.parametrize('fault',['preempt','transport_uncertain'])
def test_camera_dispatch_guard_and_unknown_delivery_remain_fail_closed(tmp_path,monkeypatch,fault):
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    request=rt.robot_client._request
    def transport(method,path,payload=None):
        if path=='/motion':return dict(ok=False,delivery_uncertain=True,reason='find_marvin_action_delivery_uncertain')
        return request(method,path,payload)
    if fault=='transport_uncertain':rt.robot_client._request=transport
    else:
        original=b.observe_find_marvin_v2
        def preempt():
            out=original();rt.request_stop();return out
        b.observe_find_marvin_v2=preempt
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert out['state']!='SAFE_APPROACH_COMPLETE' and not motions(events)
    if fault=='transport_uncertain':assert out['reason']=='find_marvin_action_delivery_uncertain'


def test_apriltag_preflight_uses_native_ownership_not_local_scan(monkeypatch):
    from test_find_marvin_admission_snapshot import make_runtime,lidar_state
    from test_marvin_continuous_lidar_recovery import stationary_status
    from voice_relay.server import VoiceRelayHandler
    from types import SimpleNamespace
    rt=make_runtime(lidar_state(age=.36,valid=False,reason='stale'),cached_reason='stale')
    status=rt.forward_interlock.status()
    status.update(bounded_active_lidar_owner='robot_bridge',stop_pending=False,last_stop_error=None)
    rt.forward_interlock=SimpleNamespace(status=lambda:copy.deepcopy(status))
    bridge=rt.robot_client.status()
    bridge['motion']['linear_y']=0.
    bridge['guarded_controller']=stationary_status()
    rt.robot_client.status=lambda:copy.deepcopy(bridge)
    snapshot=rt.get_find_marvin_admission_snapshot()
    assert not snapshot['admission_ready'] and snapshot['apriltag_admission']['admission_ready']
    handler=object.__new__(VoiceRelayHandler)
    with patch('voice_relay.server.request_json',side_effect=[dict(ok=True,data=snapshot),
            dict(ok=True,status_code=202,data=dict(accepted=True))])as request:
        assert handler.submit_find_marvin(execute=True,marvin_target_mode='apriltag')[0]==202
        assert request.call_count==2
    bridge['guarded_controller']['admission_quarantined']=True
    assert not rt.get_find_marvin_admission_snapshot()['apriltag_admission']['admission_ready']


@pytest.mark.parametrize('fault',['missing','quarantine','active','stale','writer','no_epoch','no_session'])
def test_native_stationary_unknown_never_admits_camera_movement(tmp_path,monkeypatch,fault):
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    original=robot.status
    def status():
        s=original();c=s['guarded_controller']
        if fault=='missing':s.pop('guarded_controller')
        elif fault=='quarantine':c['admission_quarantined']=True
        elif fault=='active':c['active']=True
        elif fault=='stale':c['effective_age_seconds']=.250
        elif fault=='no_epoch':c.pop('bridge_epoch')
        elif fault=='no_session':c.pop('controller_session')
        else:c['command_pending']=True
        return s
    robot.status=status
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert out['state']!='SAFE_APPROACH_COMPLETE' and not motions(events)
