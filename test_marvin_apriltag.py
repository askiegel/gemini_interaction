"""AprilTag offline tests. Camera receipts/calibration fixtures are synthetic.

Only marvin-id0.jpg is native stationary evidence; no test transports motion.
"""
import copy
import json
import socket
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import pytest
from semantic_vision import JpegFrame
from marvin_apriltag import (AprilTagDetector, AprilTagObserver, TAG_SOURCE,
    tag_identity_valid, evaluate_tag_arrival, calibration_valid)
from behavior_manager import BehaviorManager
from marvin_pursuit_state import evaluate_marvin_pursuit_state
from marvin_arrival_policy import evaluate_marvin_pursuit_arrival
from mission_manager import MissionManager
from marvin_tracking_display import tracker_snapshot, display_snapshot

F = Path(__file__).parent / 'test_fixtures/apriltag'

@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*a,**k):raise AssertionError('Offline: no network, subprocess, ROS or robot')
    monkeypatch.setattr(socket.socket,'connect',deny)
    monkeypatch.setattr('subprocess.Popen',deny)


def calibration():
    return dict(verified=True,reference='SYNTHETIC UNIT TEST CALIBRATION ONLY',
        marker_length_m=.080,marker_size_definition='outer_black_border',
        image_width=640,image_height=480,camera_matrix=[[600.,0.,320.],[0.,600.,240.],[0.,0.,1.]],
        distortion_coefficients=[0.,0.,0.,0.,0.],
        base_from_camera=[[0.,0.,1.,.08],[-1.,0.,0.,0.],[0.,-1.,0.,.05],[0.,0.,0.,1.]],
        max_reprojection_error_px=1.,distance_uncertainty_m=.01)


def visual_calibration():
    return dict(verified=True,arrival_method='stationary_apparent_size',
        reference='SYNTHETIC APPARENT SIZE TEST ONLY',reference_camera_distance_m=.305,
        marker_length_m=.080,marker_size_definition='outer_black_border',
        image_width=640,image_height=480,valid_reference_detections=10,
        minimum_width_pixels=125.,minimum_height_pixels=125.,minimum_area_pixels_squared=15625.)


def image(marker=0,center=320,size=100):
    data=np.full((480,640),255,np.uint8)
    if marker is not None:
        tag=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),marker,size)
        data[190:190+size,center-size//2:center-size//2+size]=tag
    return data


def frame(data=None,stamp=2,age=0.):
    if data is None:data=image()
    if isinstance(data,bytes):encoded=data
    else:encoded=cv2.imencode('.jpg',data)[1].tobytes()
    return JpegFrame(encoded,640,480,datetime.now(timezone.utc).isoformat(),stamp,time.monotonic()-age)


def observe(*,center=320,size=100,cal=None,data=None):
    f=[frame(image(center=center,size=size)if data is None else data,stamp=i)for i in (1,2)]
    return AprilTagObserver(lambda:f.pop(0),calibration={}if cal is None else cal).observe()


def test_real_native_stationary_marker_decodes_and_stool_does_not():
    d=AprilTagDetector({});tag=d.detect(frame((F/'marvin-id0.jpg').read_bytes()))
    assert tag['valid'] and tag['marker_id']==0 and tag['family']=='36h11'
    assert len(tag['corners'])==4 and 345<tag['center_x']<355 and 210<tag['center_y']<225
    assert 53<tag['width_pixels']<57 and 53<tag['height_pixels']<57
    assert not tag['pose']['valid']
    assert d.detect(frame((F/'stool-no-tag.jpg').read_bytes()))['reason']=='apriltag_id0_absent'
    assert not d.detect(frame((Path('test_fixtures')/'marvin_coverage_recovery.jpg').read_bytes()))['valid']


@pytest.mark.parametrize('marker',[1,2,100,None])
def test_other_ids_or_no_tag_do_not_establish_marvin(marker):
    r=AprilTagDetector({}).detect(frame(image(marker)))
    assert r['valid'] is False and r['reason']=='apriltag_id0_absent'


@pytest.mark.parametrize('rotation',[0,1,2,3])
def test_tag_rotations_keep_id_and_corners(rotation):
    marker=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),0,100)
    a=image(None);a[190:290,270:370]=np.rot90(marker,rotation)
    r=AprilTagDetector({}).detect(frame(a));assert r['valid'] and r['marker_id']==0


@pytest.mark.parametrize('center,decision',[(100,'VISUAL_READY_TO_ALIGN'),(128,'VISUAL_READY_TO_APPROACH'),
    (200,'VISUAL_READY_TO_APPROACH'),(320,'VISUAL_READY_TO_APPROACH'),(440,'VISUAL_READY_TO_APPROACH'),(513,'VISUAL_READY_TO_ALIGN'),(550,'VISUAL_READY_TO_ALIGN')])
def test_marker_center_drives_existing_band(center,decision):
    # Pixel detection is subpixel; test exact boundary below on a strict decoded certificate.
    p=observe(center=center)
    tag=p['apriltag'];dx=center-tag['center_x']
    for item in p['apriltag_support']:
        item['center_x']+=dx
        item['bbox']['x1']+=dx;item['bbox']['x2']+=dx
        for corner in item['corners']:corner[0]+=dx
    p['opencv_tracker']['center_x']=center
    r=evaluate_marvin_pursuit_state(p,{},{});assert r['state']==decision
    assert BehaviorManager._marvin_v2_preview_is_verified(p)


def test_no_gemini_yolo_or_old_semantic_episode_in_apriltag_mode():
    class NoIO:
        world_model=None
        def __getattr__(self,n):raise AssertionError('Unexpected IO: '+n)
    b=BehaviorManager(robot_client=NoIO(),semantic_vision=NoIO(),vision_adapter=NoIO())
    b.set_marvin_target_mode('apriltag')
    frames=[frame(stamp=i)for i in range(1,7)]
    b._marvin_apriltag_observer=AprilTagObserver(lambda:frames.pop(0),calibration={})
    a=b.observe_find_marvin_v2()['preview_result']
    assert a['identity_source']==TAG_SOURCE and b._marvin_v2_tracker_episode is None
    assert b.mark_strict_v2_action_dispatched(a['source_frame_stamp_ns'],'forward')
    c=b.reacquire_find_marvin_v2(minimum_source_frame_stamp_ns=a['source_frame_stamp_ns'])['preview_result']
    assert c['source_frame_stamp_ns']>a['source_frame_stamp_ns']
    b.set_marvin_target_mode('gemini')
    assert b._marvin_apriltag_observer is None and b._marvin_v2_tracker_episode is None


def test_cached_or_expired_camera_never_authorizes_forward():
    observer=AprilTagObserver(lambda:frame(stamp=1),calibration={},timeout_seconds=.03,poll_seconds=.001)
    with pytest.raises(ValueError,match='new_camera_frame_timeout'):observer.observe()
    assert not AprilTagDetector({}).detect(frame(age=2))['valid']
    p=observe();p['apriltag']['received_monotonic_seconds']-=2
    assert not tag_identity_valid(p) and not evaluate_tag_arrival(p)['candidate']


def test_cancellation_during_bounded_acquisition_has_no_identity():
    def cancel():raise RuntimeError('cancelled')
    with pytest.raises(RuntimeError,match='cancelled'):
        AprilTagObserver(lambda:pytest.fail('Cancelled observation fetched camera')).observe(guard=cancel)


def test_repeated_id0_is_ambiguous_not_nearest_target():
    a=image(center=200);tag=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),0,100)
    a[190:290,400:500]=tag
    assert AprilTagDetector({}).detect(frame(a))['reason']=='apriltag_id0_ambiguous'


def test_loss_and_reacquisition_require_current_id0():
    frames=[frame(image(marker=m),stamp=i)for i,m in enumerate([0,0,None,None,1,1,0,0],1)]
    o=AprilTagObserver(lambda:frames.pop(0),calibration={})
    assert o.observe()['identity_confirmed']
    lost=o.observe();assert lost['target_absence_confirmed'] and not lost['identity_confirmed']
    assert not o.observe()['identity_confirmed']
    assert o.observe()['identity_confirmed']


@pytest.mark.parametrize('fault',['missing','dimensions','distortion','transform','size','provenance','uncertainty'])
def test_incomplete_metric_calibration_never_becomes_arrival(fault):
    c=calibration()
    if fault=='missing':c={}
    if fault=='dimensions':c['image_width']=1280
    if fault=='distortion':c.pop('distortion_coefficients')
    if fault=='transform':c['base_from_camera'][0][0]=1
    if fault=='size':c['marker_length_m']=.100
    if fault=='provenance':c['verified']=False
    if fault=='uncertainty':c['distance_uncertainty_m']=None
    assert not calibration_valid(c,640,480)
    p=observe(cal=c,size=130)
    assert not evaluate_marvin_pursuit_arrival(p)['candidate']


def test_calibrated_pose_includes_base_offset_and_error_before_goal():
    c=calibration();d=AprilTagDetector(c);s=.04
    pts=np.array([[-s,s,0],[s,s,0],[s,-s,0],[-s,-s,0]],np.float64)
    # Marker y axis is up; near-fronto-parallel with a small tilt avoids a degenerate square.
    for camera_distance,arrives in [(.48,True),(.54,False),(.8,False)]:
        q,_=cv2.projectPoints(pts,np.array([3.0,.05,0.]),np.array([.0,.0,camera_distance]),np.array(c['camera_matrix']),np.zeros(5))
        pose=d.pose(q.reshape(4,2),640,480)
        assert pose['valid'] and abs(pose['camera_range_m']-camera_distance)<1e-5
        assert abs(pose['base_horizontal_range_m']-(camera_distance+.08))<1e-5
        assert (pose['arrival_range_upper_m']<=.60)is arrives
    p=observe(cal=c,size=130)
    assert not evaluate_tag_arrival(p)['candidate']  # Metric pose alone is not visual arrival.


def test_goal_is_not_old_robot_height_width_rule():
    p=observe(cal=visual_calibration(),size=130)
    assert p['apriltag']['height_pixels']/480<.65 and p['apriltag']['width_pixels']/640<.30
    assert evaluate_marvin_pursuit_arrival(p)['candidate']
    p['identity_confirmed']=False
    assert not evaluate_marvin_pursuit_arrival(p)['candidate']


def test_mode_is_explicit_and_scoped_to_normal_marvin_missions():
    manager=MissionManager()
    m=manager.handle_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    assert m.to_dict()['marvin_target_mode']=='apriltag'
    other=manager.handle_intent(dict(intent='FIND_OBJECT',target='backpack',marvin_target_mode='apriltag'))
    assert other.status=='REJECTED'
    manager.complete_active_mission()
    legacy=manager.handle_intent(dict(intent='FIND_OBJECT',target='marvin'))
    assert legacy.marvin_target_mode=='gemini'


def test_display_uses_tag_corners_and_expires_original_receipt():
    p=observe();result=dict(p,behavior='FIND_OBJECT',state='ADVANCING')
    t=tracker_snapshot(result)
    assert t['source']=='runtime_apriltag_marvin' and t['marker_id']==0 and len(t['corners'])==4
    state=dict(active=True,state='ADVANCING',marvin_tracker=t)
    assert display_snapshot(state,now=t['received_monotonic_seconds']+.1)
    assert display_snapshot(state,now=t['received_monotonic_seconds']+.5)is None


@pytest.mark.parametrize('center,decision',[(100,'TURN_LEFT'),(320,'FORWARD'),(550,'TURN_RIGHT')])
def test_real_runtime_observation_and_action_lease_accept_only_current_decoded_tag(center,decision):
    from test_find_marvin_runtime import _v2_runtime
    p=observe(center=center,size=60,cal=visual_calibration())
    rt,_=_v2_runtime(p)
    result=rt.observe_find_marvin_v2()
    assert result['controller']['decision']==decision,result
    lease=rt._marvin_alignment_observation
    assert lease and lease['identity_source']==TAG_SOURCE and tag_identity_valid(lease)
    assert lease['target_mode']=='apriltag'


def arrival_runtime():
    from test_find_marvin_runtime import _v2_runtime
    from test_marvin_continuous_lidar_recovery import stationary_status
    from types import SimpleNamespace
    p=observe(size=130,cal=visual_calibration());rt,_=_v2_runtime(p)
    # A camera-arrival candidate must never consult LiDAR as target evidence.
    def no_lidar(*a,**k):raise AssertionError('Arrival queried LiDAR')
    rt.world_model.get_lidar_obstacles.side_effect=no_lidar
    rt.behavior_manager.MARVIN_POST_TURN_FRAME_TIMEOUT_SECONDS=3.
    rt.robot_client=SimpleNamespace(stop=lambda:{'ok':True})
    rt.forward_interlock=SimpleNamespace(status=lambda:dict(active_forward=False,pending_forward=False,stop_pending=False,last_stop_error=None))
    zero=dict(ok=True,status='READY',ros_ready=True,controller_status_round_trip_seconds=.01,guarded_controller=stationary_status(),
        motion=dict(linear_x=0.,linear_y=0.,angular_z=0.,streaming=False,last_command_at='unchanged'))
    rt._marvin_bridge_ready_and_stopped=lambda:copy.deepcopy(zero)
    count=[2]
    def newer(**kw):
        fresh=observe(size=130,cal=visual_calibration());count[0]+=2
        # Synthetic strictly newer frame identity for the offline protocol replay.
        first,last=count[0]-1,count[0]
        fresh['identity_source_frame_stamp_ns']=first;fresh['source_frame_stamp_ns']=last
        fresh['opencv_tracker']['source_frame_stamp_ns']=last
        for obj,stamp in zip(fresh['apriltag_support'],[first,last]):obj['source_frame_stamp_ns']=stamp
        return dict(preview_result=fresh)
    rt.behavior_manager.reacquire_find_marvin_v2=newer
    return rt,p


def test_three_fresh_tag_observations_complete_only_after_acknowledged_zero():
    rt,p=arrival_runtime();first=rt.observe_find_marvin_v2()
    assert first['controller']['decision']=='STOP'
    result=rt._confirm_marvin_visual_arrival(first,lambda:True)
    assert result['ok'] and result['reason']=='find_marvin_apriltag_safe_approach_complete',result.get('reason')
    assert len(result['visual_frames'])==3
    assert len(set(x['source_frame_stamp_ns']for x in result['visual_frames']))==3


@pytest.mark.parametrize('fault',['stop','owner','stale','identity','mixed_mode'])
def test_arrival_stop_or_new_visual_fault_never_completes(fault):
    rt,p=arrival_runtime();first=rt.observe_find_marvin_v2()
    if fault=='stop':rt.robot_client.stop=lambda:{'ok':False}
    elif fault=='owner':
        native=rt._marvin_bridge_ready_and_stopped;n=[0]
        def changed():
            v=native();n[0]+=1
            if n[0]>1:v['guarded_controller']['generation']+=1
            return v
        rt._marvin_bridge_ready_and_stopped=changed
    else:
        native=rt.behavior_manager.reacquire_find_marvin_v2
        def bad(**kw):
            out=native(**kw);v=out['preview_result']
            if fault=='stale':v['apriltag']['received_monotonic_seconds']-=2
            if fault=='identity':v['apriltag']['marker_id']=1
            if fault=='mixed_mode':v['target_mode']='gemini'
            return out
        rt.behavior_manager.reacquire_find_marvin_v2=bad
    assert not rt._confirm_marvin_visual_arrival(first,lambda:True)['ok']


def tag_mission_bundle(tmp_path,monkeypatch,*,search=False,forever_absent=False):
    from test_find_marvin_closed_loop import make_runtime,motions
    from test_marvin_continuous_lidar_recovery import prepare
    c=visual_calibration();path=tmp_path/'tag-calibration.json';path.write_text(json.dumps(c))
    monkeypatch.setenv('MARVIN_APRILTAG_CALIBRATION_FILE',str(path))
    bundle=make_runtime(tmp_path,monkeypatch,[],calibrated_arrival=False)
    rt,b,robot,events,clock=bundle;prepare(bundle,monkeypatch)
    from robot_bridge.client import RobotBridgeClient
    from robot_bridge.forward_interlock import ForwardMotionInterlock
    client=RobotBridgeClient(base_url='http://offline.invalid')
    def request(method,path,payload=None):
        if path=='/status':return robot.status()
        if path=='/stop':return robot.stop()
        assert path=='/motion' and method=='POST'
        x,yaw,duration=payload['linear_x'],payload['angular_z'],payload['duration']
        if payload.get('linear_y'):
            events.append(('strafe', 'LEFT' if payload['linear_y']>0 else 'RIGHT', abs(payload['linear_y']),duration))
            clock[0]+=int(duration*1e9)
        elif x:
            value=robot.move_forward(speed=x,seconds=duration)
            if value.get('ok') is not True:return value
        else:
            events.append(('turn','LEFT' if yaw>0 else 'RIGHT',abs(yaw),duration))
            clock[0]+=int(duration*1e9)
        owner=robot.status()['guarded_controller']
        return dict(ok=True,evidence_valid=True,state='completed',completed_progress_credit=True,
            lidar_safety=dict(permitted=True, mode='display_only', reason='supervised_apriltag_display_only')
                if payload.get('motion_context') in {'find_marvin_apriltag_supervised','find_marvin_apriltag_search_supervised',
                    'find_marvin_apriltag_alignment_supervised'}
                else dict(permitted=True, reason='protected_region_clear'),
            last_verified_lidar=None if payload.get('motion_context') else
                dict(producer_session='native-1',acquisition_sequence=20,source_stamp_ns=200),
            delivery_uncertain=False,transport_attempted=True,controller_gait_zero=True,
            controller_session=owner['controller_session'],bridge_epoch=owner['bridge_epoch'],
            generation=owner['generation'],reason='bounded_deadline_completed')
    client._request=request
    fence=ForwardMotionInterlock(rt.world_model.get_lidar_obstacles,expected_session=rt.lidar_worker.session,
        stop_callback=client.stop,bridge_guarded_bounded=True)
    client.configure_forward_interlock(fence)
    rt.robot_client=client;rt.forward_interlock=fence;b.robot=client
    def fetch():
        steps=motions(events)
        absent=bool(steps)and (forever_absent or search and len(steps)==1)
        close=bool(steps)and not absent
        pixels=image(None)if absent else image(center=480 if not steps and search else 320,size=130 if close else 60)
        clock[0]+=50_000_000
        return frame(pixels,stamp=clock[0])
    native=b.set_marvin_target_mode
    def select(mode):
        native(mode)
        if mode=='apriltag':b._marvin_apriltag_observer=AprilTagObserver(fetch,calibration=c)
    b.set_marvin_target_mode=select
    # Exercise the production tag acquisition, not Perception's semantic fixture.
    b.observe_find_marvin_v2=BehaviorManager.observe_find_marvin_v2.__get__(b)
    b.reacquire_find_marvin_v2=BehaviorManager.reacquire_find_marvin_v2.__get__(b)
    return bundle


@pytest.mark.parametrize('search',[False,True])
def test_existing_full_mission_credits_forward_search_reacquisition_and_stopped_arrival(tmp_path,monkeypatch,search):
    from test_find_marvin_closed_loop import motions
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch,search=search)
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag',marvin_open_space_confirmed=True))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result.get('reason')
    assert result['completed_forward_actions']==1
    assert result['search_turns']==int(search)
    assert ('forward',.15,1.)in motions(events)
    assert result['actions_executed']==1+int(search)
    assert b._marvin_v2_tracker_episode is None and b._marvin_target_mode=='gemini'


def test_tag_search_continues_without_unverified_yaw_until_timeout_after_loss(tmp_path,monkeypatch):
    from test_find_marvin_closed_loop import motions
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch,search=True,forever_absent=True)
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['search_turns']>26,result.get('reason')
    assert result['state']=='APPROACH_TIMEOUT'
    assert result['completed_forward_actions']==1 and result['actions_executed']==result['search_turns']+1
    assert len([m for m in motions(events)if m[0]=='forward'])==1


def test_uncalibrated_tag_mission_refuses_before_first_motion(tmp_path,monkeypatch):
    from test_find_marvin_closed_loop import make_runtime,motions
    from test_marvin_continuous_lidar_recovery import prepare
    monkeypatch.delenv('MARVIN_APRILTAG_CALIBRATION_FILE',raising=False)
    bundle=make_runtime(tmp_path,monkeypatch,[],calibrated_arrival=False);prepare(bundle,monkeypatch)
    bundle[0].submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=bundle[0].run_once()
    assert result['reason']=='apriltag_visual_reference_unverified' and not motions(bundle[3])


def test_explicit_button_text_and_recognized_text_keep_same_target_mode():
    from unittest.mock import patch
    from voice_relay.server import VoiceRelayHandler
    from test_find_marvin_dashboard import safe_admission_snapshot
    from conversation_manager import ConversationResult
    from conversation_service import ConversationService
    from test_conversation_service import FakeConversationManager,FakeMissionSubmitter
    h=object.__new__(VoiceRelayHandler)
    with patch('voice_relay.server.request_json',side_effect=[
        dict(ok=True,status_code=200,data=dict(safe_admission_snapshot(),
            apriltag_admission=dict(admission_ready=True,reasons=[]))),
        dict(ok=True,status_code=202,data={'accepted':True})])as request:
        assert h.submit_find_marvin(execute=True,marvin_target_mode='apriltag')[0]==202
        assert request.call_args.kwargs['payload']['intent']['marvin_target_mode']=='apriltag'
    for text in ['Mayday find Marvin','Find Marvin.']:
        submitter=FakeMissionSubmitter()
        manager=FakeConversationManager([ConversationResult(reply='Finding Marvin.',decision_type='MISSION',
            mission_type='FIND_OBJECT',target='marvin',requires_confirmation=False)])
        service=ConversationService(conversation_manager=manager,mission_submitter=submitter)
        service.process_text(text,marvin_target_mode='apriltag',marvin_operator_workflow=True)
        assert submitter.calls[0]['intent']['marvin_target_mode']=='apriltag'


def test_existing_blocked_wait_can_complete_from_tag_without_lidar_arrival():
    from marvin_blocked_wait import blocked_wait_diagnostics
    rt,p=arrival_runtime()
    rt._publish_behavior_tracking=lambda result:None
    result=rt._wait_for_marvin_blocked_route(expected_session='offline',
        lidar=dict(acquisition_sequence=1),association=dict(route=dict(valid=True,route_to_marvin_obstructed=True)),
        execution_guard=lambda:True,diagnostics=blocked_wait_diagnostics(),history=[],
        camera_source_floor=0,open_space_confirmed=True)
    assert result.get('safe_approach_evidence',{}).get('ok'),result.get('reason')


@pytest.mark.parametrize('fault',['wrong_id','wrong_family','corners','no_decode','source_mismatch','receipt_mismatch'])
def test_identity_source_string_alone_cannot_authorize_target(fault):
    p=observe();tag=p['apriltag']
    if fault=='wrong_id':tag['marker_id']=1
    if fault=='wrong_family':tag['family']='25h9'
    if fault=='corners':tag['corners'][0][0]=float('nan')
    if fault=='no_decode':tag['decode_completed']=False
    if fault=='source_mismatch':tag['source_frame_stamp_ns']=0
    if fault=='receipt_mismatch':tag['received_monotonic_seconds']+=2
    assert not tag_identity_valid(p)


def test_provider_cannot_authorize_tag_mission_from_unrelated_conversation():
    from conversation_manager import ConversationResult,ConversationError
    from conversation_service import ConversationService
    from test_conversation_service import FakeConversationManager,FakeMissionSubmitter
    submit=FakeMissionSubmitter()
    manager=FakeConversationManager([ConversationResult(reply='Finding Marvin.',decision_type='MISSION',
        mission_type='FIND_OBJECT',target='marvin',requires_confirmation=False)])
    service=ConversationService(conversation_manager=manager,mission_submitter=submit)
    with pytest.raises(ConversationError,match='explicit_find_marvin'):
        service.process_text('Mayday hello',marvin_target_mode='apriltag')
    assert not submit.calls


def test_non_object_calibration_file_fails_closed(tmp_path,monkeypatch):
    from marvin_apriltag import load_calibration
    f=tmp_path/'bad-cal.json';f.write_text('[]')
    monkeypatch.setenv('MARVIN_APRILTAG_CALIBRATION_FILE',str(f))
    assert load_calibration()=={} and not calibration_valid([],640,480)
