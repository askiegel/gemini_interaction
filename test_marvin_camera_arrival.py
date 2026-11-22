"""Camera-only goal and stopped consensus; all sensing and clients are fakes."""
import copy
import math
import socket
import time
from types import SimpleNamespace

import pytest
from marvin_arrival_policy import evaluate_marvin_pursuit_arrival
from runtime import CognitiveRuntime
from marvin_blocked_wait import blocked_wait_diagnostics
from test_find_marvin_closed_loop import make_runtime, motions, run
from test_marvin_continuous_lidar_recovery import prepare


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):raise AssertionError('No robot, network, ROS, or service access')
    monkeypatch.setattr(socket.socket,'connect',deny)
    monkeypatch.setattr('subprocess.Popen',deny)


def observation(*, fraction=.3,width=640,height=480,height_fraction=.65,center_error=0.,stamp=101,receipt=100.):
    w=width*fraction;x=(width-w)/2
    x+=center_error*width
    h=height*height_fraction;y=(height-h)/2
    box=dict(x1=x,y1=y,x2=x+w,y2=y+h)
    return dict(ok=True,target_found=True,identity_confirmed=True,
        identity_source='gemini_marvin_candidate_selection',identity_source_frame_stamp_ns=50,
        source_frame_stamp_ns=stamp,received_monotonic_seconds=receipt,
        opencv_tracker=dict(active=True,matched=True,quality=.95,threshold=.8,bbox=box,
            image_width=width,image_height=height,source_frame_stamp_ns=stamp,
            received_monotonic_seconds=receipt,target_extent_verified=True))


@pytest.mark.parametrize('width',[320,640,1280])
@pytest.mark.parametrize('fraction,qualifies',[(.299999,False),(.3,True),(.45,True)])
def test_width_threshold_uses_actual_image_size_not_center(width,fraction,qualifies):
    r=evaluate_marvin_pursuit_arrival(observation(fraction=fraction,width=width),now_monotonic=100.)
    assert r['candidate'] is qualifies
    assert r['arrived_at_marvin'] is False  # One frame is never completion.
    assert r['calibration_verified'] is False


@pytest.mark.parametrize('fault',['identity','quality','tracker','stale','future','duplicate_identity',
    'padding','unknown_extent','clipped_left','clipped_top','bbox_nan','wrong_stamp','wrong_session'])
def test_uncertain_geometry_identity_or_freshness_cannot_arrive(fault):
    o=observation();t=o['opencv_tracker']
    if fault=='identity':o['identity_confirmed']=False
    if fault=='quality':t['quality']=.799
    if fault=='tracker':t['matched']=False
    if fault=='stale':t['received_monotonic_seconds']=98.9
    if fault=='future':t['received_monotonic_seconds']=101.
    if fault=='duplicate_identity':o['identity_source_frame_stamp_ns']=101
    if fault=='padding':t['target_extent_verified']=False
    if fault=='unknown_extent':t.pop('target_extent_verified')
    if fault=='clipped_left':t['bbox'].update(x1=0,x2=576)
    if fault=='clipped_top':t['bbox']['y1']=0
    if fault=='bbox_nan':t['bbox']['x1']=math.nan
    if fault=='wrong_stamp':t['source_frame_stamp_ns']=100
    if fault=='wrong_session':o['identity_source']='unverified_continuity'
    assert not evaluate_marvin_pursuit_arrival(o,now_monotonic=100.)['candidate']


def scene(tmp_path,monkeypatch,*,fault=None,wide=True):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]*30,calibrated_arrival=False)
    rt,behavior,robot,events,clock=b;prepare(b,monkeypatch)
    native=robot.status
    raw=behavior.observe_find_marvin_v2
    count=[0]
    def observe():
        value=raw();p=value['preview_result'];t=p['opencv_tracker'];count[0]+=1
        if wide:t['bbox']=dict(x1=32,y1=20,x2=608,y2=400);p['bbox']=t['bbox']
        t['target_extent_verified']=True
        if fault=='padded':t['target_extent_verified']=False
        if fault=='clipped':t['bbox']['y1']=0
        if count[0]>1:
            # Existing strict same-episode post-action continuity contract.
            p.update(identity_source='marvin_locked_tracker_continuity',identity_source_frame_stamp_ns=50,
                post_action_tracker_continuity=True,post_action_source_frame_stamp_ns=behavior.stamps[-2],
                marvin_tracking_episode=dict(state='POST_ACTION_TRACKED',post_action_source_frame_stamp_ns=behavior.stamps[-2]))
        else:p['identity_source_frame_stamp_ns']=50
        if count[0]>1 and fault=='tracker':t['matched']=False;p['identity_confirmed']=False
        if count[0]>1 and fault=='episode':p['identity_source_frame_stamp_ns']=51
        if count[0]>1 and fault=='duplicate':
            p['source_frame_stamp_ns']=t['source_frame_stamp_ns']=behavior.stamps[-2]
        if fault=='camera_stale':t['received_monotonic_seconds']-=2
        return value
    behavior.observe_find_marvin_v2=observe
    behavior.reacquire_find_marvin_v2=lambda **k:observe()
    stop=robot.stop
    def stopped():
        r=stop()
        if fault=='stop':r['ok']=False
        if fault=='cancel':rt.running=False
        if fault=='expired_after_stop' and count[0]>=3:clock[0]+=1_010_000_000
        return r
    robot.stop=stopped
    if fault in {'owner','quarantine','active'}:
        def changed():
            r=native()
            if count[0]>1:
                if fault=='owner':r['guarded_controller']['bridge_epoch']='other'
                if fault=='quarantine':r['guarded_controller']['admission_quarantined']=True
                if fault=='active':r['guarded_controller']['active']=True
            return r
        robot.status=changed
    return b,count


def test_three_new_frames_complete_without_any_lidar_or_motion(tmp_path,monkeypatch):
    b,count=scene(tmp_path,monkeypatch)
    b[0].world_model.get_lidar_obstacles=lambda **k:pytest.fail('Camera completion must not read LiDAR')
    result=run(b[0])
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert count[0]==3 and result['actions_executed']==0 and not motions(b[3])
    assert result['completion_conditional_on']=='camera_only_visual_arrival_not_metric_distance'
    proof=result['safe_approach_evidence']
    assert len(proof['visual_frames'])==3
    assert 'completion_lidar' not in proof and 'range_evidence' not in proof
    assert b[3][-1]=='stop'


@pytest.mark.parametrize('fault',['stop','cancel','tracker','episode','duplicate','owner','quarantine','active','expired_after_stop'])
def test_consensus_or_stop_uncertainty_never_grants_success(tmp_path,monkeypatch,fault):
    b,count=scene(tmp_path,monkeypatch,fault=fault)
    result=run(b[0])
    assert result['state'] in {'BLOCKED','STOPPED','REVERIFY_REQUIRED'},result['reason']
    assert not result['safe_approach_complete'] and not motions(b[3])


def test_stopped_blocked_wait_checks_camera_before_new_lidar(tmp_path,monkeypatch):
    b,count=scene(tmp_path,monkeypatch);rt=b[0]
    sample=rt.world_model.get_lidar_obstacles();sample.update(available=False,valid=False,reason='stale')
    rt.world_model.get_lidar_obstacles=lambda **k:pytest.fail('No LiDAR evidence is required for stopped camera completion')
    result=rt._wait_for_marvin_blocked_route(expected_session=rt.lidar_worker.session,lidar=sample,
        association=dict(route=dict(valid=True,route_to_marvin_obstructed=True)),
        execution_guard=lambda:True,diagnostics=blocked_wait_diagnostics(),history=[],camera_source_floor=1,
        open_space_confirmed=True)
    assert result['safe_approach_evidence'] and count[0]==3 and not motions(b[3])


def test_historical_point_six_does_not_shorten_or_authorize_goal(tmp_path,monkeypatch):
    b,_=scene(tmp_path,monkeypatch,wide=False)
    sample=b[0].world_model.get_lidar_obstacles();tracker=observation(fraction=.2)['opencv_tracker']
    assert b[0]._marvin_forward_duration(tracker,sample)==1.
    assert not b[0]._marvin_visual_arrival_evidence(observation(fraction=.2))['candidate']
    sample['local_motion_geometry']['points']=[dict(x_m=.36,y_m=0.)]
    assert b[0]._marvin_forward_duration(tracker,sample)==pytest.approx(.39999333333)


def test_wide_new_seed_is_unexpanded_without_changing_normal_seed_padding():
    from behavior_manager import BehaviorManager
    wide=dict(x1=32,y1=20,x2=608,y2=400)
    assert BehaviorManager._expand_marvin_tracker_seed_bbox(wide,640,480)==wide
    narrow=dict(x1=200,y1=100,x2=400,y2=300)
    expanded=BehaviorManager._expand_marvin_tracker_seed_bbox(narrow,640,480)
    assert expanded['x1']==160 and expanded['x2']==440


def test_unrelated_obstacle_never_counts_as_arrival_and_wait_is_bounded(tmp_path,monkeypatch):
    b,count=scene(tmp_path,monkeypatch,wide=False);rt=b[0]
    read=rt.world_model.get_lidar_obstacles
    def blocked(**kwargs):
        value=read(**kwargs)
        value['local_motion_geometry']['points'].append(dict(x_m=.25,y_m=0.,distance_m=.25,robot_bearing_deg=0.))
        return value
    rt.world_model.get_lidar_obstacles=blocked
    sample=blocked();diagnostics=blocked_wait_diagnostics()
    result=rt._wait_for_marvin_blocked_route(expected_session=rt.lidar_worker.session,lidar=sample,
        association=dict(route=dict(valid=True,route_to_marvin_obstructed=True)),
        execution_guard=lambda:True,diagnostics=diagnostics,history=[],camera_source_floor=1,
        open_space_confirmed=True)
    assert not result['ok'] and result['safe_approach_evidence'] is None
    assert result['reason']=='find_marvin_blocked_wait_exhausted'
    assert diagnostics['blocked_wait_recheck_count']<=rt.MARVIN_BLOCKED_WAIT_MAX_RECHECKS
    assert not motions(b[3])


def test_arrival_after_completed_forward_does_not_wait_for_lidar_first(tmp_path,monkeypatch):
    b,count=scene(tmp_path,monkeypatch);rt,behavior,robot,events,_=b
    observe=behavior.observe_find_marvin_v2
    def camera():
        value=observe()
        if count[0]==1:
            value['preview_result']['bbox']=dict(x1=260,y1=100,x2=380,y2=300)
            value['preview_result']['opencv_tracker']['bbox']=value['preview_result']['bbox']
        return value
    behavior.observe_find_marvin_v2=camera
    behavior.reacquire_find_marvin_v2=lambda **kw:camera()
    read=rt.world_model.get_lidar_obstacles
    def sensing(**kw):
        if motions(events):pytest.fail('Completed forward must permit camera-only arrival before more LiDAR')
        return read(**kw)
    rt.world_model.get_lidar_obstacles=sensing
    result=run(rt)
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['actions_executed']==1 and len(motions(events))==1
    assert motions(events)[0][1:]==(.15,1.)


def test_native_interruption_checks_camera_before_recovery_exhaustion(tmp_path,monkeypatch):
    from robot_bridge.http_response import server_error
    from test_marvin_continuous_lidar_recovery import response
    b,count=scene(tmp_path,monkeypatch);rt,behavior,robot,events,clock=b
    rt.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES=1
    observe=behavior.observe_find_marvin_v2
    def camera():
        value=observe()
        if count[0]==1:
            value['preview_result']['bbox']=dict(x1=260,y1=100,x2=380,y2=300)
            value['preview_result']['opencv_tracker']['bbox']=value['preview_result']['bbox']
        return value
    behavior.observe_find_marvin_v2=camera
    behavior.reacquire_find_marvin_v2=lambda **kw:camera()
    def interrupted(*,speed,seconds,dispatch_guard=None):
        assert dispatch_guard is None or dispatch_guard()
        events.append(('forward',speed,seconds));clock[0]+=120_000_000
        return server_error(503,response(axes=(speed,0.,0.),duration=seconds),endpoint='/motion')
    robot.move_forward=interrupted
    result=run(rt)
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['actions_executed']==0 and len(motions(events))==1
    assert result['completed_forward_actions']==0


def test_retained_72_credit_prefix_survives_fresh_to_stale_copy_recovery(tmp_path,monkeypatch):
    import json
    from pathlib import Path
    from marvin_arrival_policy import evaluate_marvin_pursuit_arrival as actual_camera_policy
    prefix=json.loads((Path(__file__).parent/'test_fixtures/marvin_744973e5_completed_prefix.json').read_text())['completed_actions']
    b,count=scene(tmp_path,monkeypatch,wide=False);rt,behavior,robot,events,clock=b
    monkeypatch.setattr('runtime.evaluate_marvin_pursuit_arrival',actual_camera_policy)
    behavior.specs=iter([(h['horizontal_error'],2.)for h in prefix]+[(0,2.)]*10)
    camera=behavior.observe_find_marvin_v2
    def observation_now():
        value=camera()
        p=value['preview_result'];t=p['opencv_tracker']
        # Retained bearings, synthetic in-frame extents: fixed120px fake boxes
        # would cross the image edge for the original far-right observations.
        error=t['horizontal_error'];half=min(60.,319.-abs(error))
        box=dict(x1=320.+error-half,y1=100,x2=320.+error+half,y2=300)
        if len(motions(events))>=73:box=dict(x1=32,y1=20,x2=608,y2=400)
        p['bbox']=t['bbox']=box
        return value
    behavior.observe_find_marvin_v2=observation_now
    behavior.reacquire_find_marvin_v2=lambda **kw:observation_now()
    inside=[False];refused=[False];execute=behavior.execute_single_marvin_approach_step
    def primitive(**kw):
        inside[0]=True
        try:return execute(**kw)
        finally:inside[0]=False
    behavior.execute_single_marvin_approach_step=primitive
    read=rt.world_model.get_lidar_obstacles
    def sensing(**kw):
        value=read(**kw)
        if inside[0] and len(motions(events))==72 and not refused[0]:
            refused[0]=True
            value.update(reason='fresh',available=True,valid=True,received_monotonic_seconds=time.monotonic(),
                age_at_receipt_seconds=.2995,effective_age_seconds=.2995)
            clock[0]+=1_000_000  # Synthetic crossing between read and evaluation.
        return value
    rt.world_model.get_lidar_obstacles=sensing
    result=run(rt)
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['actions_executed']==73 and len(motions(events))==73
    recovery,=result['stationary_lidar_recovery_history'];assert recovery['ok']
    rejected=next(h for h in result['history']if h['result']['reason']=='marvin_single_approach_lidar_not_trusted')
    index=result['history'].index(rejected)
    assert sum(h['motion_executed']for h in result['history'][:index])==72
    assert rejected['result']['actions_executed']==0 and not rejected['motion_executed']
    next_action=next(h for h in result['history'][index+1:]if h['motion_executed'])
    assert next_action['source_frame_stamp_ns']>rejected['source_frame_stamp_ns']


def test_local_collision_wait_needs_no_target_bearing_or_range(tmp_path,monkeypatch):
    from test_marvin_jit_veto_blocked_wait import evidence_bundle
    b,result,admit=evidence_bundle(tmp_path,monkeypatch)
    evidence=result['pre_transport_jit_veto']
    # A true current bounded-footprint obstruction, rather than the archived
    # fixture's .65m lookahead surface (outside this .15m command).
    evidence['lidar_snapshot']['local_motion_geometry']['points'].append(dict(x_m=.25,y_m=0.))
    a=evidence['target_association']
    for key in list(a):
        if 'bearing' in key or 'distance' in key:a.pop(key)
    admitted=admit()
    assert admitted and admitted['association']['route']['route_to_marvin_obstructed']
    assert not motions(b[3])


def test_historical_target_corridor_cannot_create_a_current_command_veto(tmp_path,monkeypatch):
    from test_marvin_jit_veto_blocked_wait import evidence_bundle
    b,result,admit=evidence_bundle(tmp_path,monkeypatch)
    geometry=result['pre_transport_jit_veto']['lidar_snapshot']['local_motion_geometry']
    geometry['points']=[p for p in geometry['points'] if (p['x_m'],p['y_m']) != (.25,0.)]
    # Archived .65m lookahead surface does not enter this .15m swept command.
    # It cannot fabricate a collision or admit a stopped collision recovery.
    assert admit() is None
    assert not motions(b[3])


@pytest.mark.parametrize('height',[240,480,720])
@pytest.mark.parametrize('fraction,qualifies',[(.649999,False),(.65,True),(.75,True)])
def test_approved_height_threshold_uses_actual_frame_height(height,fraction,qualifies):
    o=observation(height=height,height_fraction=fraction)
    assert evaluate_marvin_pursuit_arrival(o,now_monotonic=100.)['candidate'] is qualifies


@pytest.mark.parametrize('error,qualifies',[(-.300001,False),(-.30,True),(-.20,True),
    (0.,True),(.20,True),(.30,True),(.300001,False)])
def test_approved_center_band_has_inclusive_boundaries(error,qualifies):
    assert evaluate_marvin_pursuit_arrival(observation(center_error=error),now_monotonic=100.)['candidate'] is qualifies


def test_three_frame_consensus_rejects_a_middle_frame_below_height_goal(tmp_path,monkeypatch):
    b,count=scene(tmp_path,monkeypatch);rt,behavior=b[:2];observe=behavior.observe_find_marvin_v2
    def camera():
        value=observe()
        if count[0]==2:
            box=dict(x1=220,y1=100,x2=420,y2=410) #310/480<65%
            value['preview_result']['bbox']=value['preview_result']['opencv_tracker']['bbox']=box
        return value
    behavior.observe_find_marvin_v2=camera;behavior.reacquire_find_marvin_v2=lambda **kw:camera()
    result=run(rt)
    assert not result['safe_approach_complete'] and not motions(b[3])
    assert result['reason']=='find_marvin_visual_arrival_consistency_unverified'


def test_three_actual_retained_images_complete_with_real_tracker_and_fake_transport(tmp_path,monkeypatch):
    import json,hashlib
    from pathlib import Path
    import cv2
    from behavior_manager import BehaviorManager
    from marvin_local_tracker import MarvinLocalTracker
    from test_marvin_dynamic_size import frame
    root=Path(__file__).parent/'test_fixtures'
    retained=json.loads((root/'marvin_v1_visual_size.json').read_text())['frames'][1:]
    assert len({hashlib.sha256((root/r['file']).read_bytes()).hexdigest()for r in retained})==3
    first=cv2.imread(str(root/retained[0]['file']),cv2.IMREAD_GRAYSCALE);target=retained[0]['bbox']
    seed=BehaviorManager._expand_marvin_tracker_seed_bbox(target,640,480)
    tracker=MarvinLocalTracker(frame(first,50),seed);tracker.enable_target_size_tracking(target)
    b,count=scene(tmp_path,monkeypatch,wide=False);rt,behavior=b[:2];observe=behavior.observe_find_marvin_v2
    def camera():
        value=observe();p=value['preview_result'];r=retained[count[0]-1]
        image=cv2.imread(str(root/r['file']),cv2.IMREAD_GRAYSCALE)
        fresh=frame(image,p['source_frame_stamp_ns']);fresh.received_monotonic_seconds=time.monotonic()
        box=tracker.update(fresh);assert box is not None
        diagnostic=BehaviorManager._opencv_tracker_diagnostic(tracker,fresh,box)
        p['bbox']=box;p['opencv_tracker']=diagnostic
        return value
    behavior.observe_find_marvin_v2=camera;behavior.reacquire_find_marvin_v2=lambda **kw:camera()
    rt.world_model.get_lidar_obstacles=lambda **kw:pytest.fail('Arrival must not consult LiDAR')
    result=run(rt)
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert count[0]==3 and not motions(b[3]) and result['actions_executed']==0
    frames=result['safe_approach_evidence']['visual_frames'];assert len(frames)==3
    assert len({r['source_frame_stamp_ns']for r in frames})==3
    for observed in frames:
        t=observed['opencv_tracker'];box=t['target_bbox']
        assert (box['y2']-box['y1'])/t['image_height']>=.65
        assert (box['x2']-box['x1'])/t['image_width']>=.30
