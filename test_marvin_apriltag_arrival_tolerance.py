"""Offline tolerance and certified collision-refusal replay; no hardware clients.

The retained pair is real detector metadata, not three historical observations.
Later frames in fake missions are generated test images, not historical proof.
"""
import copy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from marvin_apriltag import marker_measurements, evaluate_tag_arrival, AprilTagObserver
from robot_bridge.http_response import certified_pre_start_collision_refusal, certified_pre_start_stale_refusal
from test_marvin_apriltag import offline, observe, frame, image, tag_mission_bundle
from test_marvin_apriltag_visual_reference import reference
from test_find_marvin_closed_loop import motions

FIXTURE = json.loads((Path(__file__).parent/'test_fixtures/apriltag/arrival-tolerance-retained.json').read_text())


def test_historical_tolerance_and_current_observed_size_provenance():
    c = reference()
    previous = c['previous_arrival_policy']
    for key in ('minimum_width_pixels', 'minimum_height_pixels', 'minimum_area_pixels_squared'):
        divisor = 1.10**(2 if 'area' in key else 1)
        exact = c['original_reference_thresholds'][key]/divisor
        assert exact <= previous[key] < exact + (1 if 'area' in key else .1)
    assert c['reference_camera_distance_m'] == .305
    assert previous['nominal_earliest_camera_distance_m'] == .3355
    assert 'nominal_earliest_camera_distance_m' not in c
    assert 'not independently measured' in c['threshold_basis']
    # Actual source corners, not independent medians, qualify at the reference.
    valid = [x for x in FIXTURE['calibration_observations'] if x['valid']]
    assert len(valid) >= 10
    for x in valid:
        w,h,a = marker_measurements(x['corners'])
        assert w >= c['minimum_width_pixels'] and h >= c['minimum_height_pixels'] and a >= c['minimum_area_pixels_squared']


def test_exact_retained_final_pair_passes_size_but_is_not_three_observations():
    c = reference()
    pair = FIXTURE['pair']
    assert len(pair) == 2 and pair[0]['source_frame_stamp_ns'] != pair[1]['source_frame_stamp_ns']
    for x in pair:
        w,h,a = marker_measurements(x['corners'])
        assert w >= c['minimum_width_pixels'] and h >= c['minimum_height_pixels'] and a >= c['minimum_area_pixels_squared']
        assert abs(x['center_x']/x['image_width']-.5) <= .30
        old = c['original_reference_thresholds']
        assert w < old['minimum_width_pixels'] and h < old['minimum_height_pixels'] and a < old['minimum_area_pixels_squared']


def test_exact_retained_refusal_is_stationary_only_and_does_not_become_staleness():
    cert = certified_pre_start_collision_refusal(FIXTURE['refusal'])
    assert cert and cert['lidar_safety'] == FIXTURE['refusal']['lidar_safety']
    assert cert['transport_attempted'] is False and cert['completed_progress_credit'] is False
    assert certified_pre_start_stale_refusal(FIXTURE['refusal']) is None


def test_existing_stale_certificate_keeps_its_original_routing():
    body=copy.deepcopy(FIXTURE['refusal'])
    body['reason']=body['lidar_safety']['reason']='active_lidar_stale'
    body['lidar_safety']['effective_age_seconds']=.301
    assert certified_pre_start_stale_refusal(body)
    assert certified_pre_start_collision_refusal(body) is None


def test_actual_retained_pair_replays_as_candidate_but_cannot_complete_without_new_frames(monkeypatch):
    from test_marvin_apriltag import arrival_runtime
    tags=copy.deepcopy(FIXTURE['pair'])
    for tag in tags:
        tag['source_frame_stamp_ns']=int(tag['source_frame_stamp_ns'])
        tag['arrival_reference']=reference()
    clock=[tags[0]['received_monotonic_seconds']-.01]
    monkeypatch.setattr('time.monotonic',lambda:clock[0])
    monkeypatch.setattr('time.sleep',lambda seconds:clock.__setitem__(0,clock[0]+seconds))
    def fetch():
        tag=tags.pop(0);clock[0]=tag['received_monotonic_seconds']
        return SimpleNamespace(source_frame_stamp_ns=tag['source_frame_stamp_ns'],tag=tag)
    observer=AprilTagObserver(fetch,calibration=reference())
    observer.detector.detect=lambda f:f.tag
    p=observer.observe()
    assert evaluate_tag_arrival(p)['candidate']
    original=copy.deepcopy(p)
    for tag in original['apriltag_support']:
        tag['arrival_reference'].update(reference()['original_reference_thresholds'])
    assert not evaluate_tag_arrival(original)['candidate']
    rt,_=arrival_runtime();rt.behavior_manager.preview=p
    # Same old source/receipt pair must not count as new confirmation frames.
    rt.behavior_manager.reacquire_find_marvin_v2=lambda **kw:dict(preview_result=copy.deepcopy(p))
    confirmed=rt._confirm_marvin_visual_arrival(rt.observe_find_marvin_v2(),lambda:True)
    assert not confirmed['ok'] and confirmed['reason']=='find_marvin_visual_arrival_confirmation_expired'


@pytest.mark.parametrize('fault', ['uncertain','start','status','missing_scan','source_fault','stale',
    'negative_age','radius','reason','accepted_command','credit'])
def test_uncertain_or_inconsistent_refusals_never_enter_stationary_arrival(fault):
    x = copy.deepcopy(FIXTURE['refusal'])
    if fault == 'uncertain': x['delivery_uncertain'] = True
    if fault == 'start': x['transport_attempted'] = True
    if fault == 'status': x['http_status'] = 503
    if fault == 'missing_scan': x['lidar_safety'].pop('source_stamp_ns')
    if fault == 'source_fault': x['lidar_safety']['source_fault'] = 'active_lidar_source_regressed'
    if fault == 'stale': x['lidar_safety']['effective_age_seconds'] = .301
    if fault == 'negative_age': x['lidar_safety']['effective_age_seconds'] = -.01
    if fault == 'radius': x['lidar_safety']['protected_radius_m'] = .29
    if fault == 'reason': x['lidar_safety']['reason'] = 'active_lidar_clear'
    if fault == 'accepted_command': x['generation'] = 124
    if fault == 'credit': x['completed_progress_credit'] = True
    assert certified_pre_start_collision_refusal(x) is None


@pytest.mark.parametrize('fault', ['far','wrong_id','expired','duplicate','tilt','off_center'])
def test_relaxed_rule_keeps_identity_freshness_and_both_dimensions(fault):
    o = observe(size=160,cal=reference())
    assert evaluate_tag_arrival(o)['candidate']
    if fault == 'far': o = observe(size=100,cal=reference())
    if fault == 'wrong_id': o['apriltag']['marker_id'] = 1
    if fault == 'expired': o['apriltag_support'][0]['received_monotonic_seconds'] -= 2.
    if fault == 'duplicate': o['apriltag_support'][0]['source_frame_stamp_ns'] = o['source_frame_stamp_ns']
    if fault == 'off_center': o['apriltag']['center_x'] = 600.
    if fault == 'tilt':
        # A wide but foreshortened quad must still meet the height and area limits.
        for x in o['apriltag_support']:
            q=np.array(x['corners']);q[:,1]=q[:,1].mean()+(q[:,1]-q[:,1].mean())*.7;x['corners']=q.tolist()
    assert not evaluate_tag_arrival(o)['candidate']


def collision_mission(tmp_path, monkeypatch, fault=None):
    rt,b,robot,events,clock = tag_mission_bundle(tmp_path,monkeypatch)
    state = dict(refused=False,attempts=0,camera_after_stop=0,stops=0)
    original_move = robot.move_forward
    def move(*,speed,seconds,dispatch_guard=None):
        state['attempts'] += 1
        if state['attempts'] == 1:
            return original_move(speed=speed,seconds=seconds,dispatch_guard=dispatch_guard)
        if fault == 'clear_resume' and state['attempts'] == 3:
            return original_move(speed=speed,seconds=seconds,dispatch_guard=dispatch_guard)
        assert state['attempts'] == 2, 'Rejected action was automatically repeated'
        assert dispatch_guard is None or dispatch_guard()
        state['refused'] = True
        value = copy.deepcopy(FIXTURE['refusal'])
        value['duration'] = seconds  # Fake mission demand; original certificate tested unchanged above.
        if fault in {'active_intrusion','active_far','active_stop'}:
            from test_marvin_continuous_lidar_recovery import certificate
            value=certificate(axes=(speed,0.,0.),duration=seconds)[0]
        if fault == 'delivery': value['delivery_uncertain'] = True
        return value
    robot.move_forward = move
    native_select = b.set_marvin_target_mode
    def fetch():
        stopped = state['refused']
        if stopped:
            assert robot.status()['motion']['linear_x'] == 0.
            state['camera_after_stop'] += 1
            if fault == 'cancel': rt.submit_intent(dict(intent='STOP'))
        clock[0] += 50_000_000
        marker = 1 if stopped and fault == 'wrong_id' else 0
        size = 100 if not stopped or fault in {'far','active_far'} or fault=='clear_resume' and state['attempts']<3 else 160
        return frame(image(marker=marker,size=size),stamp=clock[0],age=2. if stopped and fault=='camera_stale' else 0.)
    def select(mode):
        native_select(mode)
        if mode == 'apriltag': b._marvin_apriltag_observer = AprilTagObserver(fetch,calibration=reference())
    b.set_marvin_target_mode = select
    # A genuine obstruction remains present throughout the stationary wait.
    read = rt.world_model.get_lidar_obstacles
    def lidar(**kw):
        sample=read(**kw)
        if state['refused'] and fault!='clear_resume': sample['local_motion_geometry']['points'].append(dict(x_m=.29,y_m=0.))
        return sample
    rt.world_model.get_lidar_obstacles = lidar
    original_stop = robot.stop
    def stop():
        result = original_stop()
        if state['refused']: state['stops'] += 1
        if state['refused'] and fault in {'stop','active_stop'}: result['ok'] = False
        if state['refused'] and fault == 'stop_uncertain': result['delivery_uncertain'] = True
        if state['refused'] and state['stops'] == 2 and fault == 'wait_stop_uncertain': result['delivery_uncertain'] = True
        return result
    robot.stop = stop
    if fault == 'owner':
        status=robot.status
        def changed():
            result=status()
            if state['camera_after_stop']: result['guarded_controller']['generation'] += 1
            return result
        robot.status = changed
    rt.MARVIN_BLOCKED_WAIT_MAX_SECONDS = 2. if fault=='clear_resume' else .25  # Test-only; production unchanged.
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag',marvin_open_space_confirmed=True))
    return rt.run_once(),state,events


def test_legacy_collision_refusal_cannot_enter_demo_arrival_recovery(tmp_path,monkeypatch):
    result,state,events = collision_mission(tmp_path,monkeypatch)
    assert result['state']=='BLOCKED' and result['reason']=='apriltag_demo_context_unverified'
    assert result['completed_forward_actions']==result['actions_executed']==1
    assert state['attempts']==2 and len(motions(events))==1
    assert state['camera_after_stop']==0 and not result['blocked_wait_history']


@pytest.mark.parametrize('fault',['far','wrong_id','camera_stale','stop','stop_uncertain','wait_stop_uncertain','owner','delivery','cancel'])
def test_collision_refusal_never_completes_or_repeats_motion_on_invalid_evidence(tmp_path,monkeypatch,fault):
    result,state,events = collision_mission(tmp_path,monkeypatch,fault)
    assert result['state'] != 'SAFE_APPROACH_COMPLETE', result
    assert not result.get('arrived_at_marvin')
    assert result['completed_forward_actions'] == result['actions_executed'] == 1
    assert not result['blocked_wait_history']
    assert state['attempts'] == 2 and len(motions(events)) == 1
    if fault == 'delivery': assert result['reason'] == 'find_marvin_action_delivery_uncertain'


def test_local_clear_route_cannot_replay_native_collision_refusal(tmp_path,monkeypatch):
    result,state,events = collision_mission(tmp_path,monkeypatch,'clear_resume')
    assert result['state'] == 'BLOCKED' and result['reason'] == 'apriltag_demo_context_unverified'
    assert result['actions_executed'] == result['completed_forward_actions'] == 1
    assert state['attempts'] == 2 and len(motions(events)) == 1


@pytest.mark.parametrize('fault',['active_intrusion','active_far','active_stop'])
def test_legacy_native_interruption_never_enters_demo_lidar_recovery(tmp_path,monkeypatch,fault):
    result,state,events=collision_mission(tmp_path,monkeypatch,fault)
    assert result['state']=='BLOCKED' and not result['blocked_wait_history']
    assert result['completed_forward_actions']==result['actions_executed']==1
    assert result['interrupted_forward_attempts']==1
    assert state['attempts']==2 and len(motions(events))==1
    if fault=='active_stop':assert not result.get('blocked_wait_camera_recheck_performed')
