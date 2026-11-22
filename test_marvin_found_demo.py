"""Native retained evidence plus fake stopped missions; never hardware motion."""
import copy
import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from marvin_apriltag import evaluate_tag_found, evaluate_tag_arrival, AprilTagObserver
from robot_bridge.http_response import certified_active_lidar_interruption, certified_pre_start_collision_refusal
from runtime_reporting import result_summary
from test_marvin_apriltag import offline, observe, frame, tag_mission_bundle
from test_marvin_apriltag_visual_reference import reference
from test_find_marvin_closed_loop import motions
import test_marvin_apriltag_arrival_tolerance as helper

RETAINED = json.loads((Path(__file__).parent/'test_fixtures/apriltag/found-demo-retained.json').read_text())


def near_image(marker=0, center=320, size=160):
    if size != 160: return helper_original_image(marker=marker, center=center, size=size)
    pixels = np.full((480, 640), 255, np.uint8)
    if marker is not None:
        tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), marker, 160)
        pixels[190:324, center-64:center+64] = cv2.resize(tag, (128, 134), interpolation=cv2.INTER_NEAREST)
    return pixels


helper_original_image = helper.image


def test_retained_mission_was_search_staleness_not_forward_collision(monkeypatch):
    assert RETAINED['completed_forward_actions'] == 6
    raw = RETAINED['native_interruption']
    assert raw['angular_z'] == -.25 and raw['linear_x'] == 0.
    assert raw['http_status'] == 503 and raw['transport_attempted'] is True
    assert raw['lidar_safety']['effective_age_seconds'] == .31465105302056634
    assert certified_active_lidar_interruption(raw)
    assert certified_pre_start_collision_refusal(raw) is None
    assert raw['stop_certificate']['gait_zero'] and not raw['completed_progress_credit']
    lost = RETAINED['lost_observation']
    monkeypatch.setattr('time.monotonic', lambda: lost['received_monotonic_seconds'])
    assert not evaluate_tag_found(lost)['identified']
    # Last historical positive pair was close but cannot become current after loss.
    previous = RETAINED['last_verified_observation']
    monkeypatch.setattr('time.monotonic', lambda: previous['received_monotonic_seconds'])
    assert evaluate_tag_found(previous) == dict(identified=True, near_target=True,
        motion_authorized=False, near_target_basis='latest_fresh_centered_observation_reaches_an_existing_size_test')
    assert not evaluate_tag_arrival(previous)['candidate']
    monkeypatch.setattr('time.monotonic', lambda: lost['received_monotonic_seconds'])
    assert not evaluate_tag_found(previous)['identified']


def test_found_does_not_change_approach_arrival_rule():
    p = observe(cal=reference(), data=near_image())
    assert evaluate_tag_found(p)['identified'] and evaluate_tag_found(p)['near_target']
    assert not evaluate_tag_arrival(p)['candidate']


@pytest.mark.parametrize('fault', ['far', 'missing', 'wrong_id', 'stale', 'support_stale',
    'duplicate', 'off_center', 'padded', 'unverified_reference'])
def test_invalid_identity_or_distant_target_cannot_supply_partial_success(fault):
    p = observe(cal=reference(), data=near_image())
    if fault == 'far': p = observe(cal=reference(), size=100)
    elif fault == 'missing': p['identity_confirmed'] = False
    elif fault == 'wrong_id': p['apriltag']['marker_id'] = 1
    elif fault == 'stale': p['apriltag']['received_monotonic_seconds'] -= 2.
    elif fault == 'support_stale': p['apriltag_support'][0]['received_monotonic_seconds'] -= 2.
    elif fault == 'duplicate': p['identity_source_frame_stamp_ns'] = p['source_frame_stamp_ns']
    elif fault == 'off_center': p = observe(cal=reference(), data=near_image(center=550))
    elif fault == 'padded':
        p = observe(cal=reference(), size=100)
        for t in p['apriltag_support']: t.update(width_pixels=500., height_pixels=450., apparent_area_pixels_squared=250000.)
    else:
        for t in p['apriltag_support']: t['arrival_reference']['verified'] = False
    e = evaluate_tag_found(p)
    assert not (e['identified'] and e['near_target'])


def test_legacy_refusal_cannot_turn_near_identity_into_demo_success(tmp_path, monkeypatch):
    monkeypatch.setattr(helper,'image',near_image)
    result,state,events = helper.collision_mission(tmp_path,monkeypatch)
    assert result['state']=='BLOCKED' and result['reason']=='apriltag_demo_context_unverified'
    assert result['target_identified'] and not result['marvin_found'] and not result['approach_complete']
    assert result['completed_forward_actions']==1 and state['attempts']==2 and len(motions(events))==1
    assert not result['blocked_wait_history']
    # Historical reporting remains readable; it grants no motion authority.
    summary=result_summary(dict(state='MARVIN_FOUND',marvin_found=True,approach_complete=False))
    assert summary['state']=='MARVIN_FOUND' and summary['marvin_found'] and not summary['approach_complete']


def test_full_arrival_keeps_its_distinct_complete_result(tmp_path, monkeypatch):
    from test_apriltag_display_only_mission import demo_bundle
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch)
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE'
    assert result['approach_complete'] and result['marvin_found']
    assert result['display_outcome']=='MARVIN FOUND — APPROACH COMPLETE'
    assert len(result['safe_approach_evidence']['visual_frames'])==3


@pytest.mark.parametrize('fault', ['far', 'wrong_id', 'camera_stale', 'stop', 'stop_uncertain',
    'wait_stop_uncertain', 'owner', 'delivery', 'cancel'])
def test_obstacles_or_command_safety_failures_cannot_be_relabelled_as_success(tmp_path, monkeypatch, fault):
    monkeypatch.setattr(helper, 'image', near_image)
    result, state, events = helper.collision_mission(tmp_path, monkeypatch, fault)
    assert result['state'] not in {'MARVIN_FOUND', 'SAFE_APPROACH_COMPLETE'}, result['reason']
    assert not result.get('marvin_found') and not result.get('approach_complete')
    assert result['target_identified']  # Historical identity never authorizes another action.
    assert not result['blocked_wait_history']
    assert state['attempts'] == 2 and len(motions(events)) == 1


@pytest.mark.parametrize('fault', ['uncertain', 'nested_stop_failed', 'nested_zero_failed', 'identity_expired'])
def test_terminal_stop_uncertainty_cannot_preserve_arrival_success(tmp_path, monkeypatch, fault):
    from test_apriltag_display_only_mission import demo_bundle
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch)
    stop=robot.stop;calls=[]
    def uncertain():
        value=stop();calls.append(value)
        if len(calls)==3:  # Action STOP, arrival STOP, then terminal STOP.
            if fault=='uncertain':value['delivery_uncertain']=True
            elif fault=='nested_stop_failed':value['stop_result']=dict(ok=False)
            elif fault=='nested_zero_failed':value['stop_result']=dict(ok=True,controller_gait_zero=False)
            else:clock[0]+=2_000_000_000
        return value
    robot.stop=uncertain
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert len(calls)==3
    assert result['state']=='BLOCKED' and not result['marvin_found']
    assert result['reason']==('find_marvin_visual_arrival_confirmation_expired'
        if fault=='identity_expired' else 'find_marvin_stop_or_bridge_failed')


def test_near_identity_without_a_completed_forward_remains_blocked(tmp_path, monkeypatch):
    rt, b, robot, events, clock = tag_mission_bundle(tmp_path, monkeypatch)
    (tmp_path/'tag-calibration.json').write_text(json.dumps(reference()))
    attempts = []
    def refuse(**kw):
        attempts.append(kw)
        v = copy.deepcopy(helper.FIXTURE['refusal']); v['duration'] = kw['seconds']
        return v
    robot.move_forward = refuse
    native = b.set_marvin_target_mode
    def fetch():
        clock[0] += 50_000_000
        return frame(near_image(), stamp=clock[0])
    def select(mode):
        native(mode)
        if mode == 'apriltag': b._marvin_apriltag_observer = AprilTagObserver(fetch, calibration=reference())
    b.set_marvin_target_mode = select; rt.MARVIN_BLOCKED_WAIT_MAX_SECONDS = .25
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag', marvin_open_space_confirmed=True))
    out = rt.run_once()
    assert out['state'] == 'BLOCKED' and out['target_identified']
    assert not out['marvin_found'] and not out['approach_complete']
    assert out['completed_forward_actions'] == 0 and len(attempts) == 1 and not motions(events)
