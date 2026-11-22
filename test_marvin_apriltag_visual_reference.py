"""Real 305 mm image reference; all controller clients/receipt times are fake."""
import copy
import json
import time
from pathlib import Path

import pytest
from marvin_apriltag import (AprilTagObserver, AprilTagDetector, evaluate_tag_arrival,
    visual_reference_valid, marker_measurements)
from test_marvin_apriltag import offline, frame, observe, image, arrival_runtime

ROOT=Path(__file__).parent

def reference():
    return json.loads((ROOT/'configs/marvin_apriltag_visual_reference_305mm.json').read_text())

def native_observation():
    return observe(data=(ROOT/'test_fixtures/apriltag/marvin-id0-305mm.jpg').read_bytes(),cal=reference())

def test_actual_stationary_reference_decodes_and_qualifies_without_metric_pose():
    o=native_observation();t=o['apriltag']
    assert o['identity_confirmed'] and 164<t['width_pixels']<167
    assert 164<t['height_pixels']<166 and 27200<t['apparent_area_pixels_squared']<27400
    assert not t['pose']['valid']
    a=evaluate_tag_arrival(o)
    assert a['candidate'] and a['reference_camera_distance_m']==.305 and not a['metric_pose_required']

def test_default_threshold_window_reproduces_close_marker_miss():
    d=AprilTagDetector({});p=d.detector.getDetectorParameters();p.adaptiveThreshWinSizeMax=23;d.detector.setDetectorParameters(p)
    f=frame((ROOT/'test_fixtures/apriltag/marvin-id0-305mm.jpg').read_bytes())
    assert not d.detect(f)['valid']
    assert AprilTagDetector({}).detect(f)['valid']

def test_actual_distant_marker_cannot_arrive_at_close_reference():
    o=observe(data=(ROOT/'test_fixtures/apriltag/marvin-id0.jpg').read_bytes(),cal=reference())
    assert o['identity_confirmed'] and not evaluate_tag_arrival(o)['candidate']

@pytest.mark.parametrize('fault',['wrong_id','expired','support_expired','uncentered','padded_box','reference_resolution','reference_distance','unverified'])
def test_reference_faults_never_complete(fault):
    o=native_observation();t=o['apriltag']
    if fault=='wrong_id':t['marker_id']=1
    if fault=='expired':t['received_monotonic_seconds']-=2
    if fault=='support_expired':o['apriltag_support'][0]['received_monotonic_seconds']-=2
    if fault=='uncentered':t['center_x']=620.
    if fault=='padded_box':
        # A far marker cannot arrive by inflating telemetry dimensions.
        o=observe(cal=reference(),size=80)
        for q in o['apriltag_support']:q['width_pixels']=600.;q['height_pixels']=450.;q['apparent_area_pixels_squared']=270000.
    if fault=='reference_resolution':t['arrival_reference']['image_width']=1280
    if fault=='reference_distance':t['arrival_reference']['reference_camera_distance_m']=.60
    if fault=='unverified':t['arrival_reference']['verified']=False
    assert not evaluate_tag_arrival(o)['candidate']

def test_three_new_observations_on_real_reference_require_existing_stop_and_zero():
    rt,_=arrival_runtime();o=native_observation();rt.behavior_manager.preview=o
    data=(ROOT/'test_fixtures/apriltag/marvin-id0-305mm.jpg').read_bytes()
    frames=[frame(data,stamp=i) for i in range(3,7)]
    observer=AprilTagObserver(lambda:frames.pop(0),calibration=reference())
    rt.behavior_manager.reacquire_find_marvin_v2=lambda **kw:dict(preview_result=observer.observe(minimum_stamp=kw.get('minimum_source_frame_stamp_ns')))
    result=rt._confirm_marvin_visual_arrival(rt.observe_find_marvin_v2(),lambda:True)
    assert result['ok'],result.get('reason')
    assert len(result['visual_frames'])==3
    assert [x['source_frame_stamp_ns'] for x in result['visual_frames']]==[2,4,6]

def test_clipped_tag_cannot_become_a_size_candidate():
    import cv2
    import numpy as np
    a=image();a=np.roll(a,300,axis=1)  # marker crosses the image edge
    f=[frame(a,stamp=i)for i in (1,2)]
    o=AprilTagObserver(lambda:f.pop(0),calibration=reference()).observe()
    assert not o['identity_confirmed'] and not evaluate_tag_arrival(o)['candidate']


def test_each_frame_must_meet_all_thresholds_independent_medians_cannot_arrive():
    import cv2
    import numpy as np
    tag=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),0,190)
    frames=[]
    for stamp,(width,height) in enumerate([(190,120),(120,190)],1):
        pixels=np.full((480,640),255,np.uint8)
        pixels[150:150+height,220:220+width]=cv2.resize(tag,(width,height),interpolation=cv2.INTER_NEAREST)
        frames.append(frame(pixels,stamp=stamp))
    o=AprilTagObserver(lambda:frames.pop(0),calibration=reference()).observe()
    assert o['identity_confirmed']
    assert np.median([x['width_pixels']for x in o['apriltag_support']])>=reference()['minimum_width_pixels']
    assert np.median([x['height_pixels']for x in o['apriltag_support']])>=reference()['minimum_height_pixels']
    assert not evaluate_tag_arrival(o)['candidate']


def test_retained_near_target_geometry_shortens_before_guard_without_changing_speed():
    from runtime import CognitiveRuntime
    from local_motion_safety_envelope import _distance_to_segment,LOCAL_LIDAR_PROTECTED_RADIUS_M
    from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS
    # Original forward return: calibration scan755388, transformed to base_link.
    point=dict(x_m=.37828989436353966,y_m=-.0023878665143439145)
    rt=object.__new__(CognitiveRuntime)
    duration=rt._marvin_forward_duration({},dict(local_motion_geometry=dict(points=[point])))
    assert FIND_MARVIN_FORWARD_SPEED_MPS==.15 and FIND_MARVIN_FORWARD_MAX_SECONDS==1.
    assert LOCAL_LIDAR_PROTECTED_RADIUS_M==.30
    assert 0<duration<1. and duration==pytest.approx(.5219893186149,abs=.00002)
    assert _distance_to_segment(point['x_m'],point['y_m'],.15,0.)<=.30
    assert _distance_to_segment(point['x_m'],point['y_m'],.15*duration,0.)>.30
    assert rt._marvin_forward_duration({},dict(local_motion_geometry=dict(points=[dict(x_m=.299,y_m=0.)])))==0.


def test_real_reference_arrival_completes_before_any_forward_dispatch(tmp_path,monkeypatch):
    from test_marvin_apriltag import tag_mission_bundle
    from test_find_marvin_closed_loop import motions
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    calibration_path=tmp_path/'tag-calibration.json';calibration_path.write_text(json.dumps(reference()))
    native=b.set_marvin_target_mode
    data=(ROOT/'test_fixtures/apriltag/marvin-id0-305mm.jpg').read_bytes()
    def fetch():
        clock[0]+=50_000_000
        return frame(data,stamp=clock[0])
    def select(mode):
        native(mode)
        if mode=='apriltag':b._marvin_apriltag_observer=AprilTagObserver(fetch,calibration=reference())
    b.set_marvin_target_mode=select
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag',marvin_open_space_confirmed=True))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result.get('reason')
    assert result['actions_executed']==0 and not motions(events)
