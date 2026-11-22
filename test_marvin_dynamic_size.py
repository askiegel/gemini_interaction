"""Actual OpenCV pixels, synthetic zooms and retained photos; no network/motion."""
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
from behavior_manager import BehaviorManager
from marvin_local_tracker import MarvinLocalTracker
from marvin_arrival_policy import evaluate_marvin_pursuit_arrival
from test_marvin_camera_arrival import observation


def frame(image,stamp):
    ok,data=cv2.imencode('.png',image);assert ok
    return SimpleNamespace(data=data.tobytes(),width=image.shape[1],height=image.shape[0],
        source_frame_stamp_ns=stamp,received_monotonic_seconds=100.+stamp/1000)


def scene(scale=1.,*,center=(320,240),blank=False):
    rng=np.random.default_rng(11)
    patch=cv2.GaussianBlur(rng.integers(20,235,(160,120),dtype=np.uint8),(3,3),0)
    cv2.circle(patch,(30,40),19,250,3)
    target=cv2.resize(patch,None,fx=scale,fy=scale,interpolation=cv2.INTER_LINEAR)
    h,w=target.shape;x=round(center[0]-w/2);y=round(center[1]-h/2)
    image=np.full((480,640),12,np.uint8)
    if not blank:image[y:y+h,x:x+w]=target
    return image,dict(x1=x,y1=y,x2=x+w,y2=y+h)


def test_existing_template_matches_real_zoom_without_resetting_identity():
    image,box=scene();tracker=MarvinLocalTracker(frame(image,1),box)
    tracker.enable_target_size_tracking(box);original=tracker.template.copy();identity=id(tracker)
    widths=[]
    for i,scale in enumerate((1.,1.05,1.10,1.155,1.21),2):
        image,expected=scene(scale);bbox=tracker.update(frame(image,i))
        assert bbox is not None and tracker.last_quality>=.8
        measured=tracker.target_size_diagnostics()['target_bbox'];width=measured['x2']-measured['x1']
        assert width==pytest.approx(expected['x2']-expected['x1'],abs=2)
        widths.append(width)
    assert widths==sorted(widths) and widths[-1]>widths[0]*1.19
    assert id(tracker)==identity and np.array_equal(original,tracker.template)


def test_target_extent_excludes_background_padding():
    image,target=scene();seed=BehaviorManager._expand_marvin_tracker_seed_bbox(target,640,480)
    tracker=MarvinLocalTracker(frame(image,1),seed);tracker.enable_target_size_tracking(target)
    assert tracker.update(frame(image,2))==seed
    diagnostic=BehaviorManager._opencv_tracker_diagnostic(tracker,frame(image,2),seed)
    assert diagnostic['target_bbox']==target and diagnostic['target_extent_verified']
    assert diagnostic['bbox']['x2']-diagnostic['bbox']['x1']>120
    assert diagnostic['target_bbox']['x2']-diagnostic['target_bbox']['x1']==120
    assert diagnostic['source_frame_stamp_ns']==2


def test_background_drift_cannot_measure_arrival():
    image,target=scene();tracker=MarvinLocalTracker(frame(image,1),target)
    tracker.enable_target_size_tracking(target)
    assert tracker.update(frame(scene(blank=True)[0],2)) is None
    assert tracker.target_size_diagnostics()['target_bbox'] is None
    assert not tracker.target_size_diagnostics()['target_extent_verified']


def test_missing_target_extent_does_not_promote_a_coverage_tile():
    image,target=scene();tracker=MarvinLocalTracker(frame(image,1),target)
    assert tracker.update(frame(image,2)) is not None
    assert not tracker.target_size_diagnostics()['target_extent_verified']


@pytest.mark.parametrize('fault',['padded','clipped','stale','not_verified'])
def test_arrival_uses_current_actual_extent_and_rejects_false_proximity(fault):
    o=observation();t=o['opencv_tracker'];t['target_bbox']=dict(t['bbox'])
    if fault=='padded':t['target_bbox'].update(x1=260,x2=380)
    if fault=='clipped':t['target_bbox'].update(x1=0,x2=576)
    if fault=='stale':t['received_monotonic_seconds']=98.
    if fault=='not_verified':t['target_extent_verified']=False
    assert not evaluate_marvin_pursuit_arrival(o,now_monotonic=100.)['candidate']


def test_true_extent_can_qualify_even_when_tracking_patch_would_be_clipped():
    o=observation();t=o['opencv_tracker'];t['target_bbox']=dict(t['bbox'])
    t['bbox']=dict(x1=0,y1=10,x2=640,y2=450)  # Context padding is not target size.
    assert evaluate_marvin_pursuit_arrival(o,now_monotonic=100.)['candidate']


def test_target_extent_cannot_be_configured_outside_seed():
    image,target=scene();tracker=MarvinLocalTracker(frame(image,1),target)
    with pytest.raises(ValueError,match='outside_seed'):
        tracker.enable_target_size_tracking(dict(x1=0,y1=0,x2=600,y2=400))


def test_target_size_outside_tracking_patch_cannot_qualify():
    o=observation();t=o['opencv_tracker'];t['bbox']=dict(x1=200,y1=30,x2=440,y2=420)
    t['target_bbox']=dict(x1=32,y1=40,x2=608,y2=400)
    assert not evaluate_marvin_pursuit_arrival(o,now_monotonic=100.)['candidate']


def test_retained_actual_v1_frames_support_height_alternative_not90percent_width():
    import json
    from pathlib import Path
    root=Path(__file__).parent/'test_fixtures'
    evidence=json.loads((root/'marvin_v1_visual_size.json').read_text())
    for annotated in evidence['frames']:
        box=annotated['bbox'];image=cv2.imread(str(root/annotated['file']),cv2.IMREAD_GRAYSCALE)
        assert image.shape==(480,640)
        width=(box['x2']-box['x1'])/640;height=(box['y2']-box['y1'])/480
        assert width<.9
        assert (height>=.65 and width>=.30)==annotated['file'].endswith(('near0.jpg','near1.jpg','near2.jpg'))
        # A full-target box90%wide at the actual observed shape would exceed
        # frame height; this geometric limitation does not use LiDAR distance.
        assert .9*640/((box['x2']-box['x1'])/(box['y2']-box['y1']))>480
    image=cv2.imread(str(root/'marvin_v1_size_near0.jpg'),cv2.IMREAD_GRAYSCALE)
    box=evidence['frames'][1]['bbox'];seed=BehaviorManager._expand_marvin_tracker_seed_bbox(box,640,480)
    tracker=MarvinLocalTracker(frame(image,10),seed);tracker.enable_target_size_tracking(box)
    for i,label in enumerate(('near1','near2'),11):
        new=cv2.imread(str(root/f'marvin_v1_size_{label}.jpg'),cv2.IMREAD_GRAYSCALE)
        assert tracker.update(frame(new,i)) is not None
        measured=tracker.target_size_diagnostics()['target_bbox']
        assert (measured['x2']-measured['x1'])/640==pytest.approx(.3515625,abs=.015)
