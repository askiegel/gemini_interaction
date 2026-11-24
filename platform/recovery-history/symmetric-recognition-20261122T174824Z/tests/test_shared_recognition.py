"""Shared real detector/lock checks on retained pixels; explicit offline clocks."""
import json,copy,cv2,numpy as np,inspect,importlib.util,sys
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from harness import D,lv,Case
from semantic_vision import JpegFrame
spec=importlib.util.spec_from_file_location('before_shared',D/'evidence/installed-before/cooperative_leader_vision.py');before=importlib.util.module_from_spec(spec);sys.modules['before_shared']=before;spec.loader.exec_module(before)
def construct(module,follower,clock):
 leader=next(r for r in lv.IDS if r!=follower);mission=NS(robot_id=follower,cooperative_target_kind='leader_homing',cooperative_orientation_only=False,parent_mission_id='p');run=NS(follower=follower,leader=leader,parent=NS(robot_id='both',mission_type='FIND_MARVIN_FLEET',target='marvin',mission_id='p'),phase='FOLLOWER_HOMING',children={(follower,'join'):mission});track=module.homing_leader_track(NS(robot_id=follower),mission,run);track.clock=lambda:clock[0]
 if isinstance(track,module.JackieLowerHalfYellowTrack):track.navigation_identity_detector=module.LeaderAppearance(leader)
 return track,mission,run
def pixels(follower):
 if follower=='mayday':return (D/'camera-display-crops/060.50.png').read_bytes()
 corpus=json.loads((D/'IMAGE_CORPUS.json').read_text());return Path(next(x['path']for x in corpus if x['dataset']=='mission-ef3849f7'and x['native'])).read_bytes()
def value(raw,follower,stamp,now,age=.01):
 im=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR);h,w=im.shape[:2];raw=cv2.imencode('.jpg',im)[1].tobytes();frame=JpegFrame(raw,w,h,'retained pixels; fixture clocks',stamp,now)
 return dict(frame=frame,robot_id=follower,hostname='jackie'if follower=='jackie'else'minipupperv2',domain_id=43 if follower=='jackie'else 42,source_frame_stamp_ns=stamp,source_session='offline-source',publisher_gid='offline-publisher',received_monotonic_seconds=now,source_age_at_receipt_bound_seconds=age)
def qualified(track,v):
 row=track.observe(v)
 if row.get('acquired')and row.get('roi_truncated')is True:
  proof=lv.mayday_navigation_identity(v,row,track.navigation_identity_detector,clock=track.clock)
  if proof is None:return track.clear('LOST')
  row=dict(row,navigation_identity=proof)
 return row

def test_both_authorized_directions_use_the_exact_same_class_and_thresholds():
 a,_,_=construct(lv,'mayday',[10.]);b,_,_=construct(lv,'jackie',[10.]);assert type(a)is type(b)is lv.JackieLowerHalfYellowTrack;assert type(a.detector)is type(b.detector)is lv.JackieLowerHalfYellow
 for k in ['HSV_LOW','HSV_HIGH','MIN_AREA_FRACTION','MAX_AREA_FRACTION','MERGE_GAP_FRACTION']:assert getattr(a.detector,k)==getattr(b.detector,k)==getattr(before.JackieLowerHalfYellow,k)
 assert a.follower=='mayday'and a.leader=='jackie'and a.detector.leader=='jackie';assert b.follower=='jackie'and b.leader=='mayday'
@pytest.mark.parametrize('follower',lv.IDS)
def test_other_scope_does_not_receive_shared_demo_tracker(follower):
 track,m,r=construct(lv,follower,[10.]);m.parent_mission_id='other';fallback=lv.homing_leader_track(NS(robot_id=follower),m,r);assert type(fallback)is lv.LeaderTrack
@pytest.mark.parametrize('follower',lv.IDS)
def test_real_pixels_three_frame_lock_centroid_loss_STOP_and_reacquisition(follower):
 clock=[10.];track,_,_=construct(lv,follower,clock);raw=pixels(follower);states=[]
 for i in range(1,4):
  clock[0]+=.1;v=value(raw,follower,i,clock[0]);row=qualified(track,v);states.append(row);assert row['leader_id']==track.leader;assert row['follower_id']==follower
 assert [x['acquired']for x in states]==[False,False,True];assert states[-1]['persistent_frames']==3 and track.current()
 assert states[-1]['horizontal_error_pixels']==states[-1]['centroid']['x']-v['frame'].width/2
 blank=cv2.imencode('.jpg',np.zeros((480,640,3),np.uint8))[1].tobytes();clock[0]+=.1;lost=track.observe(value(blank,follower,4,clock[0]));assert lost['loss_requires_stop']and not lost['acquired']and not track.current()
 for i in range(5,8):clock[0]+=.1;row=qualified(track,value(raw,follower,i,clock[0]))
 assert row['acquired']and row['persistent_frames']==3
@pytest.mark.parametrize('follower',lv.IDS)
@pytest.mark.parametrize('fault',['stale','domain','host','frozen_stamp','source_change','interval_gap'])
def test_same_stale_identity_continuity_refusals_both_directions(follower,fault):
 clock=[10.];track,_,_=construct(lv,follower,clock);raw=pixels(follower)
 for i in range(1,4):clock[0]+=.1;out=qualified(track,value(raw,follower,i,clock[0]))
 assert out['acquired'];clock[0]+=.5 if fault=='interval_gap'else .1;v=value(raw,follower,4,clock[0])
 if fault=='stale':v['source_age_at_receipt_bound_seconds']=.76
 if fault=='domain':v['domain_id']=99
 if fault=='host':v['hostname']='other'
 if fault=='frozen_stamp':v=value(raw,follower,3,clock[0])
 if fault=='source_change':v['source_session']='changed'
 row=track.observe(v);assert not row['acquired']and not track.current();assert row['loss_requires_stop']
@pytest.mark.parametrize('follower',lv.IDS)
def test_duplicate_targets_remain_ambiguous_for_both(follower):
 im=np.zeros((480,640,3),np.uint8);cv2.rectangle(im,(80,300),(145,420),(0,220,220),-1);cv2.rectangle(im,(430,300),(495,420),(0,220,220),-1);raw=cv2.imencode('.jpg',im)[1].tobytes();clock=[10.];track,_,_=construct(lv,follower,clock)
 for i in range(1,4):clock[0]+=.1;out=qualified(track,value(raw,follower,i,clock[0]));assert out['state']=='AMBIGUOUS'and not out['acquired']and not track.current()
@pytest.mark.parametrize('follower',lv.IDS)
def test_unsupported_upper_scene_fragment_cannot_supply_identity(follower):
 im=np.zeros((480,640,3),np.uint8);cv2.rectangle(im,(230,100),(350,330),(0,220,220),-1);raw=cv2.imencode('.jpg',im)[1].tobytes();clock=[10.];track,_,_=construct(lv,follower,clock)
 for i in range(1,5):clock[0]+=.1;out=qualified(track,value(raw,follower,i,clock[0]));assert not out.get('acquired')
 assert not track.current()

def test_Jackie_replay_outputs_remain_exactly_equal_to_working_baseline():
 rows=json.loads((D/'RECOGNITION_REPLAY.json').read_text());base={(r['dataset'],r['index']):r for r in rows if r['version']=='before'and r['dataset']!='mission-84bd62a5-display'}
 for row in rows:
  if row['version']!='after'or row['dataset']=='mission-84bd62a5-display':continue
  old=base[(row['dataset'],row['index'])];assert row['candidates']==old['candidates'];assert row['raw_track']==old['raw_track'];assert row['qualified_track']==old['qualified_track']

def test_arrival_geometry_uses_original_body_cue_and_never_yellow_patch_size():
 clock=[10.];track,_,_=construct(lv,'mayday',clock);raw=pixels('mayday')
 for i in range(1,4):clock[0]+=.1;v=value(raw,'mayday',i,clock[0]);row=qualified(track,v)
 assert row['acquired'];model=lv.LeaderAppearance('jackie');proof=lv.mayday_navigation_identity(v,row,model,clock=lambda:clock[0]);assert proof
 profile=lv.homing_profile('mayday','jackie');oldrow=dict(row,bbox=proof['body_bbox'],quality=proof['quality']);oldcue=before.visual_scale_cue(oldrow,profile);newrow=dict(row,arrival_body_geometry=proof);assert lv.visual_scale_cue(newrow,profile)==oldcue
 assert lv.visual_scale_cue(row,profile)is None
 for field,bad in [('source_frame_stamp_ns',-1),('source_session','other'),('leader_id','mayday')]:
  broken=copy.deepcopy(newrow);broken['arrival_body_geometry'][field]=bad;assert lv.visual_scale_cue(broken,profile)is None
@pytest.mark.parametrize('name',['frame_current','LeaderCamera','homing_profile','homing_movement_limits','homing_turn_speed','homing_search_turn_speed','qualified_arrival_view','approved_view_decision','visual_approach_decision','camera_reacquisition_stop_current'])
def test_motion_arrival_and_freshness_implementation_unchanged(name):
 assert inspect.getsource(getattr(lv,name))==inspect.getsource(getattr(before,name))

def test_common_detector_does_not_make_new_background_locks():
 metrics=json.loads((D/'RECOGNITION_METRICS.json').read_text());rows=[r['by_label']['background']for r in metrics if r['version']=='after'and'background'in r['by_label']];assert sum(r['samples']for r in rows)==215;assert all(r['single_candidates']==r['multiple_candidates']==r['qualified_lock_frames']==0 for r in rows)
