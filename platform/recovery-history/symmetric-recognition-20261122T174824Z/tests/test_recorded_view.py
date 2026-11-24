"""Screen-derived held-out evidence; fixture clocks never assert native freshness."""
import json,cv2,numpy as np,copy,time,hashlib
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from harness import D,P,Case,lv,mc
from semantic_vision import JpegFrame
SOURCE=D/'camera-display-crops'
def image(t):return cv2.imread(str(SOURCE/('%06.2f.png'%t)))
def jpeg(im):return cv2.imencode('.jpg',im)[1].tobytes()
def frame(im,stamp,clock,age=.01):
 h,w=im.shape[:2];f=JpegFrame(jpeg(im),w,h,'screen-derived replay; fixture stamps',stamp,clock)
 return dict(robot_id='mayday',hostname='minipupperv2',domain_id=42,source_session='offline-source',publisher_gid='offline-gid',source_frame_stamp_ns=stamp,received_monotonic_seconds=clock,source_age_at_receipt_bound_seconds=age,frame=f)
def detector(path=None):return lv.LeaderAppearance('jackie',profile_path=path or lv.PROFILE)
@pytest.mark.parametrize('t',[57.25,58.,58.25,58.5,60.,60.5,60.75,61.,62.,62.25])
def test_held_out_visible_Jackie_is_acquired_without_relaxing_gates(t):
 im=image(t);v=frame(im,1,10.)
 assert detector(D/'BASELINE_PROFILES.json').detect(v['frame'])==[]
 rows=detector().detect(v['frame']);assert len(rows)==1
 q=rows[0]['quality'];assert q['inliers']>=12 and q['yellow_inliers']>=3 and q['body_inliers']>=6 and min(q['spatial_span'])>=.35
 assert q['proximity_reference_sha256']==next(p for p in json.loads((D/'BASELINE_PROFILES.json').read_text())['profiles']if p['leader_id']=='jackie'and p['view']=='front')['reference_sha256']
@pytest.mark.parametrize('t',[40.,42.,44.,46.,48.,50.,52.,70.,72.,74.,76.,78.,80.,82.,84.,86.])
def test_recorded_backgrounds_and_insufficient_edge_views_stay_negative(t):
 im=image(t);assert im is not None
 assert detector().detect(frame(im,1,10.)['frame'])==[]
def test_actual_held_out_streak_target_loss_and_reacquisition():
 clock=[10.];track=lv.LeaderTrack('mayday','jackie',detector=detector(),clock=lambda:clock[0]);states=[]
 for i,t in enumerate([58.,58.25,58.5],1):clock[0]=10.+i*.1;states.append(track.observe(frame(image(t),i,clock[0])))
 assert states[-1]['acquired']and states[-1]['leader_id']=='jackie',states
 clock[0]+=.1;lost=track.observe(frame(np.zeros((471,640,3),np.uint8),4,clock[0]));assert not lost['acquired']and not track.current()
 for i,t in enumerate([58.,58.25,58.5],5):clock[0]+=.1;row=track.observe(frame(image(t),i,clock[0]))
 assert row['acquired']and track.current()
def test_ambiguous_duplicate_robots_are_rejected():
 p=json.loads((D/'CANDIDATE_PROFILES.json').read_text())['profiles'][-1];im=cv2.imread(p['source_path']);x1,y1,x2,y2=p['source_bbox'];roi=im[y1:y2,x1:x2];canvas=np.zeros((480,640,3),np.uint8)
 for x in(80,420):canvas[220:220+roi.shape[0],x:x+roi.shape[1]]=roi
 model=detector();rows=model.detect(frame(canvas,1,10.)['frame']);assert len(rows)>=2
 track=lv.LeaderTrack('mayday','jackie',detector=model,clock=lambda:10.);out=track.observe(frame(canvas,1,10.));assert out['state']=='AMBIGUOUS'and not out['acquired']and not track.current()
@pytest.mark.parametrize('fault',['stale','wrong_domain','repeated_stamp'])
def test_rejected_camera_evidence_never_grants_acquisition(fault):
 clock=[10.];track=lv.LeaderTrack('mayday','jackie',detector=detector(),clock=lambda:clock[0]);v=frame(image(60.5),1,10.)
 if fault=='stale':v['source_age_at_receipt_bound_seconds']=1.
 if fault=='wrong_domain':v['domain_id']=43
 track.observe(v);out=track.observe(v);assert not out['acquired']and not track.current()
def test_reference_addition_does_not_recalibrate_arrival_or_Mayday_descriptors():
 base=json.loads((D/'BASELINE_PROFILES.json').read_text());new=json.loads((D/'CANDIDATE_PROFILES.json').read_text());assert base['profiles']==new['profiles'][:-1]
 bm=lv.LeaderAppearance('mayday',profile_path=D/'BASELINE_PROFILES.json');nm=lv.LeaderAppearance('mayday',profile_path=D/'CANDIDATE_PROFILES.json');assert bm.profiles==nm.profiles
 old=next(p for p in new['profiles']if p['leader_id']=='jackie'and p['view']=='front');nd=detector();added=nd.profiles[-1];assert added['reference_scale_fractions']==next(p for p in nd.profiles if p['reference_sha256']==old['reference_sha256'])['reference_scale_fractions']
 # New reference supports identity only; held-out centered view remains far
 # under the unchanged .80 recorded-reference scale criterion.
 v=frame(image(60.5),1,10.);d=nd.detect(v['frame'])[0];row=dict(d,acquired=True,decision='ALIGNED',image_width=640,image_height=471);cue=lv.visual_scale_cue(row,lv.homing_profile('mayday','jackie'));assert cue['relative_scale']<.8

def test_recorded_UNKNOWN_audio_uses_default_left_search_then_BOTH_ARRIVED(monkeypatch,tmp_path):
 c=Case(monkeypatch,tmp_path,'jackie')
 try:
  c.prepare_leader();c.install_sensors();old_acoustic=c.acoustic
  def received(run):
   audio=old_acoustic(run);recorded=json.loads((D/'cooperative.json').read_text())['acoustic']['beacon_reception'];bearing=copy.deepcopy(recorded);bearing.update(request_id=audio['request_id'],parent_mission_id=run.parent.mission_id,scope=audio['bearing']['scope'],consumed_for_orientation=False);audio.update(bearing=bearing,status='BEACON_VERIFIED_DIRECTION_UNKNOWN');return audio
  c.fleet.acoustic_rendezvous=received
  original=lv.LeaderCamera;reader=original('mayday');counter=[0]
  class RecordedCamera:
   def __init__(self,*a,**k):pass
   def read(self,**kw):
    v=reader.read(**kw)
    starts=c.rigs['mayday'].starts()
    if not starts:return v
    nforward=sum(p['linear_x']>0 for p in starts);im=image(60.5)
    if nforward:
     # Explicitly synthetic post-approach image scale, not recorded motion.
     box=detector().detect(frame(im,1,10.)['frame'])[0]['bbox'];cx=(box['x1']+box['x2'])/2;cy=(box['y1']+box['y2'])/2
     M=np.array([[1.65,0,320-1.65*cx],[0,1.65,250-1.65*cy]],np.float32);im=cv2.warpAffine(im,M,(640,480))
    v['frame']=JpegFrame(jpeg(im),im.shape[1],im.shape[0],'recorded identity plus synthetic approach fixture',v['source_frame_stamp_ns'],v['received_monotonic_seconds']);counter[0]+=1;return v
  monkeypatch.setattr(lv,'LeaderCamera',RecordedCamera);accepted=c.run.join();result=c.run.results['mayday'];(tmp_path/'recorded-integration.json').write_text(json.dumps(dict(accepted=accepted,phase=c.run.phase,result=result,packets=c.rigs['mayday'].packets),indent=2))
  assert accepted and c.run.phase=='BOTH_ARRIVED',result
  search=[p for p in c.rigs['mayday'].starts()if p['angular_z']];assert search and all(p['angular_z']>0 for p in search);assert result['stop_result']['ok']and result['stop_result']['stop_certificate']['last_operation']==3
  assert c.run.acoustic_result['bearing']['direction']=='UNKNOWN';assert result['completed_forward_actions']>=1
 finally:c.close()


def test_active_profile_is_the_reviewed_candidate():
 assert Path(lv.PROFILE).read_bytes()==(D/'CANDIDATE_PROFILES.json').read_bytes()

def test_retained_live_negative_sequence_reproduces_missing_view_gap():
 # Actual displayed sequence with explicit fixture timestamps; native clock proof is unavailable.
 for profile,expected in [(D/'BASELINE_PROFILES.json',False),(Path(lv.PROFILE),True)]:
  clock=[10.];track=lv.LeaderTrack('mayday','jackie',detector=detector(profile),clock=lambda:clock[0]);acquisitions=[]
  for i,t in enumerate(np.arange(54.,65.25,.25),1):
   clock[0]+=.25;row=track.observe(frame(image(float(t)),i,clock[0]))
   if row['acquired']:acquisitions.append(float(t))
  assert bool(acquisitions)==expected,acquisitions


def test_search_allowance_exhausts_after_exactly_25_verified_left_pulses(monkeypatch,tmp_path):
 c=Case(monkeypatch,tmp_path,'jackie')
 try:
  c.prepare_leader();c.install_sensors();prototype=lv.LeaderCamera('mayday').read();count=[0]
  class BlankCamera:
   def __init__(self,*a,**k):pass
   def read(self,**kw):
    count[0]+=1;v=dict(prototype);now=time.monotonic();stamp=time.time_ns();v.update(source_frame_stamp_ns=stamp,received_monotonic_seconds=now,source_age_at_receipt_bound_seconds=.01);v['frame']=JpegFrame(jpeg(np.zeros((480,640,3),np.uint8)),640,480,'synthetic blank, fresh fixture clocks',stamp,now);return v
  monkeypatch.setattr(lv,'LeaderCamera',BlankCamera);accepted=c.run.join();out=c.run.results['mayday'];rig=c.rigs['mayday']
  (tmp_path/'exhaustion.json').write_text(json.dumps(dict(accepted=accepted,result=out,packets=rig.packets),indent=2))
  assert not accepted and out['reason']=='follower_visual_sweep_exhausted'
  starts=rig.starts();assert len(starts)==25 and all(p['angular_z']==.25 and p['linear_x']==0 for p in starts)
  movement=out['last_movement'];assert movement['stop_verified']and movement['stop_certificate']['last_operation']==3
  assert movement['visual_search']['remaining_turns']==0 and movement['visual_search']['commanded_radians']==6.25
 finally:c.close()
