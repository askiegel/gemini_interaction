"""Real installed loop/client + isolated watchdog CLI; synthetic camera producer."""
import copy,json,time,hashlib
from pathlib import Path
import cv2,numpy as np,pytest
from semantic_vision import JpegFrame
from harness import Case,lv,D
import cooperative_camera_lidar as cl
from test_profile import scope

def install(case,monkeypatch,*,stale_first=False,roi=False,limit=False,fault=None):
 follower=case.follower;rig=case.rigs[follower];reads=[];stale=[False];stop_generations=[]
 def pixels(x=320,cross=False):
  a=np.zeros((480,640,3),np.uint8)
  if x is not None:cv2.rectangle(a,(x-25,100 if cross else 315),(x+25,355),(0,220,220),-1)
  return cv2.imencode('.jpg',a)[1].tobytes()
 class Reader:
  def __init__(self,robot):assert robot==follower
  def read(self,**kwargs):
   now=time.monotonic();case.owner.attestation['seen']=now
   starts=rig.starts();forwards=sum(p['linear_x']>0 for p in starts);turns=sum(p['angular_z']!=0 for p in starts)
   if fault and starts:
    if fault=='owner_loss':case.owner.cancelled=True
    elif fault=='live_off':case.owner.attestation['live_motion']=False;case.run.invalidate('offline_live_off','BLOCKED')
    elif fault=='emergency_STOP':rig.manager.emergency_stop();case.run.invalidate('offline_emergency_STOP','BLOCKED')
   if (not limit and not roi and forwards>=2)or(roi and turns>=3):case.run.invalidate('offline_fixture_finished','BLOCKED')
   stamp=time.time_ns()
   if stale_first and not stale[0]:
    stale[0]=True
    raise lv.LeaderCameraEvidenceError('leader_camera_stale',dict(source_frame_stamp_ns=stamp,source_age_at_receipt_bound_seconds=.76,received_monotonic_seconds=now))
   if roi:raw=pixels(320,cross=True)
   elif limit:raw=pixels()
   elif turns==0:raw=pixels(None)
   elif turns==1:raw=pixels(190)
   elif forwards==1 and turns==2:raw=pixels(None)
   else:raw=pixels()
   state,_=rig.snapshot();assert state['gait_zero']and not state['active'],'camera fixture must follow genuine native STOP'
   frame=JpegFrame(raw,640,480,'synthetic equivalent role observations; not physical evidence',stamp,now)
   row=dict(frame=frame,source_frame_stamp_ns=stamp,received_monotonic_seconds=now,source_age_at_receipt_bound_seconds=.01,source_session=follower+'-camera',publisher_gid=follower+'-gid',robot_id=follower,hostname='minipupperv2'if follower=='mayday'else'jackie',domain_id=42 if follower=='mayday'else 43,lidar_publishers_count=1,lidar_publisher_gid=follower+'-lidar')
   reads.append(dict(stamp=stamp,monotonic=now,generation=state['generation'],forwards=forwards,turns=turns));return row
 class NoEndpoint:
  def __init__(self,*a,**kw):self.hold=False;self.last_reason='offline_no_endpoint';self.diagnostics={};self.reflector=None
  def observe(self,*a,**kw):return None
 monkeypatch.setattr(lv,'LeaderCamera',Reader);monkeypatch.setattr(cl,'HousingRange',NoEndpoint)
 # No native hardware or source fetch is involved; the actual pipeline's unavailable-range result is injected.
 case.fleet.acoustic_rendezvous=case.acoustic
 if fault=='native_STOP_failure':rig.fail_stop=True
 return reads

def assert_native_stops(case):
 rig=case.rigs[case.follower]
 for start in rig.starts():
  stops=[p for p in rig.packets if p['operation']==3 and p['generation']==start['generation']and p['issued_ns']>=start['deadline_ns']]
  assert stops,('missing real scoped STOP packet in watchdog replay',start)
 assert not rig.manager.recovery_status()['active']

@pytest.mark.parametrize('leader',lv.IDS)
@pytest.mark.parametrize('stale_first',[False,True])
def test_shared_search_align_forward_loss_reacquire_and_STOP(monkeypatch,tmp_path,leader,stale_first):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();reads=install(c,monkeypatch,stale_first=stale_first);assert not c.run.join()
  out=c.run.results[c.follower];(tmp_path/'debug-result.json').write_text(json.dumps(out,indent=2));starts=c.rigs[c.follower].starts();vectors=[(p['linear_x'],p['angular_z'],(p['deadline_ns']-p['start_ns'])/1e9)for p in starts]
  assert vectors==[(0.,.8,1.),(0.,.4,1.),(.15,0.,1.),(0.,.8,1.),(.15,0.,1.)],(vectors,out)
  assert_native_stops(c)
  assert len({r['stamp']for r in reads})==len(reads)
  assert {r['forwards']for r in reads}>={0,1,2}
  actions=out['approach_timing']['actions'];assert [a['kind']for a in actions]==['camera_search_turn','visual_turn','forward','camera_search_turn','forward']
  assert all(a['completed']for a in actions)
  assert all(a['camera_reads']>=3 for a in actions if a['kind']!='camera_search_turn')
  history=out['camera_reacquisition']['history'];assert bool(history)==stale_first
  if stale_first:assert history[0]['completed']and history[0]['additional_reads']==1
  assert c.run.phase!='BOTH_ARRIVED'and out.get('sensor_verified')is not True
  (tmp_path/'sequence.json').write_text(json.dumps(dict(follower=c.follower,vectors=vectors,reads=reads,result=out),indent=2))
 finally:c.close()

@pytest.mark.parametrize('leader',lv.IDS)
def test_invalid_ROI_candidate_is_rejected_equally(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();install(c,monkeypatch,roi=True);assert not c.run.join();out=c.run.results[c.follower]
  (tmp_path/'debug-result.json').write_text(json.dumps(out,indent=2))
  assert len(c.rigs[c.follower].starts())==3
  assert all(p['linear_x']==0 and p['angular_z']==.8 for p in c.rigs[c.follower].starts())
  assert all(a['target_streak']==3 and a['kind']=='camera_search_turn'for a in out['approach_timing']['actions'])
  assert_native_stops(c);assert c.run.phase!='BOTH_ARRIVED'
 finally:c.close()

@pytest.mark.parametrize('leader',lv.IDS)
@pytest.mark.parametrize('fault',['owner_loss','live_off','emergency_STOP','native_STOP_failure'])
def test_genuine_refusals_remain_refusals(monkeypatch,tmp_path,leader,fault):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();install(c,monkeypatch,fault=fault);assert not c.run.join();rig=c.rigs[c.follower]
  assert len(rig.starts())<=1 and c.run.phase!='BOTH_ARRIVED'
  if fault=='native_STOP_failure':assert rig.manager.latched
  if fault=='emergency_STOP':
   i=next(i for i,p in enumerate(rig.packets)if p['operation']==4)
   assert not any(p['operation']in(1,2)for p in rig.packets[i+1:])
 finally:c.close()

@pytest.mark.parametrize('leader',lv.IDS)
def test_no_endpoint_consumes_same_64_actions_without_false_arrival(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();install(c,monkeypatch,limit=True);c.run.join();out=c.run.results[c.follower]
  (tmp_path/'debug-result.json').write_text(json.dumps(out,indent=2))
  assert len(c.rigs[c.follower].starts())==64,out
  assert out['state']=='MOTION_LIMIT_REACHED'and out['partial_completion']
  assert out['visual_proximity_met']is False and out['sensor_verified']is False
  assert c.run.phase!='BOTH_ARRIVED';assert_native_stops(c)
  assert all(p['linear_x']==.15 and p['deadline_ns']-p['start_ns']==1_000_000_000 for p in c.rigs[c.follower].starts())
 finally:c.close()
