"""Real installed loop/client + isolated watchdog CLI; synthetic camera producer."""
import copy,json,time,hashlib
from pathlib import Path
import cv2,numpy as np,pytest
from semantic_vision import JpegFrame
from harness import Case,lv,D
import cooperative_camera_lidar as cl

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
   if (not limit and not roi and forwards>=3)or(roi and turns>=3):case.run.invalidate('offline_fixture_finished','BLOCKED')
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

