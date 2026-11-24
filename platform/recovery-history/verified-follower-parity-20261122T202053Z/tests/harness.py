"""In-memory Bridge/permit boundaries; installed client, contexts and native gates.
No HTTP, ROS, device, playback, or service operations exist in this fixture.
"""
import os,sys,time,json,copy,math,threading,subprocess,importlib.util,hashlib,uuid
from pathlib import Path
from types import SimpleNamespace as NS
import cv2,numpy as np
import cooperative_find_marvin as cf
import cooperative_leader_vision as lv
import marvin_robot_context as mc
import runtime as rm
from mission_manager import MissionManager
from mission_types import create_mission
from robot_bridge.client import RobotBridgeClient
from robot_bridge.forward_interlock import ForwardMotionInterlock
from robot_bridge.http_response import completed_response,server_error
from jackie_commissioning import JackieCommissioning
D=Path(os.environ['FOLLOWER_PARITY_EVIDENCE_DIR'])
P=Path('/home/tkieg/mayday_acceptance_runs/reversed-role-0b6d3ebe-20261122T153712Z')
ALLOWED={str(P/'native-replay'/r/'guard')for r in cf.IDS}
def audit(e,a):
 if e in('socket.connect','socket.sendto','socket.sendmsg'):raise AssertionError('Hardware-disabled network denied')
 if e=='subprocess.Popen'and a[0]not in ALLOWED:raise AssertionError('Only pure watchdog CLI permitted')
 if e=='open':
  name,mode,flags=a;write=isinstance(mode,str)and any(c in mode for c in'wax+')or isinstance(flags,int)and flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC)
  if write and isinstance(name,(str,bytes,os.PathLike))and not Path(os.fsdecode(name)).resolve().is_relative_to(D)and str(name)!='/dev/null':raise AssertionError('Production write denied '+str(name))
sys.addaudithook(audit)
class Clock:
 def __init__(self):self.now=1_000_000_000_000_000_123
 def __call__(self):return self.now
 def sleep(self,s):self.now+=round(s*1e9)
class Rig:
 def __init__(self,robot):
  self.robot=robot;self.clock=Clock();self.lock=threading.RLock();self.packets=[];self.requests=[];self.acks={};self.fail_stop=False;self.intrusion=True;self.fault=None;self.run=None
  self.p=subprocess.Popen([str(P/'native-replay'/robot/'guard'),robot+'-controller',robot+'-boot'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True)
  root=(Path(os.environ.get('FOLLOWER_TEST_NATIVE_DIR',str(Path(os.environ.get('FOLLOWER_TEST_ROOT',str(D/'worktree')))/'platform/mayday/rootfs/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh/bridge'))) if robot=='mayday' else P/'active'/robot);sys.path.insert(0,str(root))
  try:
   spec=importlib.util.spec_from_file_location('current_native_'+robot,root/'champ_heartbeat.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  finally:sys.path.pop(0)
  self.manager=m.HeartbeatCommands(self,robot+'-boot',clock=self.clock,sleep=self.clock.sleep,epoch=robot+'-epoch',lidar_reader=self.scan)
  assert self.manager.prepare_ownership()['ok']
  self.client=RobotBridgeClient(base_url='http://'+robot+'.invalid:8090',timeout=1.)
  self.interlock=ForwardMotionInterlock(lambda:{},expected_session=robot+'-scan',stop_callback=self.client.stop,bridge_guarded_bounded=True);self.client.configure_forward_interlock(self.interlock);self.client._request=self.request
 def line(self,s):
  with self.lock:self.p.stdin.write(s+'\n');self.p.stdin.flush();return json.loads(self.p.stdout.readline())
 def snapshot(self):
  with self.lock:self.clock.sleep(.002);return self.line('T '+str(self.clock())),self.clock()
 def publish(self,p):
  with self.lock:
   self.packets.append(copy.deepcopy(p))
   if self.fail_stop and p['operation']==3:return
   fields=['operation','controller_session','host_boot_id','bridge_epoch','generation','sequence','issued_ns','start_ns','deadline_ns','linear_x','linear_y','angular_z'];s=self.line('P '+str(self.clock())+' '+' '.join(str(p[k])for k in fields));self.acks[(p['generation'],p['sequence'],p['operation'])]=s
 def acknowledgement(self,p):return self.acks.get((p['generation'],p['sequence'],p['operation']))
 def emergency_zero(self):return self.line('Z '+str(self.clock()))
 def scan(self):
  ranges=[2.]*80
  if self.intrusion:ranges[20]=.35
  return dict(available=True,age_seconds=.01,producer_session=self.robot+'-scan',acquisition_sequence=self.clock(),source_stamp_ns=self.clock(),received_monotonic_seconds=self.clock()/1e9-.01,currentness_fault=None,scan=dict(frame_id='lidar_link',angle_min=-math.pi,angle_increment=math.tau/80,range_min=.02,range_max=8.,ranges=ranges))
 def status(self):
  state=self.manager.recovery_status();state['effective_age_seconds']=.005
  if self.fault=='wrong_owner':state['bridge_epoch']='unowned'
  return dict(ok=True,status='READY',ros_ready=True,service='mini_pupper_robot_bridge',robot='mini_pupper_2',**({'robot_id':'jackie'}if self.robot=='jackie'else{}),controller='/quadruped_controller_node',guarded_controller=state,motion=dict(linear_x=state.get('linear_x',0.),linear_y=state.get('linear_y',0.),angular_z=state.get('angular_z',0.),streaming=False),motion_admission='ENABLED',ownership_admission=dict(boot_id=self.robot+'-boot'),commissioning_admission=dict(active=True,attempt_id='offline-attempt',state='ACTIVE',generation=1,remaining_seconds=700.))
 def request(self,method,path,payload=None,**kw):
  self.requests.append(dict(method=method,path=path,payload=copy.deepcopy(payload)))
  if method=='GET'and path=='/status':return self.status()
  if method=='POST'and path=='/cooperative/initial-stop':
   def current():
    c=self.ctx._cooperative_completion
    return self.run.motion_authorized(self.robot,'join'if c.mission.cooperative_target_kind=='leader_homing'else'search')and c._initial_current()and c.initial_scope==payload and time.monotonic()<c.initial_deadline
   return self.manager.initial_child_stop(payload,current=current)
  if method=='POST'and path=='/motion':
   raw=self.manager.execute(payload['linear_x'],payload.get('linear_y',0.),payload['angular_z'],payload['duration'],motion_context=payload.get('motion_context'));raw.update(linear_x=payload['linear_x'],linear_y=payload.get('linear_y',0.),angular_z=payload['angular_z'],duration=payload['duration'],automatic_stop=raw.get('controller_gait_zero',False),action='motion',mode='bounded',returned_immediately=False)
   return completed_response(200,raw,payload)if raw['ok']else server_error(409 if raw['state']=='refused'else 503,raw,endpoint='/motion')
  if method=='POST'and path=='/stop':return dict(ok=True,stop_result=self.manager.emergency_stop())
  raise AssertionError('Unexpected fake Bridge route '+method+' '+path)
 def starts(self):return[p for p in self.packets if p['operation']==1]
 def close(self):self.p.stdin.close();self.p.wait(timeout=2)
class World:
 def __init__(self):self.robot_state={'runtime_state':'IDLE'};self.events=[];self._thread_lock=threading.RLock()
 def update_robot_state(self,**v):self.robot_state.update(copy.deepcopy(v));self.events.append(copy.deepcopy(v))
 def save(self):pass
 def add_event(self,*a,**kw):pass
 def get_robot_state(self):return self.robot_state
class Case:
 def __init__(self,monkeypatch,tmp_path,leader):
  self.mp=monkeypatch;self.leader=leader;self.follower=next(r for r in cf.IDS if r!=leader);self.rigs={r:Rig(r)for r in cf.IDS};self.rt=NS(_state_lock=threading.RLock(),running=True,_control_generation=9,_behavior_execution_generation=None,mission_manager=MissionManager(),world_model=World(),last_error=None,provider=NS())
  monkeypatch.setattr(rm,'Tony2LocalizationFacade',lambda:NS());monkeypatch.setattr(rm.SemanticVisionClient,'from_config',lambda *a,**k:NS())
  self.config=json.loads(Path('/home/tkieg/robot_services/cognitive_deployed/config/find_marvin_robots.json').read_text())
  for r in cf.IDS:self.config[r].update(bridge_url='http://'+r+'.invalid:8090',camera_url='http://'+r+'.invalid:8091/camera/latest.jpg')
  self.fleet=cf.FindMarvinFleet(self.rt,config=self.config);self.rt._find_marvin_fleet=self.fleet
  self.parent=create_mission('FIND_MARVIN_FLEET',target='marvin',marvin_target_mode='apriltag');self.parent.robot_id='both';self.parent._jackie_commissioning_attempt='offline-attempt';self.parent._marvin_apriltag_admitted_monotonic_seconds=time.monotonic();self.rt.mission_manager.submit_mission(self.parent)
  self.owner=JackieCommissioning(self.fleet,root=tmp_path/'ownership',ordinary=True);self.fleet.commissioning=self.owner;self.owner.attempt=dict(attempt_id='offline-attempt',mission_id=self.parent.mission_id,robot_scope='both',status='RUNNING',control_generation=9);self.owner.attestation=dict(session='d'*32,authorization='a'*64,seen=time.monotonic(),live_motion=True,supervised=True,robot_scope='both')
  ready=threading.Event();ready.set();self.remote=NS(ready=ready,closing=threading.Event(),closed=threading.Event(),error=None,client=self.rigs['jackie'].client,renewal_current=lambda:True,ensure_current=lambda **k:None,renewal_evidence=lambda:dict(offline=True));self.owner.remote=self.remote
  self.run=cf.CooperativeRun(self.fleet,self.parent,9);self.fleet.job=self.run;self.run.coordination_mode='leader_follower';self.run.leader=leader;self.run.follower=self.follower;self.run.acquisition={};self.contexts={}
  for r in cf.IDS:
   rig=self.rigs[r];rig.run=self.run;ctx=mc.FindMarvinExecutionContext(self.rt,r,self.config[r]);ctx.robot_client=rig.client;ctx.forward_interlock=rig.interlock;ctx.behavior_manager.robot_client=rig.client;ctx.start_sensing=lambda:None;ctx.running=True;rig.ctx=ctx;self.contexts[r]=ctx
   child=create_mission('FIND_OBJECT',target='marvin',marvin_target_mode='apriltag');child.robot_id=r;child.parent_mission_id=self.parent.mission_id;child.cooperative_target_kind='search';self.run.register(r,child,'search');binding=dict(controller_session=rig.manager.session,bridge_epoch=rig.manager.epoch);self.run.native_bindings[r]=binding;ctx._cooperative_binding=binding;fence=mc._CooperativeCompletion(ctx,child,lambda r=r:self.run.current(r),binding=binding);ctx._cooperative_completion=fence;ctx._marvin_cooperative_final_stop=fence.stop_proof
  self.fleet.contexts=self.contexts
 def prepare_leader(self):
  rig=self.rigs[self.leader];ctx=self.contexts[self.leader];fence=ctx._cooperative_completion
  raw=fence.motion(rig.client.motion,linear_x=.15,linear_y=0.,angular_z=0.,duration=1.,streaming=False,native_collision_authority=True,supervised_apriltag_demo=True,dispatch_guard=lambda:self.run.motion_authorized(self.leader))
  assert raw['ok'],raw
  stop=fence.stop_proof();assert stop['ok'],stop
  other=self.contexts[self.follower];proof=other._cooperative_completion.stop_proof();assert proof['ok'],proof
  self.run.search_stopped[self.follower].set();self.run.done[self.follower].set()
  result=dict(ok=True,completed=True,safe_approach_complete=True,mission_id=fence.mission.mission_id,parent_mission_id=self.parent.mission_id,robot_id=self.leader,state='SAFE_APPROACH_COMPLETE',stop_result=stop)
  self.run.results[self.leader]=result;self.run.signal=dict(state='MARVIN_FOUND',leader_robot_id=self.leader,mission_id=fence.mission.mission_id,parent_mission_id=self.parent.mission_id,verified_result=result);self.run.phase='MARVIN_FOUND';return stop
 def acoustic(self,run):
  f=run.follower;child=run.children[(f,'join')];now=time.monotonic();rid=uuid.uuid4().hex;request=dict(request_id=rid,parent_mission_id=run.parent.mission_id,leader=run.leader,follower=f);run.acoustic_request=request
  original=(json.loads((P/'cooperative.json').read_text())['acoustic']['bearing'] if f=='mayday' else json.loads((P/'evidence/success-valid-bearing/relay-response.json').read_text())['bearing']);b=copy.deepcopy(original);b.update(request_id=rid,parent_mission_id=run.parent.mission_id,leader=run.leader,follower=f,receiver_robot_id=f,consumed_for_orientation=False)
  keys=('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns');b['scope']=dict(request,expires_monotonic=now+60,request_started_monotonic=now,control_generation=run.generation,follower_child_mission_id=child.mission_id,native_bindings=copy.deepcopy(run.native_bindings),stationary_commands={r:{k:run.nonmotion_stops[r].certificate[k]for k in keys}for r in cf.IDS})
  return dict(ok=True,**request,bearing=b,beacon_playback_verified=True,status='SECTOR_HINT',motion_eligible=False)
 def close(self):
  for rig in self.rigs.values():rig.close()
 def install_sensors(self,fault=None):
  from semantic_vision import JpegFrame
  import cooperative_camera_lidar as cl
  import marvin_apriltag as at
  case=self;f=self.follower;leader=self.leader
  profile=json.loads(Path(lv.PROFILE).read_text())['profiles'];ref=next(p for p in profile if p['leader_id']==leader);image=cv2.imread(ref['source_path']);x1,y1,x2,y2=ref['source_bbox'];crop=image[y1:y2,x1:x2]
  def pixels(scale):
   patch=cv2.resize(crop,None,fx=scale,fy=scale);canvas=np.zeros((480,640,3),np.uint8);h,w=patch.shape[:2];cy=355 if f=='jackie'else 240;canvas[cy-h//2:cy-h//2+h,320-w//2:320-w//2+w]=patch;return cv2.imencode('.jpg',canvas)[1].tobytes()
  far=pixels(.60);near=pixels(.95)
  if f=='mayday':
   # Held-out actual Jackie view for the shared yellow-support detector.
   # The old synthetic dark front reference has insufficient eligible yellow.
   im=cv2.imread(str(D/'camera-display-crops/060.50.png'));far=cv2.imencode('.jpg',im)[1].tobytes()
   from semantic_vision import JpegFrame
   body=lv.LeaderAppearance('jackie').detect(JpegFrame(far,640,471,'fixture',1,1.))[0]['bbox'];cx=(body['x1']+body['x2'])/2;cy=(body['y1']+body['y2'])/2
   M=np.array([[1.65,0,320-1.65*cx],[0,1.65,250-1.65*cy]],np.float32);near=cv2.imencode('.jpg',cv2.warpAffine(im,M,(640,480)))[1].tobytes()
  blank=cv2.imencode('.jpg',np.zeros((480,640,3),np.uint8))[1].tobytes();policy=cl.load_policy(primary_arrival=True);binding=policy['model']['camera_binding'];counter=[0]
  class Reader:
   def __init__(self,robot):assert robot==f
   def read(self,**kwargs):
    counter[0]+=1
    if counter[0]>60:raise AssertionError('finite sensor fixture exhausted')
    if fault=='owner_loss'and counter[0]==2:case.owner.cancelled=True
    if fault=='live_off'and counter[0]==2:case.owner.attestation['live_motion']=False;case.run.invalidate('offline_Live_Motion_OFF','BLOCKED')
    if fault=='supervision_off'and counter[0]==2:case.owner.attestation['supervised']=False;case.run.invalidate('offline_supervision_OFF','BLOCKED')
    starts=case.rigs[f].starts();turns=sum(p['angular_z']!=0 for p in starts);forwards=sum(p['linear_x']>0 for p in starts)
    if fault=='native_STOP_failure'and not turns:case.rigs[f].fail_stop=True
    if fault=='emergency_STOP'and counter[0]==2:case.rigs[f].manager.emergency_stop();case.run.invalidate('offline_emergency_STOP','BLOCKED')
    stamp=time.time_ns();received=time.monotonic();raw=blank if not turns else near if forwards else far
    if fault=='visual_loss'and turns and not forwards and counter[0]<8:raw=blank
    shape=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR).shape;frame=JpegFrame(raw,shape[1],shape[0],'hardware-disabled sensor input; recorded far/synthetic near',stamp,received)
    data=dict(robot_id=f,hostname='jackie'if f=='jackie'else'minipupperv2',domain_id=43 if f=='jackie'else 42,frame=frame,source_frame_stamp_ns=stamp,source_session=binding['source_session']if f=='jackie'else'mayday-camera-fixture',publisher_gid=binding['publisher_gid']if f=='jackie'else'mayday-gid-fixture',received_monotonic_seconds=received,source_age_at_receipt_bound_seconds=.01,lidar_publishers_count=1,lidar_publisher_gid='offline-lidar-gid')
    if fault=='wrong_camera':data['domain_id']=99
    if fault=='stale_camera':data['source_age_at_receipt_bound_seconds']=1.0
    return data
  final=json.loads((P/'evidence/success-reference/follower-arrival/metadata.json').read_text())['observations'][-1]
  class Housing:
   def __init__(self,option,**kw):self.policy=option;self.hold=False;self.last_reason='offline_range_input';self.diagnostics={};self.reflector=None
   def observe(self,frame,row,scan,scope):
    if not any(p['linear_x']>0 for p in case.rigs[f].starts()):return None
    if fault=='missing_arrival_lidar':
     if counter[0]>=12:case.run.invalidate('offline_missing_arrival_lidar','BLOCKED')
     return None
    now=time.monotonic();proof=copy.deepcopy(final['camera_lidar']);proof.pop('live_source_binding',None);proof.update(scope=copy.deepcopy(scope),policy_sha256=self.policy['policy_sha256'],camera_stamp_ns=frame['source_frame_stamp_ns'],camera_session=frame['source_session'],camera_publisher_gid=frame['publisher_gid'],scan_producer_session=self.policy['lidar_producer_session'],scan_stamp_ns=frame['source_frame_stamp_ns'],scan_time_seconds=.1,scan_receipt_monotonic=now-.005,scan_age_at_receipt=.005,association_evaluated_monotonic=now,scan_effective_age_at_association=.005,camera_effective_age_at_association=.01,image_sha256=hashlib.sha256(frame['frame'].data).hexdigest(),at_boundary=True)
    return proof
  class Tag:
   def __init__(self,**kwargs):pass
   def detect(self,frame):
    tag=copy.deepcopy(final['marvin_apriltag']);tag.update(source_frame_stamp_ns=frame.source_frame_stamp_ns,received_monotonic_seconds=frame.received_monotonic_seconds)
    if fault=='wrong_arrival_tag':tag['marker_id']=7;case.run.invalidate('offline_wrong_arrival_tag','BLOCKED')
    return tag
  self.mp.setattr(lv,'LeaderCamera',Reader);self.mp.setattr(cl,'HousingRange',Housing);self.mp.setattr(at,'AprilTagDetector',Tag);self.fleet.acoustic_rendezvous=self.acoustic
  self.sensor_reads=counter
