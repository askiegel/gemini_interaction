"""Focused hardware-disabled shared-verifier replay. No sockets/ROS/mission execution.
Native STOP certificate is retained actual Mayday evidence; replay scope is NOT
new physical authority and does not change the historical mission result.
"""
from pathlib import Path
import sys,json,copy,hashlib,types,socket,collections,ast
from unittest.mock import patch
P=Path(__file__).resolve().parent;root=Path(sys.argv[1]).resolve();label=sys.argv[2];sys.path.insert(0,str(root));sys.dont_write_bytecode=True
checks=[]
def check(name,result,expected=True):
 ok=result==expected;checks.append(dict(name=name,passed=ok,actual=result,expected=expected));assert ok,(name,result,expected)
with patch.object(socket,'socket',side_effect=AssertionError('network forbidden')),patch.object(socket,'create_connection',side_effect=AssertionError('network forbidden')):
 import cooperative_camera_lidar as c,cooperative_leader_vision as v,marvin_apriltag as at
 from semantic_vision import JpegFrame
 policy=c.load_policy(primary_arrival=True,follower='mayday',leader='jackie');profile=v.homing_profile('mayday','jackie',primary_arrival=True);check('Mayday434.5mm policy loads',policy['reflector_arrival']['components']['image_right_pole']['upper_boundary_m'],.4345)
 attempt_path=Path('/home/tkieg/mayday_acceptance_runs/read-only-5749e386-20261123T023124Z/evidence/attempt/attempt.json');attempt=json.loads(attempt_path.read_text());found=[]
 def walk(x,path):
  if isinstance(x,dict):
   if x.get('native_operation')=='STOP'and x.get('stop_certificate',{}).get('generation')==184:found.append((path,x))
   for k,q in x.items():walk(q,path+'/'+k)
  elif isinstance(x,list):
   for i,q in enumerate(x):walk(q,path+'/'+str(i))
 walk(attempt,'');stop_path,stop=found[-1];mission=types.SimpleNamespace(mission_id=stop['child_mission_id']);run=types.SimpleNamespace(follower='mayday',parent=types.SimpleNamespace(mission_id=stop['parent_mission_id']),generation=attempt['control_generation']);scope=c.native_scope(stop,run,mission);check('actual retained Mayday scoped native STOP parses',scope is not None)
 stop_hash=hashlib.sha256(json.dumps(stop,sort_keys=True).encode()).hexdigest();clock=[0.];tracker=v.JackieLowerHalfYellowTrack(follower='mayday',leader='jackie',clock=lambda:clock[0]);adapter=c.HousingRange(policy,clock=lambda:clock[0],proximity_only=True);detector=at.AprilTagDetector(calibration={});ss=json.loads(Path('/home/tkieg/mayday_acceptance_runs/mayday-final-arrival-20261123T150304Z/evidence/stationary-pairs/snapshots.json').read_text());window=collections.deque(maxlen=3);results=[];fixtures=[]
 with patch.object(at.time,'monotonic',side_effect=lambda:clock[0]):
  for i,s in enumerate(ss):
   val=dict(s['camera']);data=Path(s['camera_path']).read_bytes();val['frame']=JpegFrame(data,640,480,'offline original native frame',val['source_frame_stamp_ns'],val['received_monotonic_seconds']);ld=s['lidar'];native=ld['response']['telemetry'];receipt=ld['received_monotonic'];age=native['age_seconds']+receipt-ld['started_monotonic'];clock[0]=max(receipt,val['received_monotonic_seconds']);observation=dict(scan=native['scan'],native=native,received_monotonic_seconds=receipt,age_at_receipt_seconds=age)
   row=tracker.observe(val);proof=adapter.observe(val,row,observation,scope);tag=detector.detect(val['frame']);row['marvin_apriltag']=dict(tag,**{k:val[k]for k in['robot_id','domain_id','hostname','source_session','publisher_gid']},image_sha256=hashlib.sha256(data).hexdigest());row.update({k:val[k]for k in['robot_id','domain_id','hostname','lidar_publishers_count','lidar_publisher_gid']});
   if proof is not None:row['camera_lidar']=proof
   window.append(copy.deepcopy(row));identity=c.proximity_identity_current(list(window),now=clock[0],follower='mayday',leader='jackie');decision=c.proximity_decision(list(window),policy,scope=scope,now=clock[0]);view=v.qualified_arrival_view(list(window),profile,terminal_scope=scope,now=clock[0]);visual=v.visual_approach_decision(list(window),profile);result=dict(pair=i+1,identity_window_qualifies=identity,associated=proof is not None,associated_median_m=None if proof is None else proof['median_range_m'],same_image_ID0=tag['valid'],proximity_decision=decision,qualified_view=view,visual_decision=visual,range_reason=adapter.last_reason);results.append(result)
   if identity and proof is not None:fixtures.append(dict(pair=i+1,frames=copy.deepcopy(list(window)),now=clock[0],value=val,observation=observation))
  check('10complete scans produce associated range',sum(r['associated']for r in results),10);check('8qualified identity windows produce sensor-qualified arrival decisions',sum(r['identity_window_qualifies']and r['qualified_view']=='camera_lidar'and r['visual_decision']=='STOP_VISUAL_PROXIMITY'for r in results),8);check('same-native-imageID0 decoded',sum(r['same_image_ID0']for r in results),12);check('split/absent scans produce no range proof',[r['pair']for r in results if not r['associated']],[6,12]);check('first2frames cannot qualify body identity',any(r['identity_window_qualifies']for r in results[:2]),False)
  f=fixtures[-1];clock[0]=f['now'];frames=f['frames'];
  def mutant(name,mutate,expected=None,now=None,use_scope=scope):
   x=copy.deepcopy(frames);mutate(x);check(name,c.proximity_decision(x,policy,scope=use_scope,now=clock[0]if now is None else now),expected)
  mutant('missing same-imageID0 rejected',lambda x:x[-1]['marvin_apriltag'].update(valid=False))
  mutant('wrong tagID rejected',lambda x:x[-1]['marvin_apriltag'].update(marker_id=1))
  mutant('different JPEGhash rejected',lambda x:x[-1]['marvin_apriltag'].update(image_sha256='0'*64))
  mutant('stale sensor evidence rejected',lambda x:None,now=clock[0]+1.)
  mutant('missing scoped STOP rejected',lambda x:None,use_scope=None)
  wrongscope=dict(scope,native_generation=scope['native_generation']+1);mutant('different STOPgeneration rejected',lambda x:None,use_scope=wrongscope)
  mutant('unassociated range cannot qualify',lambda x:x[-1]['camera_lidar'].update(associated_runs=[]))
  mutant('noncontiguous selected returns rejected',lambda x:x[-1]['camera_lidar']['associated_runs'][0]['selected_returns'][1].update(raw_index=99999))
  def too_far(x):
   import statistics
   proof=x[-1]['camera_lidar']
   for rr in proof['associated_runs']:
    for q in rr['selected_returns']:q['range_m']+=.05
    rr['median_range_m']=statistics.median(q['range_m']for q in rr['selected_returns'])
   proof['median_range_m']=max(rr['median_range_m']for rr in proof['associated_runs'])
  mutant('farther-than434.5mmproof requests approach,never arrival',too_far,'APPROACH')
  x=copy.deepcopy(frames);x[-1]['role_identity_confirmed']=False;check('unqualified identity fails existing3framepredicate',c.proximity_identity_current(x,now=clock[0],follower='mayday',leader='jackie'),False)
  bad=copy.deepcopy(stop);bad['stop_certificate']['gait_zero']=False;check('genuine nonzero STOPfailure cannot produce scope',c.native_scope(bad,run,mission),None)
  bad=copy.deepcopy(stop);bad['stop_certificate']['last_request_accepted']=False;check('unacknowledged STOP cannot produce scope',c.native_scope(bad,run,mission),None)
  check('repeatedcamera/scan cannot renew evidence',adapter.observe(f['value'],frames[-1],f['observation'],scope),None)
 # Genuine opposite-direction completion fixtures stay unchanged.
 for folder in ['improved-success-ad6db4f9-20261122T024448Z','performance-baseline-ef3849f7-20261122T143623Z']:
  path=next((Path('/home/tkieg/mayday_acceptance_runs')/folder/'arrival-evidence').glob('*/metadata.json'));d=json.loads(path.read_text());rr=d['observations'][-1];check('Jackie '+d['parent_mission_id']+' sensor completion preserved',c.proximity_decision([rr],d['profile']['camera_lidar_arrival'],scope=rr['camera_lidar']['scope'],now=d['evaluated_monotonic']),'STOP_CAMERA_LIDAR')
 check('Jackie boundary remains394.9mm',c.load_policy(primary_arrival=True,follower='jackie',leader='mayday')['reflector_arrival']['components']['image_right_pole']['upper_boundary_m'],.3949)
 # Shared implementation invariance: only policy-loader AST may differ.
 before=ast.parse(Path('/home/tkieg/mayday_acceptance_runs/operator-directed-mayday-arrival-20261123T174321Z/worktree/cooperative_camera_lidar.py').read_text());after=ast.parse((root/'cooperative_camera_lidar.py').read_text());defs=lambda a:{n.name:ast.dump(n,include_attributes=False)for n in a.body if isinstance(n,(ast.FunctionDef,ast.ClassDef))};a,b=defs(before),defs(after);check('all shared association/verifier/STOP definitions unchanged',all(a[k]==b[k]for k in a if k!='load_policy'))
# Serialize actual sensor-derived proof without JPEG bytes; replay is explicitly non-authoritative.
fixture=dict(authoritative=False,certifies_physical_arrival=False,scope_is_historical_native_STOP_replay=True,stop_source=str(attempt_path),stop_json_path=stop_path,stop_sha256=stop_hash,scope=scope,policy=policy,frames=fixtures[-1]['frames'],now=fixtures[-1]['now']);(P/(label+'-REPLAY_FIXTURE.json')).write_text(json.dumps(fixture,indent=2));out=dict(label=label,checks=checks,passed=len(checks),failed=0,rows=results,network_used=False,physical_mission=False,calibration_refit=False,source_note='Real retained Mayday sensors and unmodified retained nativeSTOP184/18 under replay clock; not a retrospective mission completion or renewed physical authority');(P/(label+'-VERIFIER_REPLAY.json')).write_text(json.dumps(out,indent=2));print('PASS',len(checks),'focused checks;8qualified windows;10associated scans;12nativeID0;Jackie2referencearrivals preserved')
