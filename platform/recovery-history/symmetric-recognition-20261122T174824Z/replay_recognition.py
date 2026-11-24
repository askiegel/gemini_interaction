"""Replay actual detector/lock/helper code; all freshness clocks are explicit fixtures."""
from pathlib import Path
import sys,os,json,cv2,numpy as np,hashlib,copy,importlib.util,collections
from types import SimpleNamespace as NS
R=Path(__file__).resolve().parent;sys.dont_write_bytecode=True;source=Path(os.environ.get('ROLE_SOURCE_ROOT',str(R/'worktree')));sys.path.insert(0,str(source))
def audit(e,a):
 if e in ('socket.connect','socket.sendto','socket.sendmsg','subprocess.Popen'):raise AssertionError('Offline perception replay only')
sys.addaudithook(audit)
import cooperative_leader_vision as after
from semantic_vision import JpegFrame
spec=importlib.util.spec_from_file_location('retained_before',R/'evidence/installed-before/cooperative_leader_vision.py');before=importlib.util.module_from_spec(spec);spec.loader.exec_module(before)
corpus=json.loads((R/'IMAGE_CORPUS.json').read_text());groups=collections.defaultdict(list)
for x in corpus:groups[x['dataset']].append(x)
def construct(module,robot,leader,clock):
 mission=NS(robot_id=robot,cooperative_target_kind='leader_homing',cooperative_orientation_only=False,parent_mission_id='offline-parent');parent=NS(robot_id='both',mission_type='FIND_MARVIN_FLEET',target='marvin',mission_id='offline-parent');run=NS(follower=robot,leader=leader,parent=parent,phase='FOLLOWER_HOMING',children={(robot,'join'):mission});track=module.homing_leader_track(NS(robot_id=robot),mission,run);track.clock=lambda:clock[0]
 if isinstance(track,module.JackieLowerHalfYellowTrack):track.navigation_identity_detector=module.LeaderAppearance(leader)
 return track
def value(row,clock,stamp):
 im=cv2.imread(row['path']);h,w=im.shape[:2];raw=cv2.imencode('.jpg',im)[1].tobytes()if not row['native']else Path(row['path']).read_bytes();o=row.get('observation')or{};frame=JpegFrame(raw,w,h,'retained pixels, rebased offline clock',stamp,clock)
 return dict(frame=frame,robot_id=row['robot'],hostname='jackie'if row['robot']=='jackie'else'minipupperv2',domain_id=43 if row['robot']=='jackie'else 42,source_session=o.get('source_session','display-fixture-source'),publisher_gid=o.get('publisher_gid','display-fixture-gid'),source_frame_stamp_ns=stamp,received_monotonic_seconds=clock,source_age_at_receipt_bound_seconds=row.get('original_age_bound',.01))
# The same actual helper gates ROI-fragment navigation inside run_homing_child.
def qualified(module,track,v,raw):
 out=copy.deepcopy(raw)
 if (isinstance(track,module.JackieLowerHalfYellowTrack)and out.get('acquired')and out.get('roi_truncated')is True):
  proof=module.mayday_navigation_identity(v,out,track.navigation_identity_detector,clock=track.clock)
  if proof is None:out=dict(track.clear('LOST'),reason='navigation_identity_unconfirmed')
  else:out=dict(out,navigation_identity=proof)
 return out
rows=[];metrics=[]
for dataset,items in groups.items():
 items=sorted(items,key=lambda x:x.get('source_stamp_ns',x.get('video_seconds',0)));start=items[0].get('original_receipt_monotonic',items[0].get('video_seconds',0))
 for name,module in [('before',before),('after',after)]:
  clock=[10.];track=construct(module,items[0]['robot'],items[0]['leader'],clock);local=[]
  for i,row in enumerate(items):
   relative=row.get('original_receipt_monotonic',row.get('video_seconds',0))-start;clock[0]=10.+relative;stamp=row.get('source_stamp_ns',i+1);v=value(row,clock[0],stamp);detections=track.detector.detect(v['frame']);raw=track.observe(v);out=qualified(module,track,v,raw)
   line=dict(dataset=dataset,version=name,index=i,video_seconds=row.get('video_seconds'),native=row['native'],label=row['label'],path=row['path'],fixture_relative_seconds=relative,detector_class=type(track.detector).__name__,tracker_class=type(track).__name__,candidate_count=len(detections),candidates=detections,raw_track=raw,qualified_track=out,detector_input_sha256=hashlib.sha256(v['frame'].data).hexdigest());rows.append(line);local.append(line)
  metric=dict(dataset=dataset,version=name,samples=len(local),distinct_detector_inputs=len({x['detector_input_sha256']for x in local}),tracker_class=type(track).__name__,detector_class=type(track.detector).__name__,by_label={})
  for label in sorted({x['label']for x in local}):
   subset=[x for x in local if x['label']==label];metric['by_label'][label]=dict(samples=len(subset),single_candidates=sum(x['candidate_count']==1 for x in subset),multiple_candidates=sum(x['candidate_count']>1 for x in subset),qualified_lock_frames=sum(x['qualified_track'].get('acquired')is True for x in subset),raw_lock_frames=sum(x['raw_track'].get('acquired')is True for x in subset))
  first=next((x for x in local if x['candidate_count']==1),None);acq=next((x for x in local if x['qualified_track'].get('acquired')),None)
  metric['first_candidate_index']=first['index']if first else None;metric['first_qualified_lock_index']=acq['index']if acq else None;metric['first_qualified_lock_video_seconds']=acq['video_seconds']if acq else None;metric['frames_from_first_candidate_to_lock']=acq['index']-first['index']+1 if first and acq else None;metric['fixture_seconds_from_first_candidate_to_lock']=acq['fixture_relative_seconds']-first['fixture_relative_seconds']if first and acq else None;metrics.append(metric);print(dataset,name,json.dumps(metric['by_label']),flush=True)
(R/'REPLAY_PROVENANCE.json').write_text(json.dumps(dict(source=str(Path(after.__file__).resolve()),source_sha256=hashlib.sha256(Path(after.__file__).read_bytes()).hexdigest(),opencv=cv2.__version__,numpy=np.__version__,network_blocked=True,all_freshness_clocks_are_offline_fixtures=True),indent=2));(R/'RECOGNITION_REPLAY.json').write_text(json.dumps(rows,indent=2));(R/'RECOGNITION_METRICS.json').write_text(json.dumps(metrics,indent=2));print('completed',len(rows),'pipeline observations')
