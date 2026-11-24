from pathlib import Path
import sys,os,json,hashlib,shutil
R=Path(Path('/tmp/jackie-body-reference-path').read_text());sys.dont_write_bytecode=True;W=R/'worktree';sys.path.insert(0,str(W))
import cv2,numpy as np
from cooperative_leader_vision import LeaderAppearance
from semantic_vision import JpegFrame
base=json.loads((R/'evidence/BASELINE_PROFILES.json').read_text());anchor=next(p['reference_sha256']for p in base['profiles']if p['leader_id']=='jackie'and p['view']=='front')
old=Path('/home/tkieg/mayday_acceptance_runs/follower-transition-8907f373-20261122T183335Z/evidence/mission-8907f373/e4e22709fb8b4969ae12a6365777d393/1795371701119137843-a73308bb47f160d0.jpg')
latest=Path('/home/tkieg/mayday_acceptance_runs/read-only-104fe05a-20261122T220948Z');idx=json.loads((latest/'NATIVE_FRAME_INDEX.json').read_text());chosen=next(v for v in idx if v['actions']==[5]and v['decision']['raw'].get('acquired'))
selection=[dict(source=str(old),box=[216,214,363,337],view='native_front_oblique_8907f373',mission='mission-8907f373',stamp=1795371701119137843,group='8907-terminal'),dict(source=chosen['local_path'],box=[274,218,446,327],view='native_flank_104fe05a_action5',mission='mission-104fe05a',stamp=chosen['source_stamp_ns'],group='104-action5')]
trainhashes=set();holdout=[]
for v in idx:
 if 5 in v['actions']:trainhashes.add(v['sha256'])
 else:holdout.append(v)
split=dict(protocol='Freeze 2 enrollment views before held-out replay. Entire action5 and entire8907 terminal group excluded. No exact bytes or SHA shared. Same-session held-out action groups are not independent physical trials.',enrollment=selection,excluded_current_capture_hashes=sorted(trainhashes),heldout_native_source_stamps=[v['source_stamp_ns']for v in holdout],heldout_actual_veto_actions=[4,6,11,15,17])
(R/'SPLIT_MANIFEST.json').write_text(json.dumps(split,indent=2))
new=json.loads(json.dumps(base));assetdir=W/'config/cooperative_reference_images';assetdir.mkdir(exist_ok=True)
for s in selection:
 src=Path(s['source']);data=src.read_bytes();name='jackie-'+s['view']+'.jpg';target=assetdir/name;target.write_bytes(data);s['sha256']=hashlib.sha256(data).hexdigest();image=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR);x1,y1,x2,y2=s['box'];roi=image[y1:y2,x1:x2]
 orb=cv2.ORB_create(nfeatures=1000,edgeThreshold=5,fastThreshold=7);points,desc=orb.detectAndCompute(cv2.cvtColor(roi,cv2.COLOR_BGR2GRAY),None);assert desc is not None
 yellow=cv2.inRange(cv2.cvtColor(image,cv2.COLOR_BGR2HSV),np.array([18,65,15]),np.array([48,255,255]));flags=[bool(yellow[y1+min(y2-y1-1,max(0,round(k.pt[1]))),x1+min(x2-x1-1,max(0,round(k.pt[0])))])for k in points]
 row=dict(leader_id='jackie',view=s['view'],reference_sha256=s['sha256'],source_path='/home/tkieg/robot_services/cognitive_deployed/config/cooperative_reference_images/'+name,source_bbox=s['box'],width=x2-x1,height=y2-y1,points=[list(k.pt)for k in points],descriptors=desc.tolist(),yellow_features=flags,proximity_reference_sha256=anchor,hardware_accuracy_validated=False,annotation_basis='Jackie identified from preserved reversed-role mission, Mayday native camera and matching dashboard scene. Manually bounded chassis, yellow exoskeleton, electronics and articulated legs; Marvin and separate objects excluded. Identity reference only.',source_evidence=dict(mission_id=s['mission'],native_source_frame_stamp_ns=s['stamp'],original_native_jpeg=str(src),original_sha256=s['sha256'],observer_robot_id='mayday',observer_domain_id=42,enrollment_group=s['group'],new_physical_arrival_calibration=False,validation_excludes_enrollment_capture_group=True))
 new['profiles'].append(row);print(s['view'],len(points),'features',sum(flags),'yellow',len(points)-sum(flags),'body')
(W/'config/cooperative_leader_appearance.json').write_text(json.dumps(new,indent=2))
# A candidate test profile uses local asset paths only; production keeps permanent deployed paths.
local=json.loads(json.dumps(new))
for row in local['profiles'][len(base['profiles']):]:row['source_path']=str(assetdir/Path(row['source_path']).name)
(R/'candidate-test-profile.json').write_text(json.dumps(local,indent=2));(R/'ENROLLMENT.json').write_text(json.dumps(selection,indent=2))
# Baseline reproduction on ALL colour-qualified frames, before candidate evaluation.
d=LeaderAppearance('jackie',profile_path=R/'evidence/BASELINE_PROFILES.json');out=[]
for v in idx:
 if not v['decision']['raw'].get('acquired'):continue
 data=Path(v['local_path']).read_bytes();frame=JpegFrame(data,640,480,'retained native; offline only',v['source_stamp_ns'],v['decision']['camera_scope']['received_monotonic_seconds']);found=d.detect(frame);out.append(dict(actions=v['actions'],source_stamp_ns=v['source_stamp_ns'],qualified=bool(found),ratio_matches=[p['ratio_matches']for p in d.diagnostic['profiles']],diagnostic=d.diagnostic))
assert len(out)==15 and not any(x['qualified']for x in out)
(R/'evidence/BASELINE_REPRODUCTION.json').write_text(json.dumps(out,indent=2));print('Baseline reproduced: 0/15 qualified; split heldout',len(holdout))
