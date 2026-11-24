from pathlib import Path
import sys,json,hashlib
R=Path(Path('/tmp/jackie-body-reference-path').read_text());sys.dont_write_bytecode=True;sys.path.insert(0,str(R/'worktree'))
import cv2,numpy as np
from cooperative_leader_vision import LeaderAppearance
from semantic_vision import JpegFrame
base=LeaderAppearance('jackie',profile_path=R/'evidence/BASELINE_PROFILES.json');new=LeaderAppearance('jackie',profile_path=R/'candidate-test-profile.json');out=[]
def check(name,raw,source,kind):
 image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR);h,w=image.shape[:2];f=JpegFrame(raw,w,h,'offline negative fixture',1,100.);before=base.detect(f);after=new.detect(f);out.append(dict(name=name,source=source,kind=kind,sha256=hashlib.sha256(raw).hexdigest(),before=before,after=after,match_counts=[p['ratio_matches']for p in new.diagnostic.get('profiles',[])],diagnostic=new.diagnostic));return after
# Independent actual Mayday images from successful opposite-role missions.
seen=set()
for folder in ['improved-success-ad6db4f9-20261122T024448Z','performance-baseline-ef3849f7-20261122T143623Z']:
 for p in(Path('/home/tkieg/mayday_acceptance_runs')/folder/'arrival-evidence').rglob('*.jpg'):
  raw=p.read_bytes();sha=hashlib.sha256(raw).hexdigest()
  if sha in seen:continue
  seen.add(sha);check('other-robot-'+sha[:12],raw,str(p),'actual_Mayday_not_Jackie')
for name in ['marvin-id0.jpg','marvin-id0-305mm.jpg','stool-no-tag.jpg']:
 p=R/'worktree/test_fixtures/apriltag'/name
 if p.exists():check(name,p.read_bytes(),str(p),'actual_Marvin_or_background')
# Deliberately inadequate fragments/unrelated uniform yellow; not positive replay claims.
image=cv2.imread(str(R/'evidence/inspect-action-05.jpg'));canvas=np.zeros((480,640,3),np.uint8)
for name,patch in [('small-real-fragment',image[260:280,290:310]),('thin-real-fragment',image[253:298,281:288])]:
 a=canvas.copy();h,w=patch.shape[:2];a[280:280+h,300:300+w]=patch;check(name,cv2.imencode('.jpg',a)[1].tobytes(),'synthetic extraction from enrollment, negative guard test only','unqualified_fragment')
for i,(x1,y1,x2,y2)in enumerate([(270,260,370,320),(300,100,355,350)]):
 a=canvas.copy();cv2.rectangle(a,(x1,y1),(x2,y2),(0,220,220),-1);check('uniform-yellow-'+str(i),cv2.imencode('.jpg',a)[1].tobytes(),'generated unrelated yellow rectangle','unrelated_yellow')
(R/'evidence/NEGATIVE_REPLAY.json').write_text(json.dumps(out,indent=2));print('Negative images',len(out),'before positive',sum(bool(v['before'])for v in out),'after positive',sum(bool(v['after'])for v in out))
for v in out:
 if v['after']:print('FALSE QUALIFICATION',v['name'],v['kind'],v['match_counts'],v['after'])
