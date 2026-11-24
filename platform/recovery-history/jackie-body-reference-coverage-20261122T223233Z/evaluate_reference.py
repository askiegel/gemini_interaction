from pathlib import Path
import json,sys,os,hashlib,collections
R=Path(Path('/tmp/jackie-body-reference-path').read_text());sys.dont_write_bytecode=True;sys.path.insert(0,str(R/'worktree'))
def audit(e,a):
 if e in('socket.connect','socket.sendto','socket.sendmsg','subprocess.Popen'):raise AssertionError('Hardware/network prohibited')
 if e=='open':
  name,mode,flags=a;write=isinstance(mode,str)and any(c in mode for c in'wax+')or isinstance(flags,int)and flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC)
  if write and isinstance(name,(str,bytes,os.PathLike))and not Path(os.fsdecode(name)).resolve().is_relative_to(R):raise AssertionError('Production write prohibited')
sys.addaudithook(audit)
from cooperative_leader_vision import LeaderAppearance
from semantic_vision import JpegFrame
base=LeaderAppearance('jackie',profile_path=R/'evidence/BASELINE_PROFILES.json');cand=LeaderAppearance('jackie',profile_path=R/'candidate-test-profile.json')
source=Path('/home/tkieg/mayday_acceptance_runs/read-only-104fe05a-20261122T220948Z');frames=json.loads((source/'NATIVE_FRAME_INDEX.json').read_text());out=[];excluded=set(json.loads((R/'SPLIT_MANIFEST.json').read_text())['excluded_current_capture_hashes'])
for v in frames:
 if v['sha256']in excluded:continue
 data=Path(v['local_path']).read_bytes();f=JpegFrame(data,640,480,'retained native offline',v['source_stamp_ns'],v['decision']['camera_scope']['received_monotonic_seconds']);a=base.detect(f);b=cand.detect(f);d=v['decision']
 out.append(dict(actions=v['actions'],stamp=v['source_stamp_ns'],sha256=v['sha256'],source=v['local_path'],raw=d['raw'],effective=d['effective'],before=a,after=b,ratio_matches_before=[p['ratio_matches']for p in base.diagnostic.get('profiles',[])],ratio_matches_after=[p['ratio_matches']for p in cand.diagnostic.get('profiles',[])],after_diagnostic=cand.diagnostic,body_gate_online=bool(d.get('body_corroboration'))))
(R/'evidence/HELDOUT_REPLAY.json').write_text(json.dumps(out,indent=2))
print('Held-out native images',len(out),'baseline detections',sum(bool(x['before'])for x in out),'corrected',sum(bool(x['after'])for x in out))
for x in out:
 if x['raw'].get('acquired'):print('QUAL',x['actions'],'ROI',x['raw'].get('roi_truncated'),'match',x['ratio_matches_after'],'body',len(x['after']),[(p['attempts'])for p in x['after_diagnostic'].get('profiles',[])[-1:]])
print('Negative detections',[(x['actions'],x['after'])for x in out if x['raw'].get('state')=='LOST'and x['after']])
# Genuine previously retained native inputs from a different mission, not enrollment.
old=Path('/home/tkieg/mayday_acceptance_runs/follower-transition-8907f373-20261122T183335Z/evidence/mission-8907f373/e4e22709fb8b4969ae12a6365777d393');other=[]
for p in old.glob('*.jpg'):
 raw=p.read_bytes();f=JpegFrame(raw,640,480,'cross-mission heldout',int(p.name.split('-')[0]),100.);a=base.detect(f);b=cand.detect(f);other.append(dict(source=str(p),sha256=hashlib.sha256(raw).hexdigest(),before=a,after=b,ratio_matches_after=[x['ratio_matches']for x in cand.diagnostic['profiles']]))
(R/'evidence/CROSS_MISSION_REPLAY.json').write_text(json.dumps(other,indent=2));print('Cross-mission8907',[(len(x['after']),x['ratio_matches_after'])for x in other])
