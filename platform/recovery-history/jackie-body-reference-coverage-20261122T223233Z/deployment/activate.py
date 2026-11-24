"""Existing idle-only data activation: GET guards, atomic reference/profile files.
No service restart, mission, audio, camera, motion or native-control endpoints.
"""
import os,sys,time,json,hashlib,subprocess,importlib.util
from pathlib import Path
D=Path(__file__).resolve().parents[1];P=D/'deployment';M=json.loads((D/'DEPLOYMENT_MANIFEST.json').read_text())
assert sys.argv[1:]in([],['--rollback']);rollback=sys.argv[1:]==['--rollback'];label='rollback'if rollback else'activation'
spec=importlib.util.spec_from_file_location('read_only_safety',P/'safety_snapshot.py');safety=importlib.util.module_from_spec(spec);spec.loader.exec_module(safety)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def unit(name):return dict(v.split('=',1)for v in subprocess.check_output(['systemctl','show',name,'-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True).splitlines())
def protected():
 for p,h in M['protected_sha256'].items():assert sha(p)==h,('unrelated baseline drift',p)
def guard(name):
 data=safety.snapshot();(P/(name+'.json')).write_text(json.dumps(data,indent=2));assert data['passed'],data.get('first_blocker')
def atomic(dest,raw):
 dest=Path(dest);tmp=dest.with_name(dest.name+'.coverage.tmp')
 with tmp.open('xb')as f:f.write(raw);f.flush();os.fsync(f.fileno())
 os.chmod(tmp,M['mode']);os.chown(tmp,M['uid'],M['gid']);os.replace(tmp,dest);fd=os.open(str(dest.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
record=P/(label+'.json');assert not record.exists(),'operation already recorded'
asset=Path(M['reference']['destination']);directory_existed=asset.parent.exists()
assert sha(M['backup'])==M['before_sha256']and sha(M['candidate'])==M['after_sha256']
assert sha(M['reference']['candidate'])==M['reference']['sha256']
assert sha(M['destination'])==M['after_sha256'if rollback else'before_sha256']
assert (asset.is_file()and sha(asset)==M['reference']['sha256'])if rollback else not asset.exists()
protected();guard(label+'-before');units=['mayday-cognitive-runtime.service','mayday-voice-relay.service','mayday-vision-server.service'];before={n:unit(n)for n in units};assert all(v['ActiveState']=='active'for v in before.values())
result=dict(passed=False,before=before,physical_movement=False,missions_initiated=False,audio_playback=False,restarted_services=[],native_controls_issued=False);asset_changed=False;profile_changed=False
try:
 if rollback:
  atomic(M['destination'],Path(M['backup']).read_bytes());profile_changed=True
  assert sha(asset)==M['reference']['sha256'];asset.unlink();asset_changed=True
  if asset.parent.exists()and not any(asset.parent.iterdir()):asset.parent.rmdir()
 else:
  asset.parent.mkdir(mode=0o755,exist_ok=True);atomic(asset,Path(M['reference']['candidate']).read_bytes());asset_changed=True
  atomic(M['destination'],Path(M['candidate']).read_bytes());profile_changed=True
 guard(label+'-after');protected();after={n:unit(n)for n in units};assert before==after
 assert sha(M['destination'])==M['before_sha256'if rollback else'after_sha256']
 assert not asset.exists()if rollback else sha(asset)==M['reference']['sha256']
 result.update(passed=True,after=after,completed_utc_ns=time.time_ns(),deployed_profile_sha256=sha(M['destination']))
except BaseException as exc:
 result['error']=str(exc)
 if rollback:
  if asset_changed:asset.parent.mkdir(mode=0o755,exist_ok=True);atomic(asset,Path(M['reference']['candidate']).read_bytes())
  if profile_changed:atomic(M['destination'],Path(M['candidate']).read_bytes())
 else:
  if profile_changed:atomic(M['destination'],Path(M['backup']).read_bytes())
  if asset_changed and asset.exists():assert sha(asset)==M['reference']['sha256'];asset.unlink()
  if not directory_existed and asset.parent.exists()and not any(asset.parent.iterdir()):asset.parent.rmdir()
 result['exact_previous_data_restored']=True
 raise
finally:record.write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
