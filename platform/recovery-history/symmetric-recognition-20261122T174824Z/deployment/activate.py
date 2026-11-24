"""Single-file idle-only authorized maintenance; GET-only guards, Runtime restart."""
import os,sys,time,json,hashlib,subprocess,importlib.util
from pathlib import Path
D=Path(__file__).resolve().parents[1];P=D/'deployment';M=json.loads((D/'DEPLOYMENT_MANIFEST.json').read_text());rollback=sys.argv[1:]==['--rollback'];assert sys.argv[1:]in([],['--rollback']);label='rollback'if rollback else'activation'
spec=importlib.util.spec_from_file_location('read_only_safety',P/'safety_snapshot.py');safety=importlib.util.module_from_spec(spec);spec.loader.exec_module(safety)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def unit(name):return dict(v.split('=',1)for v in subprocess.check_output(['systemctl','show',name,'-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True).splitlines())
def protected():
 for p,h in M['protected_sha256'].items():assert sha(p)==h,('unrelated baseline drift',p)
def guard(name):
 data=safety.snapshot();(P/(name+'.json')).write_text(json.dumps(data,indent=2));assert data['passed'],data.get('first_blocker')
def replace(source):
 dest=Path(M['destination']);data=Path(source).read_bytes();compile(data,str(dest),'exec');temp=dest.with_name(dest.name+'.shared-recognition.tmp')
 with temp.open('xb')as out:out.write(data);out.flush();os.fsync(out.fileno())
 os.chmod(temp,M['mode']);os.chown(temp,M['uid'],M['gid']);os.replace(temp,dest);fd=os.open(str(dest.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def restart():
 subprocess.run(['/mnt/c/Windows/System32/wsl.exe','--distribution','Ubuntu-22.04','--user','root','--exec','/usr/bin/systemctl','restart','mayday-cognitive-runtime.service'],check=True,timeout=30)
 end=time.monotonic()+20
 while time.monotonic()<end:
  try:
   d=safety.get(8770,'/status')
   if d.get('running')is True and d.get('runtime_state')=='IDLE'and d.get('active_mission')is None and d.get('queue_count')==0 and d.get('last_error')is None:return
  except (OSError,ValueError):pass
  time.sleep(.2)
 raise RuntimeError('Runtime did not return healthy IDLE')
record=P/(label+'.json');assert not record.exists(),'operation already recorded'
assert sha(M['backup'])==M['before_sha256']and sha(M['candidate'])==M['after_sha256'];assert sha(M['destination'])==M['after_sha256'if rollback else'before_sha256']
protected();guard(label+'-before');units=['mayday-cognitive-runtime.service','mayday-voice-relay.service','mayday-vision-server.service'];before={n:unit(n)for n in units};assert all(u['ActiveState']=='active'for u in before.values());result=dict(passed=False,before=before,physical_movement=False,missions_initiated=False,audio_playback=False,restarted_services=['mayday-cognitive-runtime.service']);written=False;restart_attempted=False
try:
 replace(M['backup'if rollback else'candidate']);written=True;guard(label+'-before-restart');restart_attempted=True;restart();guard(label+'-after');protected();after={n:unit(n)for n in units};assert all(before[n]==after[n]for n in units[1:]);assert before[units[0]]['MainPID']!=after[units[0]]['MainPID'];assert sha(M['destination'])==M['before_sha256'if rollback else'after_sha256'];result.update(passed=True,after=after,completed_utc_ns=time.time_ns(),deployed_sha256=sha(M['destination']))
except BaseException as exc:
 result['error']=str(exc)
 if written:replace(M['candidate'if rollback else'backup']);result['exact_previous_file_restored']=True
 if restart_attempted:restart();guard(label+'-automatic-restoration')
 raise
finally:record.write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
