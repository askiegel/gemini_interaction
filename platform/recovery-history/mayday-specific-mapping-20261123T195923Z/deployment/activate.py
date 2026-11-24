"""Existing idle-only atomic activation/rollback procedure, adapted for one added config.
Only Runtime is restarted. No motion, mission, audio, ownership or STOP request.
"""
import os,sys,time,json,hashlib,subprocess,importlib.util
from pathlib import Path
D=Path(__file__).resolve().parents[1];P=D/'deployment';M=json.loads((D/'DEPLOYMENT_MANIFEST.json').read_text());rollback=sys.argv[1:]==['--rollback'];assert sys.argv[1:]in([],['--rollback']);label='rollback'if rollback else'activation'
spec=importlib.util.spec_from_file_location('read_only_safety',P/'safety_snapshot.py');safety=importlib.util.module_from_spec(spec);spec.loader.exec_module(safety)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def unit(name):return dict(v.split('=',1)for v in subprocess.check_output(['systemctl','show',name,'-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True).splitlines())
def protected():
 for p,h in M['protected_sha256'].items():assert sha(p)==h,('unrelated source drift',p)
def guard(name):
 data=safety.snapshot();(P/(name+'.json')).write_text(json.dumps(data,indent=2));assert data['passed'],data.get('first_blocker');return data
def restore_or_install(f,after):
 dest=Path(f['destination'])
 if not after and not f['existed_before']:
  assert sha(dest)==f['after_sha256'];dest.unlink()
 else:
  source=f['candidate']if after else f['backup'];data=Path(source).read_bytes()
  if dest.suffix=='.py':compile(data,str(dest),'exec')
  elif dest.suffix=='.json':json.loads(data)
  temp=dest.with_name(dest.name+'.operator-arrival.tmp')
  with temp.open('xb')as out:out.write(data);out.flush();os.fsync(out.fileno())
  os.chmod(temp,f['mode']);os.chown(temp,f['uid'],f['gid']);os.replace(temp,dest)
 fd=os.open(str(dest.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def restart():
 subprocess.run(['/mnt/c/Windows/System32/wsl.exe','--distribution','Ubuntu-22.04','--user','root','--exec','/usr/bin/systemctl','restart','mayday-cognitive-runtime.service'],check=True,timeout=30)
 end=time.monotonic()+20
 while time.monotonic()<end:
  try:
   d=safety.get(8770,'/status')
   if d.get('running')is True and d.get('runtime_state')=='IDLE'and d.get('active_mission')is None and d.get('queue_count')==0 and d.get('last_error')is None:return
  except(OSError,ValueError):pass
  time.sleep(.2)
 raise RuntimeError('Runtime did not return healthy IDLE')
record=P/(label+'.json');assert not record.exists(),'operation already recorded'
for f in M['files']:
 assert sha(f['candidate'])==f['after_sha256']
 if f['existed_before']:assert sha(f['backup'])==f['before_sha256']
 if rollback:assert sha(f['destination'])==f['after_sha256']
 elif f['existed_before']:assert sha(f['destination'])==f['before_sha256']
 else:assert not Path(f['destination']).exists()
protected();pre=guard(label+'-before');units=['mayday-cognitive-runtime.service','mayday-voice-relay.service','mayday-vision-server.service'];before={n:unit(n)for n in units};result=dict(passed=False,before=before,physical_movement=False,missions_initiated=False,audio_playback=False,native_Bridge_restarts=False,restarted_services=['mayday-cognitive-runtime.service']);written=[];restarted=False
try:
 order=list(reversed(M['files']))if rollback else M['files']
 for f in order:restore_or_install(f,not rollback);written.append(f)
 guard(label+'-before-restart');restarted=True;restart();post=guard(label+'-after');protected();after={n:unit(n)for n in units};assert all(after[n]==before[n]for n in units[1:]);assert after[units[0]]['MainPID']!=before[units[0]]['MainPID']
 for robot in ['mayday','jackie']:
  a=pre['robots'][robot]['status']['guarded_controller'];b=post['robots'][robot]['status']['guarded_controller']
  for key in ['controller_session','bridge_epoch','generation','sequence','last_operation','issued_ns']:
   assert a.get(key)==b.get(key),(robot,'native command identity changed',key)
 result.update(passed=True,after=after,completed_utc_ns=time.time_ns(),native_command_identity_unchanged=True)
except BaseException as exc:
 result['error']=str(exc)
 for f in reversed(written):restore_or_install(f,rollback)
 if restarted:restart();guard(label+'-automatic-restoration')
 result['exact_previous_state_restored']=True
 raise
finally:record.write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
