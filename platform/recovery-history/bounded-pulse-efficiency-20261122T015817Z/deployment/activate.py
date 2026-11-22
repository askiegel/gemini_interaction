"""Guarded Runtime-only activation of JSON serialization. No motion or authority endpoints."""
from pathlib import Path
import json,sys,hashlib,os,subprocess,time,importlib.util
D=Path(__file__).resolve().parents[1];P=D/'deployment';M=json.loads((D/'MANIFEST.json').read_text());f=M['file'];sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();rollback=sys.argv[1:]==['--rollback'];assert sys.argv[1:]in([],['--rollback']);label='rollback'if rollback else'activation';record=P/(label+'.json');assert not record.exists()
spec=importlib.util.spec_from_file_location('safety',P/'safety_snapshot.py');safety=importlib.util.module_from_spec(spec);spec.loader.exec_module(safety)
def unit(n):return dict(x.split('=',1)for x in subprocess.check_output(['systemctl','show',n,'-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True).splitlines())
def guards(label):
 s=safety.snapshot();(P/(label+'-safety.json')).write_text(json.dumps(s,indent=2));assert s['passed'],s.get('first_blocker')
def protected():
 for p,h in M['protected_sha256'].items():assert sha(p)==h,('protected source drift',p)
 cfg=json.loads(Path('/home/tkieg/robot_services/cognitive_deployed/config/find_marvin_robots.json').read_text());assert all(cfg[r]['continuous_walking']is False for r in ['mayday','jackie'])
def replace(path):
 dest=Path(f['destination']);data=Path(path).read_bytes();compile(data,str(dest),'exec');tmp=dest.with_name(dest.name+'.pulse-persistence.tmp')
 with tmp.open('xb')as o:o.write(data);o.flush();os.fsync(o.fileno())
 os.chmod(tmp,f['mode']);os.chown(tmp,f['uid'],f['gid']);os.replace(tmp,dest)
 fd=os.open(str(dest.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def restart():
 subprocess.run(['/mnt/c/Windows/System32/wsl.exe','--distribution','Ubuntu-22.04','--user','root','--exec','/usr/bin/systemctl','restart','mayday-cognitive-runtime.service'],check=True,timeout=30)
 end=time.monotonic()+20
 while time.monotonic()<end:
  try:
   s=safety.get(8770,'/status')
   if s['running']is True and s['runtime_state']=='IDLE'and s['active_mission']is None and s['queue_count']==0 and s['last_error']is None:
    if all(safety.get(8765,'/dashboard/robots/'+r+'/status').get('isolation_verified')is True for r in ['mayday','jackie']):return
  except (OSError,ValueError,KeyError):pass
  time.sleep(.2)
 raise RuntimeError('Runtime did not become healthy IDLE')
import xml.etree.ElementTree as ET
checks=ET.parse(D/'tests-output/results.xml').getroot()
assert all(int(s.get('failures','0'))==0 and int(s.get('errors','0'))==0 for s in checks.iter('testsuite'))
assert sum(int(s.get('tests','0'))for s in checks.iter('testsuite'))==19
perf=json.loads((D/'PERFORMANCE_COMPARISON.json').read_text())
assert perf['real_temporary_file_benchmark']['identical_logical_snapshots_after_every_update']
assert perf['production_motion_closure_publication']['candidate']['median_s']<perf['production_motion_closure_publication']['baseline']['median_s']
assert sha(f['backup'])==f['baseline_sha256']and sha(f['candidate'])==f['candidate_sha256'];assert sha(f['destination'])==f['candidate_sha256'if rollback else'baseline_sha256']
protected();guards(label+'-before');units=['mayday-cognitive-runtime.service','mayday-voice-relay.service','mayday-vision-server.service'];before={n:unit(n)for n in units};result=dict(passed=False,before=before,physical_motion=False,authority_created=False,robot_restarts=False,services_restarted=['mayday-cognitive-runtime.service']);changed=False
try:
 replace(f['backup'if rollback else'candidate']);changed=True;restart();guards(label+'-after');protected();after={n:unit(n)for n in units};assert all(before[n]==after[n]for n in units[1:]);assert before[units[0]]['MainPID']!=after[units[0]]['MainPID'];assert sha(f['destination'])==f['baseline_sha256'if rollback else'candidate_sha256'];result.update(passed=True,after=after,completed_utc_ns=time.time_ns())
except BaseException as e:
 result['error']=str(e)
 if changed:
  replace(f['candidate'if rollback else'backup']);restart();guards(label+'-automatic-restore');result['automatic_restore']=True
 raise
finally:record.write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
