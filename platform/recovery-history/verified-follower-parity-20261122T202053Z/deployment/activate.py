"""Exact idle-only Runtime/Mayday Bridge activation and rollback. No motion API.
Bridge startup quarantine is resolved only through the EXISTING zero-only
idle recovery endpoint/Runtime permit; no ownership or motion is granted.
"""
from pathlib import Path
import json,sys,os,time,hashlib,stat,subprocess,shlex,importlib.util,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parents[1];P=D/'deployment';M=json.loads((D/'DEPLOYMENT_MANIFEST.json').read_text());rollback=sys.argv[1:]==['--rollback'];assert sys.argv[1:]in([],['--rollback']);label='rollback'if rollback else'activation'
spec=importlib.util.spec_from_file_location('parity_safety',P/'safety_snapshot.py');safety=importlib.util.module_from_spec(spec);spec.loader.exec_module(safety)
SSH=['ssh','-i','/home/tkieg/.ssh/id_ed25519_mayday_codex','-o','BatchMode=yes','-o','ConnectTimeout=4','-o','StrictHostKeyChecking=yes','-o','HostKeyAlias=minipupperv2.local','ubuntu@192.168.50.173']
def remote(code,data=None):return subprocess.check_output([*SSH,'python3 -c '+shlex.quote(code)],input=data,timeout=20)
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def remote_sha():return remote('from pathlib import Path;import hashlib;print(hashlib.sha256(Path('+repr(M['native']['destination'])+').read_bytes()).hexdigest())').decode().strip()
def unit(name):return dict(x.split('=',1)for x in subprocess.check_output(['systemctl','show',name,'-p','MainPID','-p','ActiveState'],text=True).splitlines())
def remote_identity():
 code="""from pathlib import Path
import json,subprocess
units={n:dict(x.split('=',1)for x in subprocess.check_output(['systemctl','show',n,'-p','MainPID','-p','ActiveState'],text=True).splitlines())for n in ['mayday-robot-bridge.service','mayday-bringup.service','mayday-camera-relay.service']}
controllers=[]
for p in Path('/proc').glob('[0-9]*'):
 try:
  args=(p/'cmdline').read_bytes().split(b'\\0')
  if args[0].endswith(b'/quadruped_controller_node'):controllers.append(dict(pid=int(p.name),executable=args[0].decode()))
 except OSError:pass
print(json.dumps(dict(boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),units=units,controllers=controllers)))
"""
 return json.loads(remote(code))
def protected():
 for f,h in M['protected_sha256'].items():assert sha(f)==h,('protected file drift',f)
def guard(name):
 data=safety.snapshot();(P/(name+'.json')).write_text(json.dumps(data,indent=2));assert data['passed'],data.get('first_blocker')
def replace_local(f,which):
 dest=Path(f['destination']);data=Path(f[which]).read_bytes()
 if dest.suffix=='.py':compile(data,str(dest),'exec')
 else:json.loads(data)
 tmp=dest.with_name(dest.name+'.follower-parity.tmp')
 with tmp.open('xb')as out:out.write(data);out.flush();os.fsync(out.fileno())
 os.chmod(tmp,f['mode']);os.chown(tmp,f['uid'],f['gid']);os.replace(tmp,dest)
 fd=os.open(str(dest.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def replace_native(which,expected):
 f=M['native'];data=Path(f[which]).read_bytes()
 code='''from pathlib import Path
import sys,hashlib,os,stat
p=Path(DEST);assert hashlib.sha256(p.read_bytes()).hexdigest()==EXPECTED,'native source drift'
old=p.read_bytes();info=p.stat();backup=Path(BACKUP);backup.parent.mkdir(parents=True,exist_ok=True)
if not backup.exists():backup.write_bytes(old);os.chmod(backup,stat.S_IMODE(info.st_mode))
assert hashlib.sha256(backup.read_bytes()).hexdigest()==BEFORE,'exact native backup mismatch'
data=sys.stdin.buffer.read();compile(data,str(p),'exec');tmp=p.with_name(p.name+'.follower-parity.tmp')
with tmp.open('xb')as out:out.write(data);out.flush();os.fsync(out.fileno())
os.chmod(tmp,stat.S_IMODE(info.st_mode));os.replace(tmp,p);fd=os.open(str(p.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
print(hashlib.sha256(p.read_bytes()).hexdigest())
'''.replace('DEST',repr(f['destination'])).replace('EXPECTED',repr(expected)).replace('BACKUP',repr(f['remote_backup'])).replace('BEFORE',repr(f['before_sha256']))
 got=remote(code,data).decode().strip();assert got==f['before_sha256'if which=='backup'else'after_sha256']
def restart_bridge():subprocess.run([*SSH,'sudo -n systemctl restart mayday-robot-bridge.service'],check=True,timeout=30)
def wait_native_recovery(before):
 # One existing zero-only recovery transaction, then fresh read-only proof.
 from robot_bridge.client import RobotBridgeClient
 client=RobotBridgeClient(base_url=safety.config['mayday']['bridge_url'],timeout=2.)
 recovery=None;end=time.monotonic()+20;seen=[];attempted=False
 while time.monotonic()<end:
  try:
   s=client.find_marvin_status();g=s['guarded_controller'];seen.append({k:g.get(k)for k in('controller_session','bridge_epoch','gait_zero','active','admission_quarantined','last_operation','last_request_accepted')})
   if g.get('available')is True and g.get('admission_quarantined')is True and not attempted:
    assert g['controller_session']==safety.expected['mayday']['controller_session']
    assert g.get('gait_zero')is True and g.get('active')is False and all(g.get(k)==0 for k in ('linear_x','linear_y','angular_z'))
    attempted=True
    recovery=client._request('POST','/safety/recover',{'robot_id':'mayday','verify_stop':True},timeout=2.)
    assert recovery.get('ok')is True and recovery.get('motion_authority_created')is False and recovery.get('native_operation')==3,recovery
    assert recovery['stop_certificate']['last_request_accepted']is True
    continue
   if g.get('available')is True and g.get('admission_quarantined')is False and g.get('gait_zero')is True and g.get('active')is False:
    assert g['controller_session']==safety.expected['mayday']['controller_session'],'controller session changed'
    assert g['last_operation']==3 and g['last_request_accepted']is True,'no genuine idle-recovery STOP'
    after=remote_identity();assert after['boot']==before['boot']and after['controllers']==before['controllers'],'native controller/boot changed'
    for n in ('mayday-bringup.service','mayday-camera-relay.service'):assert after['units'][n]==before['units'][n],('unrelated robot unit changed',n)
    assert after['units']['mayday-robot-bridge.service']['ActiveState']=='active'and after['units']['mayday-robot-bridge.service']['MainPID']!=before['units']['mayday-robot-bridge.service']['MainPID']
    safety.expected['mayday']['bridge_epoch']=g['bridge_epoch'];(P/'expected-identities.json').write_text(json.dumps(safety.expected,indent=2))
    return dict(observations=seen,identity=after,zero_only_existing_idle_recovery=True,recovery_response=recovery)
  except (OSError,KeyError):pass
  time.sleep(.25)
 raise RuntimeError('Mayday Bridge did not regain genuine idle STOP; no fallback is permitted')
def restart_runtime():
 subprocess.run(['/mnt/c/Windows/System32/wsl.exe','--distribution','Ubuntu-22.04','--user','root','--exec','/usr/bin/systemctl','restart','mayday-cognitive-runtime.service'],check=True,timeout=30)
 end=time.monotonic()+20
 while time.monotonic()<end:
  try:
   s=safety.get(8770,'/status')
   if s.get('running')is True and s.get('runtime_state')=='IDLE'and s.get('active_mission')is None and s.get('queue_count')==0 and s.get('last_error')is None:return
  except (OSError,ValueError):pass
  time.sleep(.2)
 raise RuntimeError('Runtime did not return healthy IDLE')
assert not (P/(label+'.json')).exists(),'operation already recorded'
if not rollback:
 xml=ET.parse(D/'evidence/tests-candidate.xml');suites=xml.getroot();assert sum(int(x.get('tests',0))for x in suites.iter('testsuite'))==M['tests']['focused_count'];assert not any(int(x.get('failures',0))+int(x.get('errors',0))for x in suites.iter('testsuite'))
 provenance=json.loads((D/'evidence/provenance-candidate.json').read_text());assert provenance['exitstatus']==0
 for f in M['files']:
  if f['destination'].endswith('.py'):
   key=Path(f['destination']).stem;assert provenance['modules'][key]['sha256']==f['after_sha256']
for f in M['files']:
 assert sha(f['backup'])==f['before_sha256']and sha(f['candidate'])==f['after_sha256']
 assert sha(f['destination'])==f['after_sha256'if rollback else'before_sha256']
assert remote_sha()==M['native']['after_sha256'if rollback else'before_sha256'];protected();guard(label+'-before')
units=['mayday-cognitive-runtime.service','mayday-voice-relay.service','mayday-vision-server.service'];before={n:unit(n)for n in units};robot_before=remote_identity();assert len(robot_before['controllers'])==1
result=dict(passed=False,local_units_before=before,robot_before=robot_before,physical_movement=False,missions_initiated=False,audio_playback=False,restarted_services=['Mayday mayday-robot-bridge.service','Tony2 mayday-cognitive-runtime.service']);written=[];native_written=False;bridge_restarted=False;runtime_restarted=False
try:
 for f in M['files']:replace_local(f,'backup'if rollback else'candidate');written.append(f)
 replace_native('backup'if rollback else'candidate',M['native']['after_sha256'if rollback else'before_sha256']);native_written=True
 protected();guard(label+'-before-restart');bridge_restarted=True;restart_bridge();result['native_recovery']=wait_native_recovery(robot_before);guard(label+'-bridge-after')
 runtime_restarted=True;restart_runtime();guard(label+'-after');protected()
 after={n:unit(n)for n in units};assert all(before[n]==after[n]for n in units[1:]);assert before[units[0]]['MainPID']!=after[units[0]]['MainPID']
 for f in M['files']:assert sha(f['destination'])==f['before_sha256'if rollback else'after_sha256']
 assert remote_sha()==M['native']['before_sha256'if rollback else'after_sha256'];result.update(passed=True,local_units_after=after,completed_utc_ns=time.time_ns())
except BaseException as exc:
 result['error']=str(exc)
 for f in written:replace_local(f,'candidate'if rollback else'backup')
 if native_written:replace_native('candidate'if rollback else'backup',M['native']['before_sha256'if rollback else'after_sha256'])
 if bridge_restarted:
  current=remote_identity();restart_bridge();result['restoration_recovery']=wait_native_recovery(current)
 if runtime_restarted:restart_runtime()
 if bridge_restarted or runtime_restarted:guard(label+'-automatic-restoration')
 result['exact_previous_files_restored']=True
 raise
finally:(P/(label+'.json')).write_text(json.dumps(result,indent=2))
print(json.dumps(dict(passed=result['passed'],completed_utc_ns=result.get('completed_utc_ns'),local_units_after=result.get('local_units_after')),indent=2))
