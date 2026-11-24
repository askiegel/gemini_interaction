"""Exact, idle-only activation/rollback. No mission or nonzero command endpoint."""
from pathlib import Path
import subprocess,json,hashlib,os,time,shlex,urllib.request,importlib.util,sys
P=Path(__file__).resolve().parent;D=P.parent;M=json.loads((D/'DEPLOYMENT_MANIFEST.json').read_text());rollback=sys.argv[1:]==['--rollback'];assert sys.argv[1:]in([],['--rollback']);label='rollback'if rollback else'activation'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
spec=importlib.util.spec_from_file_location('maintenance_read_only',P/'safety_snapshot.py');safety=importlib.util.module_from_spec(spec);spec.loader.exec_module(safety)
def guard(name):
 data=safety.snapshot();(P/(name+'.json')).write_text(json.dumps(data,indent=2));assert data['passed'],data.get('first_blocker');return data

def protected():
 for path,h in M['protected_before'].items():assert sha(path)==h,('unrelated source drift',path)

def ssh(robot,code,payload=None):
 ip,alias=('192.168.50.173','minipupperv2.local')if robot=='mayday'else('192.168.50.169','jackie.local')
 args=['ssh','-i','/home/tkieg/.ssh/id_ed25519_mayday_codex','-o','HostKeyAlias='+alias,'-o','StrictHostKeyChecking=yes','-o','BatchMode=yes','-o','ConnectTimeout=4','ubuntu@'+ip,code]
 r=subprocess.run(args,input=payload,capture_output=True,timeout=30)
 if r.returncode:raise RuntimeError(robot+': '+r.stderr.decode(errors='replace')[-1000:])
 return r.stdout

REMOTE='''import json,sys,os,hashlib
from pathlib import Path
payload=json.load(sys.stdin);rows=payload['files'];backup={};written=[]
sha=lambda data:hashlib.sha256(data).hexdigest()
try:
 for f in rows:
  dst=Path(f['destination']);old=dst.read_bytes();assert sha(old)==f['expected'],str(dst)+' source changed'
  data=f['data'].encode();assert sha(data)==f['sha256'];compile(data,str(dst),'exec');s=dst.stat();backup[str(dst)]=(old,s)
 for f in rows:
  dst=Path(f['destination']);data=f['data'].encode();s=backup[str(dst)][1];tmp=dst.with_name(dst.name+'.bounded-recovery-stage')
  with tmp.open('xb')as out:out.write(data);out.flush();os.fsync(out.fileno())
  os.chmod(tmp,s.st_mode&0o7777);os.chown(tmp,s.st_uid,s.st_gid);os.replace(tmp,dst);written.append(dst)
 print(json.dumps({'files':[{'destination':f['destination'],'sha256':sha(Path(f['destination']).read_bytes()),'mode':backup[f['destination']][1].st_mode&0o7777}for f in rows]}))
except BaseException:
 for dst in reversed(written):
  old,s=backup[str(dst)];tmp=dst.with_name(dst.name+'.bounded-recovery-restore');tmp.write_bytes(old);os.chmod(tmp,s.st_mode&0o7777);os.chown(tmp,s.st_uid,s.st_gid);os.replace(tmp,dst)
 raise
'''

def write_native(robot,after):
 rows=[]
 for f in M['files']:
  if f['kind']!='native'or f['robot']!=robot:continue
  data=Path(f['candidate']if after else f['backup']).read_bytes();rows.append(dict(destination=f['destination'],expected=f['before_sha256']if after else f['after_sha256'],data=data.decode(),sha256=hashlib.sha256(data).hexdigest()))
 result=json.loads(ssh(robot,'python3 -c '+shlex.quote(REMOTE),json.dumps({'files':rows}).encode()))
 (P/(label+'-native-'+robot+('-install'if after else'-restore')+'.json')).write_text(json.dumps(result,indent=2))

def write_local(after):
 for f in M['files']:
  if f['kind']!='local':continue
  dst=Path(f['destination']);expected=f['before_sha256']if after else f['after_sha256'];assert sha(dst)==expected
  src=Path(f['candidate']if after else f['backup']);assert sha(src)==(f['after_sha256']if after else f['before_sha256']);data=src.read_bytes();compile(data,str(dst),'exec');tmp=dst.with_name(dst.name+'.bounded-recovery-stage')
  with tmp.open('xb')as out:out.write(data);out.flush();os.fsync(out.fileno())
  os.chmod(tmp,f['mode']);os.chown(tmp,f['uid'],f['gid']);os.replace(tmp,dst)

def quiescent():
 rt=safety.get(8770,'/status');c=safety.get(8765,'/dashboard/controls/status');auth=c['robots']['jackie']['find_marvin']['commissioning']['operator_authorization']
 assert rt['running']and rt['runtime_state']=='IDLE'and rt['active_mission']is None and rt['queue_count']==0
 assert not auth['fresh']and not auth['live_motion']and not auth['supervised']
 return c

def restart_all():
 sessions=safety.expected.copy()
 # The existing Runtime startup recovery owns re-binding after Bridge epochs
 # change. Activate both Bridges, then Runtime, before waiting for readiness.
 for robot in ['mayday','jackie']:
  quiescent();ssh(robot,'sudo -n systemctl restart mayday-robot-bridge.service')
 quiescent()
 subprocess.run(['/mnt/c/Windows/System32/wsl.exe','--distribution','Ubuntu-22.04','--user','root','--exec','/usr/bin/systemctl','restart','mayday-cognitive-runtime.service'],check=True,timeout=30)
 end=time.monotonic()+25
 while time.monotonic()<end:
  try:
   c=quiescent()
   if all(r.get('native_zero') is True and r.get('guarded_controller',{}).get('admission_quarantined') is False
          and r.get('guarded_controller',{}).get('command_pending') is False for r in c['robots'].values()):
    for robot in ['mayday','jackie']:
     g=c['robots'][robot]['guarded_controller']
     assert g['controller_session']==sessions[robot]['controller_session'],'CHAMP controller identity changed'
     assert g['bridge_epoch']!=sessions[robot]['bridge_epoch'],'Bridge epoch did not change'
     safety.expected[robot]={k:g[k]for k in ['controller_session','bridge_epoch']}
    return
  except (OSError,ValueError,KeyError):pass
  time.sleep(.25)
 raise RuntimeError('Runtime/Bridges did not return healthy stationary IDLE')

record=P/(label+'.json');assert not record.exists(),'operation already recorded';protected();pre=guard(label+'-preflight');result=dict(passed=False,rollback=rollback,services_restarted=['mayday-robot-bridge.service on Mayday','mayday-robot-bridge.service on Jackie','mayday-cognitive-runtime.service'],CHAMP_restarted=False,physical_motion=False,missions_initiated=False);native_written=[];local_written=False;restarted=False
try:
 write_local(not rollback);local_written=True
 for robot in ['mayday','jackie']:write_native(robot,not rollback);native_written.append(robot)
 guard(label+'-before-restarts');restarted=True;restart_all();post=guard(label+'-postflight');protected()
 for robot in ['mayday','jackie']:
  a=pre['robots'][robot]['status']['guarded_controller'];b=post['robots'][robot]['status']['guarded_controller'];assert a['controller_session']==b['controller_session'];assert a['bridge_epoch']!=b['bridge_epoch']
 result.update(passed=True,completed_utc_ns=time.time_ns(),controller_sessions_unchanged=True,Bridge_epochs_refreshed=True,Runtime='IDLE',Live_Motion=False)
except BaseException as exc:
 result['error']=str(exc)
 for robot in reversed(native_written):write_native(robot,rollback)
 if local_written:write_local(rollback)
 if restarted:
  restart_all();guard(label+'-automatic-restoration')
 result['exact_previous_source_restored']=True
 raise
finally:
 (P/'expected-identities.json').write_text(json.dumps(safety.expected,indent=2))
 record.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
