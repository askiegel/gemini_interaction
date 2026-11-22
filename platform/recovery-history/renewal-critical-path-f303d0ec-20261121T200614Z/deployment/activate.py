"""One-file atomic Runtime activation / exact rollback; read-only robot guards.
Uses the established Runtime-only safety_snapshot and WSL-root service control.
No motion/authority/audio/robot-service mutation endpoint exists in this script.
"""
from pathlib import Path
import json,os,sys,time,hashlib,subprocess,importlib.util,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parents[1];P=D/'deployment';M=json.loads((D/'MANIFEST.json').read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();OLD=Path('/home/tkieg/mayday_acceptance_runs/keepalive-failure-f303d0ec-20261121T194157Z')
spec=importlib.util.spec_from_file_location('safety',P/'safety_snapshot.py');safety=importlib.util.module_from_spec(spec);spec.loader.exec_module(safety)
sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4');from remote import remote,ROBOTS
rollback=sys.argv[1:]==['--rollback'];assert sys.argv[1:]in([],['--rollback']);label='rollback'if rollback else'activation-2';record_path=P/(label+'.json');assert not record_path.exists(),'Already activated; retain original activation record'
def unit(name):return dict(s.split('=',1)for s in subprocess.check_output(['systemctl','show',name,'-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True).splitlines())
def snapshot(name):
 s=safety.snapshot();(P/(name+'.json')).write_text(json.dumps(s,indent=2));assert s['passed'],s.get('first_blocker');return s
def protected():
 for p,h in {**M['protected_sha256'],**M['historical_evidence_sha256']}.items():assert sha(p)==h,('protected drift',p)
 cfg=json.loads(Path('/home/tkieg/robot_services/cognitive_deployed/config/find_marvin_robots.json').read_text());assert all(cfg[r]['continuous_walking']is False for r in('mayday','jackie'))
def robots():
 out={}
 for row in ROBOTS:
  old=json.loads((OLD/(row[0]+'-native-before.json')).read_text());hashes=dict(old['hashes']);native=old['native']
  for n in native:hashes.update(n['libraries'])
  code='''from pathlib import Path
import hashlib,json
hashes=HASHES
pids=PIDS
print(json.dumps(dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),hashes={p:hashlib.sha256(Path(p).read_bytes()).hexdigest()for p in hashes},processes={str(p):dict(stat=Path('/proc/'+str(p)+'/stat').read_text().split()[21],args=Path('/proc/'+str(p)+'/cmdline').read_bytes().decode().split('\\0'))for p in pids})))
'''.replace('HASHES',repr(list(hashes))).replace('PIDS',repr([n['pid']for n in native]));v=remote(row,code,root=True,timeout=15);assert v['hashes']==hashes and v['boot_id']==old['boot_id'];out[row[0]]=v
 return out
def replace(f,source):
 data=Path(source).read_bytes();compile(data,f['destination'],'exec');dest=Path(f['destination']);tmp=dest.with_name(dest.name+'.renewal-budget.tmp')
 with tmp.open('xb')as s:s.write(data);s.flush();os.fsync(s.fileno())
 os.chmod(tmp,f['mode']);os.chown(tmp,f['uid'],f['gid']);os.replace(tmp,dest)
 fd=os.open(str(dest.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def restart():
 subprocess.run(['/mnt/c/Windows/System32/wsl.exe','--distribution','Ubuntu-22.04','--user','root','--exec','/usr/bin/systemctl','restart','mayday-cognitive-runtime.service'],check=True,timeout=30)
 end=time.monotonic()+20
 while time.monotonic()<end:
  try:
   s=safety.get(8770,'/status')
   if s['running']is True and s['runtime_state']=='IDLE'and s['active_mission']is None and s['queue_count']==0 and s['last_error']is None:
    statuses={r:safety.get(8765,'/dashboard/robots/'+r+'/status')for r in('mayday','jackie')}
    if all(v.get('isolation_verified')is True and v.get('graph',{}).get('fresh')is True for v in statuses.values()):return
  except (OSError,KeyError,ValueError):pass
  time.sleep(.2)
 raise RuntimeError('Runtime restart not healthy IDLE')
for name in('FOCUSED_GUARDS.xml','PULSE_COMPLETION.xml'):
 root=ET.parse(D/name).getroot();assert list(root.iter('testcase'))and not any(list(root.iter(t))for t in('failure','error','skipped')),name
assert json.loads((D/'after-loopback-slot.json').read_text())['maximum_concurrent_client_RPCS']==1
assert json.loads((D/'after-real-bridge-slot.json').read_text())['current']is True
for f in M['files']:
 assert sha(f['backup'])==f['baseline_sha256']and sha(f['candidate'])==f['candidate_sha256'];assert sha(f['destination'])==f['candidate_sha256'if rollback else'baseline_sha256']
protected();before=snapshot(label+'-before-safety');remote_before=robots();(P/(label+'-robots-before.json')).write_text(json.dumps(remote_before,indent=2));before_units={n:unit(n)for n in('mayday-cognitive-runtime.service','mayday-voice-relay.service','mayday-vision-server.service')};record=dict(passed=False,rollback=rollback,units_before=before_units,physical_motion=False,physical_playback=False,authority_created=False,services_restarted=[]);changed=[]
try:
 for f in M['files']:replace(f,f['backup'if rollback else'candidate']);changed.append(f)
 record['services_restarted'].append('mayday-cognitive-runtime.service');restart();snapshot(label+'-after-safety');protected();remote_after=robots();(P/(label+'-robots-after.json')).write_text(json.dumps(remote_after,indent=2));assert remote_before==remote_after,'Robot process/source identity changed'
 after_units={n:unit(n)for n in before_units}
 for n in('mayday-voice-relay.service','mayday-vision-server.service'):assert after_units[n]==before_units[n]
 assert after_units['mayday-cognitive-runtime.service']['MainPID']!=before_units['mayday-cognitive-runtime.service']['MainPID'];assert subprocess.check_output(['systemctl','is-enabled','mayday-cognitive-runtime.service'],text=True).strip()=='enabled'
 for f in M['files']:assert sha(f['destination'])==f['baseline_sha256'if rollback else'candidate_sha256']
 record.update(passed=True,units_after=after_units,completed_utc_ns=time.time_ns())
except BaseException as e:
 record['error']=str(e)
 if changed:
  for f in changed:replace(f,f['candidate'if rollback else'backup'])
  restart();snapshot(label+'-automatic-restore-safety');record['automatic_restore_passed']=True
 raise
finally:record_path.write_text(json.dumps(record,indent=2))
print(json.dumps(record,indent=2))
