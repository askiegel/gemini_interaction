from pathlib import Path
import datetime,json,hashlib,shutil,subprocess,sys,concurrent.futures,urllib.request
OLD=Path('/home/tkieg/mayday_acceptance_runs/forward-gait-d0a6115b-20261121T233508Z');D=OLD.parent/('gait-transition-validation-'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'));D.mkdir(mode=0o700);Path('/tmp/transition-validation').write_text(str(D));sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
shutil.copytree(OLD/'trajectory-bench',D/'exact-candidate',ignore=shutil.ignore_patterns('mayday','jackie','watchdog_test'))
# Keep the reference's original report/evidence unchanged.
protected={str(p):sha(p)for p in [OLD/'REPORT.txt',OLD/'ARTIFACT_HASHES.json',OLD/'SUCCESS_REFERENCE.json']};protected.update(json.loads((OLD/'SUCCESS_REFERENCE.json').read_text())['protected_sha256'])
R=Path('/home/tkieg/robot_services/cognitive_deployed')
for root in [R,R/'config',Path('/home/tkieg/robot_services/cognitive/voice_relay')]:
 for p in root.glob('*'):
  if p.is_file()and p.suffix in('.py','.json','.js','.html','.css'):protected[str(p)]=sha(p)
(D/'PROTECTED.json').write_text(json.dumps(protected,indent=2));(D/'GIT_BEFORE.txt').write_text(subprocess.check_output(['git','-C',str(R),'status','--short'],text=True));(D/'HEAD.txt').write_text(subprocess.check_output(['git','-C',str(R),'rev-parse','HEAD'],text=True))
subprocess.run(['git','-C',str(R),'worktree','add','--detach',str(D/'worktree'),'HEAD'],check=True,capture_output=True)
for name,port,path in [('runtime-before',8770,'/status'),('controls-before',8765,'/dashboard/controls/status')]:
 with urllib.request.urlopen('http://127.0.0.1:'+str(port)+path,timeout=5)as response:value=json.load(response)
 (D/(name+'.json')).write_text(json.dumps(value,indent=2))
 if name.startswith('runtime'):assert value['runtime_state']=='IDLE'and value['active_mission']is None and value['queue_count']==0
 else:assert value['robots']['jackie']['find_marvin']['commissioning']['operator_authorization']['live_motion']is False
sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4');from remote import remote,ROBOTS
code=r'''
from pathlib import Path
import json,hashlib,time,urllib.request
out=dict(captured_monotonic_ns=time.monotonic_ns(),boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),native=[],sources={},parameters={})
for p in Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try:
  args=(p/'cmdline').read_bytes().decode().split('\0')
  if not any(Path(x).name=='quadruped_controller_node'for x in args):continue
  libs={x:hashlib.sha256(Path(x).read_bytes()).hexdigest()for x in set(l.split()[-1]for l in(p/'maps').read_text().splitlines()if'libquadruped_controller.so'in l)}
  out['native'].append(dict(pid=int(p.name),start_ticks=(p/'stat').read_text().split()[21],args=args,libraries=libs))
  for i,arg in enumerate(args):
   if arg=='--params-file':out['parameters'][args[i+1]]=Path(args[i+1]).read_text()
 except(OSError,ValueError):pass
for f in FILES:out['sources'][f]=dict(text=Path(f).read_text(),sha256=hashlib.sha256(Path(f).read_bytes()).hexdigest())
with urllib.request.urlopen('http://127.0.0.1:8090/status',timeout=3)as response:out['status']=json.load(response)
print(json.dumps(out))
'''
def one(row):
 robot=row[0];old=json.loads((OLD/(robot+'-native-source.json')).read_text());files=[f for f in old['files']if not f.endswith('CMakeCache.txt')];br=json.loads((OLD/(robot+'-installed-before.json')).read_text())['bridge_root'];files +=[br+'/'+name for name in ['champ_heartbeat.py','app.py','local_motion_guard.py']]
 value=remote(row,'FILES='+repr(files)+'\n'+code,root=True,timeout=20);(D/(robot+'-installed.json')).write_text(json.dumps(value,indent=2))
 g=value['status']['guarded_controller'];assert g['active']is False and g['gait_zero']is True and value['status']['status']=='READY'
 current={f:v['sha256']for f,v in value['sources'].items()};drift=[f for f,h in old['hashes'].items()if f in current and current[f]!=h]
 p=D/'worktree'/robot;p.mkdir()
 for f,v in value['sources'].items():(p/Path(f).name).write_text(v['text'])
 print(robot,'PID',[n['pid']for n in value['native']],'source drift since candidate',drift,flush=True)
 return robot,dict(source_drift=drift,native=value['native'])
with concurrent.futures.ThreadPoolExecutor(2)as pool:comparison=dict(pool.map(one,ROBOTS))
(D/'INSTALLED_COMPARISON.json').write_text(json.dumps(comparison,indent=2));shutil.copy2('/tmp/prepare_transition_validation.py',D/'prepare.py');print(D,flush=True)
