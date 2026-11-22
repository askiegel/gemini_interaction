from pathlib import Path
import datetime,json,hashlib,shutil,subprocess,sys,concurrent.futures,urllib.request
OLD=Path('/home/tkieg/mayday_acceptance_runs/gait-transition-validation-20261122T000704Z');D=OLD.parent/('gait-transition-native-review-'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'));D.mkdir(mode=0o700);Path('/tmp/native-transition-review').write_text(str(D));sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();protected=dict(json.loads((OLD/'PROTECTED.json').read_text()));protected.update({str(OLD/f):sha(OLD/f)for f in ['REPORT.txt','SUMMARY.json','ARTIFACT_HASHES.json']});(D/'PROTECTED.json').write_text(json.dumps(protected,indent=2))
R=Path('/home/tkieg/robot_services/cognitive_deployed');(D/'GIT.txt').write_text(subprocess.check_output(['git','-C',str(R),'status','--short'],text=True)+subprocess.check_output(['git','-C',str(R),'rev-parse','HEAD'],text=True));subprocess.run(['git','-C',str(R),'worktree','add','--detach',str(D/'worktree'),'HEAD'],check=True,capture_output=True)
for name,port,path in [('runtime-before',8770,'/status'),('controls-before',8765,'/dashboard/controls/status')]:
 with urllib.request.urlopen('http://127.0.0.1:'+str(port)+path,timeout=5)as r:v=json.load(r)
 (D/(name+'.json')).write_text(json.dumps(v,indent=2))
 if name=='runtime-before':assert v['runtime_state']=='IDLE'and v['active_mission']is None and v['queue_count']==0
 else:assert v['robots']['jackie']['find_marvin']['commissioning']['operator_authorization']['live_motion']is False
sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4');from remote import remote,ROBOTS
code=r'''
from pathlib import Path
import json,hashlib,time,urllib.request
root=Path(ROOT);out=dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),captured_ns=time.monotonic_ns(),processes=[],files={},parameters={})
files=set(FILES)
for p in(root/'src/champ/include/champ').rglob('*'):
 if p.is_file()and'.git'not in p.parts:files.add(str(p))
for p in(root/'src/champ_base/include').glob('*.h'):files.add(str(p))
for p in Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try:
  args=(p/'cmdline').read_bytes().decode().split('\0')
  if not any('quadruped_controller_node'in x or'servo_interface'in x or'esp32-proxy'in x for x in args[:4]):continue
  row=dict(pid=int(p.name),args=args,start_ticks=(p/'stat').read_text().split()[21]);out['processes'].append(row)
  if any('quadruped_controller_node'in x for x in args[:2]):
   row['libraries']={x:hashlib.sha256(Path(x).read_bytes()).hexdigest()for x in set(l.split()[-1]for l in(p/'maps').read_text().splitlines()if'libquadruped_controller.so'in l)}
   for i,a in enumerate(args):
    if a=='--params-file':out['parameters'][args[i+1]]=Path(args[i+1]).read_text()
  if any('servo_interface'in x for x in args[:4]):
   row['pythonpath']=dict(v.split('=',1)for v in(p/'environ').read_bytes().decode().split('\0')if'='in v).get('PYTHONPATH','')
   for a in args[:3]:
    f=Path(a)
    if f.is_file()and'lib/mini_pupper_driver/'in a:files.add(a)
 except(OSError,ValueError):pass
for f in sorted(files):
 p=Path(f)
 if p.is_file():out['files'][f]=dict(resolved=str(p.resolve()),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),text=p.read_text())
 else:out['files'][f]=dict(missing=True)
base=Path('/usr/local/lib/python3.10/dist-packages/MangDang/mini_pupper');out['calibration_file_names']=[str(p)for p in base.glob('*')if'calib'in p.name.lower()]
for n in ['esp32-proxy.service','mayday-bringup.service','mayday-robot-bridge.service']:
 import subprocess
 out[n]=subprocess.check_output(['systemctl','show',n,'-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True)
with urllib.request.urlopen('http://127.0.0.1:8090/status',timeout=3)as r:out['status']=json.load(r)
print(json.dumps(out))
'''
def one(row):
 r=row[0];old=json.loads((OLD/(r+'-installed.json')).read_text());root='/home/ubuntu/'+r+'_releases/continuous-walking-pnt7y3mh';files=list(old['sources']);files +=['/usr/local/lib/python3.10/dist-packages/MangDang/mini_pupper/'+f for f in ['ServoCalibration.py','HardwareInterface.py','Config.py','ESP32Interface.py']];files +=['/home/ubuntu/ros2_ws/src/mini_pupper_ros/mini_pupper_driver/mini_pupper_driver/servo_interface.py','/home/ubuntu/mini_pupper_bsp/esp32/main/mini_pupper_servos.cpp','/home/ubuntu/mini_pupper_bsp/esp32/main/mini_pupper_servos.h','/home/ubuntu/mini_pupper_bsp/esp32/main/mini_pupper.cpp','/home/ubuntu/mini_pupper_bsp/esp32_proxy/esp32-proxy.cpp']
 v=remote(row,'ROOT='+repr(root)+'\nFILES='+repr(files)+'\n'+code,root=True,timeout=25);(D/(r+'-installed.json')).write_text(json.dumps(v,indent=2));p=D/'native-source'/r;p.mkdir(parents=True)
 for f,entry in v['files'].items():
  if entry.get('missing'):continue
  if f.startswith(root+'/src/'):
   t=p/Path(f).relative_to(root+'/src');t.parent.mkdir(parents=True,exist_ok=True);t.write_text(entry['text'])
  else:
   t=D/'actuator-source'/r/Path(f).name;t.parent.mkdir(parents=True,exist_ok=True);t.write_text(entry['text'])
 print(r,'processes',[(x['pid'],Path(x['args'][1]if x['args'][0].endswith('python3')and len(x['args'])>1 else x['args'][0]).name)for x in v['processes']],'calibration',v['calibration_file_names'],flush=True)
 g=v['status']['guarded_controller'];assert g['gait_zero']is True and g['active']is False
with concurrent.futures.ThreadPoolExecutor(2)as pool:list(pool.map(one,ROBOTS))
shutil.copy2('/tmp/prepare_native_transition_review.py',D/'prepare.py');print(D,flush=True)
