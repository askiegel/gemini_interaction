from pathlib import Path
import sys,json,hashlib,datetime,concurrent.futures,shutil
sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4')
from remote import remote,ROBOTS
prior=Path('/home/tkieg/mayday_acceptance_runs/gait-transition-native-review-20261122T002525Z')
D=Path('/home/tkieg/mayday_acceptance_runs/effective-knee-limits-'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'));D.mkdir()
Path('/tmp/effective-knee-review-path').write_text(str(D))
code=r'''
from pathlib import Path
import json,hashlib,time,subprocess
out=dict(captured_ns=time.time_ns(),boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),files={},records=[],repositories={})
paths=PRIOR_PATHS
root=Path('/home/ubuntu/mini_pupper_bsp/esp32/main')
paths+= [str(p)for p in root.iterdir()if p.suffix in('.cpp','.h')]
for base in ['/home/ubuntu/mini_pupper_bsp','/var/lib/mini_pupper_bsp','/home/ubuntu/ros2_ws/src/mini_pupper_ros/mini_pupper_driver','/home/ubuntu/ros2_ws/src/mini_pupper_ros/mini_pupper_description']:
 p=Path(base)
 if p.exists():
  for q in p.rglob('*'):
   if not q.is_file()or any(s in q.parts for s in('.git','build','__pycache__')):continue
   if any(t in q.name.lower()for t in('calib','joint_limit','servo_limit')):
    out['records'].append(str(q));paths.append(str(q))
for name in sorted(set(paths)):
 p=Path(name)
 try:
  b=p.read_bytes();item=dict(resolved=str(p.resolve()),sha256=hashlib.sha256(b).hexdigest(),size=len(b))
  if len(b)<180000:
   try:item['text']=b.decode()
   except UnicodeDecodeError:pass
  out['files'][name]=item
 except Exception as e:out['files'][name]=dict(error=str(e))
for base in ['/home/ubuntu/mini_pupper_bsp','/home/ubuntu/ros2_ws/src/mini_pupper_ros']:
 item={}
 for label,args in [('head',['rev-parse','HEAD']),('remote',['remote','get-url','origin']),('limit_history',['log','-8','--format=%h %ad %s','--date=iso-strict','-S','-2.18','--','mini_pupper_description'])]:
  v=subprocess.run(['git','-C',base]+args,capture_output=True,text=True,timeout=8);item[label]=dict(exit=v.returncode,stdout=v.stdout,stderr=v.stderr)
 out['repositories'][base]=item
cmd=['journalctl','--no-pager','-o','short-iso-precise','--grep=Calibration read|Default calibration|Failed to open calibration|calib.txt','-n','80']
v=subprocess.run(cmd,capture_output=True,text=True,timeout=15);out['calibration_journal']=dict(command=cmd,exit=v.returncode,stdout=v.stdout,stderr=v.stderr)
out['processes']=[]
for p in Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try:
  args=p.joinpath('cmdline').read_bytes().decode().rstrip('\0').split('\0')
  if not any(Path(a).name in('quadruped_controller_node','servo_interface','esp32-proxy')for a in args[:3]):continue
  out['processes'].append(dict(pid=int(p.name),args=args,start_ticks=p.joinpath('stat').read_text().rsplit(')',1)[1].split()[19],exe=str(p.joinpath('exe').resolve())))
 except (OSError,UnicodeDecodeError):pass
print(json.dumps(out))
'''
def collect(row):
 r=row[0];old=json.loads((prior/(r+'-installed.json')).read_text());paths=list(old['files'])
 paths+=['/usr/local/lib/python3.10/dist-packages/MangDang/mini_pupper/ESP32Interface.py','/var/lib/mini_pupper_bsp/esp32-proxy']
 result=remote(row,'PRIOR_PATHS='+repr(paths)+'\n'+code,root=True,timeout=50)
 (D/(r+'-passive-evidence.json')).write_text(json.dumps(result,indent=2)+'\n')
 folder=D/'source'/r;folder.mkdir(parents=True)
 for name,item in result['files'].items():
  if 'text'in item:
   path=folder/name.lstrip('/');path.parent.mkdir(parents=True,exist_ok=True);path.write_text(item['text'])
 changes=[p for p,v in old['files'].items()if v.get('sha256')and result['files'].get(p,{}).get('sha256')!=v['sha256']]
 print(r,'files',len(result['files']),'changed previous',changes,'records',result['records'],'journal',result['calibration_journal']['stdout'][:1000],flush=True)
with concurrent.futures.ThreadPoolExecutor(2)as pool:list(pool.map(collect,ROBOTS))
v=D/'verification';v.mkdir()
for name in ('safety_snapshot.py','expected-identities.json'):shutil.copyfile(prior/'verification'/name,v/name)
print('EVIDENCE_DIR',D)
