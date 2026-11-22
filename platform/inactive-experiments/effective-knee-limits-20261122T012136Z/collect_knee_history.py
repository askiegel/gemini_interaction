from pathlib import Path
import json,sys,concurrent.futures
sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4')
from remote import remote,ROBOTS
D=Path(Path('/tmp/effective-knee-review-path').read_text())
code=r'''
from pathlib import Path
import subprocess,json,hashlib,time
out=dict(captured_ns=time.time_ns(),files={},history={})
def run(args):
 p=subprocess.run(args,capture_output=True,text=True,timeout=15);return dict(args=args,exit=p.returncode,stdout=p.stdout,stderr=p.stderr)
repo='/home/ubuntu/ros2_ws/src/mini_pupper_ros'
out['tracked_paths']=run(['git','-C',repo,'ls-files','mini_pupper_description'])
names=[n for n in out['tracked_paths']['stdout'].splitlines()if '/urdf/'in n and ('mini_pupper_2'in n or 'leg'in n)]
for n in names:
 p=Path(repo)/n
 if p.exists()and p.suffix in('.xacro','.urdf'):
  t=p.read_text()
  if '-2.18'in t:
   out['history'][n]=dict(blame=run(['git','-C',repo,'blame','-L','/lower="-2.18"/,+2','--',n]),log=run(['git','-C',repo,'log','-5','--format=%H %ad %s','--date=iso-strict','--',n]))
   names.append(n)if False else None
for name in names+PARAMS+['mini_pupper_description/config/ros2_controllers.yaml']:
 p=Path(name)if name.startswith('/')else Path(repo)/name
 if not p.is_file():continue
 b=p.read_bytes()
 if len(b)>200000:continue
 out['files'][str(p)]=dict(resolved=str(p.resolve()),sha256=hashlib.sha256(b).hexdigest(),text=b.decode())
out['calibration_journal']=run(['journalctl','--no-pager','-o','json','--grep=Calibration read|Default calibration|Failed to open calibration|calib.txt','_COMM=esp32-proxy','-n','80'])
out['board_log_candidates']=run(['find','/var/log','/home/ubuntu/.ros/log','-maxdepth','3','-type','f','-iname','*esp32*'])
out['description_limit_history']=run(['git','-C',repo,'show','--format=fuller','--stat','429ae9b','--','mini_pupper_description'])
print(json.dumps(out))
'''
def one(row):
 old=json.loads((Path('/home/tkieg/mayday_acceptance_runs/gait-transition-native-review-20261122T002525Z')/(row[0]+'-installed.json')).read_text())
 names=list(old['parameters'])
 result=remote(row,'PARAMS='+repr(names)+'\n'+code,root=True,timeout=45)
 (D/(row[0]+'-limits-history.json')).write_text(json.dumps(result,indent=2)+'\n')
 for n,item in result['files'].items():
  p=D/'source'/row[0]/n.lstrip('/');p.parent.mkdir(parents=True,exist_ok=True);p.write_text(item['text'])
 print(row[0],list(result['history']),result['calibration_journal']['stdout'][:200],result['board_log_candidates']['stdout'],flush=True)
with concurrent.futures.ThreadPoolExecutor(2)as pool:list(pool.map(one,ROBOTS))
