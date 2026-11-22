from pathlib import Path
import sys,json,concurrent.futures
D=Path(Path('/tmp/native-transition-review').read_text());sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtxso8y')
sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4');from remote import remote,ROBOTS
code=r'''
from pathlib import Path
from importlib.machinery import PathFinder
import sys,json,hashlib,subprocess
out=dict(module_resolution={},NVS_source_references=[])
paths=PYTHONPATH.split(':')+sys.path
for module in ['mini_pupper_driver.servo_interface','MangDang.mini_pupper.HardwareInterface','MangDang.mini_pupper.ServoCalibration','MangDang.mini_pupper.Config']:
 search=paths;spec=None
 for i,name in enumerate(module.split('.')):
  spec=PathFinder.find_spec('.'.join(module.split('.')[:i+1]),search)
  if spec is None:break
  search=spec.submodule_search_locations
 if spec and spec.origin:
  p=Path(spec.origin);out['module_resolution'][module]=dict(origin=str(p),resolved=str(p.resolve()),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
 else:out['module_resolution'][module]=None
proxy=Path('/var/lib/mini_pupper_bsp/esp32-proxy');out['proxy_sha256']=hashlib.sha256(proxy.read_bytes()).hexdigest()
root=Path('/home/ubuntu/mini_pupper_bsp/esp32/main');out['embedded_file_names']=[p.name for p in root.iterdir()if p.is_file()]
for p in root.iterdir():
 if not p.is_file()or p.suffix not in('.cpp','.h'):continue
 lines=p.read_text().splitlines();hits=[i for i,l in enumerate(lines)if any(word in l for word in ['setCalibration(','nvs_get_blob','nvs_set_blob','getCalibrationOffset','calibration_offset'])]
 if hits:
  indices=sorted({j for i in hits for j in range(max(0,i-3),min(len(lines),i+4))});out['NVS_source_references'].append(dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),lines=[dict(line=i+1,text=lines[i])for i in indices]))
print(json.dumps(out))
'''
def one(row):
 r=row[0];old=json.loads((D/(r+'-installed.json')).read_text());p=next(x for x in old['processes']if any(Path(a).name=='servo_interface'for a in x['args'][:3]));v=remote(row,'PYTHONPATH='+repr(p['pythonpath'])+'\n'+code,root=True,timeout=15);(D/(r+'-actuator-resolution.json')).write_text(json.dumps(v,indent=2));print(r,{k:None if v is None else v['resolved']for k,v in v['module_resolution'].items()},flush=True)
with concurrent.futures.ThreadPoolExecutor(2)as pool:list(pool.map(one,ROBOTS))
