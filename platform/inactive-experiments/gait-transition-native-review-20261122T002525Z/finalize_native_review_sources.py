from pathlib import Path
import json,hashlib,concurrent.futures,sys,subprocess,shutil
D=Path(Path('/tmp/native-transition-review').read_text());sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4');from remote import remote,ROBOTS
code=r'''
from pathlib import Path
import json,hashlib,subprocess
out=dict(hashes={},extra_sources={},calibration_archives=[])
for f in FILES:
 p=Path(f)
 if p.is_file():out['hashes'][f]=hashlib.sha256(p.read_bytes()).hexdigest()
for f in EXTRA:
 p=Path(f)
 if p.is_file():out['extra_sources'][f]=dict(sha256=hashlib.sha256(p.read_bytes()).hexdigest(),text=p.read_text())
for root in ['/var/lib/mini_pupper_bsp','/home/ubuntu/mini_pupper_bsp']:
 p=Path(root)
 if p.exists():out['calibration_archives'] +=[str(q)for q in p.rglob('calib.txt')if q.is_file()]
out['units']=subprocess.check_output(['systemctl','show','mayday-bringup.service','mayday-robot-bridge.service','esp32-proxy.service','-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True)
print(json.dumps(out))
'''
def one(row):
 robot=row[0];before=json.loads((D/(robot+'-installed.json')).read_text());paths=[f for f,e in before['files'].items()if not e.get('missing')];app=next(f for f in paths if f.endswith('/app.py'));extra=[str(Path(app).parent/'jackie_trial_admission.py'),'/home/ubuntu/mini_pupper_bsp/esp32/main/mini_pupper_app.cpp','/home/ubuntu/mini_pupper_bsp/esp32/main/mini_pupper_host.cpp'];v=remote(row,'FILES='+repr(paths)+'\nEXTRA='+repr(extra)+'\n'+code,root=True,timeout=20)
 drift=[f for f in paths if v['hashes'].get(f)!=before['files'][f]['sha256']];assert not drift,drift
 for f,e in v['extra_sources'].items():
  p=D/'actuator-source'/robot/Path(f).name;p.write_text(e['text'])
 (D/(robot+'-final-provenance.json')).write_text(json.dumps(v,indent=2));print(robot,'all native/driver/calibration source hashes unchanged; archived calib files',v['calibration_archives'],flush=True)
with concurrent.futures.ThreadPoolExecutor(2)as pool:list(pool.map(one,ROBOTS))
for f in ['analyze_calibrated_trace.py','prepare_native_caller.py','read_actuator_resolution.py','finalize_native_review_sources.py']:shutil.copy2('/tmp/'+f,D/f)
protected=json.loads((D/'PROTECTED.json').read_text());assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in protected.items())
OLD=Path('/home/tkieg/mayday_acceptance_runs/gait-transition-validation-20261122T000704Z');P=D/'verification';P.mkdir(exist_ok=True);shutil.copy2(OLD/'verification/safety_snapshot.py',P/'safety_snapshot.py');shutil.copy2(OLD/'verification/expected-identities.json',P/'expected-identities.json')
print('Protected production/baseline hashes unchanged',len(protected))
