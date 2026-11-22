from pathlib import Path
import json,sys,concurrent.futures
sys.path.insert(0,'/home/tkieg/mayday_acceptance_runs/continuous-walking-evaluation-kci1mtx4')
from remote import remote,ROBOTS
D=Path(Path('/tmp/effective-knee-review-path').read_text());P=Path('/home/tkieg/mayday_acceptance_runs/gait-transition-native-review-20261122T002525Z')
code=r'''
from pathlib import Path
import json,hashlib,time,subprocess
out=dict(captured_ns=time.time_ns(),libraries={})
for path in LIBS:out['libraries'][path]=hashlib.sha256(Path(path).read_bytes()).hexdigest()
v=subprocess.run(['journalctl','--no-pager','-o','json','--grep=Calibration read|Default calibration|Failed to open calibration|calib.txt','-n','300'],capture_output=True,text=True,timeout=15)
rows=[];excluded=0
for line in v.stdout.splitlines():
 try:item=json.loads(line)
 except ValueError:continue
 if item.get('_COMM')in('sudo','python3','python3.10','sshd'):excluded+=1;continue
 rows.append(item)
out['journal_search']=dict(exit=v.returncode,stderr=v.stderr,excluded_observer_records=excluded,remaining_rows=rows,scope='last 300 matching retained journal entries; sudo/python/sshd observer text excluded; does not recreate uncaptured MCU serial boot output')
print(json.dumps(out))
'''
def one(row):
 old=json.loads((P/(row[0]+'-installed.json')).read_text());proc=next(p for p in old['processes']if p['args'][0].endswith('quadruped_controller_node'))
 result=remote(row,'LIBS='+repr(list(proc['libraries']))+'\n'+code,root=True,timeout=25)
 result['libraries_match_reference']=result['libraries']==proc['libraries']
 (D/(row[0]+'-final-provenance.json')).write_text(json.dumps(result,indent=2)+'\n');print(row[0],result['libraries_match_reference'],'journal records',len(result['journal_search']['remaining_rows']),flush=True)
with concurrent.futures.ThreadPoolExecutor(2)as pool:list(pool.map(one,ROBOTS))
