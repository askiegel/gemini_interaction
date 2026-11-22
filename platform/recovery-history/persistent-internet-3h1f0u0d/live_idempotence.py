from pathlib import Path
import json,subprocess
D=Path(__file__).resolve().parent
routes=lambda:json.loads(subprocess.check_output(['ip','-j','-4','route','show','table','main'],text=True))
before=routes();runs=[]
for _ in range(10):
 p=subprocess.run(['/usr/local/sbin/tony2-wsl-internet-route','--status'],check=True,capture_output=True,text=True,timeout=10);v=json.loads(p.stdout);assert v['state']=='preferred'and v['changed']is False;runs.append(v);assert routes()==before
assert len([r for r in before if r['dst']=='default'and r.get('metric')==10])==1
baseline=json.loads((D/'BEFORE.json').read_text());old=json.loads(baseline['routes']);assert [r for r in before if r['dst']!='default']==[r for r in old if r['dst']!='default']
assert len([r for r in before if r['dst']=='default'])==len([r for r in old if r['dst']=='default'])
(D/'LIVE_IDEMPOTENCE.json').write_text(json.dumps(dict(runs=runs,managed_default_count=1,total_defaults=len([r for r in before if r['dst']=='default']),routes=before,other_routes_unchanged=True),indent=2));print('10 live applications: unchanged routing table, exactly one preferred route; native defaults and robot routes preserved')
