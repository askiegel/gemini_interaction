from pathlib import Path
import json,subprocess,time,hashlib,os
D=Path(__file__).resolve().parent
cmd=['systemctl','show','tony2-wsl-internet-route.timer','-p','ActiveState','-p','SubState','-p','LastTriggerUSecMonotonic','-p','NextElapseUSecMonotonic']
a=subprocess.check_output(cmd,text=True);time.sleep(7);b=subprocess.check_output(cmd,text=True)
def trigger(v):return next(l.split('=',1)[1]for l in v.splitlines()if l.startswith('LastTriggerUSecMonotonic='))
assert trigger(a)!=trigger(b),(a,b)
unit=subprocess.check_output(['systemctl','show','tony2-wsl-internet-route.service','-p','ExecMainStatus','-p','Result','-p','TimeoutStartUSec'],text=True);assert'ExecMainStatus=0'in unit and'Result=success'in unit
curl=subprocess.run(['curl','--noproxy','*','-I','-sS','-o','/dev/null','--connect-timeout','5','--max-time','15','-w','{"http_code":%{http_code},"http_version":"%{http_version}","remote_ip":"%{remote_ip}","local_ip":"%{local_ip}","time_total":%{time_total}}','https://chatgpt.com'],capture_output=True,text=True,check=True);https=json.loads(curl.stdout);assert https['http_code']==200 and https['http_version']=='2'
before=json.loads((D/'BEFORE.json').read_text());routes=json.loads(subprocess.check_output(['ip','-j','-4','route','show','table','main'],text=True));old=json.loads(before['routes']);assert[r for r in routes if r['dst']!='default']==[r for r in old if r['dst']!='default'];assert len(routes)==len(old)
for f in ['/etc/wsl.conf','/mnt/c/Users/tkieg/.wslconfig','/etc/resolv.conf']:
 p=Path(f);assert hashlib.sha256(p.read_bytes()).hexdigest()==before[f]['sha256']
assert Path('/proc/sys/kernel/random/boot_id').read_text().strip()==before['boot_id']
manifest=json.loads((D/'INSTALL_MANIFEST.json').read_text());assert all(hashlib.sha256(Path(n).read_bytes()).hexdigest()==v['sha256']for n,v in manifest['files'].items())
result=dict(timer_samples=[a,b],service=unit,https=https,routes=routes,robot_routes={ip:subprocess.check_output(['ip','route','get',ip],text=True)for ip in ['192.168.50.173','192.168.50.169']},internet_route=subprocess.check_output(['ip','route','get','1.1.1.1'],text=True),WSL_restarted=False,real_restart_persistence_verified=False)
(D/'FINAL_VALIDATION.json').write_text(json.dumps(result,indent=2));print('Timer repeated automatically; direct HTTP/2 200; all non-default routes unchanged; no WSL restart')
