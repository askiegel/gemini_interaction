"""Existing guarded atomic activation, scoped to voice relay diagnostics only."""
from pathlib import Path
import json,sys,os,time,hashlib,subprocess,importlib.util,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parents[1];P=D/'deployment';M=json.loads((D/'MANIFEST.json').read_text());f=M['file'];sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();rollback=sys.argv[1:]==['--rollback'];assert sys.argv[1:]in([],['--rollback']);label='rollback'if rollback else'activation';assert not(P/(label+'.json')).exists()
spec=importlib.util.spec_from_file_location('existing_idle_guard','/home/tkieg/mayday_acceptance_runs/renewal-critical-path-f303d0ec-20261121T200614Z/deployment/safety_snapshot.py');guard=importlib.util.module_from_spec(spec);spec.loader.exec_module(guard)
def service(name):return dict(l.split('=',1)for l in subprocess.check_output(['systemctl','show',name,'-p','MainPID','-p','ActiveState','-p','ExecMainStartTimestampMonotonic'],text=True).splitlines())
def protected():
 for p,h in M['protected_sha256'].items():assert sha(p)==h,p
 assert sha(f['backup'])==f['baseline_sha256']and sha(f['candidate'])==f['candidate_sha256']
def snapshot(name):
 v=guard.snapshot();(P/(name+'.json')).write_text(json.dumps(v,indent=2));assert v['passed'],v.get('first_blocker');return v
def replace(source):
 dest=Path(f['destination']);data=Path(source).read_bytes();compile(data,str(dest),'exec');tmp=dest.with_name(dest.name+'.capture-diagnostic.tmp')
 with tmp.open('xb')as s:s.write(data);s.flush();os.fsync(s.fileno())
 os.chmod(tmp,f['mode']);os.chown(tmp,f['uid'],f['gid']);os.replace(tmp,dest);fd=os.open(str(dest.parent),os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def restart():
 subprocess.run(['/mnt/c/Windows/System32/wsl.exe','--distribution','Ubuntu-22.04','--user','root','--exec','/usr/bin/systemctl','restart',M['service']],check=True,timeout=30)
 deadline=time.monotonic()+20
 while time.monotonic()<deadline:
  try:
   v=guard.get(8765,'/dashboard/controls/status');a=v['robots']['jackie']['find_marvin']['commissioning']['operator_authorization']
   if a['live_motion']is False and a['supervised']is False and guard.get(8765,'/onboard-voice/exchange')['state']=='IDLE':return
  except (OSError,ValueError,KeyError,TypeError):pass
  time.sleep(.2)
 raise RuntimeError('Voice relay did not become healthy IDLE/OFF')
root=ET.parse(D/'after-CAPTURE.xml').getroot();assert len(list(root.iter('testcase')))==10 and not any(list(root.iter(n))for n in('failure','error','skipped'));assert json.loads((D/'UNCHANGED_CAPTURE_CONTRACT.json').read_text())['exact_WAV_and_timing_validators_unchanged'];protected();assert sha(f['destination'])==f['candidate_sha256'if rollback else'baseline_sha256']
before=snapshot(label+'-before-safety');units={n:service(n)for n in('mayday-voice-relay.service','mayday-cognitive-runtime.service','mayday-vision-server.service')};out=dict(passed=False,rollback=rollback,units_before=units,physical_mission=False,movement=False,capture_started=False,playback=False,source_file=f['destination'],changed=False,services_restarted=[])
try:
 replace(f['backup'if rollback else'candidate']);out['changed']=True;out['services_restarted'].append(M['service']);restart();after=snapshot(label+'-after-safety');protected()
 new={n:service(n)for n in units}
 for n in('mayday-cognitive-runtime.service','mayday-vision-server.service'):assert new[n]==units[n],n
 assert new[M['service']]['MainPID']!=units[M['service']]['MainPID'];assert subprocess.check_output(['systemctl','is-enabled',M['service']],text=True).strip()=='enabled'
 for r in('mayday','jackie'):
  old=before['robots'][r]['status']['guarded_controller'];current=after['robots'][r]['status']['guarded_controller'];assert all(old[k]==current[k]for k in('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns'))
 assert sha(f['destination'])==f['baseline_sha256'if rollback else'candidate_sha256'];out.update(passed=True,units_after=new,completed_utc_ns=time.time_ns())
except BaseException as e:
 out['error']=str(e)
 if out['changed']:replace(f['candidate'if rollback else'backup']);restart();snapshot(label+'-automatic-restore-safety');out['automatic_restore_passed']=True
 raise
finally:(P/(label+'.json')).write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
