"""Remove only this deployment; retain exact pre-existing temporary preference if possible."""
from pathlib import Path
import hashlib,json,os,subprocess,importlib.util,importlib.machinery
assert os.geteuid()==0
D=Path(__file__).resolve().parent;manifest=json.loads((D/'INSTALL_MANIFEST.json').read_text());files=manifest['files'];backup=Path(manifest['backup'])
assert json.loads((backup/'manifest.json').read_text())==files
for name,v in files.items():
 p=Path(name);assert p.is_file()and hashlib.sha256(p.read_bytes()).hexdigest()==v['sha256'],'Refusing later/missing source edit: '+name
loader=importlib.machinery.SourceFileLoader('installed_route','/usr/local/sbin/tony2-wsl-internet-route');spec=importlib.util.spec_from_loader(loader.name,loader);m=importlib.util.module_from_spec(spec);loader.exec_module(m)
subprocess.run(['systemctl','disable','--now','tony2-wsl-internet-route.timer','tony2-wsl-internet-route.service'],check=True)
old=json.loads((D/'BEFORE.json').read_text());original=[r for r in json.loads(old['routes'])if r['dst']=='default'and r.get('metric',0)==m.METRIC and r.get('gateway')==m.GATEWAY]
current=m.ip('route','show','table','main',json_output=True);addresses=m.ip('address','show',json_output=True);interface=m.choose_interface(addresses,current);action='no managed route present'
if original and interface:
 # Restore original TEMPORARY preference/protocol on the currently identified
 # internet NIC, never an old DHCP source/interface or an entire stale table.
 r=original[0];m.ip('route','replace','default','via',m.GATEWAY,'dev',interface,'proto',r.get('protocol','boot'),'metric',str(m.METRIC));action='original temporary preference restored on '+interface
else:
 for r in current:
  if r['dst']=='default'and r.get('gateway')==m.GATEWAY and r.get('metric',0)==m.METRIC and r.get('protocol')=='static':
   m.ip('route','del','default','via',m.GATEWAY,'dev',r['dev'],'proto','static','metric',str(m.METRIC));action='removed only managed route; native routes retained'
for name in files:Path(name).unlink()
subprocess.run(['systemctl','daemon-reload'],check=True)
(D/'ROLLBACK_RESULT.json').write_text(json.dumps(dict(restored=True,route_action=action,removed=list(files)),indent=2));print('Rollback complete: '+action+'; no WSL/robot/service restart')
