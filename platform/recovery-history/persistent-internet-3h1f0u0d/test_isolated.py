"""Real iproute2 in private user/network namespaces; no host route mutation."""
from pathlib import Path
import json,subprocess,os,importlib.util,importlib.machinery
D=Path(__file__).resolve().parent
assert os.readlink('/proc/self/ns/net')!=(D/'HOST_NETNS.txt').read_text().strip()
loader=importlib.machinery.SourceFileLoader('route_helper',str(D/'tony2-wsl-internet-route'));spec=importlib.util.spec_from_loader(loader.name,loader);m=importlib.util.module_from_spec(spec);loader.exec_module(m)
def ip(*args,j=False):return m.ip(*args,json_output=j)
def pair(name,peer,address):
 ip('link','add',name,'type','veth','peer','name',peer);ip('link','set',name,'up');ip('link','set',peer,'up');ip('address','add',address,'dev',name)
def routes():return ip('route','show','table','main',j=True)
def canonical(v):return json.dumps(v,sort_keys=True)
def robot_route():return ip('route','get','192.168.50.173',j=True)[0]
checks=[]
def record(name):checks.append(dict(name=name,PASS=True));print(name,'PASS',flush=True)
ip('link','set','lo','up');pair('robot-test','robot-peer','192.168.50.117/24');ip('route','add','default','via','192.168.50.1','dev','robot-test','proto','kernel','metric','25');before=canonical(routes());baseline=robot_route()
assert m.reconcile()['state']=='deferred'and canonical(routes())==before;record('missing internet leaves all routes untouched')
pair('uplink77','peer77','192.168.68.201/24');ip('route','add','default','via','192.168.68.1','dev','uplink77','proto','kernel','metric','35');first=m.reconcile();assert first['changed']and first['interface']=='uplink77';r=ip('route','get','1.1.1.1',j=True)[0];assert r['gateway']=='192.168.68.1'and r['dev']=='uplink77';assert robot_route()==baseline;record('delayed interface discovered; correct default and robot route')
snapshot=canonical(routes())
for _ in range(10):assert m.reconcile()['changed']is False and canonical(routes())==snapshot
assert len([r for r in routes()if r['dst']=='default'and r.get('metric')==10])==1;record('10 repeated applications; no mutations or route accumulation')
ip('link','set','uplink77','name','renamed-net');assert m.reconcile()['interface']=='renamed-net';assert ip('route','get','1.1.1.1',j=True)[0]['dev']=='renamed-net';assert robot_route()==baseline;record('interface rename handled without pinned name')
ip('address','del','192.168.68.201/24','dev','renamed-net');ip('address','add','192.168.68.222/24','dev','renamed-net');assert m.reconcile()['state']=='preferred';assert ip('route','get','1.1.1.1',j=True)[0]['prefsrc']=='192.168.68.222';record('DHCP address change; source selected dynamically')
ip('link','set','renamed-net','down');before=canonical(routes());assert m.reconcile()['state']=='deferred'and canonical(routes())==before;assert robot_route()==baseline;record('down adapter fails safely without route mutation')
ip('link','del','renamed-net');before=canonical(routes());assert m.reconcile()['state']=='deferred'and canonical(routes())==before;assert robot_route()==baseline;record('removed adapter does not redirect direct robot traffic')
pair('another-link','another-peer','192.168.68.223/24');assert m.reconcile()['changed'];assert ip('route','get','1.1.1.1',j=True)[0]['dev']=='another-link';record('replacement adapter discovered and route recreated')
pair('ambiguous-link','ambig-peer','192.168.68.224/24');before=canonical(routes());assert m.reconcile()['state']=='deferred'and canonical(routes())==before;record('ambiguous uplinks cause no route mutation')
ip('link','del','ambiguous-link');ip('route','replace','default','via','192.168.50.1','dev','robot-test','proto','static','metric','10');before=canonical(routes())
try:m.reconcile();raise AssertionError('conflict silently overwritten')
except RuntimeError:pass
assert canonical(routes())==before;record('unrelated reserved-priority conflict fails closed')
(D/'ISOLATED_TESTS.json').write_text(json.dumps(dict(checks=checks,host_network_mutations=0,namespace=os.readlink('/proc/self/ns/net')),indent=2));print(len(checks),'isolated route checks PASS')
