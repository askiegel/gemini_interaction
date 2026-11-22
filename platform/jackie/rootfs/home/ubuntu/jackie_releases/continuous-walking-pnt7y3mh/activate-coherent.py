ROBOT='jackie'
ENTRIES=[{'robot': 'jackie', 'component': 'bringup', 'source': '/home/tkieg/mayday_acceptance_runs/continuous-walking-deployment-pnt7y3mh/prepared-startup/jackie/bringup-wrapper.sh', 'target': '/home/ubuntu/jackie_releases/guarded-control-20261030T004410Z/bringup-wrapper.sh', 'before_sha256': '1f5c7a1fe8b4b258ad3c7f542bee7eeea72069ea3127e41271f7e7586095305e', 'prepared_sha256': '140130df4abf5dbe7437f2ad2b3a807e47b92d4aac127a8194612ae9f99cb388', 'installed': False}, {'robot': 'jackie', 'component': 'bridge', 'source': '/home/tkieg/mayday_acceptance_runs/continuous-walking-deployment-pnt7y3mh/prepared-startup/jackie/bridge-wrapper.sh', 'target': '/home/ubuntu/jackie_releases/guarded-control-20261030T004410Z/bridge-wrapper.sh', 'before_sha256': '4aace683304611d01f89eff241ab1b1fdd36618e4711f978c551a860d06adb5b', 'prepared_sha256': '79b0fedc00c009ec230f7f65447eea29814383cd4814719d98faba28a4b97ecc', 'installed': False}]
META={'robot': 'jackie', 'release': '/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh', 'pid': 231751, 'log': '/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/ARM_BUILD.log', 'install': '/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/guarded_install', 'actuation_started': False}
HASHES={'libquadruped_controller.so': '07381d87e9ab81232b1d89ddb658d35cf992dce6ef055385e24b79236c87aa04', 'quadruped_controller_node': '47436340c9eb9ecf09868ea57d7300e58aea382b96d6d7088e6267513ebafd50'}

from pathlib import Path
import os,json,subprocess,hashlib,urllib.request,time
release=Path(META['release']);prefix=Path(META['install'])
for e in ENTRIES:
 assert hashlib.sha256(Path(e['target']).read_bytes()).hexdigest()==e['before_sha256']
 p=release/'cross-activation'/(e['component']+'-wrapper.sh')
 assert hashlib.sha256(p.read_bytes()).hexdigest()==e['prepared_sha256']
for name,path in [('libquadruped_controller.so',prefix/'champ_base/lib/libquadruped_controller.so'),('quadruped_controller_node',prefix/'champ_base/lib/champ_base/quadruped_controller_node')]:assert hashlib.sha256(path.read_bytes()).hexdigest()==HASHES[name]
# Existing units own the controller/Bridge; no new service or controller is created.
events=[]
def unit(action,name):
 subprocess.run(['systemctl',action,name],check=True,timeout=35);events.append(dict(action=action,unit=name,monotonic_ns=time.monotonic_ns()))
unit('stop','mayday-robot-bridge.service');unit('stop','mayday-bringup.service')
remaining=[]
for p in Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try:
  args=(p/'cmdline').read_bytes().decode().split('\0')
  if any(Path(x).name=='quadruped_controller_node'for x in args):remaining.append(p.name)
 except OSError:pass
assert not remaining,remaining
for e in ENTRIES:
 dst=Path(e['target']);src=release/'cross-activation'/(e['component']+'-wrapper.sh');st=dst.stat();tmp=dst.with_name(dst.name+'.continuous-deploy.tmp')
 tmp.write_bytes(src.read_bytes());os.chmod(tmp,st.st_mode&0o777);os.chown(tmp,st.st_uid,st.st_gid);os.replace(tmp,dst)
unit('start','mayday-bringup.service');unit('start','mayday-robot-bridge.service')
print(json.dumps(dict(robot=ROBOT,events=events,wrappers={e['target']:hashlib.sha256(Path(e['target']).read_bytes()).hexdigest()for e in ENTRIES},actuator_supplies='operator confirmed independently isolated; not altered',motion_commands_issued=False)))
