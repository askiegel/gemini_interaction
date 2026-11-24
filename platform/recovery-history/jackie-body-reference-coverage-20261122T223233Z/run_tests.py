"""Hardware-disabled focused validation; no production writes or network."""
import os,sys,json,hashlib
from pathlib import Path
R=Path(__file__).resolve().parent
source=Path(sys.argv[1]);label=sys.argv[2];selection=sys.argv[3:]or[str(R/'tests')]
import tempfile
(R/'tmp-internal').mkdir(exist_ok=True);tempfile.tempdir=str(R/'tmp-internal')
state=R/('state-'+label);state.mkdir(exist_ok=True);os.chdir(state)
os.environ.update(PYTHONDONTWRITEBYTECODE='1',PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',FIND_MARVIN_ARRIVAL_EVIDENCE_DIR=str(R/('arrival-fixtures-'+label)),FOLLOWER_TEST_ROOT=str(source),FOLLOWER_PARITY_EVIDENCE_DIR=str(R))
if label=='installed':
 os.environ['FOLLOWER_TEST_NATIVE_DIR']=str(R/'evidence/native-installed')
 assert (R/'evidence/native-installed/champ_heartbeat.py').is_file()
sys.dont_write_bytecode=True;sys.path.insert(0,str(source));sys.path.insert(0,str(source/'acceptance_tests/follower_parity'));sys.path.append('/usr/lib/python3/dist-packages')
allowed={str(Path('/home/tkieg/mayday_acceptance_runs/reversed-role-0b6d3ebe-20261122T153712Z/native-replay')/r/'guard')for r in ('mayday','jackie')}
def audit(event,args):
 if event in ('socket.connect','socket.sendto','socket.sendmsg'):raise AssertionError('Hardware network prohibited')
 if event=='subprocess.Popen'and args[0]not in allowed:raise AssertionError('Only isolated watchdog CLI is allowed')
 if event=='open':
  name,mode,flags=args;write=isinstance(mode,str)and any(x in mode for x in 'wax+')or isinstance(flags,int)and flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC)
  if write and isinstance(name,(str,bytes,os.PathLike))and str(name)!='/dev/null'and not Path(os.fsdecode(name)).resolve().is_relative_to(R):raise AssertionError('Production write prohibited: '+str(name))
sys.addaudithook(audit)
import pytest
result=pytest.main(['-q','-p','no:cacheprovider','--basetemp='+str(R/('tmp-'+label)),'--junitxml='+str(R/'evidence'/('tests-'+label+'.xml')),*selection])
import cv2,numpy
modules={}
for name in ('cooperative_leader_vision','cooperative_camera_lidar','cooperative_find_marvin','marvin_robot_context','runtime','lidar_perception'):
 m=sys.modules.get(name)
 if m:modules[name]=dict(path=m.__file__,sha256=hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest())
(R/'evidence'/('provenance-'+label+'.json')).write_text(json.dumps(dict(exitstatus=int(result),source=str(source),modules=modules,hardware_disabled=True,opencv=cv2.__version__,numpy=numpy.__version__,native_module_path=os.environ.get('FOLLOWER_TEST_NATIVE_DIR',str(source/'platform/mayday/rootfs/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh/bridge'))),indent=2));raise SystemExit(result)
