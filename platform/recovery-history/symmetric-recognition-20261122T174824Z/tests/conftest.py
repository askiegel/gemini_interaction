import os,sys
from pathlib import Path
D=Path(__file__).resolve().parents[1];sys.dont_write_bytecode=True
os.chdir(D)
sys.path.insert(0,os.environ.get('ROLE_SOURCE_ROOT',str(D/'worktree')))
os.environ.update(FIND_MARVIN_ARRIVAL_EVIDENCE_DIR=str(D/'tests-output/arrival'),FIND_MARVIN_STATUS_EVIDENCE_DIR=str(D/'tests-output/status'),PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',MARVIN_ODOM_DIAGNOSTICS_ENABLED='0')

def pytest_sessionfinish(session,exitstatus):
 import hashlib,json
 source=Path(os.environ.get('ROLE_SOURCE_ROOT',str(D/'worktree'))).resolve();rows={}
 for name in('runtime','cooperative_find_marvin','cooperative_leader_vision','marvin_robot_context','jackie_commissioning','robot_bridge.client','robot_bridge.http_response','robot_bridge.forward_interlock','cooperative_camera_lidar'):
  module=sys.modules.get(name)
  if module is None:continue
  p=Path(module.__file__).resolve();assert p.is_relative_to(source),(name,str(p));rows[name]={'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}
 label='installed'if str(source)=='/home/tkieg/robot_services/cognitive_deployed'else'candidate'
 (D/'tests-output'/('provenance-'+label+'.json')).write_text(json.dumps({'exitstatus':exitstatus,'source':str(source),'modules':rows,'hardware_disabled':True,'dependencies':{'opencv':__import__('cv2').__version__,'opencv_path':__import__('cv2').__file__,'numpy':__import__('numpy').__version__}},indent=2))
