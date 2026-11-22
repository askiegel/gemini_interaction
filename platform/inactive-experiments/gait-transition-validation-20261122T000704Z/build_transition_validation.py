from pathlib import Path
import json,shutil,subprocess,hashlib,csv,yaml
D=Path(Path('/tmp/transition-validation').read_text());OLD=Path('/home/tkieg/mayday_acceptance_runs/forward-gait-d0a6115b-20261121T233508Z');W=D/'worktree';shutil.copy2('/tmp/transition_controller_sweep.cpp',W/'controller_sweep.cpp')
for robot in ['mayday','jackie']:
 p=W/robot;shutil.copytree(D/'exact-candidate/include',p/'include',dirs_exist_ok=True,ignore=shutil.ignore_patterns('.git'))
 for name,rel in [('phase_generator.h','leg_controller/phase_generator.h'),('leg_controller.h','leg_controller/leg_controller.h'),('trajectory_planner.h','leg_controller/trajectory_planner.h'),('body_controller.h','body_controller/body_controller.h')]:shutil.copy2(p/name,p/'include'/rel)
 shutil.copy2(D/'exact-candidate/normal_transition_candidate.h',p/'normal_transition_candidate.h');shutil.copy2(D/'exact-candidate'/(robot+'_geometry.h'),p/'geometry_config.h')
 # Verify separately that the robot still loads its preserved individual configuration/URDF.
 params={}
 for text in json.loads((D/(robot+'-installed.json')).read_text())['parameters'].values():
  for node in yaml.safe_load(text).values():params.update(node.get('ros__parameters',{}))
 old=json.loads((D/'exact-candidate'/(robot+'-effective.json')).read_text());assert params['gait']==old['gait'];assert hashlib.sha256(params['urdf'].encode()).hexdigest()==old['urdf_sha256'];assert params.get('loop_rate',200)==old['loop_rate']
 (D/(robot+'-configuration-verification.json')).write_text(json.dumps(dict(passed=True,gait=params['gait'],urdf_sha256=old['urdf_sha256'],loop_rate=params.get('loop_rate',200)),indent=2))
 command=['g++','-std=c++17','-O2','-Wall','-I'+str(p),' -I'+str(p/'include')];command[-1]=command[-1].strip();command +=[str(W/'controller_sweep.cpp'),'-o',str(p/'controller_sweep')];r=subprocess.run(command,capture_output=True,text=True);(D/(robot+'-build.log')).write_text(r.stdout+r.stderr);r.check_returncode()
 r=subprocess.run([str(p/'controller_sweep')],capture_output=True,text=True);(D/(robot+'-controller-sweep.csv')).write_text(r.stdout);(D/(robot+'-controller-sweep.stderr')).write_text(r.stderr);r.check_returncode();print(robot,len(r.stdout.splitlines())-1,'cases passed',flush=True)
