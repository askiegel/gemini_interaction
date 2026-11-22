from pathlib import Path
from types import SimpleNamespace as NS
import json,ast,csv,math,subprocess,shutil,xml.etree.ElementTree as ET,yaml
import numpy as np
D=Path(Path('/tmp/native-transition-review').read_text());W=D/'worktree/native';shutil.copy2('/tmp/dump_calibrated_trace.cpp',W/'calibration_trace.cpp');result={}
def defs(path,names):
 tree=ast.parse(path.read_text());return ast.Module(body=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef))and n.name in names],type_ignores=[])
for robot in ['mayday','jackie']:
 p=W/robot;cmd=['g++','-std=c++17','-O2','-I'+str(p/'champ_base/include'),'-I'+str(p/'champ/include/champ'),'-I'+str(W),str(W/'calibration_trace.cpp'),'-o',str(p/'calibration_trace')];v=subprocess.run(cmd,capture_output=True,text=True);(D/(robot+'-calibration-build.log')).write_text(v.stderr);v.check_returncode();out=subprocess.check_output([str(p/'calibration_trace')],text=True);(D/(robot+'-kinematic-trace.csv')).write_text(out);rows=list(csv.DictReader(out.splitlines()))
 src=D/'actuator-source'/robot;env=dict(np=np)
 # Execute only inspected NumPy calibration assignments and pure metadata/functions.
 tree=ast.parse((src/'ServoCalibration.py').read_text());exec(compile(ast.Module(body=[n for n in tree.body if isinstance(n,ast.Assign)],type_ignores=[]),'captured_numeric_calibration','exec'),env)
 exec(compile(defs(src/'Config.py',{'ServoParams'}),'captured_pure_servo_parameters','exec'),env);params=env['ServoParams']()
 exec(compile(defs(src/'HardwareInterface.py',{'angle_to_position','angle_to_servo_position'}),'captured_pure_angle_conversion','exec'),env)
 tree=ast.parse((src/'servo_interface.py').read_text());callback=next(n for c in tree.body if isinstance(c,ast.ClassDef)and c.name=='ServoInterface'for n in c.body if isinstance(n,ast.FunctionDef)and n.name=='cmd_callback');exec(compile(ast.Module(body=[callback],type_ignores=[]),'captured_callback_without_Node_or_hardware_constructor','exec'),env)
 ids=np.array([[1,4,7,10],[2,5,8,11],[3,6,9,12]]);counts=[];matrix=[]
 for row in rows:
  q=[float(row['q'+str(j)])for j in range(12)];captured=[];sink=NS(hardware_interface=NS(set_actuator_postions=lambda a:captured.append(a.copy())));env['cmd_callback'](sink,NS(points=[NS(positions=q)]));angles=captured[0];goals=[None]*12
  for axis in range(3):
   for leg in range(4):goals[ids[axis,leg]-1]=env['angle_to_servo_position'](angles[axis,leg],None,params,axis,leg)
  assert all(0<=n<=1023 for n in goals)
  item=dict(mode=row['mode'],ms=int(row['ms']),goal_positions=goals,servo_angles=angles.tolist(),q=q);counts.append(item)
  matrix.append(dict(mode=row['mode'],ms=row['ms'],**{'servo_'+str(i+1):g for i,g in enumerate(goals)}))
 with(D/(robot+'-servo-goals.csv')).open('w')as f:w=csv.DictWriter(f,fieldnames=list(matrix[0]));w.writeheader();w.writerows(matrix)
 installed=json.loads((D/(robot+'-installed.json')).read_text());par={}
 for text in installed['parameters'].values():
  for node in yaml.safe_load(text).values():par.update(node.get('ros__parameters',{}))
 urdf=ET.fromstring(par['urdf']);joints={n.get('name'):n for n in urdf.findall('joint')};names=[n for leg in ['left_front','right_front','left_hind','right_hind']for n in par['joints_map'][leg][:3]]
 violations=[]
 for i,name in enumerate(names):
  lim=joints[name].find('limit');low,high=float(lim.get('lower')),float(lim.get('upper'));lo=min(float(row['q'+str(i)])for row in rows);hi=max(float(row['q'+str(i)])for row in rows)
  if lo<low or hi>high:violations.append(dict(joint=name,joint_index=i,minimum=lo,maximum=hi,URDF_lower=low,URDF_upper=high,maximum_excursion_below=low-lo))
 minimum_row=min(rows,key=lambda row:float(row['q2']));minimum=next(c for c in counts if c['mode']==minimum_row['mode']and str(c['ms'])==minimum_row['ms']);per=[]
 for i in range(12):
  lo=min(c['goal_positions'][i]for c in counts);hi=max(c['goal_positions'][i]for c in counts);per.append(dict(servo_ID=i+1,calibrated_goal_min=lo,calibrated_goal_max=hi,embedded_trim_needed_to_avoid_raw_clipping_inclusive=[hi-1023,lo]))
 live=json.loads((D/'ROS_NATIVE_RESULTS.json').read_text());live_range={}
 for label,cases in live.items():
  if not label.startswith(robot+'-'):continue
  values=[v['positions'][j]for c in cases if c['case']=='normal'for v in c['joint_targets']for j in [2,5,8,11]];live_range[label]=[min(values),max(values)]
 # q3 bound gives a geometrically different minimum leg reach, not a units fix.
 lengths=[.05,.056];reach=lambda knee:math.sqrt(lengths[0]**2+lengths[1]**2+2*lengths[0]*lengths[1]*math.cos(knee))
 result[robot]=dict(host_calibration_counts_per_radian=float(params.micros_per_rad),neutral_angles_degrees=params.neutral_angle_degrees.tolist(),multipliers=params.servo_multipliers.tolist(),servo_IDs=ids.tolist(),pure_callback_and_conversion_executed=True,driver_initialized=False,goal_packets_sent=False,URDF_exceedances=violations,at_worst_front_left_knee=dict(mode=minimum['mode'],time_ms=minimum['ms'],q_hip=minimum['q'][1],q_knee=minimum['q'][2],lower_segment_angle=minimum['q'][1]+minimum['q'][2],servo_ID=6,calibrated_servo_goal=minimum['goal_positions'][5],foot_xyz=[float(minimum_row['foot0'+a])for a in ['x','y','z']],modeled_hip_to_foot_length_m=reach(minimum['q'][2]),minimum_at_URDF_lower_m=reach(-2.18)),servo_goal_ranges=per,real_isolated_ROS_knee_ranges=live_range,embedded_trims='UNKNOWN: stored in MCU /data/calib.txt; not exported by existing host protocol',actual_servo_EEPROM_minmax='UNKNOWN: registers9..12 are defined in source but no safe existing capture retained',flashed_MCU_identity='UNKNOWN',classification='C for URDF intended relative-joint bound: installed trajectory exceeds it; A applies only to comparison with absolute motor angle and does not erase the URDF violation; physical mechanical limit unverified')
(D/'KNEE_RECONCILIATION.json').write_text(json.dumps(result,indent=2));print(json.dumps({r:dict(worst=v['at_worst_front_left_knee'],goals=v['servo_goal_ranges'],ros=v['real_isolated_ROS_knee_ranges'])for r,v in result.items()},indent=2))
