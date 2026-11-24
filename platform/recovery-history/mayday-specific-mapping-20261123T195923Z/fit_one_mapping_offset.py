"""One-parameter Mayday optical-yaw offset fit to reviewed cylinder edges.
Uses only named fitting observations, not verifier acceptance as an objective.
No new camera model, tolerance, association code or production policy write.
"""
from pathlib import Path
import json,copy,hashlib,math,numpy as np,cv2 as cv
from scipy.optimize import least_squares
O=Path(__file__).resolve().parent;source=Path('/home/tkieg/robot_services/cognitive_deployed/config/cooperative_camera_lidar_mayday.json');raw=source.read_bytes();policy=json.loads(raw);m=policy['model'];K=np.array(m['camera_matrix']);D=np.array(m['distortion_coefficients']);T=np.array(m['T_camera_optical_from_lidar']);trace=json.loads(Path('/home/tkieg/mayday_acceptance_runs/mayday-demo-boundary-evaluation-20261123T195013Z/TWELVE_OBSERVATION_EDGE_TRACE.json').read_text())['deployed_43afa8d'];samples=[]
for pair in [1,3,5]:
 r=trace[pair-1];q=r['near_runs'][0];ix=q['raw_indices'];sn=json.loads(Path('/home/tkieg/mayday_acceptance_runs/mayday-final-arrival-20261123T150304Z/evidence/stationary-pairs/snapshots.json').read_text())[pair-1];scan=sn['lidar']['response']['telemetry']['scan'];median=float(np.median([scan['ranges'][i]for i in ix]));angle=float(np.median([scan['angle_min']+i*scan['angle_increment']for i in ix]));cx=(median+.010)*math.cos(angle);cy=(median+.010)*math.sin(angle)
 for level in q['levels']:
  if level['level_index']not in[8,9,10]or' observed_edges'in level:continue
  if 'observed_edges'not in level:continue
  samples.append(dict(pair=pair,level_index=level['level_index'],source_image=r['native_image'],native_y=level['y'],observed_edges=level['observed_edges'],points=np.array([[cx+.010*math.cos(a),cy+.010*math.sin(a),level['z_relative_scan_m']]for a in np.linspace(0,2*math.pi,32)])))
def correction(angle):
 c,s=math.cos(angle),math.sin(angle);B=np.eye(4);B[:3,:3]=[[c,0,s],[0,1,0],[-s,0,c]];return B@T
def edges(v,t):
 q=(t[:3,:3]@v['points'].T).T+t[:3,3];uv=cv.projectPoints(q,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2);return np.array([uv[:,0].min(),uv[:,0].max()])
def res(x):return np.concatenate([edges(v,correction(float(x[0])))-v['observed_edges']for v in samples])
f=least_squares(res,[0.],max_nfev=200,xtol=1e-12,gtol=1e-12,ftol=1e-12);fixed=correction(float(f.x[0]));model=copy.deepcopy(m);model['T_camera_optical_from_lidar']=fixed.tolist();out={'status':'NARROW_MAPPING_CANDIDATE_ONLY; NOT_DEPLOYED','source_policy_sha256':hashlib.sha256(raw).hexdigest(),'correction':'left-multiply original camera-optical-from-lidar transform by a proper rotation about optical Y; rotate translation consistently','angle_radians':float(f.x[0]),'angle_degrees':float(np.degrees(f.x[0])),'fit_pairs':[1,3,5],'heldout_pairs':[2,4,7,8,9,10,11],'unavailable_scan_pairs':[6,12],'heldout_views_are_same_stationary_arrangement':True,'different_pose_independence_not_claimed':True,'independent_negative_batch':'mayday-arrival-position-20261123T145049Z:Jackiebodyvisible,cylinderoutsideframe','samples':[{k:v for k,v in x.items()if k!='points'}for x in samples],'edge_residual_rms_before_px':float(np.sqrt(np.mean(res([0.])**2))),'edge_residual_rms_after_px':float(np.sqrt(np.mean(f.fun**2))),'unchanged_intrinsics_and_geometry':True,'model':model,'production_changed':False};(O/'FROZEN_YAW_MAPPING_CANDIDATE.json').write_text(json.dumps(out,indent=2));print(json.dumps({k:v for k,v in out.items()if k not in ['samples','model']},indent=2))
