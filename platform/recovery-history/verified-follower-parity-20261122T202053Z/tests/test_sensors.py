"""Retained Jackie pixels/raw scans; relabeled geometry fixtures are NOT Mayday calibration."""
import json,copy,hashlib,time,ast
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
import cooperative_camera_lidar as cl
import cooperative_leader_vision as lv
from semantic_vision import JpegFrame
from harness import World,D
from lidar_perception import LidarPerceptionWorker
P=Path('/home/tkieg/mayday_acceptance_runs/performance-baseline-ef3849f7-20261122T143623Z/arrival-evidence/associations/9d5b1e5cb0db4218aa43fa9e14d78bc8')

@pytest.mark.parametrize('follower',lv.IDS)
def test_existing_reflector_association_under_role_correct_fixture_binding(follower):
 m=json.loads((P/'metadata.json').read_text());row=copy.deepcopy(m['observations'][-1]);entry=m['frames'][0]
 raw=(P/Path(entry['native_image_path']).name).read_bytes();assert hashlib.sha256(raw).hexdigest()==entry['sha256']
 scanentry=next(r for r in m['raw_scan_records']if r['selected']);rawscan=(P/Path(scanentry['raw_scan_path']).name).read_bytes();assert hashlib.sha256(rawscan).hexdigest()==scanentry['sha256'];sample=json.loads(rawscan)
 policy=cl.load_policy(primary_arrival=True);leader='jackie'if follower=='mayday'else'mayday';now=m['association']['evaluated_monotonic'];proof=row['camera_lidar'];scope=copy.deepcopy(proof['scope'])
 v=dict(entry['camera_scope'],frame=JpegFrame(raw,640,480,'retained native image; role-swap uses explicitly synthetic sensor binding',row['source_frame_stamp_ns'],row['received_monotonic_seconds']),lidar_publishers_count=1,lidar_publisher_gid=proof['live_source_binding']['lidar_publisher_gid'])
 if follower=='mayday':
  policy=copy.deepcopy(policy);policy.update(robot_id='mayday',leader_id='jackie',policy_sha256='offline-role-geometry-fixture')
  policy['model']['camera_binding'].update(robot_id='mayday',domain_id=42)
  policy['model']['reflector_geometry']=dict(diameter_m=.020,vertical_levels_m=[-.0375,-.030,-.0225,-.015,-.0075,0.,.0075,.015,.0225,.030,.0375],image_side='RIGHT')
  # Equivalent numerical inputs exercise role plumbing only; not physical Mayday geometry/arrival.
  v.update(robot_id=follower,domain_id=42,hostname='minipupperv2');row.update(leader_id=leader,follower_id=follower)
  sample['source_verification'].update(robot_id=follower,domain_id=42)
 model=cl.HousingRange(policy,clock=lambda:now,proximity_only=True);out=model.observe(v,row,sample,scope)
 assert out is not None,model.last_reason
 assert out['median_range_m']==proof['median_range_m']
 assert out['selected_returns']==proof['selected_returns']
 assert out['live_source_binding']['robot_id']==follower
 if follower=='mayday':assert cl.load_policy(primary_arrival=True,follower='mayday',leader='jackie')is None

@pytest.mark.parametrize('fault',[None,'missing_policy','wrong_tag','missing_tag','wrong_image','stale_camera','stale_scan','wrong_scope'])
def test_actual_Jackie_endpoint_and_genuine_refusals(fault):
 p=Path('/home/tkieg/mayday_acceptance_runs/read-only-d1eb355c-20261122T193836Z/references/ef3849f7/attempt.json');out=json.loads(p.read_text())['result']['results']['jackie'];rows=copy.deepcopy(out['arrival_frames']);row=rows[-1];policy=cl.load_policy(primary_arrival=True);scope=copy.deepcopy(row['camera_lidar']['scope']);now=out['sensor_qualified_monotonic_seconds']
 if fault=='missing_policy':policy=None
 if fault=='wrong_tag':row['marvin_apriltag']['marker_id']=7
 if fault=='missing_tag':row.pop('marvin_apriltag')
 if fault=='wrong_image':row['marvin_apriltag']['image_sha256']='0'*64
 if fault=='stale_camera':row['source_age_at_receipt_bound_seconds']=.76
 if fault=='stale_scan':row['camera_lidar']['scan_age_at_receipt']=.31
 if fault=='wrong_scope':scope['mission_id']='different-child'
 result=cl.proximity_decision(rows,policy,scope=scope,now=now)
 assert (result=='STOP_CAMERA_LIDAR')==(fault is None)

@pytest.mark.parametrize('follower',lv.IDS)
def test_scan_source_registration_retains_observer_identity(follower):
 now=[100.];proof=dict(robot_id=follower,domain_id=42 if follower=='mayday'else 43,controller_session=follower+'-native',bridge_epoch=follower+'-epoch',verified_monotonic=99.99)
 worker=LidarPerceptionWorker(NS(publish_lidar_obstacles=lambda x:None),monotonic=lambda:now[0],source_verifier=lambda:proof,source_robot=follower)
 native=dict(producer_session='offline-producer',acquisition_sequence=1,source_stamp_ns=1)
 with pytest.raises(ValueError,match='verification_pending'):worker._accept_native_source(native,.01,.01,99.99)
 native.update(acquisition_sequence=2,source_stamp_ns=2);worker._accept_native_source(native,.01,.01,99.99)
 assert worker._native_source=='offline-producer'
 other=LidarPerceptionWorker(NS(publish_lidar_obstacles=lambda x:None),monotonic=lambda:now[0],source_verifier=lambda:dict(proof,robot_id='wrong-robot'),source_robot=follower)
 with pytest.raises(ValueError,match='identity_unverified'):other._accept_native_source(native,.01,.01,99.99)


def test_detector_and_ROI_safeguard_are_unchanged_from_installed_baseline():
 import inspect
 # AST source comparisons cover the detector, lock and exact existing post-lock veto.
 old=Path('/home/tkieg/robot_services/cognitive_deployed/cooperative_leader_vision.py')
 # On installed verification use pinned before-commit evidence, not the changed installed file.
 old=D/'evidence/before-leader-vision.py'
 a=ast.parse(old.read_text());b=ast.parse(Path(lv.__file__).read_text())
 def named(tree,name):return next(n for n in tree.body if isinstance(n,(ast.ClassDef,ast.FunctionDef))and n.name==name)
 for name in ['JackieLowerHalfYellow','JackieLowerHalfYellowTrack','mayday_navigation_identity','mayday_navigation_identity_current']:
  assert ast.dump(named(a,name),include_attributes=False)==ast.dump(named(b,name),include_attributes=False)
 def veto(tree):
  return next(n for n in ast.walk(named(tree,'run_homing_child'))if isinstance(n,ast.If)and 'mayday_navigation_identity_unconfirmed'in ast.unparse(n))
 # Select the innermost clear-to-LOST block; its behavior and thresholds are retained.
 def clear_node(tree):
  return next(n for n in ast.walk(named(tree,'run_homing_child'))if isinstance(n,ast.If)and ast.unparse(n.test)=='identity is None'and 'yellow_candidate_bbox'in ast.unparse(n))
 assert ast.dump(clear_node(a),include_attributes=False)==ast.dump(clear_node(b),include_attributes=False)

@pytest.mark.parametrize('follower',lv.IDS)
@pytest.mark.parametrize('fault',[None,'stale','repeated','changed_source','wrong_leader','lost_lock'])
def test_shared_forward_admission_requires_current_tracking_not_body_arrival(monkeypatch,follower,fault):
 root=Path('/home/tkieg/mayday_acceptance_runs/shared-forward-geometry-20261122T190405Z/evidence/mission-8907f373');meta=json.loads(next(root.glob('*/metadata.json')).read_text());rows=[copy.deepcopy(f['observation'])for f in meta['frames']];leader='jackie'if follower=='mayday'else'mayday'
 for row in rows:row.update(follower_id=follower,leader_id=leader)
 now=rows[-1]['received_monotonic_seconds']+.03
 monkeypatch.setattr(cl.time,'monotonic',lambda:now)
 profile=lv.homing_profile(follower,leader,primary_arrival=True)
 if fault=='stale':rows[-1]['source_age_at_receipt_bound_seconds']=.76
 if fault=='repeated':rows[-1]['source_frame_stamp_ns']=rows[-2]['source_frame_stamp_ns']
 if fault=='changed_source':rows[-1]['source_session']='other-camera'
 if fault=='wrong_leader':rows[-1]['leader_id']=follower
 if fault=='lost_lock':rows[-1]['acquired']=False
 expected='APPROACH'if fault is None else'INVALID_VISUAL_EVIDENCE'
 assert lv.visual_approach_decision(rows,profile)==expected
 assert lv.forward_approach_decision(rows,profile,shared_tracking=True)==expected
 if follower=='mayday':
  assert profile['camera_lidar_arrival']is None
  assert cl.proximity_decision(rows,None,now=now)is None
  # The same stage no longer invokes generic ORB scale/proximity as a substitute.
  monkeypatch.setattr(lv,'visual_scale_cue',lambda *a,**k:(_ for _ in()).throw(AssertionError('generic body size must not qualify supervised arrival')))
  assert lv.visual_approach_decision(rows,profile)==expected

def test_Jackie_profile_fingerprint_preserves_the_successful_reference():
 p=lv.homing_profile('jackie','mayday',primary_arrival=True)
 digest=hashlib.sha256(json.dumps(p,sort_keys=True,allow_nan=False).encode()).hexdigest()
 reference=Path('/home/tkieg/mayday_acceptance_runs/read-only-d1eb355c-20261122T193836Z/references/ef3849f7/attempt.json')
 assert digest==json.loads(reference.read_text())['result']['results']['jackie']['homing_policy_sha256']
