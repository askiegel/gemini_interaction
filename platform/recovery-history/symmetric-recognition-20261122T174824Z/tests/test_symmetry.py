import json,time,copy
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from harness import Case,mc,lv,D
@pytest.mark.parametrize('leader',['mayday','jackie'])
def test_owned_follower_native_context_and_STOP(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();records=[]
  def worker(ctx,mission,run,lease):
   assert ctx._marvin_cooperative_final_stop()['ok']
   run.acoustic_result=c.acoustic(run)
   speed=.80 if ctx.robot_id=='jackie'else .25;duration=1. if ctx.robot_id=='jackie'else .25
   for x,z,d in[(0.,speed,1.),(.15,0.,duration)]:
    raw=ctx.robot_client.motion(linear_x=x,linear_y=0.,angular_z=z,duration=d,streaming=False,native_collision_authority=True,dispatch_guard=lambda:run.motion_authorized(ctx.robot_id,'join'))
    stop=ctx._marvin_cooperative_final_stop();records.append(dict(raw=raw,stop=stop));assert raw['ok'],raw;assert stop['ok'],stop
   return dict(ok=False,state='JOIN_BLOCKED',reason='fixture_worker_complete')
  monkeypatch.setattr(lv,'run_homing_child',worker)
  c.run.join();assert len(records)==2
  ctx=c.contexts[c.follower];payloads=[r['payload']for r in c.rigs[c.follower].requests if r['path']=='/motion'];assert all(p['motion_context']==('find_marvin_cooperative_follower_supervised'if c.follower=='jackie'else'find_marvin_apriltag_supervised')for p in payloads)
  (tmp_path/'worker.json').write_text(json.dumps(dict(leader=leader,records=records,payloads=payloads),indent=2))
 finally:c.close()
@pytest.mark.parametrize('leader',['mayday','jackie'])
def test_full_existing_follower_loop_and_parent_BOTH_ARRIVED(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();c.install_sensors()
  accepted=c.run.join();result=c.run.results.get(c.follower)
  (tmp_path/'full-result.json').write_text(json.dumps(dict(accepted=accepted,phase=c.run.phase,result=result,requests=c.rigs[c.follower].requests,packets=c.rigs[c.follower].packets),indent=2))
  assert accepted and c.run.phase=='BOTH_ARRIVED',result
  assert result['state']=='LEADER_REACHED'and result['stop_result']['ok']
  assert result['leader_visual']['perception_policy']==lv.JackieLowerHalfYellow.POLICY
  assert any(p['angular_z']!=0 for p in c.rigs[c.follower].starts())
  assert any(p['linear_x']>.0 for p in c.rigs[c.follower].starts())
  assert result['acoustic']['bearing']['sector']=='FRONT'if 'acoustic'in result else c.run.acoustic_result['bearing']['sector']=='FRONT'
 finally:c.close()
@pytest.mark.parametrize('leader',['mayday','jackie'])
@pytest.mark.parametrize('fault',['owner_loss','live_off','supervision_off','native_STOP_failure','emergency_STOP','wrong_camera','stale_camera'])
def test_genuine_refusals_cannot_complete_or_continue(monkeypatch,tmp_path,leader,fault):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();c.install_sensors(fault);accepted=c.run.join();result=c.run.results.get(c.follower);rig=c.rigs[c.follower]
  (tmp_path/'failure.json').write_text(json.dumps(dict(accepted=accepted,phase=c.run.phase,result=result,packets=rig.packets,requests=rig.requests),indent=2))
  assert not accepted and c.run.phase!='BOTH_ARRIVED',result
  if fault in('wrong_camera','stale_camera'):assert not rig.starts()
  if fault in('owner_loss','live_off','supervision_off','emergency_STOP'):assert len(rig.starts())<=1
  if fault=='native_STOP_failure':assert len(rig.starts())==1 and rig.manager.latched
  if fault=='emergency_STOP':
   end=next(i for i,p in enumerate(rig.packets)if p['operation']==4);assert not any(p['operation']in(1,2)for p in rig.packets[end+1:])
 finally:c.close()
@pytest.mark.parametrize('fault',['missing_arrival_lidar','wrong_arrival_tag'])
def test_Jackie_arrival_still_requires_lidar_and_ID0(monkeypatch,tmp_path,fault):
 c=Case(monkeypatch,tmp_path,'mayday')
 try:
  c.prepare_leader();c.install_sensors(fault);accepted=c.run.join();assert not accepted and c.run.phase!='BOTH_ARRIVED';assert any(p['linear_x']>0 for p in c.rigs['jackie'].starts())
  (tmp_path/'arrival-refused.json').write_text(json.dumps(c.run.results,indent=2))
 finally:c.close()
@pytest.mark.parametrize('leader',['mayday','jackie'])
def test_target_loss_and_safe_reacquisition(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();c.install_sensors('visual_loss');accepted=c.run.join();assert accepted and c.run.phase=='BOTH_ARRIVED',c.run.results.get(c.follower)
  packets=c.rigs[c.follower].starts();assert sum(p['angular_z']!=0 for p in packets)>1
  (tmp_path/'reacquired.json').write_text(json.dumps(c.run.results[c.follower],indent=2))
 finally:c.close()
@pytest.mark.parametrize('leader',['mayday','jackie'])
def test_unmarked_motion_retains_collision_veto_after_follower(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();c.install_sensors();assert c.run.join();rig=c.rigs[c.follower];before=len(rig.starts())
  raw=rig.client.motion(linear_x=0.,linear_y=0.,angular_z=.25,duration=1.,streaming=False,native_collision_authority=True,dispatch_guard=lambda:True)
  assert raw['reason']=='active_lidar_intrusion'and raw['transport_attempted']is False and len(rig.starts())==before
  assert rig.requests[-1]['payload'].get('motion_context')is None
 finally:c.close()
@pytest.mark.parametrize('leader',['mayday','jackie'])
def test_unsupervised_and_Live_Motion_OFF_cannot_start_follower(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();c.owner.attestation['supervised']=False;assert not c.fleet.cooperative_authorization_current(c.parent);assert not c.run.join();assert not c.rigs[c.follower].starts()
 finally:c.close()

def test_generic_Mayday_arrival_does_not_require_Jackie_side_profile():
 import importlib.util
 from harness import P
 spec=importlib.util.spec_from_file_location('installed_before_arrival',P/'source/runtime/cooperative_leader_vision.py');before=importlib.util.module_from_spec(spec);spec.loader.exec_module(before)
 profile=lv.homing_profile('mayday','jackie')
 with pytest.raises(KeyError,match='approved_stopping_view'):before.qualified_arrival_view([{}, {}, {}],profile)
 assert lv.qualified_arrival_view([{}, {}, {}],profile)is None
@pytest.mark.parametrize('leader',['mayday','jackie'])
@pytest.mark.parametrize('fault',['live_off','supervision_off','expired_authorization','ownership_lost','invalid_forward_duration'])
def test_last_dispatch_guard_cannot_be_overridden_by_supervised_context(monkeypatch,tmp_path,leader,fault):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();responses=[]
  def worker(ctx,mission,run,lease):
   assert ctx._marvin_cooperative_final_stop()['ok'];run.acoustic_result=c.acoustic(run)
   if fault=='live_off':c.owner.attestation['live_motion']=False
   if fault=='supervision_off':c.owner.attestation['supervised']=False
   if fault=='expired_authorization':c.owner.attestation['seen']-=6
   if fault=='ownership_lost':c.owner.cancelled=True
   duration=(.25 if ctx.robot_id=='jackie'else 1.) if fault=='invalid_forward_duration'else (1. if ctx.robot_id=='jackie'else .25)
   raw=ctx.robot_client.motion(linear_x=.15,linear_y=0.,angular_z=0.,duration=duration,streaming=False,native_collision_authority=True,dispatch_guard=lambda:True);responses.append(raw)
   return dict(ok=False,state='JOIN_BLOCKED',reason='offline_guard_refusal')
  monkeypatch.setattr(lv,'run_homing_child',worker);c.run.join();assert responses and not responses[0]['ok'];assert not c.rigs[c.follower].starts();assert not any(q['path']=='/motion'for q in c.rigs[c.follower].requests)
  (tmp_path/'dispatch-refusal.json').write_text(json.dumps(responses,indent=2))
 finally:c.close()
@pytest.mark.parametrize('leader',['mayday','jackie'])
def test_other_mission_target_does_not_receive_demo_context(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();c.parent.target='unrelated_target';replies=[]
  def worker(ctx,mission,run,lease):
   assert ctx._marvin_cooperative_final_stop()['ok'];run.acoustic_result=c.acoustic(run)
   raw=ctx.robot_client.motion(linear_x=0.,linear_y=0.,angular_z=.25,duration=1.,streaming=False,native_collision_authority=True,dispatch_guard=lambda:True);replies.append(raw);return dict(ok=False,state='JOIN_BLOCKED',reason='offline_other_target')
  monkeypatch.setattr(lv,'run_homing_child',worker);c.run.join();assert replies[0]['reason']=='active_lidar_intrusion'and replies[0]['transport_attempted']is False;assert not c.rigs[c.follower].starts()
  payload=next(q['payload']for q in c.rigs[c.follower].requests if q['path']=='/motion');assert 'motion_context'not in payload
 finally:c.close()
