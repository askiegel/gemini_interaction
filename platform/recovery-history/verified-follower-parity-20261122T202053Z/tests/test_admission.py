import json,copy
from pathlib import Path
import pytest
from harness import Case,lv

@pytest.mark.parametrize('leader',lv.IDS)
def test_owned_admission_and_completion_reject_250ms(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader);record=[]
 try:
  c.prepare_leader()
  def worker(ctx,child,run,lease):
   run.acoustic_result=c.acoustic(run);assert ctx._marvin_cooperative_final_stop()['ok']
   rig=c.rigs[ctx.robot_id];before=len(rig.requests)
   refused=ctx.robot_client.motion(linear_x=.15,linear_y=0.,angular_z=0.,duration=.25,streaming=False,native_collision_authority=True,dispatch_guard=lambda:True)
   assert refused['error']=='leader_homing_bounded_scope_invalid'and refused['transport_attempted']is False
   assert len(rig.requests)==before
   raw=ctx.robot_client.motion(linear_x=.15,linear_y=0.,angular_z=0.,duration=1.,streaming=False,native_collision_authority=True,dispatch_guard=lambda:True)
   stop=ctx._marvin_cooperative_final_stop();assert raw['ok']and stop['ok']
   result=dict(completed_forward_actions=1,last_completed_approach=stop)
   assert lv.guarded_approach_completed(result,run,child)
   bad=copy.deepcopy(result);bad['last_completed_approach']['stop_result']['duration']=.25
   assert not lv.guarded_approach_completed(bad,run,child)
   record.append(dict(raw=raw,stop=stop));return dict(ok=False,state='JOIN_BLOCKED',reason='offline_contract_complete')
  monkeypatch.setattr(lv,'run_homing_child',worker);c.run.join();assert record
  (tmp_path/'admission.json').write_text(json.dumps(record,indent=2))
  # Unmarked commands retain the real pre-START collision veto after the demo.
  rig=c.rigs[c.follower];before=len(rig.starts())
  reply=rig.client.motion(linear_x=0.,linear_y=0.,angular_z=.25,duration=1.,streaming=False,native_collision_authority=True,dispatch_guard=lambda:True)
  assert reply['reason']=='active_lidar_intrusion'and reply['transport_attempted']is False
  assert len(rig.starts())==before
 finally:c.close()

def test_Jackie_primary_parent_completion_remains_available(monkeypatch,tmp_path):
 c=Case(monkeypatch,tmp_path,'mayday')
 try:
  c.prepare_leader();c.install_sensors();assert c.run.join(),c.run.results.get('jackie')
  assert c.run.phase=='BOTH_ARRIVED'
  assert c.run.results['jackie']['sensor_verified']is True
  assert c.run.results['jackie']['arrival_qualification']=='MAYDAY_REFLECTOR_AND_MARVIN_ID0'
 finally:c.close()

@pytest.mark.parametrize('leader',lv.IDS)
def test_native_watchdog_still_zeroes_without_heartbeats(monkeypatch,tmp_path,leader):
 c=Case(monkeypatch,tmp_path,leader)
 try:
  c.prepare_leader();rig=c.rigs[c.follower];state,_=rig.snapshot();rig.clock.sleep(.01)
  now=rig.clock();packet=dict(operation=1,controller_session=rig.manager.session,host_boot_id=rig.robot+'-boot',bridge_epoch=rig.manager.epoch,generation=state['generation']+1,sequence=1,issued_ns=now,start_ns=now,deadline_ns=now+1_000_000_000,linear_x=.15,linear_y=0.,angular_z=0.)
  rig.publish(packet);accepted=rig.acks[(packet['generation'],1,1)];assert accepted['active']
  rig.clock.sleep(.6);expired,_=rig.snapshot()
  assert expired['gait_zero']and not expired['active']and expired['linear_x']==0
  (tmp_path/'watchdog.json').write_text(json.dumps(dict(accepted=accepted,expired=expired),indent=2))
 finally:c.close()
