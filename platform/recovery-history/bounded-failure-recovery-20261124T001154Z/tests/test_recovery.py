import copy,json,time,threading
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from harness import Case,D,rm,cf,lv
from sensors import install
from robot_bridge.http_response import stopped_heartbeat_failure

FAILURE=json.loads(Path('/home/tkieg/mayday_acceptance_runs/read-only-6c230af5-20261123T235004Z/last_movement.json').read_text())['native_failure_evidence']['response']

def inject(case, fault=None, search=False):
    rig=case.rigs[case.follower];original=rig.publish;packet_builder=rig.manager._packet;hit=[]
    def prepare(operation, command=None):
        if (not hit and len(rig.starts())>=(1 if search else 2) and operation==2 and command and command['axes'][2]!=0 and
                200_000_000<command['end']-rig.clock()<450_000_000):
            rig.clock.now=command['end']-1_000_000
        return packet_builder(operation, command)
    rig.manager._packet=prepare
    def publish(packet):
        if (not hit and packet['operation']==2 and packet['angular_z']!=0 and
                0<packet['deadline_ns']-rig.clock()<2_000_000):
            hit.append(copy.deepcopy(packet));rig.clock.now=packet['deadline_ns']+1_000_000
            if fault=='STOP':rig.fail_stop=True
        result=original(packet)
        if hit and packet['operation']==3 and fault=='authorization':case.owner.attestation['live_motion']=False
        return result
    rig.publish=publish
    if fault in ('unavailable','operator_STOP','ownership'):
        original_request=rig.request
        def request(method,path,payload=None,**kwargs):
            if path=='/safety/recover':
                if fault=='operator_STOP':case.run.invalidate('explicit_stop','CANCELLED')
                if fault=='unavailable':return dict(ok=False,reason='recovery_stationary_unverified')
            result=original_request(method,path,payload,**kwargs)
            if path=='/safety/recover' and fault=='ownership':case.remote.renewal_current=lambda:False
            return result
        rig.client._request=request
    return hit

def test_retained_failure_has_STOP_but_no_completion_credit():
    assert FAILURE['ok'] is False and FAILURE['transport_result']['state']=='uncertain'
    cert=stopped_heartbeat_failure(FAILURE)
    assert cert['generation']==226 and cert['sequence']==19 and cert['last_operation']==3
    assert FAILURE['transport_result']['completed_progress_credit'] is False

@pytest.mark.parametrize('mutation', ['STOP_missing','STOP_rejected','STOP_active','STOP_nonzero','wrong_session',
    'wrong_generation','wrong_operation','unknown_reason','no_native_attempt','claimed_credit'])
def test_recovery_classification_is_STOP_only_and_narrow(mutation):
    raw=copy.deepcopy(FAILURE);r=raw['transport_result'];c=r['stop_certificate']
    if mutation=='STOP_missing':del r['stop_certificate']
    if mutation=='STOP_rejected':c['last_request_accepted']=False
    if mutation=='STOP_active':c['active']=True
    if mutation=='STOP_nonzero':c['angular_z']=.4
    if mutation=='wrong_session':c['controller_session']='foreign-controller'
    if mutation=='wrong_generation':c['generation']+=1
    if mutation=='wrong_operation':c['last_operation']=4
    if mutation=='unknown_reason':r['reason']='controller_restarted'
    if mutation=='no_native_attempt':r['transport_attempted']=False
    if mutation=='claimed_credit':r['completed_progress_credit']=True
    assert stopped_heartbeat_failure(raw) is None

@pytest.mark.parametrize('leader',lv.IDS)
def test_real_follower_resumes_only_after_STOP_and_fresh_reacquisition(monkeypatch,tmp_path,leader):
    c=Case(monkeypatch,tmp_path,leader)
    try:
        c.prepare_leader();reads=install(c,monkeypatch);hit=inject(c)
        c.run.join();out=c.run.results[c.follower]
        (tmp_path/'result.json').write_text(json.dumps(out,indent=2))
        assert hit, out
        recovery=[r for r in c.run.recovery_history if r['reason']=='bounded_action_native_failure']
        assert recovery and recovery[0]['resumed'],out
        actions=out['approach_timing']['actions'];failed=[x for x in actions if not x['completed']]
        assert len(failed)==1 and failed[0]['movement_budget_consumed'] is True,actions
        index=actions.index(failed[0]);assert actions[index+1:]
        assert all(x['camera_reads']>=3 for x in actions[index+1:] if x['kind']!='camera_search_turn')
        assert sum(p['linear_x']>0 for p in c.rigs[c.follower].starts())>=3
        assert c.rigs[c.follower].recovery_permit['runtime_idle'] is False
        assert c.rigs[c.follower].recovery_permit['motion_authority_created'] is False
        assert c.run.reason!='follower_visual_turn_or_stop_failed'
        assert not c.rigs[c.follower].manager.recovery_status()['active']
        assert c.run.results[c.follower].get('sensor_verified') is not True # No endpoint in this fixture.
    finally:c.close()

@pytest.mark.parametrize('leader',lv.IDS)
def test_uncertain_search_consumes_allowance_without_coverage_credit(monkeypatch,tmp_path,leader):
    c=Case(monkeypatch,tmp_path,leader)
    try:
        c.prepare_leader();install(c,monkeypatch);hit=inject(c,search=True)
        c.run.join();out=c.run.results[c.follower]
        assert hit and any(r.get('resumed') for r in c.run.recovery_history)
        actions=out['approach_timing']['actions']
        assert actions[0]['kind']=='camera_search_turn' and not actions[0]['completed']
        assert actions[0]['movement_budget_consumed']
        progress=out['visual_search']
        assert progress['completed_turns']==1 and progress['remaining_turns']==23
        assert sum(x['kind']=='camera_search_turn' for x in actions)==2
        assert out['actions_executed']==len(actions)
        assert sum(p['linear_x']>0 for p in c.rigs[c.follower].starts())>=3
    finally:c.close()

@pytest.mark.parametrize('leader',lv.IDS)
@pytest.mark.parametrize('fault',['STOP','authorization','unavailable','operator_STOP','ownership'])
def test_genuine_failure_does_not_continue(monkeypatch,tmp_path,leader,fault):
    c=Case(monkeypatch,tmp_path,leader)
    try:
        c.prepare_leader();install(c,monkeypatch);hit=inject(c,fault)
        assert not c.run.join()
        assert hit
        assert not any(r.get('resumed') for r in c.run.recovery_history)
        assert len(c.rigs[c.follower].starts())==2 # Initial search and failed alignment; no retry/forward.
        assert not c.rigs[c.follower].manager.recovery_status()['active']
    finally:c.close()

@pytest.mark.parametrize('leader',lv.IDS)
@pytest.mark.parametrize('camera_fault',['stale','nonadvancing'])
def test_recovery_requires_new_fresh_camera_before_movement(monkeypatch,tmp_path,leader,camera_fault):
    c=Case(monkeypatch,tmp_path,leader)
    try:
        c.prepare_leader();install(c,monkeypatch);hit=inject(c)
        Reader=lv.LeaderCamera;read=Reader.read
        def camera(self,**kwargs):
            row=read(self,**kwargs)
            if hasattr(c.rigs[c.follower],'recovery_permit'):
                if camera_fault=='stale':row['source_age_at_receipt_bound_seconds']=1.
                else:row['source_frame_stamp_ns']=1
            return row
        monkeypatch.setattr(Reader,'read',camera)
        recover=c.run.recover
        def bounded(*args,**kwargs):
            kwargs['deadline']=min(kwargs.get('deadline',time.monotonic()+.2),time.monotonic()+.2)
            return recover(*args,**kwargs)
        c.run.recover=bounded
        assert not c.run.join()
        assert hit and len(c.rigs[c.follower].starts())==2
        assert not any(r.get('resumed') for r in c.run.recovery_history)
    finally:c.close()
