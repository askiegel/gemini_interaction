"""Coordinated supervised profile, with fake camera/native scans/transports."""
import copy
import math
import socket
import time
from types import SimpleNamespace

import pytest

from runtime import CognitiveRuntime
from local_motion_safety_envelope import (
    evaluate_local_motion_safety, LOCAL_LIDAR_PROTECTED_RADIUS_M,
    MAYDAY_OPERATIONAL_FOOTPRINT_RADIUS_M)
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS
from test_find_marvin_closed_loop import make_runtime, motions, run, delayed_runtime
from test_marvin_continuous_lidar_recovery import prepare


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*a, **k):
        raise AssertionError('No network, services or real robot in offline validation')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def sample(bundle, rays, *, seq=1, depth=.55, age=0.):
    rt, behavior = bundle[:2]
    scan = behavior.lidar()
    scan.update(acquisition_sequence=seq, received_monotonic_seconds=time.monotonic()-age,
        age_at_receipt_seconds=0., effective_age_seconds=age,
        bridge_scan_identity=dict(producer_session='native', acquisition_sequence=seq,
            source_stamp_ns=seq*100_000_000))
    # Keep valid octant coverage, replace the target surface only. Each ray is
    # a geometrically distinct return inside the verified synthetic bbox.
    scan['local_motion_geometry']['points'] = [p for p in scan['local_motion_geometry']['points']
        if math.hypot(p['x_m'],p['y_m']) > 1.]
    for y in rays:
        scan['local_motion_geometry']['points'].append(dict(x_m=depth,y_m=y,
            robot_bearing_deg=math.degrees(math.atan2(y,depth)),distance_m=math.hypot(depth,y)))
    return scan


def observed(bundle):
    return bundle[0]._prefer_visible_marvin_forward(bundle[0].observe_find_marvin_v2())


def test_shared_profile_and_full_bounded_forward_accounting(tmp_path,monkeypatch):
    assert FIND_MARVIN_FORWARD_SPEED_MPS==.15 and FIND_MARVIN_FORWARD_MAX_SECONDS==1.
    assert LOCAL_LIDAR_PROTECTED_RADIUS_M==.30 and MAYDAY_OPERATIONAL_FOOTPRINT_RADIUS_M==.22
    b=delayed_runtime(tmp_path,monkeypatch,[(0,.8),(0,.8),(0,.5)])
    result=run(b[0]);assert result['state']=='ARRIVED',result['reason']
    assert motions(b[3])==[('forward',.15,1.)]*2
    assert result['completed_forward_actions']==result['actions_executed']==2
    assert b[1].semantic_calls==len(b[1].created_trackers)==1
    assert b[3][-1]=='stop'


@pytest.mark.parametrize('depth', [.61,.65,.70,.74])
def test_proximity_shortens_instead_of_forcing_one_second(tmp_path,monkeypatch,depth):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)])
    o=observed(b);s=sample(b,[-.02,-.01,0,.01,.02],depth=depth)
    clearance=b[0]._marvin_v2_motion_clearance(o['opencv_tracker'],s)
    assert clearance['ok'] and not clearance['direct_path_blocked']
    duration=clearance['forward_duration']
    assert 0<duration<1 and duration<=(depth-.60)/.15+1e-6
    assert clearance['route']['route_lookahead_m']==pytest.approx(.15*duration)
    safe=evaluate_local_motion_safety(s,expected_session=b[0].lidar_worker.session,linear_x=.15,duration=duration)
    assert safe['permitted']


def test_obstacle_shortens_clear_sweep_but_inner_footprint_still_blocks(tmp_path,monkeypatch):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]);o=observed(b)
    s=sample(b,[],depth=2.);s['local_motion_geometry']['points'].append(dict(x_m=.39,y_m=.10))
    c=b[0]._marvin_v2_motion_clearance(o['opencv_tracker'],s)
    assert c['ok'] and 0<c['forward_duration']<1 and not c['direct_path_blocked']
    s['local_motion_geometry']['points'].append(dict(x_m=.21,y_m=0.))
    c=b[0]._marvin_v2_motion_clearance(o['opencv_tracker'],s)
    assert not c['ok'] and c['reason']=='operational_footprint_violated' and c['forward_duration']==0.


def test_two_fresh_sparse_scans_collectively_confirm_goal_without_duplicates(tmp_path,monkeypatch):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]);o=observed(b)
    a=sample(b,[-.02,-.01,0],seq=10);z=sample(b,[0,.01,.02],seq=11)
    assert not b[0]._marvin_proximity_evidence(o,a,b[0].lidar_worker.session)['ok']
    pooled=b[0]._marvin_proximity_evidence(o,z,b[0].lidar_worker.session,supporting_lidar=[a])
    assert pooled['ok'],pooled['reason']
    assert pooled['recent_surface_evidence']['unique_returns']==5
    assert pooled['recent_surface_evidence']['scan_count']==2
    assert not motions(b[3])


@pytest.mark.parametrize('fault',['duplicate_scan','duplicate_points','expired','native_session',
    'native_regressed','far','mixed_depth','identity','tracker','camera','unrelated'])
def test_sparse_window_never_fabricates_target_or_freshness(tmp_path,monkeypatch,fault):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]);o=observed(b)
    a=sample(b,[-.02,-.01,0],seq=10);z=sample(b,[0,.01,.02],seq=11)
    if fault=='duplicate_scan':z['bridge_scan_identity']=copy.deepcopy(a['bridge_scan_identity']);z['local_motion_geometry']=copy.deepcopy(a['local_motion_geometry'])
    if fault=='duplicate_points':z['local_motion_geometry']=copy.deepcopy(a['local_motion_geometry'])
    if fault=='expired':a['received_monotonic_seconds']-=.301
    if fault=='native_session':a['bridge_scan_identity']['producer_session']='other'
    if fault=='native_regressed':z['bridge_scan_identity']['source_stamp_ns']=1
    if fault=='far':z=sample(b,[0,.01,.02],seq=11,depth=.65)
    if fault=='mixed_depth':a=sample(b,[-.02,-.01,0],seq=10,depth=.42)
    if fault=='identity':o['identity_confirmed']=False
    if fault=='tracker':o['opencv_tracker']['matched']=False
    if fault=='camera':o['received_monotonic_seconds']-=1.01
    if fault=='unrelated':z['local_motion_geometry']['points'].append(dict(x_m=.1,y_m=.1))
    e=b[0]._marvin_proximity_evidence(o,z,b[0].lidar_worker.session,supporting_lidar=[a])
    assert not e['ok'] and not motions(b[3])


@pytest.mark.parametrize('seconds',[.10,.25,.50,1.])
def test_requested_shorter_bound_execution_and_prediction_match(tmp_path,monkeypatch,seconds):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]);o=observed(b)
    result=b[0].execute_single_marvin_approach(linear_speed=.15,duration=seconds,
        source_frame_stamp_ns=o['source_frame_stamp_ns'])
    assert result['ok'],result['reason']
    assert motions(b[3])==[('forward',.15,seconds)]
    assert result['target_standoff']['forward_duration']==seconds
    assert result['full_step_completed']


def test_stopped_sparse_collection_reuses_existing_wait_then_completes(tmp_path,monkeypatch):
    from marvin_blocked_wait import blocked_wait_diagnostics
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]*8,calibrated_arrival=False)
    prepare(b,monkeypatch)
    rt,behavior,robot,events,clock=b
    initial=observed(b);floor=initial['source_frame_stamp_ns']
    seq=[20]
    def lidar(**kwargs):
        seq[0]+=1
        return sample(b,[-.02,-.01,0] if seq[0]%2 else [0,.01,.02],seq=seq[0])
    rt.world_model.get_lidar_obstacles=lidar
    first=lidar();association=rt._marvin_v2_motion_clearance(initial['opencv_tracker'],first)
    diag=blocked_wait_diagnostics();history=[]
    result=rt._wait_for_marvin_blocked_route(expected_session=rt.lidar_worker.session,
        lidar=first,association=association,execution_guard=lambda:True,
        diagnostics=diag,history=history,camera_source_floor=floor,open_space_confirmed=True)
    assert result.get('safe_approach_evidence'),result['reason']
    assert result['safe_approach_evidence']['recent_surface_evidence']['unique_returns']==5
    assert not motions(events) and 'stop' in events

@pytest.mark.parametrize('fault',[None,'expired','stop','owner','unrelated'])
def test_full_mission_sparse_goal_is_revalidated_after_terminal_stop(tmp_path,monkeypatch,fault):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]*15,calibrated_arrival=False)
    prepare(b,monkeypatch)
    rt,behavior,robot,events,clock=b
    seq=[20];state={'final':False}
    def lidar(**kwargs):
        seq[0]+=1
        s=sample(b,[-.02,-.01,0] if seq[0]%2 else [0,.01,.02],seq=seq[0])
        if state['final'] and fault=='expired':s['received_monotonic_seconds']-=.301
        if fault=='unrelated':s['local_motion_geometry']['points'].append(dict(x_m=.1,y_m=.1))
        return s
    rt.world_model.get_lidar_obstacles=lidar
    stop=robot.stop
    def stopped():
        value=stop()
        if state['final'] and fault=='stop':value.update(ok=False,delivery_uncertain=True)
        if state['final'] and fault=='owner':
            status=robot.status
            def changed():
                v=status();v['guarded_controller']['bridge_epoch']='changed';return v
            robot.status=changed
        return value
    # Detect terminal STOP using the existing successful proximity decision.
    evidence=rt._marvin_proximity_evidence
    def measured(*a,**kw):
        result=evidence(*a,**kw)
        if result.get('ok'):state['candidate']=True
        return result
    rt._marvin_proximity_evidence=measured
    def final_stop():
        if state.get('candidate'):state['final']=True
        return stopped()
    robot.stop=final_stop
    rt.submit_intent(dict(intent='FIND_OBJECT',target='Marvin',marvin_open_space_confirmed=True))
    result=rt.run_once()
    assert (result['state']=='SAFE_APPROACH_COMPLETE') is (fault is None),result['reason']
    assert not motions(events) and result['actions_executed']==0
    if fault is None:
        assert result['safe_approach_evidence']['final_evaluation']['recent_surface_evidence']['unique_returns']==5
    assert events[-1]=='stop'


def test_exact_inner_probe_expiry_preserves_original_refusal_and_uses_existing_recovery(tmp_path,monkeypatch):
    import runtime as module
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]*12)
    prepare(b,monkeypatch)
    rt,behavior,robot,events,clock=b
    o=observed(b);s=sample(b,[],seq=3359,depth=2.)
    s.update(age_at_receipt_seconds=.21747620901442133,
        effective_age_seconds=.21747620901442133,received_monotonic_seconds=time.monotonic())
    s['bridge_scan_identity']=dict(producer_session='2bb5fb46-20cd-4018-8e23-5988bef4ce0b',
        acquisition_sequence=619216,source_stamp_ns=1792358773335191064)
    evaluate=module.evaluate_local_motion_safety
    def expiring(snapshot,**kwargs):
        if kwargs.get('decision_evidence') is not None:
            clock[0]+=round((.30001361601171084-.21747620901442133)*1e9)
        return evaluate(snapshot,**kwargs)
    monkeypatch.setattr(module,'evaluate_local_motion_safety',expiring)
    certificate={}
    result=rt._marvin_v2_motion_clearance(o['opencv_tracker'],s,refusal_evidence=certificate)
    assert not result['ok'] and result['reason']=='find_marvin_lidar_not_current'
    assert certificate['gate']=='marvin_clearance.inner_forward_probe'
    assert certificate['effective_age_seconds']==pytest.approx(.30001361601171084,abs=1e-8)
    rejected=result['expired_planning_snapshot']
    assert rejected['bridge_scan_identity']==s['bridge_scan_identity']
    assert rejected['received_monotonic_seconds']==s['received_monotonic_seconds']
    assert rejected['effective_age_seconds']==certificate['effective_age_seconds']
    assert not motions(events)

@pytest.mark.parametrize('fault',[None,'cached','expired','stop','cancel'])
def test_inner_probe_gap_full_mission_existing_recovery_and_completed_credit(tmp_path,monkeypatch,fault):
    import runtime as module
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]*40)
    flags=prepare(b,monkeypatch)
    rt,behavior,robot,events,clock=b
    state={'injected':False,'waited':False}
    specs=behavior.specs
    behavior.specs=((0,.5) if state['waited'] and len(motions(events))>12 else s for s in specs)
    evaluate=module.evaluate_local_motion_safety
    def expiring(snapshot,**kwargs):
        if len(motions(events))==12 and kwargs.get('decision_evidence') is not None and not state['injected']:
            state['injected']=True
            snapshot.update(age_at_receipt_seconds=.21747620901442133,
                received_monotonic_seconds=time.monotonic(),effective_age_seconds=.21747620901442133)
            clock[0]+=round((.30001361601171084-.21747620901442133)*1e9)
        return evaluate(snapshot,**kwargs)
    monkeypatch.setattr(module,'evaluate_local_motion_safety',expiring)
    recover=rt._recover_marvin_stationary_lidar
    def recovery(**kwargs):
        assert kwargs['entry_point']=='late_pre_dispatch_clearance'
        assert len(motions(events))==12
        rejected=copy.deepcopy(kwargs['snapshot'])
        read=rt.world_model.get_lidar_obstacles
        def lidar(**kw):
            value=read(**kw)
            if fault=='cached':value=copy.deepcopy(rejected)
            if fault=='expired':value.update(valid=False,available=False,reason='stale',effective_age_seconds=.301)
            return value
        rt.world_model.get_lidar_obstacles=lidar
        if fault=='stop':robot.stop=lambda:dict(ok=False,delivery_uncertain=True)
        if fault=='cancel':rt._control_generation+=1
        result=recover(**kwargs);state['waited']=True;state['recovery']=result
        return result
    rt._recover_marvin_stationary_lidar=recovery
    execute=rt._execute_normal_marvin_find_mission
    def mission(*a,**kw):
        state['result']=execute(*a,**kw);return state['result']
    rt._execute_normal_marvin_find_mission=mission
    result=run(rt) or state['result']
    assert state['injected'] and state['waited']
    assert (result['state']=='ARRIVED') is (fault is None),result['reason']
    assert result['actions_executed']==len(motions(events))==(13 if fault is None else 12)
    row=result['progress_diagnostics']['clearance_refusals'][0]
    assert row['gate']=='marvin_clearance.inner_forward_probe' and row['bounded_recovery_entered']
    assert row['completed_movement_count']==12 and not row['movement_transport_attempted']
    assert row['effective_age_seconds']==pytest.approx(.30001361601171084,abs=1e-8)
    assert state['recovery']['ok'] is (fault is None)


def test_existing_bypass_phase_predicts_and_requests_the_same_forward_bound():
    from test_marvin_authoritative_phases import plan,OPEN_LEFT
    _,decision=plan(OPEN_LEFT)
    assert decision['phase']=='PASS_OBSTACLE' and decision['action_type']=='BYPASS_FORWARD'
    assert decision['options']['BYPASS_FORWARD']['requested_duration']==FIND_MARVIN_FORWARD_MAX_SECONDS
    assert decision['local_bypass']['protected_radius_m']==LOCAL_LIDAR_PROTECTED_RADIUS_M
    assert decision['local_bypass']['bypass_forward_permitted']
