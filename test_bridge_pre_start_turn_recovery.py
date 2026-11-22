"""Retained HTTP409 replay. Fake clients/observations; never ROS or a robot."""
import copy
import json
import socket
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from behavior_manager import BehaviorManager
from robot_bridge.client import RobotBridgeClient
from robot_bridge.forward_interlock import ForwardMotionInterlock
from robot_bridge.http_response import certified_pre_start_stale_refusal
from test_find_marvin_closed_loop import make_runtime, motions, run
from test_turn_pre_dispatch_refusal import turn_case
from test_guarded_turn_execution import snapshot

FIXTURE=json.loads((Path(__file__).parent/'test_fixtures/marvin_38310acc_bridge_pre_start_stale.json').read_text())
RAW=FIXTURE['refusal']


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*a,**k):raise AssertionError('No network/services/robot access')
    monkeypatch.setattr(socket,'socket',deny)
    monkeypatch.setattr('subprocess.Popen',deny)
    monkeypatch.setattr('behavior_manager._GuardedTurnMonitor.start',lambda self:None)


def test_exact_retained_http_refusal_stays_known_after_wrapper_stop(monkeypatch):
    execute,_,_,_,_=turn_case(monkeypatch,stale=False,motion_reply=copy.deepcopy(RAW))
    result=execute()
    assert result['transport_result']==RAW
    assert result['reason']=='active_lidar_stale'
    assert result['delivery_uncertain'] is False and result['transport_attempted'] is False
    assert result['http_request_attempted'] is True
    assert result['bridge_pre_start_refusal']['lidar_safety']==RAW['lidar_safety']
    assert result['stop_fallback_result']['stop_result']['controller_gait_zero']


def episode(tmp_path,monkeypatch,fault=None):
    prefix=[(row['error_px'],.8)for row in FIXTURE['completed_prefix']]
    b=make_runtime(tmp_path,monkeypatch,prefix+[(214.5,.8),(0,.8),(0,.5)])
    rt,behavior,robot,events,clock=b
    state=dict(injected=False,waiting=False,reads=0,http=[],recoveries=[])
    stop=robot.stop
    def zero():
        result=stop()
        if state['injected']and fault=='stop':return dict(ok=False)
        if state['injected']and fault=='stop_uncertain':
            return dict(ok=True,delivery_uncertain=True,
                stop_result=dict(ok=True,controller_gait_zero=True))
        return dict(result,stop_result=dict(ok=True,controller_gait_zero=True))
    robot.stop=zero
    status=robot.status
    robot.status=lambda:dict(status(),motion=dict(status()['motion'],linear_y=0.))
    rt.forward_interlock=SimpleNamespace(status=lambda:dict(active_forward=False,pending_forward=False))
    read=rt.world_model.get_lidar_obstacles
    def scan(**kw):
        sample=read(**kw);sequence=sample['acquisition_sequence']
        sample['sectors']=snapshot()['sectors']
        native=RAW['lidar_safety']
        sample['bridge_scan_identity']=dict(producer_session=native['producer_session'],
            acquisition_sequence=native['acquisition_sequence']+sequence,
            source_stamp_ns=native['source_stamp_ns']+sequence*100_000_000)
        state['latest']=copy.deepcopy(sample)
        if state['waiting']:
            assert len(motions(events))==17
            state['reads']+=1
            if fault=='cached':sample['bridge_scan_identity']=copy.deepcopy(state['jit_native'])
            if fault=='expired':sample.update(available=False,valid=False,reason='stale',effective_age_seconds=.301)
            if fault=='worker_cached':sample['acquisition_sequence']=state['jit_sequence']
        return sample
    rt.world_model.get_lidar_obstacles=scan
    original_turn=behavior._execute_target_directed_turn
    def turn(direction,speed,duration,**kw):
        if state['injected']or len(motions(events))!=17:return original_turn(direction,speed,duration,**kw)
        state['injected']=True
        client=RobotBridgeClient(base_url='http://offline.invalid')
        lock=ForwardMotionInterlock(lambda **kw:state['latest'],expected_session=rt.lidar_worker.session,
            stop_callback=zero,bridge_guarded_bounded=True,monotonic=lambda:time.monotonic())
        client.configure_forward_interlock(lock);lock.refresh()
        def request(method,path,payload=None):
            if path=='/stop':return zero()
            assert path=='/motion';state['http'].append(payload)
            state['jit_native']=copy.deepcopy(state['latest']['bridge_scan_identity'])
            state['jit_sequence']=state['latest']['acquisition_sequence']
            response=copy.deepcopy(RAW)
            if fault=='uncertain':response.update(state='uncertain',delivery_uncertain=True)
            if fault=='obstacle':response['reason']=response['lidar_safety']['reason']='active_lidar_intrusion'
            return response
        client._request=request
        previous=behavior.robot;behavior.robot=client
        try:
            value=BehaviorManager.execute_guarded_turn(behavior,direction,speed,duration,
                expected_lidar_session=kw['expected_lidar_session'],safety_mode=kw['safety_mode'],
                target_directed=True,dispatch_guard=kw['dispatch_guard'])
            if fault=='missing_jit_native':value['action_lidar_evidence'].pop('bridge_scan_identity')
            if fault=='jit_native_session':value['action_lidar_evidence']['bridge_scan_identity']['producer_session']='different'
            state['turn']=copy.deepcopy(value)
            return value
        finally:behavior.robot=previous
    behavior._execute_target_directed_turn=turn
    recover=rt._recover_marvin_stationary_lidar
    def recovery(**kw):
        state['waiting']=True
        if fault=='owner':rt._marvin_motion_owner_is_current=lambda:False
        if fault=='cancel':rt._control_generation+=1
        if fault=='recovery_stop':robot.stop=lambda:dict(ok=False)
        try:
            value=recover(**kw);state['recoveries'].append(copy.deepcopy(value));return value
        finally:state['waiting']=False
    rt._recover_marvin_stationary_lidar=recovery
    def camera(**kw):
        value=behavior.observe_find_marvin_v2()
        if fault=='tracker':value['preview_result']['opencv_tracker']['matched']=False
        if fault=='identity':value['preview_result']['identity_confirmed']=False
        if fault=='fresh_obstacle':behavior.unsafe_forward=True
        return value
    behavior.reacquire_find_marvin_v2=camera
    execute_mission=rt._execute_normal_marvin_find_mission
    def mission(*args,**kwargs):
        state['mission_result']=execute_mission(*args,**kwargs)
        return state['mission_result']
    rt._execute_normal_marvin_find_mission=mission
    return b,state


def test_retained_seventeen_credits_survive_and_same_mission_resumes(tmp_path,monkeypatch):
    b,state=episode(tmp_path,monkeypatch);result=run(b[0])
    assert result['state']=='ARRIVED',result['reason']  # Synthetic arrival only.
    assert result['history'][17]['motion_executed'] is False
    assert len(state['http'])==1 and state['http'][0]['angular_z']==-.25
    assert result['completed_forward_actions']==13 and result['actions_executed']==18
    assert len([m for m in motions(b[3])if m[0]=='turn'])==5
    recovery,=result['stationary_lidar_recovery_history']
    assert recovery['entry_point']=='bridge_pre_start_currentness'
    assert recovery['new_sequence']>state['jit_sequence']
    assert recovery['new_native_identity']['acquisition_sequence']>state['jit_native']['acquisition_sequence']
    assert recovery['new_camera_source_stamp_ns']>result['history'][17]['source_frame_stamp_ns']
    assert recovery['bridge_pre_start_refusal']['lidar_safety']==RAW['lidar_safety']
    assert len(b[0].mission_manager.get_history())==1


@pytest.mark.parametrize('fault',['cached','expired','worker_cached','owner','cancel','recovery_stop','tracker','identity','fresh_obstacle'])
def test_failed_recovery_or_reauthorization_retains_credits_and_stops(tmp_path,monkeypatch,fault):
    b,state=episode(tmp_path,monkeypatch,fault);result=run(b[0])
    if fault=='cancel':
        assert result is None  # Existing old-generation publication fence.
        result=state['mission_result']
        assert result['state']=='STOPPED'
    assert result['state']!='ARRIVED'
    assert result['mission_outcome']==('safe_failure' if fault=='recovery_stop' else 'safe_incomplete')
    assert result['actions_executed']==17 and result['completed_forward_actions']==12
    assert len(motions(b[3]))==17 and len(state['http'])==1
    assert state['recoveries']
    if fault in ['cached','expired','worker_cached']:
        assert result['reason']=='find_marvin_new_lidar_evidence_timeout'
        assert state['recoveries'][0]['wait_elapsed_seconds']<=.60000001


@pytest.mark.parametrize('fault',['uncertain','obstacle','stop','stop_uncertain','missing_jit_native','jit_native_session'])
def test_uncertainty_obstacle_and_stop_failure_do_not_recover(tmp_path,monkeypatch,fault):
    b,state=episode(tmp_path,monkeypatch,fault);result=run(b[0])
    assert result['state']!='ARRIVED'
    if fault=='stop':assert result['mission_outcome']=='safe_failure'
    assert result['actions_executed']==17 and len(motions(b[3]))==17
    assert state['recoveries']==[]


@pytest.mark.parametrize('change',[
    {'http_status':503}, {'http_response_received':False}, {'evidence_valid':False},
    {'transport_attempted':True}, {'delivery_uncertain':True}, {'generation':118},
    {'reason':'active_lidar_intrusion'}, {'state':'interrupted'}, {'retry_permitted':True},
    {'angular_z':float('nan')}, {'duration':0},
])
def test_incomplete_or_uncertain_certificate_never_recovers(change):
    value=copy.deepcopy(RAW);value.update(change)
    assert certified_pre_start_stale_refusal(value) is None


@pytest.mark.parametrize('change',[
    {'source_fault':'native_identity_invalid'}, {'effective_age_seconds':.30},
    {'producer_session':None}, {'acquisition_sequence':0}, {'source_stamp_ns':None},
    {'protected_radius_m':.44}, {'permitted':True},
])
def test_invalid_original_scan_evidence_never_recovers(change):
    value=copy.deepcopy(RAW);value['lidar_safety'].update(change)
    assert certified_pre_start_stale_refusal(value) is None


@pytest.mark.parametrize('change',[{'angular_z':.25},{'duration':.4}])
def test_other_command_certificate_never_resolves_this_turn(monkeypatch,change):
    value=copy.deepcopy(RAW);value.update(change)
    execute,_,_,_,_=turn_case(monkeypatch,stale=False,motion_reply=value)
    result=execute()
    assert result['delivery_uncertain'] is True
    assert 'bridge_pre_start_refusal' not in result
