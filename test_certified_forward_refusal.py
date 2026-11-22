"""Certified client-boundary refusal replay. Fake clients only; no ROS/network."""
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS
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
from test_find_marvin_closed_loop import make_runtime, motions, run
from test_guarded_turn_execution import FakeWorldModel, snapshot

RETAINED = json.loads((Path(__file__).parent / 'test_fixtures/marvin_28498b9f_pre_http_forward_refusal.json').read_text())
RAW = RETAINED['forward_result']
AGE = RAW['pre_dispatch_refusal']['lidar_evidence']['effective_age_seconds']


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):
        raise AssertionError('Offline test attempted robot/network/service access')
    monkeypatch.setattr(socket, 'socket', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def retained_wrapper(monkeypatch, response=None):
    now = RAW['pre_dispatch_refusal']['refusal_monotonic_seconds']
    monkeypatch.setattr('behavior_manager.time.monotonic', lambda: now)
    fresh = snapshot()
    session = RAW['pre_dispatch_refusal']['expected_producer_session']
    fresh.update(producer_session=session, received_monotonic_seconds=now, age_at_receipt_seconds=0., effective_age_seconds=0.)
    robot = SimpleNamespace(move_forward=lambda **kw: copy.deepcopy(RAW if response is None else response))
    behavior = BehaviorManager(robot_client=robot, world_model=FakeWorldModel(fresh))
    return behavior.execute_single_marvin_approach_step(expected_lidar_session=session,
        linear_speed=FIND_MARVIN_FORWARD_SPEED_MPS, duration=.5, dispatch_guard=lambda: True)


def test_retained_exact_forward_refusal_is_normalized_without_losing_certificate(monkeypatch):
    result = retained_wrapper(monkeypatch)
    assert result['reason'] == 'stale'
    assert result['forward_result'] == RAW
    assert result['pre_dispatch_refusal'] == RAW['pre_dispatch_refusal']
    assert result['transport_attempted'] is False and result['delivery_uncertain'] is False
    assert result['delivery_resolved'] is True and result['motion_executed'] is False


def replay(tmp_path, monkeypatch, *, prefix=0, fault=None):
    # Retained 54-command prefix length; synthetic geometry/camera oracle only.
    specs = [(0, .8)] * (prefix + 7) + [(0, .5)]
    b = make_runtime(tmp_path, monkeypatch, specs)
    rt, behavior, robot, events, clock = b
    state = dict(injected=False, waiting=False, refusals=[], recoveries=[], reads=[])
    status = robot.status
    robot.status = lambda: dict(status(), motion=dict(status()['motion'], linear_y=0.))
    original_stop = robot.stop
    def stop():
        result = original_stop()
        if state['injected'] and fault == 'stop':return {'ok':False}
        if state['injected'] and fault == 'stop_uncertain':
            return {'ok':True,'stop_result':{'ok':False,'controller_gait_zero':False}}
        return dict(result, stop_result=dict(ok=True, controller_gait_zero=True))
    robot.stop = stop
    rt.forward_interlock = SimpleNamespace(status=lambda: dict(active_forward=False, pending_forward=False))
    read = rt.world_model.get_lidar_obstacles
    def scan(**kwargs):
        sample = read(**kwargs)
        seq = sample['acquisition_sequence']
        sample['bridge_scan_identity'] = dict(producer_session='synthetic-native',
            acquisition_sequence=seq, source_stamp_ns=1_000_000_000+seq*100_000_000)
        state['latest_scan'] = copy.deepcopy(sample)
        if state['waiting']:
            assert len(motions(events)) == prefix
            state['reads'].append(copy.deepcopy(sample))
            if fault in {'cached', 'cached_then_fresh'} and (fault == 'cached' or len(state['reads'])<=3):
                sample['bridge_scan_identity'] = copy.deepcopy(state['jit_native'])
            if fault == 'worker_cached':sample['acquisition_sequence'] = state['primitive_jit_sequence']
            if fault == 'expired':sample.update(available=False, valid=False, reason='stale', effective_age_seconds=.301)
            if fault == 'native_session':sample['bridge_scan_identity']['producer_session'] = 'changed'
            if fault == 'native_regression':sample['bridge_scan_identity']['acquisition_sequence'] = 0
            if fault == 'partial_native':sample['bridge_scan_identity']['source_stamp_ns'] = state['certificate']['bridge_scan_identity']['source_stamp_ns']
            if fault == 'geometry':sample['local_motion_geometry']['valid'] = False
            if fault == 'operator_stop' and len(state['reads']) == 1:
                rt.submit_intent({'intent':'STOP','speech':'Stopping.'})
        return sample
    rt.world_model.get_lidar_obstacles = scan
    move = robot.move_forward
    def forward(**kwargs):
        if not state['injected'] and len(motions(events)) == prefix:
            state['injected'] = True
            state['last_jit'] = rt._marvin_last_action_lidar_evidence
            rejected = copy.deepcopy(state['latest_scan'])
            state['jit_native'] = copy.deepcopy(rejected['bridge_scan_identity'])
            state['primitive_jit_sequence'] = rejected['acquisition_sequence']
            rejected['acquisition_sequence'] = state['last_jit'][1] - 1
            rejected['bridge_scan_identity']['acquisition_sequence'] -= 1
            rejected['bridge_scan_identity']['source_stamp_ns'] -= 100_000_000
            rejected.update(available=False,valid=False,reason='stale',effective_age_seconds=AGE,
                received_monotonic_seconds=time.monotonic()-.25,age_at_receipt_seconds=.1)
            client = RobotBridgeClient(base_url='http://offline.invalid')
            client._request = lambda *a, **k: pytest.fail('Certified refusal must precede all HTTP')
            lock = ForwardMotionInterlock(lambda **kw: rejected, expected_session=rt.lidar_worker.session,
                stop_callback=lambda: {'ok': True},bridge_guarded_bounded=True,
                monotonic=lambda: time.monotonic())
            client.configure_forward_interlock(lock)
            lock.refresh()
            response = client.move_forward(**kwargs)
            state['raw'] = copy.deepcopy(response)
            state['certificate'] = copy.deepcopy(response['pre_dispatch_refusal'])
            if fault == 'uncertain':response['delivery_uncertain'] = True
            if fault == 'http':response.update(http_status=409,http_response_received=True,response_origin='server_error')
            if fault == 'uncertified':response.pop('pre_dispatch_refusal')
            return response
        state.setdefault('fresh_dispatches',[]).append(dict(stamp=behavior.stamps[-1],identity_source=behavior.identity_sources[-1],jid=rt._marvin_last_action_lidar_evidence))
        return move(**kwargs)
    robot.move_forward = forward
    execute = rt._execute_single_marvin_approach
    def action(**kwargs):
        if state.get('recovery_succeeded'):
            if fault == 'final_jit':behavior.unsafe_forward = True
            if fault == 'dispatch_owner':rt._marvin_motion_owner_is_current = lambda:False
            if fault == 'dispatch_cancel':rt._control_generation += 1
        value = execute(**kwargs)
        if not value['motion_executed'] and state['injected']:
            state['refusals'].append(copy.deepcopy(value))
            if value.get('reason') == 'stale':
                state['refusal_observation'] = copy.deepcopy(rt._marvin_alignment_observation)
        return value
    rt._execute_single_marvin_approach = action
    recover = rt._recover_marvin_stationary_lidar
    def recovery(**kwargs):
        state['waiting'] = True
        if fault == 'owner':rt._marvin_motion_owner_is_current = lambda:False
        if fault == 'cancel':rt._control_generation += 1
        if fault == 'recovery_stop':robot.stop = lambda:{'ok':False}
        if fault == 'obstacle':behavior.unsafe_forward = True
        if fault == 'pending':rt.forward_interlock.status = lambda:dict(active_forward=False,pending_forward=True)
        if fault == 'active_interlock':rt.forward_interlock.status = lambda:dict(active_forward=True,pending_forward=False)
        if fault == 'bridge':robot.ready = False
        if fault == 'worker_stopped':rt.lidar_worker.running = False
        try:
            value = recover(**kwargs);state['recoveries'].append(copy.deepcopy(value))
            state['recovery_succeeded'] = value['ok']
            return value
        finally:state['waiting'] = False
    rt._recover_marvin_stationary_lidar = recovery
    def reverify(**kwargs):
        value = behavior.observe_find_marvin_v2()
        preview = value['preview_result']
        if fault == 'identity':preview['identity_confirmed'] = False
        if fault == 'tracker':preview['opencv_tracker']['matched'] = False
        if fault == 'quality':preview['opencv_tracker']['quality'] = .79
        if fault == 'camera_stale':
            preview['received_monotonic_seconds'] -= 2.
            preview['opencv_tracker']['received_monotonic_seconds'] -= 2.
        if fault == 'duplicate_camera':
            old = state['refusals'][0]['source_frame_stamp_ns']
            preview['source_frame_stamp_ns'] = preview['identity_source_frame_stamp_ns'] = old
            preview['opencv_tracker']['source_frame_stamp_ns'] = old
        if fault == 'post_owner':rt._marvin_motion_owner_is_current = lambda:False
        if fault == 'post_cancel':rt._control_generation += 1
        return value
    behavior.reacquire_find_marvin_v2 = reverify
    execute_mission = rt._execute_normal_marvin_find_mission
    def mission(*args,**kwargs):
        state['mission_result'] = execute_mission(*args,**kwargs)
        return state['mission_result']
    rt._execute_normal_marvin_find_mission = mission
    return b,state


def test_54_completed_forwards_survive_refusal_and_resume_same_mission(tmp_path,monkeypatch,record_property):
    b,state = replay(tmp_path,monkeypatch,prefix=RETAINED['completed_forward_actions'])
    result = run(b[0])
    assert result['state']=='ARRIVED',result['reason']
    recovery, = result['stationary_lidar_recovery_history']
    assert recovery['entry_point']=='pre_http_forward_currentness'
    assert recovery['new_sequence']>max(state['last_jit'][1], state['primitive_jit_sequence'])
    assert recovery['new_native_identity']['acquisition_sequence']>state['jit_native']['acquisition_sequence']
    assert recovery['new_camera_source_stamp_ns']>state['refusals'][0]['source_frame_stamp_ns']
    assert result['history'][54]['motion_executed'] is False
    assert all(h['motion_executed'] for h in result['history'][:54])
    assert result['actions_executed']==len(motions(b[3]))>54
    assert result['completed_forward_actions']==result['actions_executed']
    assert not result['interrupted_forward_attempts'] and not result['search_turns']
    resumed = state['fresh_dispatches'][54]
    assert resumed['stamp']>=recovery['new_camera_source_stamp_ns']>state['refusals'][0]['source_frame_stamp_ns']
    assert resumed['identity_source']=='gemini_marvin_candidate_selection'
    assert resumed['jid'][1]>recovery['selected_sequence_floor']
    assert len(b[0].mission_manager.get_history())==1
    record_property('replay',json.dumps(dict(completed=result['completed_forward_actions'],refused=1,original_prefix=54,recovery=recovery)))


@pytest.mark.parametrize('fault',['cached_then_fresh',None])
def test_replacement_requires_advancing_native_scan_and_new_identity(tmp_path,monkeypatch,fault):
    b,state = replay(tmp_path,monkeypatch,fault=fault)
    result = run(b[0])
    assert result['state']=='ARRIVED',result['reason']
    recovery, = result['stationary_lidar_recovery_history']
    assert recovery['acquisition_sequence'] < recovery['selected_sequence_floor']
    assert recovery['new_sequence'] > recovery['selected_sequence_floor']
    for key in ['acquisition_sequence','source_stamp_ns']:
        assert recovery['new_native_identity'][key]>recovery['previous_native_identity'][key]
    assert recovery['refused_native_identity']==state['certificate']['bridge_scan_identity']
    assert recovery['previous_native_identity']==state['jit_native']
    assert recovery['wait_elapsed_seconds']<=b[0].MARVIN_NEW_LIDAR_TIMEOUT_SECONDS
    assert recovery['new_camera_source_stamp_ns']>state['refusals'][0]['source_frame_stamp_ns']
    row = result['progress_diagnostics']['clearance_refusals'][0]
    assert row['lidar_evidence']==state['certificate']['lidar_evidence']
    assert row['bridge_scan_identity']==state['certificate']['bridge_scan_identity']
    assert row['completed_movement_count']==0 and row['bounded_recovery_entered'] is True
    if fault=='cached_then_fresh':assert recovery['wait_poll_count']>=4
    assert result['history'][0]['result']['approach_result']['forward_result']==state['raw']
    assert all(event[0]=='forward' for event in motions(b[3]))


@pytest.mark.parametrize('fault',['cached','worker_cached','expired','geometry','native_session',
    'native_regression','partial_native','owner','cancel','operator_stop','recovery_stop','pending',
    'active_interlock','bridge','worker_stopped','obstacle','identity','tracker','quality','camera_stale',
    'duplicate_camera','post_owner','post_cancel','final_jit','dispatch_owner','dispatch_cancel'])
def test_failed_recovery_or_reauthorization_never_replays_motion(tmp_path,monkeypatch,fault):
    b,state = replay(tmp_path,monkeypatch,prefix=2,fault=fault)
    result = run(b[0])
    if result is None or result.get('behavior')=='STOP':result = state['mission_result']
    assert result['state']!='ARRIVED' and not result.get('safe_approach_complete')
    assert result['actions_executed']==result['completed_forward_actions']==2
    assert motions(b[3])==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,.5)]*2
    assert state['refusals'] and result['history'][2]['motion_executed'] is False
    assert not result['interrupted_forward_attempts']
    assert len(result['stationary_lidar_recovery_history'])>=1
    if fault in {'cached','worker_cached','expired','geometry'}:
        recovery, = state['recoveries']
        assert not recovery['ok'] and recovery['final_recovery_result']=='find_marvin_new_lidar_evidence_timeout'
        assert recovery['wait_elapsed_seconds']<=b[0].MARVIN_NEW_LIDAR_TIMEOUT_SECONDS+1e-8
        assert result['mission_outcome']=='safe_incomplete'
    if fault in {'obstacle','final_jit'}:
        assert result['reason']!='stale'
    if fault=='operator_stop':assert b[0].last_result['state']=='STOPPED'


def test_expired_recovery_preserves_all_54_retained_completion_credits(tmp_path,monkeypatch):
    b,state = replay(tmp_path,monkeypatch,prefix=54,fault='cached')
    result = run(b[0])
    assert result['state']=='BLOCKED' and result['mission_outcome']=='safe_incomplete'
    assert result['reason']=='find_marvin_new_lidar_evidence_timeout'
    assert result['actions_executed']==result['completed_forward_actions']==54
    assert len(motions(b[3]))==54 and len(result['history'])==55
    assert not result['history'][-1]['motion_executed']
    assert not result['interrupted_forward_attempts']
    assert len(b[0].mission_manager.get_history())==1


@pytest.mark.parametrize('fault',['uncertain','http','uncertified','stop','stop_uncertain'])
def test_noncertified_delivery_or_stop_uncertainty_cannot_enter_recovery(tmp_path,monkeypatch,fault):
    b,state = replay(tmp_path,monkeypatch,prefix=2,fault=fault)
    result = run(b[0])
    assert result['state']!='ARRIVED' and not result.get('safe_approach_complete')
    assert result['completed_forward_actions']==2
    assert motions(b[3])==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,.5)]*2
    assert result['stationary_lidar_recovery_history']==[] and state['recoveries']==[]
    if fault=='uncertain':assert result['reason']=='find_marvin_action_delivery_uncertain'


@pytest.mark.parametrize('fault',[None,'certificate','origin','attempted','uncertain','forwarded','http',
    'version','gate','reason','fresh_age','nan_age','missing_native','bad_native','bad_session',
    'wrong_worker','future_refusal','old_refusal','receipt_future','nan_receipt','source_stamp',
    'consumption','actions','completed','interrupted','outer_uncertain','outer_attempted','unsafe',
    'stop','stop_body','stop_uncertain','native_acceptance','state','missing_jit_native',
    'jit_native_session','jit_native_partial','jit_native_order','jit_worker_session','jit_worker_sequence'])
def test_classifier_requires_original_negative_provenance_and_resolved_stop(tmp_path,monkeypatch,fault):
    b,state = replay(tmp_path,monkeypatch)
    result = run(b[0]);rt=b[0]
    value = copy.deepcopy(state['refusals'][0]);approach=value['approach_result'];forward=approach['forward_result']
    cert=forward['pre_dispatch_refusal'];sample=cert['lidar_evidence']
    rt._marvin_alignment_observation=copy.deepcopy(state['refusal_observation'])
    stamp=value['source_frame_stamp_ns'];session=rt.lidar_worker.session
    if fault=='certificate':forward.pop('pre_dispatch_refusal')
    if fault=='origin':forward['response_origin']='server_error'
    if fault=='attempted':forward['transport_attempted']=True
    if fault=='uncertain':forward['delivery_uncertain']=True
    if fault=='forwarded':forward['forwarded']=True
    if fault=='http':forward['http_status']=409
    if fault=='version':cert['version']=True
    if fault=='gate':cert['gate']='different'
    if fault=='reason':forward['error']='obstacle'
    if fault=='fresh_age':sample['effective_age_seconds']=.299
    if fault=='nan_age':sample['effective_age_seconds']=float('nan')
    if fault=='missing_native':cert.pop('bridge_scan_identity')
    if fault=='bad_native':cert['bridge_scan_identity']['acquisition_sequence']=True
    if fault=='bad_session':sample['producer_session']='changed'
    if fault=='wrong_worker':rt.lidar_worker.session='changed'
    if fault=='future_refusal':cert['refusal_monotonic_seconds']=time.monotonic()+1
    if fault=='old_refusal':cert['refusal_monotonic_seconds']=rt._marvin_alignment_observation['received_monotonic_seconds']-.001
    if fault=='receipt_future':sample['received_monotonic_seconds']=time.monotonic()+1
    if fault=='nan_receipt':sample['received_monotonic_seconds']=float('nan')
    if fault=='source_stamp':value['source_frame_stamp_ns']=True
    if fault=='consumption':rt._marvin_alignment_consumed_source_frame_stamps.remove(stamp)
    if fault=='actions':value['actions_executed']=True
    if fault=='completed':value['full_step_completed']=True
    if fault=='interrupted':value['interrupted']=True
    if fault=='outer_uncertain':value['delivery_uncertain']=True
    if fault=='outer_attempted':value['transport_attempted']=True
    if fault=='unsafe':approach['forward_safety']['permitted']=False
    if fault=='stop':value['stop_result']['ok']=False
    if fault=='stop_body':value['stop_result'].pop('stop_result')
    if fault=='stop_uncertain':value['stop_result']['stop_result']['delivery_uncertain']=True
    if fault=='native_acceptance':forward['controller_acceptance']={'last_request_accepted':True}
    if fault=='state':forward['state']='completed'
    jit=approach['action_lidar_evidence']
    if fault=='missing_jit_native':jit.pop('bridge_scan_identity')
    if fault=='jit_native_session':jit['bridge_scan_identity']['producer_session']='changed'
    if fault=='jit_native_partial':jit['bridge_scan_identity']['source_stamp_ns']=cert['bridge_scan_identity']['source_stamp_ns']
    if fault=='jit_native_order':jit['bridge_scan_identity']['source_stamp_ns']=cert['bridge_scan_identity']['source_stamp_ns']-1
    if fault=='jit_worker_session':jit['producer_session']='changed'
    if fault=='jit_worker_sequence':jit['acquisition_sequence']=True
    # For certificate mutations, keep the wrapper's copy identical: reject the
    # bad provenance itself, not merely a copy mismatch.
    if 'pre_dispatch_refusal' in forward:approach['pre_dispatch_refusal']=copy.deepcopy(forward['pre_dispatch_refusal'])
    normalized=rt._marvin_certified_forward_stale_lidar(value,stamp=stamp,expected_session=session)
    assert (normalized is not None)==(fault is None)
    if normalized is not None:
        assert normalized['pre_dispatch_refusal']==state['certificate']
        assert normalized['acquisition_sequence']==state['certificate']['lidar_evidence']['acquisition_sequence']


def test_exact_retained_runtime_certificate_stays_immutable(tmp_path,monkeypatch):
    b,state=replay(tmp_path,monkeypatch);run(b[0]);rt=b[0]
    value=copy.deepcopy(state['refusals'][0]);approach=value['approach_result']
    approach['forward_result']=copy.deepcopy(RAW);approach['pre_dispatch_refusal']=copy.deepcopy(RAW['pre_dispatch_refusal'])
    cert=RAW['pre_dispatch_refusal'];session=cert['expected_producer_session']
    value['producer_session']=rt.lidar_worker.session=session
    # Historical positive-JIT native identity was not retained. This explicit
    # synthetic floor models the extra metadata captured by the new wrapper;
    # the original negative certificate above remains byte-for-byte intact.
    approach['action_lidar_evidence'].update(producer_session=session,
        acquisition_sequence=RETAINED['route_planning_sequence'],
        bridge_scan_identity=copy.deepcopy(cert['bridge_scan_identity']))
    stamp=value['source_frame_stamp_ns'];rt._marvin_alignment_observation=dict(source_frame_stamp_ns=stamp,
        received_monotonic_seconds=cert['refusal_monotonic_seconds']-.01)
    monkeypatch.setattr('runtime.time.monotonic',lambda:cert['refusal_monotonic_seconds'])
    original=copy.deepcopy(value)
    frozen=rt._marvin_certified_forward_stale_lidar(value,stamp=stamp,expected_session=session)
    assert frozen is not None and frozen['acquisition_sequence']==71042
    assert frozen['pre_dispatch_refusal']==RAW['pre_dispatch_refusal'] and value==original
    frozen['bridge_scan_identity']['acquisition_sequence']=999
    assert RAW['pre_dispatch_refusal']==original['approach_result']['pre_dispatch_refusal']
