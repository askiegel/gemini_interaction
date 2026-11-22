"""One existing bounded stopped decision, retained geometry and fake transport.

Only the initial five-return and final four-return scans are historical. Future
scan identities/observations are explicit synthetic continuations, not evidence
that the real mission later arrived. Original fixture stamps stay immutable.
"""
import ast
import copy
import gzip
import itertools
import json
import os
import socket
import time
from pathlib import Path

import pytest
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS
import runtime as runtime_module
from test_find_marvin_closed_loop import make_runtime, motions
from test_marvin_continuous_lidar_recovery import prepare

RETAINED = json.loads(gzip.decompress((Path(__file__).parent /
    'test_fixtures/marvin_3a7a7c88_proximity.json.gz').read_bytes()))


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*a, **k): raise AssertionError('No robot/network/services')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def episode(tmp_path, monkeypatch, *, continuation='five', full=False, baseline=False):
    prefix = RETAINED['completed_prefix'] if full else []
    specs = [(h['horizontal_error'], .8) for h in prefix]
    bundle = make_runtime(tmp_path, monkeypatch, specs, calibrated_arrival=False)
    r, b, robot, events, clock = bundle
    b.specs = itertools.chain(b.specs, itertools.repeat((0, .8)))
    prepare(bundle, monkeypatch)
    state = dict(prefix=len(prefix),close_frames=0,stopped=False,waiting=False,reads=0,
        waits=[],clear_resume=False,camera_since_stop=False,moved_after_wait=False)
    read, camera, stop = r.world_model.get_lidar_obstacles, b.observe_find_marvin_v2, robot.stop
    proof = RETAINED['proof']
    def observe():
        value = camera()
        if len(motions(events)) >= len(prefix):
            state['close_frames'] += 1
            state['camera_since_stop'] = True
            preview=value['preview_result'];tracked=copy.deepcopy(proof['observation']['opencv_tracker'])
            tracked.update(source_frame_stamp_ns=preview['source_frame_stamp_ns'],
                received_monotonic_seconds=preview['received_monotonic_seconds'])
            preview.update(opencv_tracker=tracked,bbox=tracked['bbox'])
            if b._marvin_v2_tracker_episode is not None:
                b._marvin_v2_tracker_episode['tracker_bbox']=copy.deepcopy(tracked['bbox'])
            if state['waiting'] and continuation == 'mismatch':
                tracked['bbox']=dict(x1=100.,y1=20.,x2=250.,y2=300.)
                preview['bbox']=tracked['bbox']
                if b._marvin_v2_tracker_episode is not None:
                    b._marvin_v2_tracker_episode['tracker_bbox']=copy.deepcopy(tracked['bbox'])
            if state['waiting'] and (continuation == 'identity' or
                    continuation == 'identity_then_fresh' and state['close_frames'] == 2):
                preview.update(identity_confirmed=False,target_found=False)
                tracked['matched']=False
            if state['waiting'] and (continuation == 'camera_stale' or
                    continuation == 'camera_then_fresh' and state['close_frames'] == 2):
                preview['received_monotonic_seconds'] -= 1.01
                tracked['received_monotonic_seconds'] -= 1.01
            if state['clear_resume'] and continuation not in {'four_then_forward','uncertain'}:
                # Stop before any extra physical action, after proving wakeup
                # re-enters normal fresh semantic/JIT handling in the same mission.
                r.submit_intent(dict(intent='STOP',speech='offline observation complete'))
        return value
    def lidar(**kw):
        value=read(**kw);state['reads']+=1
        if not state['close_frames']:
            value['bridge_scan_identity']=dict(producer_session=proof['bridge_scan_identity']['producer_session'],
                acquisition_sequence=520000+state['reads'],source_stamp_ns=1792349000000000000+state['reads']*1000000)
            return value
        original=proof['final_lidar'] if state['stopped'] else proof['completion_lidar']
        if (state['waiting'] and (continuation in {'five','oscillating','identity_then_fresh','camera_then_fresh','lidar_then_fresh','obstacle_with_target'}
                    or continuation == 'four_then_forward' and state['moved_after_wait'])
                and state['close_frames']>1 and (continuation != 'oscillating' or state['camera_since_stop'])):
            original=proof['completion_lidar']
        value=copy.deepcopy(original)
        value.update(producer_session=r.lidar_worker.session,
            received_monotonic_seconds=time.monotonic()-original['effective_age_seconds']+original['age_at_receipt_seconds'])
        if state['waiting']:
            # Explicit synthetic advancing acquisitions of the chosen geometry.
            value['acquisition_sequence']=5000+state['reads']
            value['bridge_scan_identity']=dict(producer_session=proof['bridge_scan_identity']['producer_session'],
                acquisition_sequence=540000+state['reads'],source_stamp_ns=1792349300000000000+state['reads']*1000000)
            state.setdefault('first_wait_read',time.monotonic())
            if continuation == 'stale' or continuation == 'lidar_then_fresh' and time.monotonic()-state['first_wait_read'] < .2:
                value['effective_age_seconds']=.301
            if continuation == 'frozen':value['bridge_scan_identity']=copy.deepcopy(proof['final_lidar']['bridge_scan_identity'])
            if continuation in {'obstacle','obstacle_with_target'}:value['local_motion_geometry']['points'].append(dict(x_m=0.,y_m=.28))
            if continuation in {'four_then_forward','uncertain'} and not state['moved_after_wait']:
                # Current profile stops at the 0.60m goal rather than inching
                # forward for a fifth ray. A clear-path continuation fixture
                # must therefore place the current surface beyond that goal.
                for point in value['local_motion_geometry']['points']:
                    if point['x_m']**2+point['y_m']**2<1.:
                        point['x_m']*=1.4;point['y_m']*=1.4
            if continuation == 'far':
                for point in value['local_motion_geometry']['points']:
                    if point['x_m']**2 + point['y_m']**2 < 1.:
                        point['x_m'] *= 2.; point['y_m'] *= 2.
        return value
    def stopped():
        value=stop()
        if state['close_frames']:
            state['stopped']=True
            state['camera_since_stop']=False
            if continuation == 'stop':value.update(ok=False,delivery_uncertain=True)
        return value
    r.world_model.get_lidar_obstacles,b.observe_find_marvin_v2,robot.stop=lidar,observe,stopped
    robot.on_motion=lambda: state.update(moved_after_wait=state['waiting'])
    if continuation == 'uncertain':
        forward=robot.move_forward
        def uncertain_forward(**kwargs):
            if state['waiting']:
                assert kwargs.get('dispatch_guard') is None or kwargs['dispatch_guard']()
                state['uncertain_attempts']=state.get('uncertain_attempts',0)+1
                return dict(ok=False,delivery_uncertain=True,transport_attempted=True)
            return forward(**kwargs)
        robot.move_forward=uncertain_forward
    status=robot.status
    def current_status():
        value=status()
        if state['stopped'] and continuation == 'owner':value['guarded_controller']['bridge_epoch']='changed'
        return value
    robot.status=current_status
    wait=r._wait_for_marvin_blocked_route
    def wait_existing(**kwargs):
        state['waiting']=True
        result=wait(**kwargs);state['waits'].append(copy.deepcopy(result))
        state['clear_resume']=result['ok'] is True
        return result
    r._wait_for_marvin_blocked_route=wait_existing
    if continuation == 'budget':
        diagnostics=runtime_module.blocked_wait_diagnostics
        def exhausted():
            value=diagnostics(); value['blocked_wait_recheck_count']=12; return value
        monkeypatch.setattr(runtime_module,'blocked_wait_diagnostics',exhausted)
    if baseline:
        baseline_path=os.environ.get('MAYDAY_BLOCKED_ORDER_BASELINE_RUNTIME')
        if not baseline_path:
            pytest.skip('Unchanged baseline source required for historical replay')
        source=Path(baseline_path).read_text()
        tree=ast.parse(source);ns=dict(vars(runtime_module))
        for name in ['_execute_normal_marvin_find_mission_locked','_wait_for_marvin_blocked_route']:
            node=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name==name)
            exec(compile(ast.fix_missing_locations(ast.Module(body=[node],type_ignores=[])),
                '<unchanged-7d1f1e7>', 'exec'),ns)
            setattr(r,name,ns[name].__get__(r))
    execute=r._execute_normal_marvin_find_mission
    def retained_result(*a,**kw):
        state['result']=execute(*a,**kw);return state['result']
    r._execute_normal_marvin_find_mission=retained_result
    def run():
        r.submit_intent(dict(intent='FIND_OBJECT',target='Marvin',marvin_open_space_confirmed=True))
        returned=r.run_once();return state.get('result',returned)
    return bundle,state,run


def test_original_thirteen_action_failure_is_exactly_reproduced(tmp_path,monkeypatch):
    bundle,state,run=episode(tmp_path,monkeypatch,full=True,baseline=True)
    result=run()
    assert result['reason']=='find_marvin_proximity_surface_unverified'
    assert result['actions_executed']==13 and result['completed_forward_actions']==10
    assert len(motions(bundle[3]))==13 and result['blocked_wait_recheck_count']==0
    proof=result['safe_approach_evidence']
    assert proof['range_evidence']['arrival_surface_point_count']==5
    assert proof['final_evaluation']['range_evidence']['arrival_surface_point_count']==4
    assert not state['waits'] and not result['safe_approach_complete']


@pytest.mark.parametrize('full',[False,True])
def test_new_valid_proximity_completes_after_existing_wait_without_extra_movement(tmp_path,monkeypatch,full):
    bundle,state,run=episode(tmp_path,monkeypatch,full=full)
    result=run()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['actions_executed']==state['prefix']==len(motions(bundle[3]))
    if full:assert result['completed_forward_actions']==10
    assert len(state['waits'])==1 and state['waits'][0]['safe_approach_evidence']
    assert result['blocked_wait_recheck_count']==1
    refused=result['blocked_wait_last_proximity_refusal']
    assert refused['final_evaluation']['range_evidence']['arrival_surface_point_count']==4
    assert result['safe_approach_evidence']['final_evaluation']['range_evidence']['arrival_surface_point_count']==5
    assert bundle[3][-1]=='stop'


def test_four_returns_do_not_complete_but_clear_route_resumes_same_mission(tmp_path,monkeypatch):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation='four',full=True)
    result=run()
    assert state['waits'][0]['ok'] and not state['waits'][0]['safe_approach_evidence']
    assert state['waits'][0]['reason']=='find_marvin_blocked_wait_route_cleared'
    assert not result['safe_approach_complete'] and result['state']=='STOPPED'
    assert result['actions_executed']==13 and result['completed_forward_actions']==10
    assert len(motions(bundle[3]))==13
    assert result['blocked_wait_last_proximity_refusal']['reason']=='find_marvin_proximity_surface_unverified'


@pytest.mark.parametrize('condition',['obstacle','obstacle_with_target','identity','stale','frozen','stop','owner'])
def test_unavailable_or_uncertain_evidence_never_becomes_arrival_or_motion(tmp_path,monkeypatch,condition):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation=condition)
    result=run()
    assert not result['safe_approach_complete'] and not result['arrived_at_marvin']
    assert not motions(bundle[3]) and result['actions_executed']==0
    if condition in {'stop','owner'}:assert not state['waits']
    if condition in {'obstacle','obstacle_with_target','identity'}:
        assert result['blocked_wait_recheck_count']==12
        assert result['blocked_wait_total_seconds']<=30
        assert result['reason']=='find_marvin_blocked_wait_exhausted'
    if condition in {'stale','frozen'}:assert result['reason']=='find_marvin_new_lidar_evidence_timeout'
    assert bundle[3][-1]=='stop'


@pytest.mark.parametrize('condition',['identity_then_fresh','camera_then_fresh','lidar_then_fresh'])
def test_temporary_identity_or_camera_uncertainty_reuses_bounded_wait(tmp_path,monkeypatch,condition):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation=condition)
    result=run()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['blocked_wait_recheck_count']==(1 if condition=='lidar_then_fresh' else 2)
    assert not motions(bundle[3])


def test_far_target_clear_route_is_wakeup_not_arrival(tmp_path,monkeypatch):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation='far')
    result=run()
    assert state['waits'][0]['ok'] and not state['waits'][0]['safe_approach_evidence']
    assert result['state']=='STOPPED' and not result['safe_approach_complete']
    assert result['blocked_wait_last_proximity_reason']=='find_marvin_proximity_not_reached'
    assert not motions(bundle[3])


@pytest.mark.parametrize('condition',['oscillating','camera_stale','budget'])
def test_existing_global_budget_bounds_repeated_incomplete_goal(tmp_path,monkeypatch,condition):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation=condition)
    result=run()
    assert result['state']=='BLOCKED' and not result['safe_approach_complete']
    assert result['blocked_wait_recheck_count']==12
    assert result['blocked_wait_total_seconds']<=30
    assert result['reason']=='find_marvin_blocked_wait_exhausted'
    assert not motions(bundle[3]) and bundle[3][-1]=='stop'
    assert len(state['waits'])<=13  # Last call refuses the already-exhausted budget.


def test_clear_wakeup_requires_new_authorized_forward_and_preserves_credit(tmp_path,monkeypatch):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation='four_then_forward',full=True)
    result=run()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['actions_executed']==14 and result['completed_forward_actions']==11
    assert len([a for a in motions(bundle[3]) if a[0]=='turn'])==3
    assert motions(bundle[3])[-1]==('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)
    assert state['clear_resume'] and state['moved_after_wait']


def test_bearing_mismatch_cannot_be_converted_to_arrival(tmp_path,monkeypatch):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation='mismatch')
    result=run()
    assert result['state']=='STOPPED' and not result['safe_approach_complete']
    assert state['waits'][0]['ok'] and not state['waits'][0]['safe_approach_evidence']
    assert not motions(bundle[3])


def test_actual_delivery_uncertainty_does_not_reenter_proximity_recovery(tmp_path,monkeypatch):
    bundle,state,run=episode(tmp_path,monkeypatch,continuation='uncertain',full=True)
    result=run()
    assert result['state']=='BLOCKED' and result['reason']=='find_marvin_action_delivery_uncertain'
    assert not result['safe_approach_complete']
    assert result['actions_executed']==13 and result['completed_forward_actions']==10
    assert state['uncertain_attempts']==1 and len(state['waits'])==1
    assert bundle[3][-1]=='stop'
