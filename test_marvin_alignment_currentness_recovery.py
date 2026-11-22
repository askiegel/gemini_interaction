"""Local alignment currentness: fake sensing/transport only, no ROS or services."""
import copy
import json
import math
import socket
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from runtime import CognitiveRuntime
from test_marvin_alignment_step import runtime as alignment_runtime
from test_find_marvin_closed_loop import make_runtime, motions, run, Worker

FIXTURE = json.loads((Path(__file__).parent / 'test_fixtures/marvin_52dc1a54_alignment_currentness.json').read_text())
FAILED = FIXTURE['failed_action']['result']
SNAPSHOT = FAILED['lidar']
AGE = SNAPSHOT['effective_age_seconds']
STAMP = FAILED['source_frame_stamp_ns']


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def denied(*args, **kwargs):
        raise AssertionError('Offline test must not access a robot, ROS, or services')
    monkeypatch.setattr(socket, 'socket', denied)
    monkeypatch.setattr('subprocess.Popen', denied)


def refusal(monkeypatch):
    rt, robot = alignment_runtime(lidar=copy.deepcopy(SNAPSHOT))
    rt.lidar_worker.session = SNAPSHOT['producer_session']
    now = SNAPSHOT['received_monotonic_seconds'] + AGE - SNAPSHOT['age_at_receipt_seconds']
    monkeypatch.setattr('runtime.time.monotonic', lambda: now)
    result = rt._execute_single_marvin_alignment(direction='RIGHT', angular_speed=.25,
        duration=.5, source_frame_stamp_ns=STAMP, dispatch_guard=lambda: True)
    classify = lambda: rt._marvin_initial_approach_stale_lidar(result,
        stamp=STAMP, expected_session=SNAPSHOT['producer_session'])
    return rt, robot, result, classify


def test_retained_301_124687ms_refusal_preserves_original_snapshot(monkeypatch):
    rt, robot, result, classify = refusal(monkeypatch)
    assert result['reason'] == FAILED['reason']
    assert result['transport_attempted'] is False and result['delivery_resolved'] is True
    assert result['source_stamp_consumed'] is False
    assert result['initial_currentness_refusal']['stage'] == 'INITIAL_ALIGNMENT_CURRENTNESS'
    # Advancing the classifier clock cannot rewrite the original rejection age.
    monkeypatch.setattr('runtime.time.monotonic', lambda: SNAPSHOT['received_monotonic_seconds'] + 10)
    sample = classify()
    assert sample == SNAPSHOT and sample is not result['lidar']
    assert sample['effective_age_seconds'] == .3011246870155446
    assert sample['acquisition_sequence'] == 147417
    assert sample['bridge_scan_identity']['acquisition_sequence'] == 3677
    assert not rt.behavior_manager.calls and robot.stop_calls == 0
    assert STAMP not in rt._marvin_alignment_consumed_source_frame_stamps


@pytest.mark.parametrize('fault', ['uncertain','transport','authorized','consumed','turn_result',
    'reason','stage','session','worker','native','age','nan','fresh','receipt','negative_receipt','stop'])
def test_uncertified_alignment_refusals_never_gain_recovery(monkeypatch, fault):
    rt, _, r, classify = refusal(monkeypatch)
    if fault == 'uncertain': r['delivery_uncertain'] = True
    if fault == 'transport': r['transport_attempted'] = True
    if fault == 'authorized': r['execution_authorized'] = True
    if fault == 'consumed': rt._marvin_alignment_consumed_source_frame_stamps.add(STAMP)
    if fault == 'turn_result': r['turn_result'] = {'ok': False}
    if fault == 'reason': r['reason'] = 'controller_command_owner_changed'
    if fault == 'stage': r['initial_currentness_refusal']['stage'] = 'INITIAL_APPROACH_CURRENTNESS'
    if fault == 'session': r['lidar']['producer_session'] = 'other'
    if fault == 'worker': rt.lidar_worker.running = False
    if fault == 'native': r['lidar'].pop('bridge_scan_identity')
    if fault == 'age': r['lidar']['effective_age_seconds'] = .3
    if fault == 'nan': r['lidar']['effective_age_seconds'] = math.nan
    if fault == 'fresh': r['lidar']['reason'] = 'fresh'
    if fault == 'receipt': r['lidar']['received_monotonic_seconds'] += 1
    if fault == 'negative_receipt': r['lidar']['received_monotonic_seconds'] = -1
    if fault == 'stop': r['stop_result'] = {'ok': False}
    assert classify() is None


def mission(tmp_path, monkeypatch, *, replacement=212.5, fault=None):
    # Retained decisions/centers and completed-action prefix; future sensing and
    # final visual-arrival oracle are synthetic, never a physical prediction.
    monkeypatch.setattr(Worker, 'session', SNAPSHOT['producer_session'])
    b = make_runtime(tmp_path, monkeypatch,
        [(164.5,.8),(246.5,.8),(219.5,.8),(212.5,.8),(replacement,.8)]
        + ([(212.5,.8)] * 32 if fault == 'obstacle' else [(0,.5)] * 12))
    rt, behavior, robot, events, clock = b
    behavior.sequence = 147000
    status = robot.status
    robot.status = lambda: dict(status(), motion=dict(status()['motion'], linear_y=0.))
    rt.forward_interlock = SimpleNamespace(status=lambda: {'active_forward': False, 'pending_forward': False})
    rt._marvin_motion_owner_is_current = lambda: True
    if fault == 'exhausted': rt.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES = 1
    state = dict(inside=False, refused=False, waiting=False, align_calls=0, wait_calls=0)
    native = SNAPSHOT['bridge_scan_identity']
    read = rt.world_model.get_lidar_obstacles
    def sample(**kwargs):
        v = read(**kwargs)
        seq = v['acquisition_sequence']
        v['bridge_scan_identity'] = dict(producer_session=native['producer_session'],
            acquisition_sequence=3677+seq-147417,
            source_stamp_ns=native['source_stamp_ns']+(seq-147417)*100_000_000)
        if state['inside'] and state['align_calls']==3 and not state['refused']:
            state['refused'] = True
            behavior.sequence = 147417
            v = copy.deepcopy(SNAPSHOT)
            v['received_monotonic_seconds'] = time.monotonic() - (AGE-v['age_at_receipt_seconds'])
            state['failed'] = copy.deepcopy(v)
        if state['waiting']:
            assert motions(events) == state['at_wait']
            if fault == 'cached': v = copy.deepcopy(state['failed'])
            if fault == 'frozen_native': v['bridge_scan_identity'] = copy.deepcopy(native)
            if fault == 'expired':
                v.update(available=False,valid=False,reason='stale',age_at_receipt_seconds=AGE,effective_age_seconds=AGE)
            if fault == 'cancel': rt.running = False
        if state['wait_calls'] and not state['waiting'] and fault == 'obstacle':
            v['local_motion_geometry']['points'].append(dict(x_m=.25,y_m=0.,distance_m=.25,robot_bearing_deg=0.))
        return v
    rt.world_model.get_lidar_obstacles = sample
    action = rt._execute_single_marvin_alignment
    def alignment(**kwargs):
        state['align_calls'] += 1;state['inside'] = True
        try:
            result = action(**kwargs)
            if result.get('reason') == 'marvin_alignment_lidar_not_current':
                state['refusal'] = copy.deepcopy(result)
            return result
        finally: state['inside'] = False
    rt._execute_single_marvin_alignment = alignment
    recover = rt._recover_marvin_stationary_lidar
    def wait(**kwargs):
        state.update(waiting=True, at_wait=list(motions(events)))
        state['wait_calls'] += 1
        if fault == 'stop': robot.stop = lambda: {'ok': False}
        if fault == 'owner': rt._marvin_motion_owner_is_current = lambda: False
        try:return recover(**kwargs)
        finally:state['waiting'] = False
    rt._recover_marvin_stationary_lidar = wait
    observe = behavior.observe_find_marvin_v2
    def observation():
        value = observe()
        if state['wait_calls'] and fault in {'tracker','camera'}:
            preview = value['preview_result']
            preview['identity_confirmed'] = False
            preview['opencv_tracker']['matched'] = False
            if fault == 'camera': preview['received_monotonic_seconds'] -= 2
        return value
    behavior.observe_find_marvin_v2 = observation
    behavior.reacquire_find_marvin_v2 = lambda **kwargs: observation()
    turn = behavior._execute_target_directed_turn
    def dispatch(*args, **kwargs):
        if state['wait_calls'] and fault == 'uncertain':
            return dict(ok=False,permitted=True,confirmed_forwarded=False,delivery_uncertain=True,reason='transport_exception')
        return turn(*args, **kwargs)
    behavior._execute_target_directed_turn = dispatch
    return b, state


@pytest.mark.parametrize('replacement,expected', [(212.5,'ALIGNING'),(0,'ADVANCING'),(-212.5,'ALIGNING')])
def test_recovery_reselects_without_replaying_and_keeps_three_completed_actions(tmp_path, monkeypatch, replacement, expected):
    b,state = mission(tmp_path,monkeypatch,replacement=replacement)
    result = run(b[0])
    assert result['state']=='ARRIVED', result['reason']
    assert state['wait_calls']==1
    recovery, = result['stationary_lidar_recovery_history']
    assert recovery['entry_point']=='initial_alignment_currentness' and recovery['ok']
    assert recovery['new_sequence']>147417
    assert recovery['new_native_identity']['acquisition_sequence']>3677
    assert recovery['new_native_identity']['source_stamp_ns']>SNAPSHOT['bridge_scan_identity']['source_stamp_ns']
    failed = next(h for h in result['history'] if h['result']['reason']=='marvin_alignment_lidar_not_current')
    index = result['history'].index(failed)
    assert sum(h['motion_executed'] for h in result['history'][:index])==3
    assert not failed['motion_executed'] and failed['result']['actions_executed']==0
    next_action = next(h for h in result['history'][index+1:] if h['motion_executed'])
    assert next_action['state']==expected
    if replacement<0: assert next_action['result']['direction']=='LEFT'
    assert next_action['source_frame_stamp_ns']>failed['source_frame_stamp_ns']
    assert next_action['action_lidar_evidence'][1]>147417
    assert failed['source_frame_stamp_ns'] not in b[0]._marvin_alignment_consumed_source_frame_stamps
    assert result['actions_executed']==sum(h['motion_executed'] for h in result['history'])
    assert result['actions_executed']==4


@pytest.mark.parametrize('fault', ['cached','frozen_native','expired','tracker','camera','stop','owner','cancel'])
def test_failed_recovery_or_lost_authority_cannot_resume_turn(tmp_path,monkeypatch,fault):
    b,state=mission(tmp_path,monkeypatch,fault=fault)
    result=run(b[0])
    assert result['state'] in {'BLOCKED','STOPPED','REVERIFY_REQUIRED'},result['reason']
    assert result['mission_outcome']==('safe_failure' if fault == 'stop' else 'safe_incomplete')
    assert state['wait_calls']==1
    assert result['actions_executed']==3 and len(motions(b[3]))==3
    assert result['reason']!='marvin_alignment_lidar_not_current'
    if fault in {'cached','frozen_native','expired'}:
        r,=result['stationary_lidar_recovery_history']
        assert not r['ok'] and r['wait_elapsed_seconds']<=.600001
        assert r['final_recovery_result']=='find_marvin_new_lidar_evidence_timeout'


@pytest.mark.parametrize('fault', ['exhausted','uncertain','obstacle'])
def test_exhaustion_uncertain_delivery_and_real_obstacle_remain_fail_closed(tmp_path,monkeypatch,fault):
    b,state=mission(tmp_path,monkeypatch,fault=fault)
    result=run(b[0])
    assert result['state'] in {'BLOCKED','STOPPED','REVERIFY_REQUIRED'},result['reason']
    assert result['actions_executed']==3 and len(motions(b[3]))==3
    if fault=='exhausted':
        assert state['wait_calls']==0
        assert result['reason']=='find_marvin_lidar_recovery_exhausted'
    elif fault=='uncertain':
        assert state['wait_calls']==1
        assert result['reason']=='find_marvin_action_delivery_uncertain'
    else:
        assert state['wait_calls']==1
        assert any(token in result['reason'] for token in ('collision','blocked','obstruct','stationary_unverified')), result['reason']
