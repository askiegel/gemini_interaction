"""Retained scan7935 fresh->stale copy race; synthetic clock/future sensing only."""
import copy
import gzip
import json
import math
import socket
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from behavior_manager import BehaviorManager
from runtime import CognitiveRuntime
from test_find_marvin_closed_loop import run, motions
from test_marvin_forward_currentness_recovery import mission_bundle

RETAINED=json.loads(gzip.decompress((Path(__file__).parent/'test_fixtures/marvin_744973e5_stale_copy.json.gz').read_bytes()))


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*a,**kw):raise AssertionError('Offline only')
    monkeypatch.setattr(socket.socket,'connect',deny)
    monkeypatch.setattr('subprocess.Popen',deny)


def evaluated_refusal(monkeypatch):
    wrapper=copy.deepcopy(RETAINED['result']);original=wrapper['approach_result']['lidar'];stamp=int(wrapper['source_frame_stamp_ns'])
    # This300.200ms replay instant is synthetic. The actual final evaluation
    # age was not retained;299.482272ms was the preceding World Model read.
    now=original['received_monotonic_seconds']+.3002-original['age_at_receipt_seconds']
    monkeypatch.setattr('behavior_manager.time.monotonic',lambda:now)
    robot=SimpleNamespace(move_forward=lambda **kw:pytest.fail('Refusal must precede transport'))
    behavior=BehaviorManager(robot_client=robot,world_model=SimpleNamespace(get_lidar_obstacles=lambda **kw:copy.deepcopy(original)))
    primitive=behavior.execute_single_marvin_approach_step(expected_lidar_session=original['producer_session'],linear_speed=.15,duration=wrapper['duration'])
    wrapper.update(approach_result=primitive,source_frame_stamp_ns=stamp)
    rt=object.__new__(CognitiveRuntime);rt.lidar_worker=SimpleNamespace(running=True,session=original['producer_session'])
    rt._marvin_alignment_consumed_source_frame_stamps={stamp}
    classify=lambda:rt._marvin_primitive_approach_stale_lidar(wrapper,stamp=stamp,expected_session=original['producer_session'],planning_sequence=7935)
    return wrapper,primitive,original,classify


def test_original_fresh_label_cannot_hide_the_actual_stale_decision(monkeypatch):
    wrapper,p,original,classify=evaluated_refusal(monkeypatch)
    assert original['reason']=='fresh' and original['effective_age_seconds']==.29948227186105214
    assert p['forward_safety']['reason']=='stale' and p['forward_safety']['geometry'] is None
    assert p['transport_attempted'] is False and p['delivery_resolved'] is True
    assert p['action_lidar_evidence']['effective_age_seconds']==original['effective_age_seconds']
    sample=classify();assert sample is not None
    assert sample['reason']=='stale' and sample['effective_age_seconds']==pytest.approx(.3002)
    assert sample['acquisition_sequence']==7935 and sample['bridge_scan_identity']['acquisition_sequence']==20300
    before=copy.deepcopy(sample['pre_dispatch_refusal'])
    monkeypatch.setattr('runtime.time.monotonic',lambda:original['received_monotonic_seconds']+50)
    assert classify()['pre_dispatch_refusal']==before
    assert classify()['effective_age_seconds']==sample['effective_age_seconds']
    assert wrapper['actions_executed']==0


@pytest.mark.parametrize('fault',['transport','uncertain','stop','wrong_scan','wrong_native','age','gate','time'])
def test_refusal_evidence_is_not_permission_for_unknown_delivery(monkeypatch,fault):
    wrapper,p,_,classify=evaluated_refusal(monkeypatch)
    if fault=='transport':p['transport_attempted']=True
    if fault=='uncertain':wrapper['delivery_uncertain']=True
    if fault=='stop':wrapper['stop_result']['ok']=False
    if fault=='wrong_scan':p['pre_dispatch_refusal']['acquisition_sequence']+=1
    if fault=='wrong_native':p['pre_dispatch_refusal']['native_acquisition_sequence']+=1
    if fault=='age':p['pre_dispatch_refusal']['effective_age_seconds']=math.nan
    if fault=='gate':p['pre_dispatch_refusal']['gate']='other'
    if fault=='time':p['pre_dispatch_refusal']['evaluated_monotonic_seconds']=0
    assert classify() is None


@pytest.mark.parametrize('fault',[None,'cached','frozen','stop','owner','identity','cancel'])
def test_existing_bounded_recovery_resumes_only_on_fresh_authority(tmp_path,monkeypatch,fault):
    b,state=mission_bundle(tmp_path,monkeypatch,fault)
    result=run(b[0])
    if result is None:result=state['mission_result']
    assert state['refusals'] and state['waits']
    rejected=state['refusals'][0]
    assert rejected['actions_executed']==0 and not rejected['motion_executed']
    if fault is None:
        assert result['state']=='ARRIVED',result['reason']  # Existing fake lifecycle oracle, not90% proof.
        recovery=state['waits'][0]
        assert recovery['new_sequence']>recovery['selected_sequence_floor']
        assert recovery['new_native_identity']['acquisition_sequence']>recovery['previous_native_identity']['acquisition_sequence']
        assert result['actions_executed']==len(motions(b[3]))
    else:
        assert result['state']!='ARRIVED'
        assert not motions(b[3])
        if fault in {'cached','frozen'}:assert state['waits'][0]['wait_elapsed_seconds']<=.600001
