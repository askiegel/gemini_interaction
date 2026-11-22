"""Offline speed/geometry contracts; fake sensing and robot clients only."""
import socket

import pytest

from behavior_manager import BehaviorManager, FIND_MARVIN_FORWARD_SPEED_MPS
from local_motion_safety_envelope import evaluate_local_motion_safety
from marvin_local_bypass import BYPASS_FORWARD_SPEED_MPS, BYPASS_FORWARD_SECONDS
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS as CONFIGURED_SPEED
from marvin_route_obstruction import evaluate_marvin_route
from test_find_marvin_closed_loop import make_runtime, motions, run
from test_guarded_turn_execution import snapshot
from test_marvin_local_bypass import bypass_plan


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):
        raise AssertionError('No robot/network/service access in speed tests')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def fresh_scene(monkeypatch, x=2.):
    monkeypatch.setattr('time.monotonic', lambda: 10.)
    s = snapshot()
    s['local_motion_geometry']['points'] = [dict(x_m=x, y_m=0.)]
    return s


def test_all_forward_consumers_share_one_candidate_speed():
    import runtime
    assert CONFIGURED_SPEED == FIND_MARVIN_FORWARD_SPEED_MPS == .15
    assert runtime.FIND_MARVIN_FORWARD_SPEED_MPS == CONFIGURED_SPEED
    assert BehaviorManager.FIND_APPROACH_FORWARD_SPEED == BYPASS_FORWARD_SPEED_MPS == CONFIGURED_SPEED
    assert BehaviorManager.FIND_APPROACH_FORWARD_SECONDS == BYPASS_FORWARD_SECONDS == .50


@pytest.mark.parametrize('x,old_clear,new_clear',[(.509,False,False),(.520,True,False),(.530,True,True)])
def test_longer_command_expands_swept_clearance_without_changing_radius(monkeypatch,x,old_clear,new_clear):
    s=fresh_scene(monkeypatch,x)
    for speed,permitted in [(.12,old_clear),(.15,new_clear)]:
        checked=evaluate_local_motion_safety(s,expected_session=s['producer_session'],linear_x=speed,duration=.5)
        assert checked['permitted'] is permitted
        assert checked['protected_radius_m']==.45
    route=evaluate_marvin_route(s,dict(motion_safety_only=True,target_bearing_degrees=0.),expected_session=s['producer_session'])
    assert route['route_lookahead_m']==pytest.approx(.075)
    assert route['route_to_marvin_obstructed'] is not new_clear


@pytest.mark.parametrize('fault',['stale','receipt_expired','invalid','missing','session','coverage'])
def test_higher_speed_never_bypasses_sensing_guards(monkeypatch,fault):
    s=fresh_scene(monkeypatch);expected=s['producer_session']
    if fault=='stale':s.update(valid=False,reason='stale',effective_age_seconds=.301)
    if fault=='receipt_expired':s['received_monotonic_seconds']-=.301
    if fault=='invalid':s['valid']=False
    if fault=='missing':s['available']=False
    if fault=='session':s['producer_session']='changed'
    if fault=='coverage':s['local_motion_geometry']['sectors']['front']['valid_sample_count']=0
    checked=evaluate_local_motion_safety(s,expected_session=expected,linear_x=CONFIGURED_SPEED,duration=.5)
    assert not checked['permitted']


def test_bypass_prediction_uses_actual_nominal_forward_distance(monkeypatch):
    monkeypatch.setattr('time.monotonic',lambda:10.)
    _,plan=bypass_plan()
    assert plan['action_type']=='BYPASS_FORWARD'
    assert plan['options']['BYPASS_FORWARD']['nominal_forward_displacement_m']==pytest.approx(.075)
    assert plan['options']['BYPASS_FORWARD']['requested_duration']==.5


def test_new_speed_keeps_bounded_completion_and_explicit_stop(tmp_path,monkeypatch):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8),(0,.7),(0,.5)])
    result=run(b[0])
    assert result['state']=='ARRIVED'  # Existing synthetic arrival oracle only.
    assert motions(b[3])==[('forward',.15,.5)]*2
    assert result['actions_executed']==result['completed_forward_actions']==2
    assert not result['interrupted_forward_attempts'] and not result['search_turns']
    assert b[3][-1]=='stop'
    assert len({r['source_frame_stamp_ns']for r in result['history']})==2


def test_runtime_rechecks_the_new_fifteen_millimetre_tail_before_dispatch(tmp_path,monkeypatch):
    b=make_runtime(tmp_path,monkeypatch,[(0,.8)]*4)
    read=b[0].world_model.get_lidar_obstacles
    def scan(**kwargs):
        s=read(**kwargs)
        s['local_motion_geometry']['points'].append(dict(x_m=.520,y_m=0.))
        return s
    b[0].world_model.get_lidar_obstacles=scan
    result=run(b[0])
    assert result['mission_outcome']=='safe_incomplete'
    assert not any(m[0]=='forward'for m in motions(b[3]))
    assert result['completed_forward_actions']==0


@pytest.mark.parametrize('confirmed',[True,False])
def test_conditional_completion_still_requires_its_existing_evidence(tmp_path,monkeypatch,confirmed):
    import test_marvin_open_space_completion as completion
    original=completion.certificate
    # The retained helper defaults to the old command speed. Match this fake
    # response to the actual request; no acceptance/STOP requirement is removed.
    monkeypatch.setattr(completion,'certificate',lambda **kw:
        original(axes=(CONFIGURED_SPEED,0.,0.),**kw))
    b,_,execute=completion.scene(tmp_path,monkeypatch,confirmed=confirmed)
    result=execute()
    assert result['completed_forward_actions']==0
    assert result['interrupted_forward_attempts']==1
    assert motions(b[3])==[('forward',CONFIGURED_SPEED,.5)]
    assert (result['state']=='SAFE_APPROACH_COMPLETE') is confirmed
    assert result['mission_outcome']==('safe_approach_complete'if confirmed else 'safe_incomplete')
