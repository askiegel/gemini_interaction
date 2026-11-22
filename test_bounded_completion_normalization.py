"""Actual retained completion through HTTP decoding and fake AprilTag missions.

No robot/ROS or sockets. Later camera frames and successor command identities
are synthetic; the first completion is the retained decoded certificate.
"""
import copy
import io
import json
from pathlib import Path

import pytest

from robot_bridge.client import RobotBridgeClient
from robot_bridge.http_response import completed_response
from test_find_marvin_closed_loop import motions
from test_marvin_apriltag import offline, tag_mission_bundle, frame, image, AprilTagObserver, visual_calibration

RETAINED=json.loads((Path(__file__).parent/'test_fixtures/apriltag/bounded-completion-retained.json').read_text())
PAYLOAD=dict(linear_x=.15,linear_y=0.,angular_z=0.,duration=1.)


@pytest.mark.parametrize('flag',['omitted',False])
def test_retained_validated_success_normalizes_known_delivery(flag):
    body=copy.deepcopy(RETAINED['response'])
    assert 'delivery_uncertain'not in body
    if flag != 'omitted':body['delivery_uncertain']=flag
    result=completed_response(200,body,PAYLOAD)
    assert result['ok'] and result['evidence_valid'] and result['completed_progress_credit']
    assert result.get('delivery_uncertain')is False
    assert result['generation']==133 and result['stop_certificate']==body['stop_certificate']


@pytest.mark.parametrize('field',['state','ok','transport_attempted','controller_gait_zero',
    'completed_progress_credit','generation','start_ns','deadline_ns','controller_session',
    'bridge_epoch','reason','stop_reason','linear_x','linear_y','angular_z','duration',
    'action','mode','returned_immediately','automatic_stop'])
def test_missing_required_completion_evidence_cannot_normalize_known_delivery(field):
    body=copy.deepcopy(RETAINED['response']);body.pop(field)
    result=completed_response(200,body,PAYLOAD)
    assert not result['ok'] and not result['evidence_valid']
    assert result['delivery_uncertain']is True and not result['completed_progress_credit']


@pytest.mark.parametrize('flag',[True,None,'false',0])
def test_explicit_uncertainty_or_invalid_boolean_is_never_normalized(flag):
    body=dict(RETAINED['response'],delivery_uncertain=flag)
    result=completed_response(200,body,PAYLOAD)
    assert not result['ok'] and not result['evidence_valid'] and result['delivery_uncertain']is True


@pytest.mark.parametrize('change',[{'state':'uncertain'},{'state':'interrupted'},
    {'stop_result':{'ok':False,'controller_gait_zero':False}},
    {'controller_gait_zero':False},{'completed_progress_credit':False},
    {'duration':.5},{'linear_x':.12}])
def test_unknown_failed_stop_and_mismatched_completion_remain_blocked(change):
    body=copy.deepcopy(RETAINED['response']);body.update(change)
    result=completed_response(200,body,PAYLOAD)
    assert not result['ok'] and not result['evidence_valid'] and result['delivery_uncertain']is True


@pytest.mark.parametrize('status',[201,204,409,503])
def test_only_successful_200_certificate_establishes_known_delivery(status):
    result=completed_response(status,RETAINED['response'],PAYLOAD)
    assert not result['ok'] and not result['evidence_valid'] and result['delivery_uncertain']is True


class Reply(io.BytesIO):
    status=200
    def __enter__(self):return self
    def __exit__(self,*args):self.close()


def mission(tmp_path,monkeypatch,*,steps=1,flag='omitted',fault=None):
    rt,b,robot,events,clock=tag_mission_bundle(tmp_path,monkeypatch)
    client=rt.robot_client;fake_request=client._request;status=robot.status
    state=dict(requests=0,bodies=[],camera_stamps=[],stop_failed=False)
    original_stop=robot.stop
    def stopped():
        out=original_stop()
        if state['stop_failed']:out['ok']=False
        return out
    robot.stop=stopped
    def current_status():
        s=status();c=s['guarded_controller']
        c.update(controller_session=RETAINED['response']['controller_session'],
            bridge_epoch=RETAINED['response']['bridge_epoch'],generation=132+state['requests'])
        if fault=='owner'and state['requests']:c['bridge_epoch']='unexpected-owner'
        return s
    robot.status=current_status
    def send(request,**kwargs):
        assert request.method=='POST'and request.full_url==client.base_url+'/motion'
        payload=json.loads(request.data)
        assert payload=={k:PAYLOAD[k]for k in('linear_x','angular_z','duration')}
        state['requests']+=1
        body=copy.deepcopy(RETAINED['response'])
        delta=(state['requests']-1)*2_000_000_000
        # First response is historical; subsequent identities are explicit fakes.
        body['generation']+=state['requests']-1
        for k in('start_ns','deadline_ns'):body[k]+=delta
        for name in('controller_acceptance','stop_certificate'):
            cert=body[name];cert['last_request_generation']=body['generation']
            for k in('evaluated_ns','last_request_issued_ns'):cert[k]+=delta
            if name=='stop_certificate':cert['generation']=body['generation']
        if flag != 'omitted':body['delivery_uncertain']=flag
        if fault=='unknown':body['state']='uncertain'
        if fault=='incomplete':body.pop('completed_progress_credit')
        robot.move_forward(speed=payload['linear_x'],seconds=payload['duration'])
        if fault=='stop':state['stop_failed']=True
        if fault=='cancel':rt.submit_intent(dict(intent='STOP'))
        state['bodies'].append(body)
        return Reply(json.dumps(body).encode())
    monkeypatch.setattr('urllib.request.urlopen',send)
    def request(method,path,payload=None):
        if path=='/motion':return RobotBridgeClient._request(client,method,path,payload)
        return fake_request(method,path,payload)
    client._request=request
    select=b.set_marvin_target_mode
    def fetch():
        clock[0]+=50_000_000
        f=frame(image(size=130 if state['requests']>=steps else 60),stamp=clock[0])
        state['camera_stamps'].append(f.source_frame_stamp_ns)
        return f
    def target(mode):
        select(mode)
        if mode=='apriltag':b._marvin_apriltag_observer=AprilTagObserver(fetch,calibration=visual_calibration())
    b.set_marvin_target_mode=target
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    return rt.run_once(),state,events


@pytest.mark.parametrize('flag',['omitted',False])
@pytest.mark.parametrize('steps',[1,2])
def test_http_parser_wrapper_credits_once_and_continues_with_new_camera(tmp_path,monkeypatch,flag,steps):
    result,state,events=mission(tmp_path,monkeypatch,steps=steps,flag=flag)
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert result['actions_executed']==result['completed_forward_actions']==steps
    assert state['requests']==steps and len(motions(events))==steps
    stamps=[x['source_frame_stamp_ns']for x in result['history']]
    assert len(set(stamps))==steps and stamps==sorted(stamps)
    for row in result['history']:
        out=row['result'];native=out['approach_result']['forward_result']
        assert out['full_step_completed']and out['bridge_stop_confirmed']
        assert native['delivery_uncertain']is False and native['completed_progress_credit']
    frames=result['safe_approach_evidence']['visual_frames']
    assert len(frames)==3 and all(x['source_frame_stamp_ns']>stamps[-1]for x in frames)


@pytest.mark.parametrize('fault',['explicit_true','incomplete','unknown','stop','owner','cancel'])
def test_bad_execution_stop_owner_or_cancel_cannot_gain_credit_or_continue(tmp_path,monkeypatch,fault):
    result,state,events=mission(tmp_path,monkeypatch,flag=True if fault=='explicit_true'else 'omitted',fault=fault)
    assert result['state']!='SAFE_APPROACH_COMPLETE'
    assert state['requests']==1 and len(motions(events))==1  # Fake execution, no retries.
    assert result.get('completed_forward_actions',0)==0
    if fault!='cancel':assert result['actions_executed']==0
