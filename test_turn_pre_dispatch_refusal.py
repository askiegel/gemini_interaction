"""Offline local refusal provenance through the real client/turn/mission layers."""
import copy
import json
import socket
import http.client
from pathlib import Path

import pytest

from behavior_manager import BehaviorManager
from guarded_turn_policy import ROTATIONAL_SWEPT_FOOTPRINT
from robot_bridge.client import RobotBridgeClient
from robot_bridge.forward_interlock import ForwardMotionInterlock
from robot_bridge.http_response import transport_error
from test_guarded_turn_execution import FakeWorldModel, snapshot


RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/marvin_369d61cc_pre_http_refusal.json').read_text())


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def denied(*args, **kwargs):
        raise AssertionError('Offline test cannot access network or start services')
    monkeypatch.setattr(socket, 'socket', denied)
    monkeypatch.setattr('subprocess.Popen', denied)
    # Dispatch/STOP are synchronous here; no background polling or ROS is needed.
    monkeypatch.setattr('behavior_manager._GuardedTurnMonitor.start', lambda self: None)


def turn_case(monkeypatch, *, stale=True, stop_ok=True, session='session-1',
              motion_reply=None, reason='stale', real_motion_http=False):
    fresh = snapshot()
    fresh.update(producer_session=session, acquisition_sequence=90,
                 effective_age_seconds=.05)
    rejected = copy.deepcopy(fresh)
    rejected.update(available=False, valid=False, reason=reason,
        acquisition_sequence=89, source_stamp_ns=123456789,
        received_monotonic_seconds=9.7, age_at_receipt_seconds=.02,
        effective_age_seconds=.32,
        bridge_scan_identity={'producer_session': 'offline-native',
            'acquisition_sequence': 456, 'source_stamp_ns': 123456789},
        source={'stamp_seconds': .123456789, 'received_at': 'offline-receipt'})
    current = {'sample': rejected if stale else fresh}
    calls = []
    client = RobotBridgeClient(base_url='http://offline.invalid')
    interlock = ForwardMotionInterlock(lambda **kwargs: current['sample'],
        expected_session=session, stop_callback=client.stop,
        monotonic=lambda: 10., bridge_guarded_bounded=True)
    client.configure_forward_interlock(interlock)
    interlock.refresh()
    def request(method, path, payload=None, **kwargs):
        calls.append((method, path, payload))
        if path == '/stop':
            # A later valid scan during STOP must not replace refusal evidence.
            current['sample'] = fresh
            interlock.refresh()
            return {'ok': stop_ok, 'stop_result': {'ok': stop_ok,
                'controller_gait_zero': stop_ok, 'reason': 'emergency_gait_zero'}}
        assert path == '/motion'
        if real_motion_http:
            return RobotBridgeClient._request(client, method, path, payload)
        return copy.deepcopy(motion_reply)
    monkeypatch.setattr(client, '_request', request)
    world = FakeWorldModel(fresh)
    behavior = BehaviorManager(robot_client=client, world_model=world)
    def execute(**kwargs):
        return behavior.execute_guarded_turn('RIGHT', .25, .5,
            expected_lidar_session=session, now=10.,
            safety_mode=ROTATIONAL_SWEPT_FOOTPRINT, **kwargs)
    return execute, calls, interlock, current, rejected


@pytest.mark.parametrize('reason', ['stale', 'stale_lidar'])
def test_local_stale_refusal_is_known_before_http(monkeypatch, reason, record_property):
    execute, calls, _, _, _ = turn_case(monkeypatch, reason=reason)
    result = execute()
    assert not result['ok'] and not result['forwarded']
    assert result['transport_attempted'] is False
    assert result['delivery_uncertain'] is False
    assert result['reason'] == reason
    assert result['transport_result']['error'] == reason
    assert result['transport_result']['forwarded'] is False
    assert result['pre_dispatch_refusal']['forwarded'] is False
    assert result['pre_dispatch_refusal'] == result['transport_result']['pre_dispatch_refusal']
    assert result['stop_fallback_result']['stop_result']['controller_gait_zero']
    assert [path for _, path, _ in calls] == ['/stop']
    record_property('refusal_certificate', json.dumps(result['pre_dispatch_refusal']))


def test_original_gate_snapshot_is_frozen_before_stop(monkeypatch):
    execute, calls, _, current, rejected = turn_case(monkeypatch)
    result = execute()
    cert = result['pre_dispatch_refusal']
    assert cert['gate'] == 'ForwardMotionInterlock.begin_positive_dispatch'
    assert cert['reason'] == 'stale' and cert['refusal_monotonic_seconds'] == 10.
    assert cert['expected_producer_session'] == 'session-1'
    evidence = cert['lidar_evidence']
    for key in ('producer_session', 'acquisition_sequence', 'source_stamp_ns',
                'received_monotonic_seconds', 'age_at_receipt_seconds', 'effective_age_seconds'):
        assert evidence[key] == rejected[key]
    assert current['sample']['acquisition_sequence'] == 90
    assert cert['bridge_scan_identity'] == rejected['bridge_scan_identity']
    assert cert['source'] == rejected['source']
    rejected['acquisition_sequence'] = 999
    rejected['bridge_scan_identity']['acquisition_sequence'] = 999
    assert evidence['acquisition_sequence'] == 89
    assert cert['bridge_scan_identity']['acquisition_sequence'] == 456
    assert cert['transport_attempted'] is False and cert['delivery_uncertain'] is False
    assert len(json.dumps(cert, allow_nan=False)) < 1500
    assert 'points' not in json.dumps(cert)
    assert not any(path == '/motion' for _, path, _ in calls)


@pytest.mark.parametrize('fault', ['certificate', 'origin', 'attempted', 'uncertain',
    'forwarded', 'http_status', 'http_response', 'version', 'boundary', 'reason'])
def test_conflicting_or_missing_negative_certificate_is_not_trusted(monkeypatch, fault):
    execute, _, _, _, _ = turn_case(monkeypatch)
    response = copy.deepcopy(execute()['transport_result'])
    if fault == 'certificate': response.pop('pre_dispatch_refusal')
    if fault == 'origin': response['response_origin'] = 'server_error'
    if fault == 'attempted': response['transport_attempted'] = True
    if fault == 'uncertain': response['delivery_uncertain'] = True
    if fault == 'forwarded': response['forwarded'] = True
    if fault == 'http_status': response['http_status'] = 409
    if fault == 'http_response': response['http_response_received'] = True
    if fault == 'version': response['pre_dispatch_refusal']['version'] = True
    if fault == 'boundary': response['pre_dispatch_refusal']['transport_boundary'] = 'after_POST_motion'
    if fault == 'reason': response['pre_dispatch_refusal']['reason'] = 'different'
    assert RobotBridgeClient.certified_pre_http_refusal(response) is None


def test_other_interlock_failures_do_not_gain_stale_sensing_classification(monkeypatch):
    execute, calls, _, _, _ = turn_case(monkeypatch, reason='producer_session_mismatch')
    result = execute()
    assert not result['ok'] and result['delivery_uncertain']
    assert result['reason'] == 'transport_failed'
    assert [path for _, path, _ in calls] == ['/stop']


@pytest.mark.parametrize('missing', [None, [], {}])
def test_missing_original_scan_metadata_is_not_invented(monkeypatch, missing):
    execute, _, interlock, current, _ = turn_case(monkeypatch)
    current['sample'].update(source=missing, bridge_scan_identity=missing)
    current['sample'].pop('source_stamp_ns')
    interlock.refresh()
    cert = execute()['pre_dispatch_refusal']
    assert cert['source'] == {} and cert['bridge_scan_identity'] == {}
    assert 'source_stamp_ns' not in cert['lidar_evidence']


@pytest.mark.parametrize('reply', [
    {'ok': False, 'forwarded': False, 'error': 'stale'},
    {'ok': False, 'forwarded': False, 'error': 'stale',
     'transport_attempted': False, 'delivery_uncertain': False},
    transport_error(TimeoutError('HTTP result unavailable')),
])
def test_uncertified_or_http_uncertain_results_remain_fail_closed(monkeypatch, reply):
    execute, calls, _, _, _ = turn_case(monkeypatch, stale=False, motion_reply=reply)
    result = execute()
    assert not result['ok'] and result['delivery_uncertain'] is True
    assert result['transport_attempted'] is True
    assert any(path == '/motion' for _, path, _ in calls)
    assert any(path == '/stop' for _, path, _ in calls)
    assert 'pre_dispatch_refusal' not in result


@pytest.mark.parametrize('error', [TimeoutError('HTTP timed out'),
    http.client.RemoteDisconnected('Acknowledgment lost after POST')])
def test_real_client_http_exception_remains_uncertain_without_retry(monkeypatch, error):
    requests = []
    def urlopen(request, **kwargs):
        requests.append(request)
        raise error
    monkeypatch.setattr('urllib.request.urlopen', urlopen)
    execute, calls, _, _, _ = turn_case(monkeypatch, stale=False, real_motion_http=True)
    result = execute()
    assert not result['ok'] and result['delivery_uncertain']
    assert result['transport_attempted'] and len(requests) == 1
    assert requests[0].method == 'POST' and requests[0].full_url.endswith('/motion')
    assert 'pre_dispatch_refusal' not in result
    assert any(path == '/stop' for _, path, _ in calls)


def test_failed_stop_is_not_hidden_by_known_local_refusal(monkeypatch):
    execute, calls, _, _, _ = turn_case(monkeypatch, stop_ok=False)
    result = execute()
    assert not result['ok'] and result['delivery_uncertain'] is True
    assert result['stop_fallback_error']
    assert not any(path == '/motion' for _, path, _ in calls)


def test_fresh_sensing_still_dispatches_once(monkeypatch):
    execute, calls, _, _, _ = turn_case(monkeypatch, stale=False,
        motion_reply={'ok': True, 'evidence_valid': True, 'delivery_uncertain': False})
    result = execute()
    assert result['ok'] and result['confirmed_forwarded']
    assert result['transport_attempted'] is True and not result['delivery_uncertain']
    assert [path for _, path, _ in calls] == ['/motion']
    assert 'pre_dispatch_refusal' not in result


def test_cancellation_before_client_call_does_not_become_local_stale_refusal(monkeypatch):
    execute, calls, _, _, _ = turn_case(monkeypatch)
    result = execute(dispatch_guard=lambda: False)
    assert not result['ok'] and result['delivery_uncertain']
    assert result['reason'] == 'transport_exception'
    assert 'pre_dispatch_refusal' not in result
    assert [path for _, path, _ in calls] == ['/stop']


def test_retained_89_completed_movements_keep_credit_and_refusal_is_safe_incomplete(
        tmp_path, monkeypatch):
    from test_find_marvin_closed_loop import make_runtime, motions, run, Worker
    observations = RETAINED['observations']
    specs = [(x['center_x'] - x['image_width'] / 2, .8) for x in observations]
    runtime, behavior, _, events, _ = make_runtime(tmp_path, monkeypatch, specs)
    original = behavior._execute_target_directed_turn
    execute, calls, _, _, _ = turn_case(monkeypatch, session=Worker.session)
    turns = 0
    def turn(*args, **kwargs):
        nonlocal turns
        turns += 1
        if turns == 34:
            return execute(dispatch_guard=kwargs['dispatch_guard'])
        return original(*args, **kwargs)
    behavior._execute_target_directed_turn = turn
    result = run(runtime)
    assert result['state'] == 'BLOCKED' and result['mission_outcome'] == 'safe_incomplete'
    assert result['reason'] == 'stale'
    assert result['actions_executed'] == 89 and result['completed_forward_actions'] == 56
    completed = [h for h in result['history'] if h['result'].get('full_step_completed')]
    assert len(completed) == 89
    assert sum(h['result']['action'] == 'single_marvin_alignment_turn' for h in completed) == 33
    refused = result['history'][-1]['result']
    assert not refused['motion_executed'] and not refused['full_step_completed']
    assert refused['source_stamp_consumed']  # Existing stamp retirement stays intact.
    assert refused['turn_result']['transport_attempted'] is False
    assert refused['turn_result']['pre_dispatch_refusal']['reason'] == 'stale'
    assert len(motions(events)) == 89 and [x[1] for x in calls] == ['/stop']
    assert not result['stationary_lidar_recovery_history']  # No new recovery routing.
    assert result['stop_result']['ok'] and events[-1] == 'stop'
    assert runtime.mission_manager.get_active_mission() is None
    assert RETAINED['original_final_client_result'] == {'ok': False, 'forwarded': False, 'error': 'stale'}
    assert RETAINED['original_refusing_scan_evidence'] is None
