"""Actual one-action Runtime -> client -> Bridge -> C++ guard, fake I/O only."""
import json
from types import SimpleNamespace
import urllib.request

import pytest

pytest.importorskip('champ_heartbeat', reason='requires pinned offline Bridge fixture')
from champ_heartbeat import START, STOP, EMERGENCY
from test_champ_heartbeat import gate, rig
from test_bridge_active_lidar_ownership import connected, Reply
from test_apriltag_search_proof import bundle, step
from test_marvin_apriltag import image, frame
from runtime_api import RuntimeAPIHandler


def native_runtime(tmp_path, monkeypatch, rig):
    rt, behavior, robot, events, old_clock, old_requests = bundle(tmp_path, monkeypatch)
    g, node, adapter, manager = rig
    client, fence, current, requests = connected(rig, monkeypatch)
    rt.robot_client = behavior.robot = client
    rt.forward_interlock = fence
    fence._thread = SimpleNamespace(is_alive=lambda: True)
    assert manager._synchronize()[0]  # Offline zero-only SYNC, never START.
    g.clock.sleep(.001)
    monkeypatch.setattr('time.monotonic', lambda: g.clock()/1e9)
    monkeypatch.setattr('time.time_ns', g.clock)
    monkeypatch.setattr('time.sleep', g.clock.sleep)
    original = urllib.request.urlopen
    def respond(request, **kwargs):
        if request.full_url.endswith('/status'):
            state = manager.recovery_status()
            body = dict(ok=True, status='READY', ros_ready=True, guarded_controller=state,
                motion=dict(linear_x=state['linear_x'], linear_y=state['linear_y'],
                            angular_z=state['angular_z'], streaming=False),
                motion_capabilities=dict(linear_y=True, max_linear_y=.1))
            return Reply(json.dumps(body).encode())
        return original(request, **kwargs)
    monkeypatch.setattr('urllib.request.urlopen', respond)
    select = behavior.set_marvin_target_mode
    def mode(value):
        select(value)
        if value == 'apriltag':
            def fetch():
                g.clock.sleep(.05)
                return frame(image(None), stamp=g.clock())
            behavior._marvin_apriltag_observer.fetch_frame = fetch
    behavior.set_marvin_target_mode = mode
    return rt, manager, requests


@pytest.mark.parametrize('duration', [.25, .50, 1.00])
def test_complete_real_cognitive_admission_and_one_native_search(tmp_path, monkeypatch, rig, duration):
    rt, manager, requests = native_runtime(tmp_path, monkeypatch, rig)
    g, node, adapter, manager = rig
    manager.lidar_reader = manager.lidar_admission_reader = lambda: pytest.fail('Display-only SEARCH read LiDAR')
    handler = object.__new__(RuntimeAPIHandler)
    handler.path = '/find-marvin/live-proof-step'
    handler.server = SimpleNamespace(runtime=rt)
    handler.require_json_request = lambda: dict(max_physical_actions=1,
        profile='apriltag_left_search', duration=duration, execute=True)
    responses = []
    handler.send_json = lambda code, body: responses.append((code, body))
    handler.do_POST()
    assert len(responses) == 1 and responses[0][0] == 200, responses
    result = responses[0][1]
    assert result['ok'], result
    starts = [p for p in node.messages if p['operation'] == START]
    assert len(starts) == 1
    command = starts[0]
    assert command['angular_z'] == .80 and command['linear_x'] == command['linear_y'] == 0.
    assert command['deadline_ns']-command['start_ns'] == round(duration*1e9)
    action = result['controller_result']['history'][0]['result']
    assert action['action_type'] == 'SEARCH_LEFT'
    native = action['approach_result']['forward_result']
    assert native['bridge_epoch'] == command['bridge_epoch'] == manager.epoch
    assert native['controller_session'] == command['controller_session']
    assert native['generation'] == command['generation']
    assert native['state'] == 'completed' and native['evidence_valid']
    assert native['stop_certificate']['last_request_accepted']
    assert action['stop_result']['ok'] and action['bridge_stop_confirmed']
    assert not g.last['active'] and g.last['gait_zero']
    assert g.last['linear_x'] == g.last['linear_y'] == g.last['angular_z'] == 0.
    assert not manager.current and not manager.latched
    assert rt.get_status()['runtime_state'] == 'IDLE'
    assert not step(rt)['ok']
    assert len([p for p in node.messages if p['operation'] == START]) == 1
    (tmp_path/'native-search-proof.json').write_text(json.dumps(dict(result=result, commands=node.messages), indent=2))


@pytest.mark.parametrize('fault', ['stop', 'receipt_expiry', 'ownership', 'uncertain'])
def test_native_fault_or_stop_never_retries_or_gets_completion(tmp_path, monkeypatch, rig, fault):
    rt, manager, requests = native_runtime(tmp_path, monkeypatch, rig)
    g, node, adapter, manager = rig
    def hook(packet):
        if packet['operation'] != START: return
        node.hook = None
        if fault == 'stop':
            rt.submit_intent(dict(intent='STOP', speech='Stop'))
        elif fault == 'receipt_expiry':
            g.clock.sleep(.251)
            g.tick()
        elif fault == 'ownership':
            # A competing producer cannot acquire the running native lease.
            refused = manager.execute(0., 0., .8, .25,
                motion_context='find_marvin_apriltag_search_supervised')
            assert refused['reason'] == 'owner_busy_or_unresolved'
            assert manager.emergency_stop()['ok']
        else:
            raise RuntimeError('Simulated uncertain native publication')
    node.hook = hook
    result = step(rt, 1.)
    assert not result['ok'] and result['proof_state'] == 'FAILED_LOCKED', result
    assert len([p for p in node.messages if p['operation'] == START]) == 1
    assert not g.last['active'] and g.last['gait_zero']
    assert not step(rt)['ok']
    assert not rt.rearm_find_marvin_live_proof(rearm=True, profile='apriltag_left_search', execute=True)['ok']
    assert len([p for p in node.messages if p['operation'] == START]) == 1
    if fault == 'stop':
        assert rt.get_status()['runtime_state'] == 'STOPPED'
        assert any(p['operation'] == EMERGENCY for p in node.messages)
