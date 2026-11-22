"""Two-speed mission through real decoder/Bridge/C++ gate; all robot I/O fake."""
import json
import math

import pytest

from champ_heartbeat import START, HEARTBEAT, EMERGENCY
from test_apriltag_search_proof_native import native_runtime
from test_champ_heartbeat import gate, rig
from test_marvin_apriltag import frame, image


def setup_mission(tmp_path, monkeypatch, rig, *, duration=1.):
    rt, manager, requests = native_runtime(tmp_path, monkeypatch, rig)
    g, node, _, _ = rig
    behavior = rt.behavior_manager
    behavior.MARVIN_SEARCH_TURN_SECONDS = duration
    fast_count = math.ceil(math.tau/(.8*duration))
    target_after = fast_count+2
    select = behavior.set_marvin_target_mode
    pictures = [image(None), image(size=60), image(size=160)]
    def mode(value):
        select(value)
        if value == 'apriltag':
            def fetch():
                starts = [p for p in node.messages if p['operation'] == START]
                g.clock.sleep(.05)
                found = len(starts) >= target_after
                forwarded = any(p['linear_x'] for p in starts)
                return frame(pictures[2 if forwarded else 1 if found else 0], stamp=g.clock())
            behavior._marvin_apriltag_observer.fetch_frame = fetch
    behavior.set_marvin_target_mode = mode
    rt._marvin_search_yaw_sample = lambda: None
    manager.lidar_reader = manager.lidar_admission_reader = lambda: pytest.fail('SEARCH consulted LiDAR')
    return rt, fast_count


@pytest.mark.parametrize('duration', [1., .5, .25])
def test_real_native_credit_switch_and_stopped_visual_arrival(tmp_path, monkeypatch, rig, duration):
    rt, fast_count = setup_mission(tmp_path, monkeypatch, rig, duration=duration)
    g, node, _, manager = rig
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    result = rt.run_once()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    starts = [p for p in node.messages if p['operation'] == START]
    assert [p['angular_z'] for p in starts] == [.8]*fast_count + [.6]*2 + [0.]
    assert len(starts) == result['actions_executed'] == fast_count+3
    assert len({p['generation'] for p in starts}) == len(starts)
    for command, history in zip(starts, result['history']):
        action = history['result']
        raw = action['approach_result']['forward_result']
        assert raw['evidence_valid'] and raw['completed_progress_credit'] and raw['state'] == 'completed'
        assert raw['stop_certificate']['last_request_accepted'] and raw['controller_gait_zero']
        assert action['bridge_stop_confirmed'] and action['full_step_completed']
        assert raw['generation'] == command['generation'] and raw['bridge_epoch'] == manager.epoch
        assert command['deadline_ns']-command['start_ns'] == round((1. if command['linear_x'] else duration)*1e9)
    for a, b in zip(result['history'], result['history'][1:]):
        assert a['result']['approach_result']['forward_result']['stop_certificate']['evaluated_ns'] < b['result']['approach_result']['forward_result']['start_ns']
    assert result['apriltag_search']['speed_policy']['commanded_left_radians'] == pytest.approx(6.4+1.2*duration)
    assert result['stop_result']['ok'] and len(result['safe_approach_evidence']['visual_frames']) == 3
    assert g.last['gait_zero'] and not g.last['active'] and not manager.current and not manager.latched
    assert g.last['linear_x'] == g.last['linear_y'] == g.last['angular_z'] == 0.
    assert rt.get_status()['runtime_state'] == 'IDLE'
    (tmp_path/'two-speed-native-replay.json').write_text(json.dumps(dict(
        evidence_kind='offline_fake_transport_not_measured_physical_yaw', result=result,
        native_commands=node.messages), indent=2))


@pytest.mark.parametrize('at', [3, 9])
@pytest.mark.parametrize('fault', ['STOP', 'receipt_expiry', 'ownership'])
def test_native_STOP_expiration_and_owner_fences_in_both_phases(tmp_path, monkeypatch, rig, at, fault):
    rt, _ = setup_mission(tmp_path, monkeypatch, rig)
    g, node, _, manager = rig
    def hook(packet):
        if packet['operation'] != START:
            return
        count = sum(p['operation'] == START for p in node.messages)
        if count != at:
            return
        node.hook = None
        if fault == 'STOP':
            rt.submit_intent(dict(intent='STOP'))
        elif fault == 'receipt_expiry':
            g.clock.sleep(.251)
            assert not g.tick()['active']
        else:
            other = manager.execute(0., 0., packet['angular_z'], 1.,
                motion_context='find_marvin_apriltag_search_supervised')
            assert other['reason'] == 'owner_busy_or_unresolved'
            assert manager.emergency_stop()['ok']
    node.hook = hook
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    result = rt.run_once()
    assert result['state'] in {'BLOCKED', 'STOPPED'}
    starts = [p for p in node.messages if p['operation'] == START]
    assert len(starts) == at and starts[-1]['angular_z'] == (.8 if at == 3 else .6)
    assert not g.last['active'] and g.last['gait_zero']
    if result['state'] == 'BLOCKED':
        assert result['search_turns'] == at-1
        assert result['apriltag_search']['speed_policy']['commanded_left_radians'] == pytest.approx((at-1)*.8)
    if fault in {'STOP', 'ownership'}:
        # Earlier completed actions have their own normal zero STOP requests.
        # Inspect the emergency caused by this fault, after its actual START.
        interrupted_start = node.messages.index(starts[-1])
        emergency = next(i for i,p in enumerate(node.messages)
            if i > interrupted_start and p['operation'] == EMERGENCY)
        assert all(p['operation'] not in (START, HEARTBEAT) for p in node.messages[emergency+1:])
