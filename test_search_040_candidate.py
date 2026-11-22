"""Offline speed evaluation against the unchanged, deployed Bridge contract.

Cognitive continuation fixtures simulate accepting commands. They do not prove
that this Bridge accepts 0.80 rad/s, nor any physical yaw/stopping performance.
"""
import hashlib
import importlib.util
import json
import os
import sys
from pathlib import Path

import pytest
from behavior_manager import BehaviorManager
from test_apriltag_display_only_mission import demo_bundle
from test_find_marvin_closed_loop import motions
from test_marvin_apriltag import offline


def bridge_contract():
    root = Path(os.environ['MAYDAY_VERIFIED_BRIDGE_SOURCE'])
    identity = json.loads(Path(os.environ['MAYDAY_BRIDGE_CONTRACT_IDENTITY']).read_text())
    source = root / 'champ_heartbeat.py'
    assert hashlib.sha256(source.read_bytes()).hexdigest() == identity['champ_heartbeat_sha256']
    spec = importlib.util.spec_from_file_location('unchanged_verified_bridge_contract', source)
    module = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(root))
    try:
        spec.loader.exec_module(module)
    finally:
        sys.path.pop(0)

    class NoTransport:
        def __getattr__(self, name):
            raise AssertionError('Refused candidate must not access native transport: '+name)

    return module.HeartbeatCommands(NoTransport(), 'offline-host', epoch='offline-owner')


def test_only_search_speed_changes_existing_movement_constants():
    b = BehaviorManager
    assert b.MARVIN_SEARCH_TURN_SPEED == .25
    assert b.MARVIN_APRILTAG_SEARCH_TURN_SPEED == .80
    assert b.MARVIN_SEARCH_TURN_SECONDS == 1.
    assert b.MARVIN_CENTERING_TURN_SPEED == .25
    assert b.MARVIN_CENTERING_TURN_DURATION == .25
    assert b.FIND_APPROACH_FORWARD_SPEED == .15
    assert b.FIND_APPROACH_FORWARD_SECONDS == 1.
    assert b.SEARCH_TURN_SPEED == .30  # Unrelated search stays unchanged.


@pytest.mark.parametrize('yaw', [.80, -.80])
def test_deployed_bridge_refuses_faster_demo_turn_before_native_transport(yaw):
    gate = bridge_contract()
    result = gate.execute(0., 0., yaw, 1., motion_context='find_marvin_apriltag_supervised')
    assert result['state'] == 'refused'
    assert result['reason'] == 'unsupported_demo_command'
    assert result['transport_attempted'] is False
    assert result['completed_progress_credit'] is False
    assert gate.current is None and gate.generation == 0


@pytest.mark.parametrize('x,yaw', [(0., .25), (0., -.25), (.15, 0.)])
def test_existing_alignment_and_forward_pass_same_whitelist_without_bypassing_ownership(x, yaw):
    gate = bridge_contract()
    gate.current = object()  # An occupied owner must still refuse accepted axes.
    result = gate.execute(x, 0., yaw, 1., motion_context='find_marvin_apriltag_supervised')
    assert result['reason'] == 'owner_busy_or_unresolved'
    assert result['transport_attempted'] is False
    assert result['completed_progress_credit'] is False


def test_new_search_refused_by_old_bridge_without_retry_or_action_credit(tmp_path, monkeypatch):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch, absent=True)
    native = bridge_contract()
    previous = rt.robot_client._request
    attempts = []
    def transport(method, path, payload=None):
        if path != '/motion':
            return previous(method, path, payload)
        result = native.execute(payload['linear_x'], payload.get('linear_y', 0.),
            payload['angular_z'], payload['duration'], motion_context=payload.get('motion_context'))
        attempts.append(dict(payload=payload.copy(), result=result.copy()))
        return result
    rt.robot_client._request = transport
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    result = rt.run_once()
    # Paired deployment is required: old Bridge refuses the new explicit context.
    assert len(attempts) == 1
    assert attempts[0]['payload']['motion_context'] == 'find_marvin_apriltag_search_supervised'
    assert attempts[0]['result']['reason'] == 'unsupported_demo_command'
    assert not motions(events)
    assert result['state'] == 'BLOCKED'
    assert result['search_turns'] == result['actions_executed'] == 0
    assert result['completed_forward_actions'] == 0
    assert result['stop_result']['ok']
    assert rt.get_status()['active_mission'] is None
    (tmp_path/'actual-bridge-candidate-refusal.json').write_text(json.dumps(dict(
        attempts=attempts, state=result['state'], reason=result['reason'],
        actions=result['actions_executed'], stop=result['stop_result']), indent=2))
