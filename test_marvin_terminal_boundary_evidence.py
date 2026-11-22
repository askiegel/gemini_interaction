"""Recorded stopped boundary evidence; fake clocks/clients, no robot access.

Original fixtures stay immutable. Lifecycle replay explicitly rebases receipt
times and camera frames onto the fake clock, never claims archived sensing live.
"""
import copy
import json
import socket
import time
from pathlib import Path

import pytest

from lidar_perception import read_lidar_state
from runtime import CognitiveRuntime
from test_find_marvin_closed_loop import motions
from test_marvin_open_space_completion import scene

RECORDS = json.loads((Path(__file__).parent /
    'test_fixtures/marvin_terminal_boundary_records.json').read_text())


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):
        raise AssertionError('Offline replay forbids network/services')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def retained_scene(tmp_path, monkeypatch, record, fault=None):
    proof = record['source_stopped_confirmation']
    bundle, flags, execute = scene(tmp_path, monkeypatch, mode='initial',
        recorded=proof['observation']['opencv_tracker'])
    runtime, behavior, robot, events, clock = bundle
    read, stop, observe = runtime.world_model.get_lidar_obstacles, robot.stop, behavior.observe_find_marvin_v2
    completion = proof['completion_lidar']
    # Exact elapsed interval from the retained completion read to terminal
    # reporting. Native identity and physical scan geometry stay unmodified.
    evaluated = (completion['received_monotonic_seconds'] + completion['effective_age_seconds']
                 - completion['age_at_receipt_seconds'])
    delay = record['terminal_monotonic_seconds'] - evaluated
    assert 0 <= delay < 1
    state = {'entry_reads': 0, 'delay': delay}

    def lidar(**kwargs):
        value = read(**kwargs)
        if not flags.get('after_camera'):
            state['entry_reads'] += 1
            value['acquisition_sequence'] = proof['lidar_sequence'] + state['entry_reads']
            native = dict(proof['bridge_scan_identity'])
            native['acquisition_sequence'] += state['entry_reads']
            native['source_stamp_ns'] += state['entry_reads']
            value['bridge_scan_identity'] = native
            return value
        final = flags.get('final_stop')
        original = proof['final_lidar'] if final else completion
        value = copy.deepcopy(original)
        value['producer_session'] = runtime.lidar_worker.session
        phase = 'final' if final else 'completion'
        state.setdefault(phase + '_evaluated', time.monotonic())
        value['received_monotonic_seconds'] = (state[phase + '_evaluated']
            - original['effective_age_seconds'] + original['age_at_receipt_seconds'])
        if not final:
            state['confirmed_scan'] = copy.deepcopy(value)
        else:
            if fault == 'stale': value['effective_age_seconds'] = .301
            if fault == 'cached': value = copy.deepcopy(state['confirmed_scan'])
            if fault == 'native_session': value['bridge_scan_identity']['producer_session'] = 'different'
            if fault == 'ambiguous_obstacle': value['local_motion_geometry']['points'].append(dict(x_m=0., y_m=.3))
            state['final_scan'] = copy.deepcopy(value)
        return value

    def final_stop():
        value = stop()
        if flags.get('after_camera'):
            flags['final_stop'] = True
            clock[0] += round(delay * 1e9)
            if fault == 'stop': value['ok'] = False
            if fault == 'stop_uncertain': value.update(ok=False, delivery_uncertain=True)
            if fault == 'camera_stale': clock[0] += 1_100_000_000
        return value

    def camera():
        value = observe()
        if len(behavior.stamps) == 2:
            preview = value['preview_result']
            if fault == 'identity': preview['identity_confirmed'] = False
            if fault == 'tracker': preview['opencv_tracker']['matched'] = False
        return value

    runtime.world_model.get_lidar_obstacles, robot.stop, behavior.observe_find_marvin_v2 = lidar, final_stop, camera
    return bundle, state, execute


@pytest.mark.parametrize('record', RECORDS, ids=lambda r:r['label'])
def test_retained_stopped_confirmation_completes_without_another_forward(tmp_path, monkeypatch, record):
    bundle, state, execute = retained_scene(tmp_path, monkeypatch, record)
    result = execute()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    assert result['safe_approach_complete'] and not result['arrived_at_marvin']
    proof = result['safe_approach_evidence']
    assert proof['camera_recheck_performed'] and proof['marvin_confirmed_forward']
    assert proof['final_lidar']['bridge_scan_identity'] == record['source_stopped_confirmation']['final_lidar']['bridge_scan_identity']
    assert not motions(bundle[3]) and result['actions_executed'] == 0
    assert len(bundle[1].stamps) == 2  # One fresh, stationary confirmation.
    if record['label'] == 'latest':
        old = read_lidar_state(proof['completion_lidar'], expected_session=bundle[0].lidar_worker.session)
        assert old['reason'] == 'stale'
        assert CognitiveRuntime._marvin_forward_collision_boundary(proof['final_lidar'], bundle[0].lidar_worker.session)


@pytest.mark.parametrize('fault', ['identity', 'tracker', 'stale', 'cached', 'native_session',
    'ambiguous_obstacle', 'stop', 'stop_uncertain', 'camera_stale'])
def test_missing_current_evidence_never_becomes_success(tmp_path, monkeypatch, fault):
    bundle, state, execute = retained_scene(tmp_path, monkeypatch, RECORDS[0], fault)
    result = execute()
    assert result['state'] == 'BLOCKED' and not result['safe_approach_complete']
    assert not result['arrived_at_marvin'] and not motions(bundle[3])
    assert result['actions_executed'] == 0
