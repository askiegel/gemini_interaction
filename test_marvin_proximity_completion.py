"""Conditional proximity goal: retained geometry, fake clocks/clients only.

Retained source stamps/identities are immutable. Receipt times are explicitly
translated onto the offline clock; no archived observation is claimed live.
"""
import copy
import gzip
import json
import socket
import time
from pathlib import Path

import pytest
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS

from runtime import CognitiveRuntime
from marvin_lidar_standoff import MARVIN_SAFE_APPROACH_DISTANCE_M, evaluate_marvin_lidar_standoff
from test_find_marvin_closed_loop import make_runtime, motions
from test_marvin_continuous_lidar_recovery import prepare

RETAINED = json.loads(gzip.decompress((Path(__file__).parent /
    'test_fixtures/marvin_proximity_retained.json.gz').read_bytes()))


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):
        raise AssertionError('Offline test forbids network/services')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def proximity_scene(tmp_path, monkeypatch, *, distance=.45, confirmed=True, retained=None, fault=None):
    bundle = make_runtime(tmp_path, monkeypatch, [(0, distance)], calibrated_arrival=False)
    r, b, robot, events, clock = bundle
    prepare(bundle, monkeypatch)
    read, observe, stop = r.world_model.get_lidar_obstacles, b.observe_find_marvin_v2, robot.stop
    state = {'final': False}

    def camera():
        value = observe()
        preview = value['preview_result']
        if retained is not None:
            tracker = copy.deepcopy(retained['observation']['opencv_tracker'])
            tracker.update(source_frame_stamp_ns=preview['source_frame_stamp_ns'],
                received_monotonic_seconds=preview['received_monotonic_seconds'])
            preview.update(opencv_tracker=tracker, bbox=tracker['bbox'])
        if fault == 'identity': preview['identity_confirmed'] = False
        if fault == 'tracker': preview['opencv_tracker']['matched'] = False
        if fault == 'camera':
            preview['received_monotonic_seconds'] -= 1.01
            preview['opencv_tracker']['received_monotonic_seconds'] -= 1.01
        return value

    def lidar(**kw):
        value = read(**kw)
        if retained is not None:
            original = retained['final_lidar'] if state['final'] else retained['completion_lidar']
            value = copy.deepcopy(original)
            value.update(producer_session=r.lidar_worker.session,
                received_monotonic_seconds=time.monotonic() - original['effective_age_seconds']
                    + original['age_at_receipt_seconds'])
        if state['final']:
            if fault == 'stale': value['received_monotonic_seconds'] -= .301
            if fault == 'advertised_stale': value['effective_age_seconds'] = .301
            if fault == 'native_session': value['bridge_scan_identity']['producer_session'] = 'other'
            if fault == 'regression': value['bridge_scan_identity']['source_stamp_ns'] = 1
            if fault == 'coverage': value['local_motion_geometry']['sectors']['rear']['valid_sample_count'] = 0
            if fault == 'worker': r.lidar_worker.session = 'other-worker'
            if fault == 'obstacle': value['local_motion_geometry']['points'].append(dict(x_m=0., y_m=.3))
        state['last_scan'] = copy.deepcopy(value)
        return value

    def final_stop():
        value = stop()
        state['final'] = True
        if fault == 'stop': value.update(ok=False, delivery_uncertain=True)
        if fault == 'owner':
            status = robot.status
            def changed():
                result = status()
                result['guarded_controller']['bridge_epoch'] = 'different'
                return result
            robot.status = changed
        if fault == 'camera_after_stop': clock[0] += 1_010_000_000
        if fault == 'cancel': r.running = False
        return value

    b.observe_find_marvin_v2, r.world_model.get_lidar_obstacles, robot.stop = camera, lidar, final_stop
    def execute():
        intent = dict(intent='FIND_OBJECT', target='Marvin', speech='offline')
        if confirmed is not None: intent['marvin_open_space_confirmed'] = confirmed
        r.submit_intent(intent)
        return r.run_once()
    return bundle, state, execute


@pytest.mark.parametrize('label', ['latest', 'v1'])
def test_retained_close_surface_completes_without_required_intrusion_or_extra_step(tmp_path, monkeypatch, label):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch, retained=RETAINED[label])
    result = execute()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    assert result['safe_approach_complete'] and not result['arrived_at_marvin']
    assert result['completion_conditional_on'] == 'operator_confirmed_open_space'
    proof = result['safe_approach_evidence']
    final = proof['final_evaluation']
    assert final['range_evidence']['bbox_surface_point_count'] >= 5
    assert final['range_evidence']['measured_distance_m'] < .60
    assert not motions(bundle[3]) and result['actions_executed'] == 0
    assert len(bundle[1].stamps) == 1  # No duplicate identity window.
    assert bundle[3][-1] == 'stop'
    assert not proof['motion_authorized'] and not proof['boundary_object_identity_verified']
    if label == 'latest':
        # This retained surface is outside the new 0.30m protected capsule.
        # Completion still occurs while stopped, without
        # attempting another forward action to obtain a boundary refusal.
        assert not CognitiveRuntime._marvin_forward_collision_boundary(
            final['completion_lidar'], bundle[0].lidar_worker.session)
    assert bundle[0].get_status()['runtime_state'] == 'IDLE'


@pytest.mark.parametrize('distance,success', [(.45, True), (.499, True), (.50001, False), (.7, False)])
def test_raw_base_range_goal_not_uncertainty_subtracted(tmp_path, monkeypatch, distance, success):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch, distance=distance)
    if not success:
        # A far target must remain eligible for guarded pursuit, not completion.
        r, b = bundle[:2]
        observation = r._observe_find_marvin_v2()
        snapshot = r.world_model.get_lidar_obstacles()
        evidence = r._marvin_proximity_evidence(observation, snapshot, r.lidar_worker.session)
        assert not evidence['ok'] and evidence['reason'] == 'find_marvin_proximity_not_reached'
        assert r._marvin_v2_motion_clearance(observation['opencv_tracker'], snapshot)['ok']
        assert not motions(bundle[3])
    else:
        assert execute()['state'] == 'SAFE_APPROACH_COMPLETE'
    assert MARVIN_SAFE_APPROACH_DISTANCE_M == .60


@pytest.mark.parametrize('fault', ['stale', 'advertised_stale', 'native_session', 'regression',
    'coverage', 'worker', 'obstacle', 'stop', 'owner', 'camera_after_stop', 'cancel'])
def test_final_evidence_or_stop_uncertainty_cannot_complete(tmp_path, monkeypatch, fault):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch, retained=RETAINED['latest'], fault=fault)
    result = execute()
    assert result['state'] != 'SAFE_APPROACH_COMPLETE', result
    assert not result['safe_approach_complete'] and not result['arrived_at_marvin']
    assert not motions(bundle[3]) and result['actions_executed'] == 0
    assert bundle[3][-1] == 'stop'


@pytest.mark.parametrize('fault', ['identity', 'tracker', 'camera'])
def test_fresh_identity_and_tracking_are_required(tmp_path, monkeypatch, fault):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch, fault=fault)
    r = bundle[0]
    observation = r._observe_find_marvin_v2()
    evidence = r._marvin_proximity_evidence(observation, r.world_model.get_lidar_obstacles(), r.lidar_worker.session)
    assert not evidence['ok'] and not motions(bundle[3])


@pytest.mark.parametrize('kind', ['single', 'duplicates', 'side', 'bbox_continuation', 'footprint'])
def test_unrelated_or_unsupported_returns_are_not_marvin(tmp_path, monkeypatch, kind):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch)
    r = bundle[0]
    obs = r._observe_find_marvin_v2()
    snapshot = r.world_model.get_lidar_obstacles()
    points = snapshot['local_motion_geometry']['points']
    if kind in {'single', 'duplicates'}:
        points[:] = [p for p in points if p['x_m'] != .55]
        points.extend([dict(x_m=.55, y_m=0.)] * (1 if kind == 'single' else 10))
    elif kind == 'side': points.append(dict(x_m=0., y_m=.3))
    elif kind == 'footprint': points.append(dict(x_m=.1, y_m=0.))
    else:
        # Same close surface extends past the box: cannot identify it as Marvin.
        points.append(dict(x_m=.55, y_m=.08))
    assert not r._marvin_proximity_evidence(obs, snapshot, r.lidar_worker.session)['ok']
    assert not motions(bundle[3])


@pytest.mark.parametrize('pixels,allowed', [(-193,False),(-192,True),(0,True),(192,True),(193,False)])
def test_existing_central_sixty_percent_is_unchanged(tmp_path, monkeypatch, pixels, allowed):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch)
    r = bundle[0]
    obs = r._observe_find_marvin_v2()
    # Move the box and project a coherent surface into that same region.
    box = obs['opencv_tracker']['bbox']
    box.update(x1=box['x1']+pixels,x2=box['x2']+pixels)
    snapshot = r.world_model.get_lidar_obstacles()
    from test_find_marvin_closed_loop import CALIBRATION
    for p in snapshot['local_motion_geometry']['points']:
        if p['x_m'] == .55:
            p['y_m'] -= pixels * (.55-CALIBRATION['x_m']) / CALIBRATION['fx_pixels']
    result = r._marvin_proximity_evidence(obs, snapshot, r.lidar_worker.session)
    assert result['ok'] is allowed, result


def test_completed_actions_and_tracking_episode_survive_until_goal(tmp_path, monkeypatch):
    bundle = make_runtime(tmp_path, monkeypatch, [(0, .8),(0, .7),(0, .45)], calibrated_arrival=False)
    r, b, robot, events, clock = bundle
    prepare(bundle, monkeypatch)
    r.submit_intent(dict(intent='FIND_OBJECT', target='Marvin', marvin_open_space_confirmed=True))
    result = r.run_once()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    assert result['actions_executed'] == result['completed_forward_actions'] == 2
    assert motions(events) == [('forward', FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS)] * 2
    assert len(b.stamps) == 3 and b.identity_sources[-1] == 'marvin_locked_tracker_continuity'
    assert not result['lidar_recovery_history'] and not result['reacquisition_history']
    assert events[-1] == 'stop' and r.get_status()['runtime_state'] == 'IDLE'


@pytest.mark.parametrize('confirmed', [False, None])
def test_proximity_cannot_replace_mission_authorization(tmp_path, monkeypatch, confirmed):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch, confirmed=confirmed)
    r, b, robot, events, clock = bundle
    # Cancel after the independently guarded fake action, so the test cannot
    # fabricate an automatic terminal completion from proximity alone.
    robot.on_motion = lambda: r.submit_intent(dict(intent='STOP', speech='offline cancellation'))
    result = execute()
    assert not result.get('safe_approach_complete') and not result.get('arrived_at_marvin')
    assert not motions(events)  # Goal candidate stays stopped without completion authorization.
    assert events[-1] == 'stop'


@pytest.mark.parametrize('radius,allowed', [(.60,True),(.600001,False)])
def test_inclusive_goal_requires_multiple_unique_close_rays(tmp_path, monkeypatch, radius, allowed):
    import math
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch)
    r = bundle[0]
    obs = r._observe_find_marvin_v2()
    scan = r.world_model.get_lidar_obstacles()
    points = scan['local_motion_geometry']['points']
    points[:] = [p for p in points if p['x_m'] != .55]
    # Round inward by one representable float when constructing the arc;
    # production comparison remains exactly <= .60 without a tolerance.
    points.extend(dict(x_m=math.nextafter(math.sqrt(radius*radius-y*y), 0.),y_m=y)
        for y in (-.02,-.01,0.,.01,.02))
    assert r._marvin_proximity_evidence(obs, scan, r.lidar_worker.session)['ok'] is allowed


def test_one_close_ray_with_other_returns_beyond_goal_does_not_complete(tmp_path, monkeypatch):
    bundle, state, execute = proximity_scene(tmp_path, monkeypatch)
    r = bundle[0]
    obs = r._observe_find_marvin_v2()
    scan = r.world_model.get_lidar_obstacles()
    points = scan['local_motion_geometry']['points']
    points[:] = [p for p in points if p['x_m'] != .55]
    points.extend(dict(x_m=.64,y_m=y) for y in (-.02,-.01,0.,.01,.02))
    points.append(dict(x_m=.55,y_m=0.))
    assert not r._marvin_proximity_evidence(obs, scan, r.lidar_worker.session)['ok']
