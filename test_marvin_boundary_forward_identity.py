"""Original camera/blocker and stopped V1 evidence; bounded fake clients only."""
import ast
import copy
import json
import math
import socket
from pathlib import Path

import pytest
import runtime as runtime_module
from runtime import CognitiveRuntime
from marvin_lidar_standoff import project_base_point_to_camera_x
from test_find_marvin_closed_loop import motions
from test_marvin_open_space_completion import scene
from test_marvin_terminal_boundary_evidence import RECORDS, retained_scene

RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/marvin_2c2e0090_boundary_identity.json').read_text())
OBS = RETAINED['boundary']['observation']
POINT = OBS['arrival']['association_forward_probe']['violating_point']


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def deny(*args, **kwargs):
        raise AssertionError('Offline validation forbids network/services')
    monkeypatch.setattr(socket.socket, 'connect', deny)
    monkeypatch.setattr('subprocess.Popen', deny)


def boundary_scene(tmp_path, monkeypatch, *, fault=None, baseline_source=None):
    tracker = copy.deepcopy(OBS['opencv_tracker'])
    if fault == 'unrelated_box':
        tracker.update(bbox=dict(x1=200, y1=40, x2=350, y2=187), horizontal_error=-45.)
    bundle, flags, execute = scene(tmp_path, monkeypatch, mode='initial',
        point=(POINT['x_m'], POINT['y_m']), recorded=tracker,
        extra_point=(.49, .13) if fault == 'unrelated_return' else None,
        sensor_fault={'stale_scan':'stale', 'cached_scan':'frozen'}.get(fault))
    rt, behavior, robot, events, clock = bundle
    rt.marvin_camera_model = copy.deepcopy(RETAINED['calibration'])
    if fault == 'calibration': rt.marvin_camera_model['x_m'] = 999.
    if fault == 'resolution': rt.marvin_camera_model['image_width'] += 1
    camera = behavior.observe_find_marvin_v2
    def observe():
        value = camera()
        if flags.get('after_camera'):
            preview = value['preview_result'];tracked = preview['opencv_tracker']
            if fault == 'identity': preview['identity_confirmed'] = False
            if fault == 'source': preview['identity_source'] = 'unverified'
            if fault == 'tracker': tracked['matched'] = False
            if fault == 'quality': tracked['quality'] = .79
            if fault == 'camera_stale':
                preview['received_monotonic_seconds'] -= 1.01
                tracked['received_monotonic_seconds'] -= 1.01
            if fault == 'duplicate_identity': preview['identity_source_frame_stamp_ns'] = behavior.stamps[0]
        return value
    behavior.observe_find_marvin_v2 = observe
    stop = robot.stop
    def stopped():
        value = stop()
        if fault == 'stop_uncertain': value.update(ok=False, delivery_uncertain=True)
        if flags.get('after_camera'):
            flags['final_stop'] = True
            if fault == 'terminal_stop': value.update(ok=False, delivery_uncertain=True)
        return value
    robot.stop = stopped
    read = rt.world_model.get_lidar_obstacles
    def lidar(**kwargs):
        value = read(**kwargs)
        if flags.get('final_stop') and fault == 'terminal_unrelated':
            value['local_motion_geometry']['points'].append(dict(x_m=.49, y_m=.13))
        return value
    rt.world_model.get_lidar_obstacles = lidar
    if baseline_source:
        tree = ast.parse(Path(baseline_source).read_text())
        node = next(n for n in ast.walk(tree)if isinstance(n, ast.FunctionDef)
            and n.name == '_wait_for_marvin_blocked_route')
        ns = dict(vars(runtime_module))
        exec(compile(ast.fix_missing_locations(ast.Module(body=[node], type_ignores=[])), '<original-boundary-wait>', 'exec'), ns)
        rt._wait_for_marvin_blocked_route = ns[node.name].__get__(rt)
    return bundle, flags, execute


def test_original_identity_was_fresh_but_rejected_by_legacy_centering():
    t = OBS['opencv_tracker']
    assert OBS['identity_confirmed'] and OBS['identity_source'] == 'gemini_marvin_candidate_selection'
    assert RETAINED['camera_source_floor'] < OBS['identity_source_frame_stamp_ns'] < OBS['source_frame_stamp_ns']
    assert 0 <= RETAINED['stopped_monotonic_seconds'] - OBS['received_monotonic_seconds'] < 1
    assert t['active'] and t['matched'] and t['quality'] >= max(.8, t['threshold'])
    assert 50 < abs(t['horizontal_error']) <= .30 * t['image_width']
    projected = project_base_point_to_camera_x(POINT, RETAINED['calibration'])
    assert projected == pytest.approx(399.26293389194313)
    assert t['bbox']['x1'] <= projected <= t['bbox']['x2']
    assert RETAINED['controller_zero']['gait_zero'] and not RETAINED['controller_zero']['active']


def test_compatible_fresh_boundary_completes_without_moving(tmp_path, monkeypatch):
    bundle, flags, execute = boundary_scene(tmp_path, monkeypatch)
    result = execute()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    assert result['completion_conditional_on'] == 'operator_confirmed_open_space'
    proof = result['safe_approach_evidence']
    assert proof['fresh_identity_verified'] and proof['forward_band_verified']
    assert proof['range_evidence']['ok'] and proof['camera_recheck_performed']
    assert not proof['boundary_object_identity_verified'] and not proof['motion_authorized']
    assert not result['arrived_at_marvin'] and result['actions_executed'] == 0
    assert not motions(bundle[3]) and len(bundle[1].stamps) == 2
    assert bundle[0]._marvin_alignment_observation is None


@pytest.mark.parametrize('fault', ['identity', 'source', 'tracker', 'quality', 'camera_stale',
    'duplicate_identity', 'unrelated_box', 'unrelated_return', 'calibration', 'resolution',
    'stale_scan', 'cached_scan', 'stop_uncertain', 'terminal_stop', 'terminal_unrelated'])
def test_missing_or_ambiguous_evidence_stays_stopped(tmp_path, monkeypatch, fault):
    bundle, flags, execute = boundary_scene(tmp_path, monkeypatch, fault=fault)
    result = execute()
    assert result['state'] in {'BLOCKED', 'REVERIFY_REQUIRED'}
    assert not result['safe_approach_complete'] and not result['arrived_at_marvin']
    assert not motions(bundle[3]) and result['actions_executed'] == 0
    if fault in {'unrelated_box', 'unrelated_return', 'calibration'}:
        assert result['reason'] == 'find_marvin_blocked_wait_exhausted'
        assert any(row['reason'] in {'find_marvin_proximity_surface_unverified',
            'find_marvin_proximity_obstacle_ambiguity'}
            for row in result['collision_boundary_observations'])


def test_v1_exact_stopped_scans_still_complete(tmp_path, monkeypatch):
    record = next(r for r in RECORDS if r['label'] == 'v1')
    bundle, state, execute = retained_scene(tmp_path, monkeypatch, record)
    result = execute()
    assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    proof = result['safe_approach_evidence']
    assert proof['range_evidence']['ok']
    assert proof['final_lidar']['bridge_scan_identity'] == record['source_stopped_confirmation']['final_lidar']['bridge_scan_identity']
    assert not motions(bundle[3]) and result['actions_executed'] == 0


@pytest.mark.parametrize('point', [dict(x_m=.5, y_m=-.05), dict(x_m=.5, y_m=.05),
    dict(x_m=-.5, y_m=0.), dict(x_m=.081299, y_m=0.)])
def test_shared_projection_preserves_existing_calibrated_math(point):
    m = RETAINED['calibration'];yaw = math.radians(m['yaw_degrees'])
    dx,dy = point['x_m'] - m['x_m'],point['y_m'] - m['y_m']
    forward = math.cos(yaw)*dx + math.sin(yaw)*dy
    lateral = -math.sin(yaw)*dx + math.cos(yaw)*dy
    expected = m['cx_pixels'] - m['fx_pixels']*lateral/forward if forward > 0 else None
    assert project_base_point_to_camera_x(point,m) == expected


def test_camera_boundary_projection_uses_actual_image_dimensions(tmp_path, monkeypatch):
    bundle, flags, execute = boundary_scene(tmp_path, monkeypatch)
    result = execute();proof = result['safe_approach_evidence']
    tracker = copy.deepcopy(proof['observation']['opencv_tracker'])
    model = copy.deepcopy(RETAINED['calibration'])
    for k in ['image_width', 'center_x', 'horizontal_error']: tracker[k] *= 2
    for k in ['x1', 'x2']: tracker['bbox'][k] *= 2
    for k in ['image_width', 'cx_pixels', 'fx_pixels']: model[k] *= 2
    assert bundle[0]._marvin_forward_collision_boundary(proof['final_lidar'], bundle[0].lidar_worker.session,
        tracker=tracker, camera_model=model)
    model['image_width'] = 640
    assert not bundle[0]._marvin_forward_collision_boundary(proof['final_lidar'], bundle[0].lidar_worker.session,
        tracker=tracker, camera_model=model)


@pytest.mark.parametrize('error', [-193., -192., 192., 193.])
def test_stationary_confirmation_obeys_existing_forward_band(tmp_path, monkeypatch, error):
    tracker = copy.deepcopy(OBS['opencv_tracker']);center = 320 + error
    tracker.update(center_x=center, horizontal_error=error,
        bbox=dict(x1=center-94, y1=40, x2=center+94, y2=187))
    m = RETAINED['calibration']
    x = .488  # All four synthetic surfaces must actually enter the protected capsule.
    y = (m['cx_pixels']-center)/m['fx_pixels'] * (x-m['x_m'])
    bundle, flags, execute = scene(tmp_path, monkeypatch, mode='initial', point=(x,y), recorded=tracker)
    result = execute()
    assert not motions(bundle[3]) and result['actions_executed'] == 0
    if abs(error) <= 192:
        assert result['state'] == 'SAFE_APPROACH_COMPLETE', result['reason']
    else:
        assert result['state'] == 'BLOCKED'
        assert result['reason'] == 'find_marvin_blocked_wait_exhausted'
        assert any(row['reason'] == 'find_marvin_proximity_forward_bearing_unverified'
            for row in result['collision_boundary_observations'])
