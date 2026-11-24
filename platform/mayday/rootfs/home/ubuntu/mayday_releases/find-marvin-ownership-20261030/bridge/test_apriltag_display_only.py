"""Offline: actual handler/Bridge, serialized ROS messages and native C++ gate.
No ROS initialization, network, services, or actuator interfaces.
"""
import copy
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest
from champ_heartbeat import START, HEARTBEAT, STOP, EMERGENCY
from lidar_telemetry import LidarTelemetry
from test_champ_heartbeat import gate, rig, clear_lidar
from test_champ_heartbeat_http import handlers
from test_continuous_lidar_safety import no_network, message

CONTEXT = 'find_marvin_apriltag_supervised'
AXES = [(.15, 0., 0.), (0., 0., .25), (0., 0., -.25)]
FAULTS = ['intrusion', 'swept_path', 'stale', 'missing', 'coverage', 'invalid',
          'frozen', 'cache_busy', 'exception']


def reader(g, fault):
    frozen = clear_lidar(g.clock)
    def read():
        if fault == 'exception': raise TimeoutError('offline LiDAR unavailable')
        if fault == 'cache_busy': return dict(available=False, reason='active_lidar_cache_busy')
        s = copy.deepcopy(frozen) if fault == 'frozen' else clear_lidar(g.clock)
        if fault in {'intrusion', 'swept_path'}: s['scan']['ranges'] = [.10] * 80
        elif fault == 'stale': s['age_seconds'] = .301
        elif fault == 'missing': s['available'] = False
        elif fault == 'coverage': s['scan']['ranges'] = [None] * 80
        elif fault == 'invalid': s['scan']['frame_id'] = 'untrusted'
        elif fault == 'frozen': s['age_seconds'] = g.clock()/1e9 - s['received_monotonic_seconds']
        return s
    return read


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('fault', FAULTS)
@pytest.mark.parametrize('active', [False, True])
def test_demo_does_not_read_or_veto_on_prestart_or_active_lidar(rig, axes, fault, active):
    g, n, _, m = rig
    ns, req = handlers(m)
    start = g.clock(); bad = reader(g, fault); reads = []
    def scan():
        reads.append(g.clock())
        return clear_lidar(g.clock) if active and g.clock()-start < 90_000_000 else bad()
    m.lidar_reader = m.lidar_admission_reader = scan
    req.body = dict(zip(('linear_x', 'linear_y', 'angular_z'), axes), duration=1., motion_context=CONTEXT)
    out, status = ns['motion']()
    assert status == 200 and out['completed_progress_credit'] and out['controller_gait_zero'], out
    assert out['lidar_safety']['mode'] == 'display_only' and out['last_verified_lidar'] is None
    assert not reads
    assert n.messages[-1]['operation'] == STOP and not g.last['active'] and g.last['gait_zero']
    assert len({p['deadline_ns'] for p in n.messages if p['operation'] in (START, HEARTBEAT)}) == 1
    # The mode cannot leak into the next ordinary command.
    req.body.pop('motion_context'); m.lidar_reader = m.lidar_admission_reader = bad
    protected, status = ns['motion']()
    assert status != 200 and not protected['completed_progress_credit'], protected
    assert protected['reason'].startswith('active_lidar_')


@pytest.mark.parametrize('axes,duration,context', [
    ((.15, 0., 0.), 1.001, CONTEXT), ((.16, 0., 0.), 1., CONTEXT),
    ((-.1, 0., 0.), .5, CONTEXT), ((0., .08, 0.), .5, CONTEXT),
    ((0., 0., .3), .5, CONTEXT), ((.15, 0., 0.), .5, 'apriltag'),
    ((.15, 0., 0.), .5, True), ((.15, 0., 0.), .5, {}),
])
def test_demo_context_is_exact_and_only_allows_existing_bounded_demo_commands(rig, axes, duration, context):
    g, n, _, m = rig
    out = m.execute(*axes, duration, motion_context=context)
    assert out['state'] == 'refused' and not n.messages and not g.last['active']


@pytest.mark.parametrize('fault', ['emergency', 'owner', 'stop_uncertain', 'status_lost'])
def test_display_only_keeps_emergency_ownership_and_stop_uncertainty_fences(rig, fault):
    g, n, a, m = rig
    m.lidar_reader = lambda: pytest.fail('Demo consulted LiDAR')
    if fault == 'stop_uncertain': n.fail = lambda p: p['operation'] == STOP
    def hook(p):
        if p['operation'] != START: return
        n.hook = None
        if fault == 'emergency': assert m.emergency_stop()['ok']
        elif fault == 'owner':
            out = m.execute(0., 0., .25, .5, motion_context=CONTEXT)
            assert out['reason'] == 'owner_busy_or_unresolved'
        elif fault == 'status_lost': a.snapshot = lambda: (None, None)
    n.hook = hook
    out = m.execute(.15, 0., 0., 1., motion_context=CONTEXT)
    assert bool(out['completed_progress_credit']) == (fault == 'owner'), out
    assert not g.last['active']
    if fault == 'emergency':
        i = next(i for i, p in enumerate(n.messages) if p['operation'] == EMERGENCY)
        assert all(p['operation'] not in (START, HEARTBEAT) for p in n.messages[i+1:])
    if fault in {'stop_uncertain', 'status_lost'}:
        assert m.latched
        assert m.execute(.15, 0., 0., .5, motion_context=CONTEXT)['reason'] == 'owner_busy_or_unresolved'


@pytest.mark.parametrize('expiry', ['deadline', 'receipt'])
def test_demo_native_controller_expires_without_bridge_completion(rig, expiry):
    g, n, _, m = rig
    observed = []
    def hook(p):
        if not observed and ((expiry == 'receipt' and p['operation'] == START)
                or (expiry == 'deadline' and p['operation'] == HEARTBEAT
                    and p['deadline_ns'] - g.clock() < 100_000_000)):
            g.clock.sleep(.25 if expiry == 'receipt' else (p['deadline_ns'] - g.clock())/1e9)
            observed.append(g.tick())
    n.hook = hook
    m.execute(.15, 0., 0., 1., motion_context=CONTEXT)
    assert observed and not observed[0]['active'] and observed[0]['gait_zero']
    assert observed[0]['reason'] == ('command_deadline_expired' if expiry == 'deadline' else 'command_receipt_expired')


def test_zero_command_still_uses_emergency_stop_even_with_demo_context(rig):
    g, n, _, m = rig
    ns, req = handlers(m)
    req.body = dict(linear_x=0., duration=1., motion_context=CONTEXT)
    out, status = ns['motion']()
    assert status == 200 and out['ok'] and not g.last['active']
    assert n.messages[-1]['operation'] == EMERGENCY
    assert not any(p['operation'] == START for p in n.messages)


def test_display_scan_cache_and_actual_get_handler_advance_during_demo(rig):
    g, n, _, m = rig
    cache = LidarTelemetry(monotonic_clock=lambda: g.clock()/1e9)
    cache.update(message(100))
    # Extract only the read-only handler; importing app would start ROS.
    tree = ast.parse(Path('app.py').read_text())
    f = next(f for f in tree.body if isinstance(f, ast.FunctionDef) and f.name == 'lidar_status')
    f.decorator_list = []
    class Response(dict):
        headers = {}
    ns = dict(lidar_telemetry=cache, jsonify=lambda value: Response(value), now_iso=lambda: 'offline')
    exec(compile(ast.fix_missing_locations(ast.Module(body=[f], type_ignores=[])), 'app.py', 'exec'), ns)
    first, code = ns['lidar_status']()
    assert code == 200
    def hook(p):
        if p['operation'] == HEARTBEAT:
            cache.update(message(100 + len(n.messages)))
    n.hook = hook
    m.lidar_reader = lambda: pytest.fail('Demo touched collision cache')
    out = m.execute(.15, 0., 0., 1., motion_context=CONTEXT)
    second, code = ns['lidar_status']()
    assert code == 200
    assert out['ok']
    assert second['telemetry']['acquisition_sequence'] > first['telemetry']['acquisition_sequence']
    assert second['telemetry']['source_stamp_ns'] > first['telemetry']['source_stamp_ns']
    assert second['telemetry']['scan']['ranges']
