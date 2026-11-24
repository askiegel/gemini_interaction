"""Offline pre-START handoff replay; real native watchdog, no ROS participant."""
import ast
import importlib
from pathlib import Path
import subprocess
import threading
import types

import pytest

from champ_heartbeat import START, STOP
from test_champ_heartbeat import gate, rig
from test_champ_heartbeat_http import handlers
from test_continuous_lidar_safety import AXES, message, no_network


@pytest.fixture(params=['deployed', 'candidate'])
def cache_source(request):
    if request.param == 'candidate':
        return importlib.import_module('lidar_telemetry')
    module = types.ModuleType('deployed_cache_857d696')
    source = subprocess.check_output(
        ['git', 'show', '857d696cea3863c479fa1455923dba8e77a20523:lidar_telemetry.py'],
        text=True)
    exec(compile(source, 'deployed-lidar_telemetry.py', 'exec'), module.__dict__)
    return module


class ScheduledHandoff:
    """Deterministic scheduling-delay model, not a real-time guarantee.

    One mutex becomes available after 2.5 ms; a shorter wait fails. Oversleep
    separately models Python resumption after acquisition/timeout.
    """
    def __init__(self, clock, delay=.0025, oversleep=0.):
        self.clock, self.delay, self.oversleep = clock, delay, oversleep
        self.calls = []
        self.raw = threading.Lock()

    def acquire(self, *, timeout):
        self.calls.append(timeout)
        delay, self.delay = self.delay, 0.
        self.clock.sleep(min(delay, timeout) + self.oversleep)
        if delay > timeout:
            return False
        return self.raw.acquire(timeout=timeout)

    def release(self):
        self.raw.release()


def wire(source, rig):
    g, node, adapter, manager = rig
    cache = source.LidarTelemetry(monotonic_clock=lambda: g.clock()/1e9)
    cache.update(message(100))
    manager.lidar_reader = cache.snapshot
    manager.lidar_admission_reader = getattr(cache, 'admission_snapshot', None)
    return cache, manager


def motion(manager, axes):
    ns, request = handlers(manager)
    request.body = dict(linear_x=axes[0], linear_y=axes[1], angular_z=axes[2], duration=.1)
    return ns['motion']()


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('phase', ['initial', 'final_pre_start', 'active'])
def test_short_handoff_before_after_actual_handlers(cache_source, rig, axes, phase):
    g, node, adapter, _ = rig
    cache, manager = wire(cache_source, rig)
    delay = ScheduledHandoff(g.clock)
    if phase == 'initial':
        cache._lock = delay
    elif phase == 'active':
        node.hook = lambda p: setattr(cache, '_lock', delay) if p['operation'] == START else None
    else:
        read = manager.lidar_admission_reader or manager.lidar_reader
        calls = []
        def admission():
            calls.append(1)
            if len(calls) == 2:
                cache._lock = delay
            return read()
        manager.lidar_admission_reader = admission
    result, status = motion(manager, axes)
    improved = cache_source.__name__ == 'lidar_telemetry' and phase != 'active'
    assert delay.calls[0] == (.005 if improved else .001)
    if improved:
        assert status == 200 and result['state'] == 'completed'
        assert result['completed_progress_credit'] and result['controller_gait_zero']
        packets = [p for p in node.messages if p['operation'] == START]
        assert len(packets) == 1
        assert packets[0]['deadline_ns'] - packets[0]['start_ns'] == 100_000_000
    else:
        assert status == (503 if phase == 'active' else 409)
        assert result['reason'] == 'active_lidar_cache_busy'
        assert not result['completed_progress_credit']
        assert result['transport_attempted'] is (phase == 'active')
        if phase == 'active':
            assert node.messages[-1]['operation'] == STOP
            assert result['stop_certificate']['last_request_accepted']
            assert result['controller_gait_zero']
        else:
            # The final gate follows an allowed zero-only native SYNC.
            assert not any(p['operation'] == START for p in node.messages)
    assert not manager.latched and not g.last['active']


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('phase', ['initial', 'active'])
def test_prolonged_contention_still_refuses_or_stops(rig, axes, phase):
    import lidar_telemetry as source
    g, node, adapter, _ = rig
    cache, manager = wire(source, rig)
    delay = ScheduledHandoff(g.clock, delay=.050)
    if phase == 'initial':
        cache._lock = delay
    else:
        node.hook = lambda p: setattr(cache, '_lock', delay) if p['operation'] == START else None
    result, status = motion(manager, axes)
    assert delay.calls[0] == (.005 if phase == 'initial' else .001)
    assert status == (409 if phase == 'initial' else 503)
    assert result['reason'] == 'active_lidar_cache_busy'
    assert not result['completed_progress_credit'] and not manager.latched
    assert not g.last['active']
    if phase == 'initial':
        assert not node.messages
    else:
        assert result['controller_gait_zero'] and result['stop_certificate']['last_request_accepted']


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('initial_age,oversleep', [(.298, 0.), (0., .301)])
def test_admission_handoff_never_extends_scan_lifetime(rig, axes, initial_age, oversleep):
    import lidar_telemetry as source
    g, node, adapter, _ = rig
    cache, manager = wire(source, rig)
    receipt, stamp, seq = cache._received_monotonic, cache._source_stamp_ns, cache._acquisition_sequence
    g.clock.sleep(initial_age)
    cache._lock = ScheduledHandoff(g.clock, oversleep=oversleep)
    result, status = motion(manager, axes)
    assert status == 409 and result['reason'] == 'active_lidar_stale'
    assert not result['transport_attempted'] and not result['completed_progress_credit']
    assert not node.messages and not manager.latched
    assert (cache._received_monotonic, cache._source_stamp_ns, cache._acquisition_sequence) == (receipt, stamp, seq)


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('fault', ['missing', 'stale', 'frozen', 'obstacle'])
def test_admission_reader_retains_all_sensor_refusals(rig, axes, fault):
    import lidar_telemetry as source
    g, node, adapter, _ = rig
    cache, manager = wire(source, rig)
    if fault == 'missing':
        cache = source.LidarTelemetry(monotonic_clock=lambda: g.clock()/1e9)
        manager.lidar_admission_reader = cache.admission_snapshot
    elif fault in ('stale', 'frozen'):
        g.clock.sleep(.301)
        if fault == 'frozen':
            cache.update(message(100))
    else:
        blocked = message(101)
        blocked.ranges = [.28] * 80
        cache.update(blocked)
    result, status = motion(manager, axes)
    reason = 'active_lidar_unavailable' if fault == 'missing' else (
        'active_lidar_intrusion' if fault == 'obstacle' else 'active_lidar_stale')
    assert status == 409 and result['reason'] == reason
    assert not result['transport_attempted'] and not result['completed_progress_credit']
    assert not node.messages and not manager.latched


def test_pre_start_reader_used_only_before_start_and_app_wires_both(rig):
    g, node, adapter, manager = rig
    original = manager.lidar_reader
    reads = []
    def admission():
        assert not any(p['operation'] == START for p in node.messages)
        reads.append('admission')
        return original()
    def active():
        assert any(p['operation'] == START for p in node.messages)
        reads.append('active')
        return original()
    manager.lidar_admission_reader, manager.lidar_reader = admission, active
    assert motion(manager, AXES[0])[1] == 200
    assert reads[:2] == ['admission', 'admission'] and set(reads[2:]) == {'active'}
    tree = ast.parse(Path('app.py').read_text())
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and
             isinstance(n.func, ast.Name) and n.func.id == 'HeartbeatCommands']
    assert len(calls) == 1
    keywords = {k.arg: ast.unparse(k.value) for k in calls[0].keywords}
    assert keywords['lidar_reader'] == 'lidar_telemetry.snapshot'
    assert keywords['lidar_admission_reader'] == 'lidar_telemetry.admission_snapshot'


def test_emergency_stop_does_not_read_or_wait_for_either_lidar_reader(rig):
    g, node, adapter, manager = rig
    def forbidden():
        raise AssertionError('STOP must not wait for LiDAR acquisition')
    manager.lidar_admission_reader = manager.lidar_reader = forbidden
    result = manager.emergency_stop()
    assert result['ok'] and result['controller_gait_zero'] and not g.last['active']


def test_contended_admission_cannot_hold_emergency_stop_indefinitely(rig):
    import lidar_telemetry as source
    g, node, adapter, _ = rig
    cache, manager = wire(source, rig)
    reading, stopped = threading.Event(), threading.Event()
    answers = {}
    def admission():
        reading.set()
        return cache.admission_snapshot()
    manager.lidar_admission_reader = admission
    def command():
        answers['command'] = motion(manager, AXES[0])
    def stop():
        answers['stop'] = manager.emergency_stop()
        stopped.set()
    runner, stopper = threading.Thread(target=command), threading.Thread(target=stop)
    cache._lock.acquire()
    try:
        runner.start()
        assert reading.wait(1.)
        stopper.start()
        assert stopped.wait(.5), 'Pre-START cache wait blocked emergency STOP'
        runner.join(1.)
        assert not runner.is_alive()
        result, status = answers['command']
        assert status == 409 and result['reason'] == 'active_lidar_cache_busy'
        assert not result['transport_attempted'] and not result['completed_progress_credit']
        assert answers['stop']['ok'] and answers['stop']['controller_gait_zero']
        assert not any(p['operation'] == START for p in node.messages)
        assert not manager.latched and not g.last['active']
    finally:
        cache._lock.release()
        for worker in (runner, stopper):
            if worker.ident is not None:
                worker.join(2.)
                assert not worker.is_alive()
