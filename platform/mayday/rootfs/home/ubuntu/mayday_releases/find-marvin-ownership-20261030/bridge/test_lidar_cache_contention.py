"""Offline cache concurrency + actual handlers/native watchdog; never start ROS."""
import importlib
import json
import subprocess
import threading
import types

import pytest

from champ_heartbeat import START, HEARTBEAT, STOP
from local_motion_guard import bounded_command_clearance
from test_champ_heartbeat import gate, rig
from test_champ_heartbeat_http import handlers
from test_continuous_lidar_safety import AXES, message, no_network


@pytest.fixture(params=['baseline', 'candidate'])
def source(request):
    if request.param == 'candidate':
        return importlib.import_module('lidar_telemetry')
    # The deployed reference is deliberately immutable, not the changing HEAD.
    text = subprocess.check_output(
        ['git', 'show', '00baa0a179743c5545e51000bd3901ec501d0d82:lidar_telemetry.py'],
        text=True)
    module = types.ModuleType('deployed_cache_reference')
    exec(compile(text, 'deployed-lidar_telemetry.py', 'exec'), module.__dict__)
    return module


def cache_for(source, clock):
    cache = source.LidarTelemetry(monotonic_clock=lambda: clock()/1e9)
    cache.update(message(100))
    return cache


def held_cache(cache):
    entered, release = threading.Event(), threading.Event()
    def hold():
        with cache._lock:
            entered.set()
            assert release.wait(3.)
    worker = threading.Thread(target=hold)
    worker.start()
    assert entered.wait(2.)
    return worker, release


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('phase', ['pre_start', 'active'])
def test_actual_handlers_fail_closed_on_unresolved_cache_hold(source, rig, axes, phase):
    g, node, adapter, manager = rig
    cache = cache_for(source, g.clock)
    manager.lidar_reader = cache.snapshot
    workers = []
    if phase == 'pre_start':
        workers.append(held_cache(cache))
    else:
        def hook(packet):
            if packet['operation'] == START:
                workers.append(held_cache(cache))
        node.hook = hook
    ns, request = handlers(manager)
    request.body = dict(linear_x=axes[0], linear_y=axes[1], angular_z=axes[2], duration=.1)
    try:
        result, status = ns['motion']()
    finally:
        for worker, release in workers:
            release.set()
            worker.join(2.)
            assert not worker.is_alive()
    assert result['reason'] == 'active_lidar_cache_busy'
    assert not result['completed_progress_credit'] and not manager.latched
    if phase == 'pre_start':
        assert status == 409 and result['state'] == 'refused'
        assert result['transport_attempted'] is False and not node.messages
    else:
        assert status == 503 and result['state'] == 'interrupted'
        assert result['transport_attempted'] and result['controller_gait_zero']
        assert result['controller_acceptance']['last_request_accepted']
        assert result['stop_certificate']['last_request_accepted']
        assert result['stop_certificate']['gait_zero']
        assert node.messages[-1]['operation'] == STOP and not g.last['active']


@pytest.mark.parametrize('phase', ['pre_start', 'active'])
def test_paused_telemetry_copy_before_after_native_command(source, rig, monkeypatch, phase):
    g, node, adapter, manager = rig
    cache = cache_for(source, g.clock)
    manager.lidar_reader = cache.snapshot
    entered, release = threading.Event(), threading.Event()
    answers, workers = {}, []
    def copy_ranges(value):
        if threading.current_thread().name == 'telemetry-copy':
            entered.set()
            assert release.wait(3.)
        return list(value)
    monkeypatch.setattr(source, 'list', copy_ranges, raising=False)
    def start_reader():
        worker = threading.Thread(name='telemetry-copy', target=lambda: answers.update(sample=cache.snapshot()))
        worker.start()
        workers.append(worker)
        assert entered.wait(2.)
    if phase == 'pre_start':
        start_reader()
    else:
        node.hook = lambda p: start_reader() if p['operation'] == START else None
    ns, request = handlers(manager)
    request.body = dict(linear_x=.1, duration=.1)
    try:
        result, status = ns['motion']()
    finally:
        release.set()
        for worker in workers:
            worker.join(2.)
            assert not worker.is_alive()
    if source.__name__ == 'deployed_cache_reference':
        assert status == (409 if phase == 'pre_start' else 503)
        assert result['reason'] == 'active_lidar_cache_busy'
        assert not result['completed_progress_credit']
    else:
        assert status == 200 and result['state'] == 'completed'
        assert result['completed_progress_credit'] and result['controller_gait_zero']
        packets = [p for p in node.messages if p['operation'] in (START, HEARTBEAT)]
        assert len({p['deadline_ns'] for p in packets}) == 1
        assert packets[0]['deadline_ns'] - packets[0]['start_ns'] == 100_000_000
    assert not manager.latched and not g.last['active']
    assert answers['sample']['available']


class DelayAcquire:
    """Deterministic elapsed-time injection, not a real-time scheduling claim."""
    def __init__(self, clock, seconds):
        self.clock, self.seconds = clock, seconds
        self.lock = threading.Lock()
        self.calls = []
    def acquire(self, *args, **kwargs):
        self.calls.append((args, kwargs))
        self.clock.sleep(self.seconds)
        return self.lock.acquire(*args, **kwargs)
    def release(self):
        self.lock.release()


@pytest.mark.parametrize('initial_age,permitted', [(0., True), (.2998, False)])
def test_one_small_acquisition_budget_does_not_refresh_old_receipt(rig, initial_age, permitted):
    import lidar_telemetry as source
    g, node, adapter, manager = rig
    cache = cache_for(source, g.clock)
    original_receipt = cache._received_monotonic
    g.clock.sleep(initial_age)
    delay = DelayAcquire(g.clock, .00075)
    cache._lock = delay
    manager.lidar_reader = cache.snapshot
    decision = manager._lidar_decision((.1, 0., 0.), .1)
    assert decision['permitted'] is permitted
    assert len(delay.calls) == 1
    assert delay.calls[0][1] == {'timeout': .001}
    assert cache._received_monotonic == original_receipt
    if not permitted:
        assert decision['reason'] == 'active_lidar_stale'
    assert not node.messages


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('phase', ['pre_start', 'active'])
def test_wait_residence_cannot_authorize_expired_scan(rig, axes, phase):
    import lidar_telemetry as source
    g, node, adapter, manager = rig
    cache = cache_for(source, g.clock)
    manager.lidar_reader = cache.snapshot
    delay = DelayAcquire(g.clock, .301)
    if phase == 'pre_start':
        cache._lock = delay
    else:
        node.hook = lambda p: setattr(cache, '_lock', delay) if p['operation'] == START else None
    ns, request = handlers(manager)
    request.body = dict(linear_x=axes[0], linear_y=axes[1], angular_z=axes[2], duration=.1)
    result, status = ns['motion']()
    assert result['reason'] == 'active_lidar_stale' and not result['completed_progress_credit']
    assert delay.calls[0][1] == {'timeout': source.CACHE_READ_TIMEOUT_SECONDS}
    assert source.CACHE_READ_TIMEOUT_SECONDS == .001
    if phase == 'pre_start':
        assert status == 409 and not node.messages
    else:
        assert status == 503 and result['controller_gait_zero'] and not g.last['active']


def test_age_includes_copy_time_and_response_cannot_mutate_cache(rig, monkeypatch):
    import lidar_telemetry as source
    g, node, adapter, manager = rig
    cache = cache_for(source, g.clock)
    def slow_copy(value):
        g.clock.sleep(.301)
        return list(value)
    monkeypatch.setattr(source, 'list', slow_copy, raising=False)
    first = cache.snapshot()
    assert first['age_seconds'] >= .3
    assert not bounded_command_clearance(first, (.1, 0., 0.), .1)['permitted']
    first['scan']['ranges'][0] = .01
    first['scan']['frame_id'] = 'changed'
    monkeypatch.delattr(source, 'list')
    second = cache.snapshot()
    assert second['scan']['ranges'][0] == 2. and second['scan']['frame_id'] == 'lidar_link'
    assert second['received_monotonic_seconds'] == first['received_monotonic_seconds']
    assert second['acquisition_sequence'] == first['acquisition_sequence']
    json.dumps(second)  # HTTP shape remains JSON-compatible, including lists.


def test_update_can_publish_while_old_response_copy_is_paused(rig, monkeypatch):
    import lidar_telemetry as source
    g, node, adapter, manager = rig
    cache = cache_for(source, g.clock)
    entered, release = threading.Event(), threading.Event()
    result = {}
    def copy_ranges(value):
        if threading.current_thread().name == 'old-copy':
            entered.set()
            assert release.wait(3.)
        return list(value)
    monkeypatch.setattr(source, 'list', copy_ranges, raising=False)
    reader = threading.Thread(name='old-copy', target=lambda: result.update(old=cache.snapshot()))
    reader.start()
    try:
        assert entered.wait(2.)
        g.clock.sleep(.01)
        newer = message(101)
        newer.ranges = [3.]*80
        cache.update(newer)
        latest = cache.snapshot()
        assert latest['acquisition_sequence'] == 2 and latest['source_stamp_ns'] == 101
        assert latest['scan']['ranges'] == [3.]*80
    finally:
        release.set()
        reader.join(2.)
        assert not reader.is_alive()
    old = result['old']
    assert old['acquisition_sequence'] == 1 and old['source_stamp_ns'] == 100
    assert old['scan']['ranges'] == [2.]*80
    assert old['received_monotonic_seconds'] < latest['received_monotonic_seconds']


def test_concurrent_reads_and_updates_keep_scan_identity_atomic():
    import lidar_telemetry as source
    cache = source.LidarTelemetry()
    first = message(1)
    first.ranges = [3.]*80
    cache.update(first)
    start = threading.Barrier(5)
    done = threading.Event()
    failures, reads = [], []
    def writer():
        try:
            start.wait()
            for seq in range(2, 202):
                new = message(seq)
                new.ranges = [2. + seq % 2]*80
                cache.update(new)
        except BaseException as exc:
            failures.append(exc)
        finally:
            done.set()
    def reader():
        try:
            start.wait()
            for _ in range(500):
                r = cache.snapshot()
                if r['available']:
                    assert r['acquisition_sequence'] == r['source_stamp_ns']
                    assert r['scan']['ranges'] == [2. + r['source_stamp_ns'] % 2]*80
                    reads.append(1)
        except BaseException as exc:
            failures.append(exc)
    workers = [threading.Thread(target=writer)] + [threading.Thread(target=reader) for _ in range(3)]
    for worker in workers:
        worker.start()
    start.wait()
    for worker in workers:
        worker.join(3.)
        assert not worker.is_alive()
    assert not failures and reads and done.is_set()
