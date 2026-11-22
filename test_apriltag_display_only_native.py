"""Exact Cognitive client/decoder -> pinned Bridge -> native watchdog, fake I/O."""
import pytest
pytest.importorskip('champ_heartbeat', reason='requires pinned offline Bridge fixtures')
from test_bridge_active_lidar_ownership import connected
from test_champ_heartbeat import gate, rig
from champ_heartbeat import START, EMERGENCY

AXES = [(.15, 0., 0.), (0., 0., .25), (0., 0., -.25)]


@pytest.mark.parametrize('axes', AXES)
@pytest.mark.parametrize('fault', ['missing', 'stale', 'cache_busy', 'exception'])
def test_actual_client_preserves_display_only_certificate_without_native_scan(rig, monkeypatch, axes, fault):
    g, node, _, manager = rig
    client, fence, current, requests = connected(rig, monkeypatch)
    current.update(available=False, valid=False, reason='stale'); fence.refresh()
    def bad():
        if fault == 'exception': raise TimeoutError('offline scan failed')
        return dict(available=False, reason=fault)
    manager.lidar_reader = manager.lidar_admission_reader = bad
    out = client.motion(linear_x=axes[0], angular_z=axes[2], duration=1.,
        dispatch_guard=lambda: True, native_collision_authority=True, supervised_apriltag_demo=True)
    assert out['ok'] and out['evidence_valid'] and out['completed_progress_credit'], out
    assert out['lidar_safety'] == dict(permitted=True, mode='display_only', reason='supervised_apriltag_display_only')
    assert out['controller_gait_zero'] and not g.last['active'] and g.last['gait_zero']
    # Opting into native collision authority alone retains native LiDAR vetoes.
    protected = client.motion(linear_x=axes[0], angular_z=axes[2], duration=1.,
        dispatch_guard=lambda: True, native_collision_authority=True)
    assert not protected['ok'] and protected['state'] == 'refused'
    assert sum(p['operation'] == START for p in node.messages) == 1


def test_actual_client_stop_preempts_display_only_command(rig, monkeypatch):
    g, node, _, manager = rig
    client, fence, _, _ = connected(rig, monkeypatch)
    def hook(p):
        if p['operation'] == START:
            node.hook = None
            assert client.stop()['ok']
    node.hook = hook
    out = client.motion(linear_x=.15, duration=1., dispatch_guard=lambda: True,
        native_collision_authority=True, supervised_apriltag_demo=True)
    assert not out['ok'] and not out['completed_progress_credit']
    assert not g.last['active'] and g.last['gait_zero']
    assert any(p['operation'] == EMERGENCY for p in node.messages)


@pytest.mark.parametrize('fault', ['mode', 'permitted', 'reason', 'invented_scan', 'last_verified'])
def test_inconsistent_display_only_response_never_gets_completion_credit(rig, monkeypatch, fault):
    import json
    import urllib.request
    from test_bridge_active_lidar_ownership import Reply
    g, node, _, manager = rig
    client, _, _, _ = connected(rig, monkeypatch)
    respond = urllib.request.urlopen
    def malformed(request, **kw):
        response = respond(request, **kw)
        value = json.loads(response.read())
        if fault == 'mode': value['lidar_safety']['mode'] = 'unknown'
        elif fault == 'permitted': value['lidar_safety']['permitted'] = False
        elif fault == 'reason': value['lidar_safety']['reason'] = 'active_lidar_intrusion'
        elif fault == 'invented_scan': value['lidar_safety']['producer_session'] = 'invented'
        else: value['last_verified_lidar'] = dict(producer_session='invented', acquisition_sequence=1, source_stamp_ns=1)
        return Reply(json.dumps(value).encode())
    monkeypatch.setattr(urllib.request, 'urlopen', malformed)
    out = client.motion(linear_x=.15, duration=1., dispatch_guard=lambda: True,
        native_collision_authority=True, supervised_apriltag_demo=True)
    assert not out['ok'] and not out['evidence_valid'] and not out.get('completed_progress_credit')
    assert not g.last['active'] and g.last['gait_zero']
