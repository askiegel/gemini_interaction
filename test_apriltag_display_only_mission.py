"""Offline demo scoping and camera-only missions, fake clients and clocks."""
import copy

import pytest
from robot_bridge.client import RobotBridgeClient
from test_marvin_apriltag import offline, tag_mission_bundle, image, frame
from test_marvin_apriltag_visual_reference import reference
from test_find_marvin_closed_loop import motions

CONTEXT = 'find_marvin_apriltag_supervised'


def demo_bundle(tmp_path, monkeypatch, *, absent=False, center=320):
    bundle = tag_mission_bundle(tmp_path, monkeypatch)
    rt, b, robot, events, clock = bundle
    native = b.set_marvin_target_mode
    config = reference()
    import json
    (tmp_path/'tag-calibration.json').write_text(json.dumps(config))
    def select(mode):
        native(mode)
        if mode == 'apriltag':
            observer = b._marvin_apriltag_observer
            observer.detector.calibration = config
            # Construct a detector with the actual preserved arrival thresholds.
            from marvin_apriltag import AprilTagDetector
            observer.detector = AprilTagDetector(config)
            def fetch():
                clock[0] += 50_000_000
                return frame(image(None) if absent else image(center=center if not motions(events) else 320,
                    size=60 if not motions(events) else 160), stamp=clock[0])
            observer.fetch_frame = fetch
    b.set_marvin_target_mode = select
    return bundle


@pytest.mark.parametrize('center,first', [(100, 'turn'), (320, 'forward'), (550, 'turn')])
@pytest.mark.parametrize('fault', ['missing', 'stale', 'exception', 'obstacle'])
def test_full_demo_uses_tag_and_stops_at_preserved_visual_arrival(tmp_path, monkeypatch, center, first, fault):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch, center=center)
    def local(**kw):
        if fault == 'exception': raise TimeoutError('No display telemetry')
        return dict(available=False, valid=False, reason=fault)
    rt.world_model.get_lidar_obstacles = local
    def forbidden(*a, **kw): pytest.fail('Display-only demo entered LiDAR wait/recovery')
    rt._wait_for_marvin_blocked_route = forbidden
    rt._active_localization_lidar_is_current = forbidden
    rt._recover_marvin_stationary_lidar_currentness = forbidden
    request = rt.robot_client._request; payloads = []
    def transport(method, path, payload=None):
        if path == '/motion': payloads.append(copy.deepcopy(payload))
        return request(method, path, payload)
    rt.robot_client._request = transport
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    out = rt.run_once()
    assert out['state'] == 'SAFE_APPROACH_COMPLETE', out['reason']
    assert out['lidar_mode'] == 'display_only' and out['marvin_found'] and out['approach_complete']
    assert len(motions(events)) == 1 and motions(events)[0][0] == first
    assert all(p['motion_context'] == (CONTEXT if p['linear_x'] else
        'find_marvin_apriltag_alignment_supervised') and p['duration'] <= 1. for p in payloads)
    assert all(p['angular_z']==0. if p['linear_x'] else
        abs(p['angular_z'])==.40 and p['duration']==.5 for p in payloads)
    assert not out['blocked_wait_history'] and not out['stationary_lidar_recovery_history']
    frames = out['safe_approach_evidence']['visual_frames']
    assert len(frames) == 3 and len({p['source_frame_stamp_ns'] for p in frames}) == 3
    for p in frames:
        t = p['apriltag']
        assert t['marker_id'] == 0 and t['width_pixels'] >= 135 and t['height_pixels'] >= 130
        assert t['apparent_area_pixels_squared'] >= 17500
    assert out['stop_result']['ok'] and out['safe_approach_evidence']['safe_approach_complete']


def test_absent_tag_cannot_authorize_forward_or_unverified_relocation(tmp_path, monkeypatch):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch, absent=True)
    rt.world_model.get_lidar_obstacles = lambda **kw: dict(available=False, valid=False)
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    out = rt.run_once()
    assert out['state'] == 'SEARCH_TIMEOUT' and out['completed_forward_actions'] == 0
    assert out['search_turns'] > 26
    steps = motions(events)
    assert [m[2] for m in steps] == [.80]*8+[.60]*(len(steps)-8)
    assert all(m[0] == 'turn' and 0<m[3]<=1. for m in steps)
    assert sum(m[2]*m[3] for m in motions(events)) > 6.5
    assert out['max_search_turns'] is None and out['stop_result']['ok']
    assert out['apriltag_search']['relocations_completed']==0


@pytest.mark.parametrize('fault', ['stop', 'owner', 'cancel'])
def test_demo_cannot_move_after_stop_or_ownership_uncertainty(tmp_path, monkeypatch, fault):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch)
    if fault == 'stop': rt.forward_interlock._last_stop_error = 'STOP uncertain'
    elif fault == 'owner': robot.ready = False
    else:
        original = b.observe_find_marvin_v2
        def cancelled():
            out = original(); rt.request_stop(); return out
        b.observe_find_marvin_v2 = cancelled
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    out = rt.run_once()
    assert not motions(events) and out['state'] != 'SAFE_APPROACH_COMPLETE'


def test_old_bridge_reply_is_deployment_mismatch_and_never_lidar_wait(tmp_path, monkeypatch):
    rt, b, robot, events, clock = demo_bundle(tmp_path, monkeypatch)
    request = rt.robot_client._request
    def transport(method, path, payload=None):
        out = request(method, path, payload)
        if path == '/motion': out.pop('lidar_safety', None)
        return out
    rt.robot_client._request = transport
    rt._wait_for_marvin_blocked_route = lambda **kw: pytest.fail('Old Bridge caused LiDAR wait')
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    out = rt.run_once()
    assert out['state'] == 'BLOCKED' and out['reason'] == 'apriltag_demo_context_unverified'
    assert len(motions(events)) == 1  # No replay or recovery command.


@pytest.mark.parametrize('demo', [False, True])
def test_client_never_adds_context_implicitly(demo):
    from test_apriltag_collision_authority import fence
    client = RobotBridgeClient(base_url='http://offline.invalid')
    f = fence(); client.configure_forward_interlock(f)
    sent = []
    client._request = lambda method, path, payload=None: sent.append(payload) or dict(ok=False)
    client.motion(linear_x=.15, duration=1., dispatch_guard=lambda: True,
        native_collision_authority=True, supervised_apriltag_demo=demo)
    assert len(sent) == 1
    assert sent[0].get('motion_context') == (CONTEXT if demo else None)


@pytest.mark.parametrize('kw', [dict(linear_x=.16), dict(linear_x=-.1), dict(linear_y=.08),
    dict(angular_z=.3), dict(linear_x=.15, duration=1.01), dict(linear_x=.15, streaming=True)])
def test_client_rejects_out_of_scope_demo_commands_without_transport(kw):
    from test_apriltag_collision_authority import fence
    client = RobotBridgeClient(base_url='http://offline.invalid'); client.configure_forward_interlock(fence())
    client._request = lambda *a, **kw: pytest.fail('Invalid demo reached HTTP')
    out = client.motion(dispatch_guard=lambda: True, native_collision_authority=True,
        supervised_apriltag_demo=True, **kw)
    assert out['ok'] is False and out['forwarded'] is False
