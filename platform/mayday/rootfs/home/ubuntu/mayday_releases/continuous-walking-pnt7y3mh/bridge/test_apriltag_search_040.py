"""Search-only permission through actual HTTP handler/native gate; fake ROS I/O."""
import pytest
from champ_heartbeat import START, HEARTBEAT, STOP, EMERGENCY
from test_champ_heartbeat import gate, rig
from test_champ_heartbeat_http import handlers
from test_continuous_lidar_safety import no_network
from test_apriltag_display_only import FAULTS, reader

SEARCH = 'find_marvin_apriltag_search_supervised'
DEMO = 'find_marvin_apriltag_supervised'


@pytest.mark.parametrize('duration', [1., .5, .25])
@pytest.mark.parametrize('fault', FAULTS)
@pytest.mark.parametrize('yaw', [.80, .60])
def test_explicit_left_search_completes_with_original_native_stop_and_deadline(rig, duration, fault, yaw):
    g, node, adapter, manager = rig
    ns, req = handlers(manager)
    manager.lidar_reader = manager.lidar_admission_reader = reader(g, fault)
    req.body = dict(linear_x=0., linear_y=0., angular_z=yaw,
        duration=duration, motion_context=SEARCH)
    result, status = ns['motion']()
    assert status == 200 and result['completed_progress_credit']
    assert result['stop_certificate']['last_request_accepted']
    assert result['controller_gait_zero'] and result['lidar_safety']['mode'] == 'display_only'
    packets = [p for p in node.messages if p['operation'] in (START, HEARTBEAT)]
    assert sum(p['operation'] == START for p in packets) == 1
    assert all(p['linear_x'] == p['linear_y'] == 0. and p['angular_z'] == yaw for p in packets)
    assert len({p['deadline_ns'] for p in packets}) == 1
    assert all(p['deadline_ns']-p['start_ns'] == round(duration*1e9) for p in packets)
    assert node.messages[-1]['operation'] == STOP
    assert not g.last['active'] and g.last['gait_zero']
    # Establish a genuinely stale frozen scan before testing pre-START refusal.
    # A quarter-second action can finish while its original scan is still fresh.
    if fault == "frozen":
        g.clock.sleep(.301)
    before = len(node.messages)
    # This permission must not persist into an ordinary command.
    refused = manager.execute(0., 0., yaw, duration)
    assert refused['state'] == 'refused' and refused['reason'].startswith('active_lidar_')
    assert refused['transport_attempted'] is False and len(node.messages) == before


@pytest.mark.parametrize('axes,duration,context', [
    ((0., 0., .80), 1., DEMO),
    ((0., 0., .60), 1., DEMO),
    ((0., 0., .80), 1., 'find_marvin'),
    ((0., 0., .60), 1., 'find_marvin'),
    ((0., 0., .80), 1., True),
    ((0., 0., .80), 1., {}),
    ((0., 0., -.80), 1., SEARCH),
    ((0., 0., .25), 1., SEARCH),
    ((0., 0., -.25), 1., SEARCH),
    ((0., 0., .50), 1., SEARCH),
    ((0., 0., -.60), 1., SEARCH),
    ((0., 0., .20), 1., SEARCH),
    ((0., 0., .40), 1., SEARCH),
    ((0., 0., .599), 1., SEARCH),
    ((0., 0., .601), 1., SEARCH),
    ((0., 0., 1.0), 1., SEARCH),
    ((0., 0., .799), 1., SEARCH),
    ((0., 0., .801), 1., SEARCH),
    ((.15, 0., 0.), 1., SEARCH),
    ((0., .08, 0.), 1., SEARCH),
    ((0., -.08, 0.), 1., SEARCH),
    ((.15, 0., .80), 1., SEARCH),
    ((0., 0., .80), 1.001, SEARCH),
    ((0., 0., .80), 0., SEARCH),
])
def test_context_does_not_grant_nonsearch_or_extended_movement(rig, axes, duration, context):
    g, node, adapter, manager = rig
    result = manager.execute(*axes, duration, motion_context=context)
    assert result['state'] == 'refused' and not result['transport_attempted']
    assert not result['completed_progress_credit'] and not node.messages


@pytest.mark.parametrize('yaw', [.80, .60])
def test_unmarked_search_speeds_still_require_existing_collision_protection(rig, yaw):
    g, node, adapter, manager = rig
    manager.lidar_reader = manager.lidar_admission_reader = lambda: dict(available=False)
    result = manager.execute(0., 0., yaw, 1.)
    assert result['state'] == 'refused' and result['reason'].startswith('active_lidar_')
    assert not node.messages


@pytest.mark.parametrize('fault', ['emergency', 'owner', 'stop_uncertain', 'status_lost'])
@pytest.mark.parametrize('yaw', [.80, .60])
def test_search_preserves_stop_preemption_ownership_and_uncertainty_fences(rig, fault, yaw):
    g, node, adapter, manager = rig
    if fault == 'stop_uncertain': node.fail = lambda p: p['operation'] == STOP
    def hook(p):
        if p['operation'] != START: return
        node.hook = None
        if fault == 'emergency': assert manager.emergency_stop()['ok']
        elif fault == 'owner':
            concurrent = manager.execute(0., 0., yaw, 1., motion_context=SEARCH)
            assert concurrent['reason'] == 'owner_busy_or_unresolved'
        elif fault == 'status_lost': adapter.snapshot = lambda: (None, None)
    node.hook = hook
    result = manager.execute(0., 0., yaw, 1., motion_context=SEARCH)
    assert bool(result['completed_progress_credit']) == (fault == 'owner')
    assert not g.last['active']
    assert sum(p['operation'] == START for p in node.messages) == 1
    if fault == 'emergency':
        stopped = next(i for i,p in enumerate(node.messages) if p['operation'] == EMERGENCY)
        assert all(p['operation'] not in (START, HEARTBEAT) for p in node.messages[stopped+1:])
    if fault in {'stop_uncertain', 'status_lost'}:
        assert manager.latched
        assert manager.execute(0., 0., yaw, 1., motion_context=SEARCH)['reason'] == 'owner_busy_or_unresolved'


@pytest.mark.parametrize('expiry', ['deadline', 'receipt'])
@pytest.mark.parametrize('yaw', [.80, .60])
def test_search_native_expiration_preserves_existing_completion_accounting(rig, expiry, yaw):
    g, node, adapter, manager = rig
    expired = []
    def hook(p):
        if not expired and ((expiry == 'receipt' and p['operation'] == START)
                or (expiry == 'deadline' and p['operation'] == HEARTBEAT
                    and p['deadline_ns']-g.clock() < 100_000_000)):
            g.clock.sleep(.25 if expiry == 'receipt' else (p['deadline_ns']-g.clock())/1e9)
            expired.append(g.tick())
    node.hook = hook
    result = manager.execute(0., 0., yaw, 1., motion_context=SEARCH)
    assert expired and not expired[0]['active'] and expired[0]['gait_zero']
    # Reaching the accepted absolute deadline is normal bounded completion;
    # losing the receipt lease early must never earn completion credit.
    assert result['completed_progress_credit'] is (expiry == 'deadline')
    assert expired[0]['reason'] == ('command_receipt_expired' if expiry == 'receipt' else 'command_deadline_expired')
