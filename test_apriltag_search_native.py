"""Actual Cognitive decoder/Bridge/native guard with fake HTTP and ROS I/O."""
import pytest

pytest.importorskip('champ_heartbeat', reason='requires isolated offline Bridge fixtures')
from test_bridge_active_lidar_ownership import connected
from test_champ_heartbeat import gate, rig
from champ_heartbeat import START, EMERGENCY


@pytest.mark.parametrize('yaw',[.80, .60])
@pytest.mark.parametrize('duration',[1.,.5,.25,.5663706143591725])
def test_search_context_crosses_real_client_decoder_and_native_guard(rig,monkeypatch,yaw,duration):
    g,n,a,m=rig
    client,fence,current,requests=connected(rig,monkeypatch)
    m.lidar_reader=m.lidar_admission_reader=lambda:pytest.fail('Search consulted LiDAR')
    out=client.motion(angular_z=yaw,duration=duration,dispatch_guard=lambda:True,
        native_collision_authority=True,supervised_apriltag_demo=True,supervised_apriltag_search=True)
    assert out['ok'] and out['evidence_valid'] and out['completed_progress_credit'],out
    assert out['lidar_safety']['mode']=='display_only' and not g.last['active']
    assert sum(p['operation']==START for p in n.messages)==1
    assert not fence.status()['pending_forward']


@pytest.mark.parametrize('fault',['no_demo','forward','strafe','alignment','overspeed','overduration'])
def test_client_search_opt_in_is_narrow_and_explicit(rig,monkeypatch,fault):
    g,n,a,m=rig;client,fence,current,requests=connected(rig,monkeypatch)
    kw=dict(angular_z=.80,duration=1.,dispatch_guard=lambda:True,
        native_collision_authority=True,supervised_apriltag_demo=True,supervised_apriltag_search=True)
    if fault=='no_demo':kw['supervised_apriltag_demo']=False
    elif fault=='forward':kw.update(linear_x=.15,angular_z=0.)
    elif fault=='strafe':kw.update(linear_y=.08,angular_z=0.)
    elif fault=='alignment':kw['angular_z']=.25
    elif fault=='overspeed':kw['angular_z']=.81
    else:kw['duration']=1.01
    out=client.motion(**kw)
    assert not out['ok'] and not requests and not n.messages


def test_native_search_stop_through_actual_client_prevents_later_heartbeat(rig,monkeypatch):
    g,n,a,m=rig;client,fence,current,requests=connected(rig,monkeypatch)
    def stop(packet):
        if packet['operation']==START:
            n.hook=None;assert client.stop()['ok']
    n.hook=stop
    out=client.motion(angular_z=.80,duration=1.,dispatch_guard=lambda:True,
        native_collision_authority=True,supervised_apriltag_demo=True,supervised_apriltag_search=True)
    assert not out['ok'] and not out['completed_progress_credit'] and not g.last['active']
    assert n.messages[-1]['operation']==EMERGENCY


@pytest.mark.parametrize('side',[.08,-.08])
def test_native_relocation_has_continuous_collision_protection(rig,monkeypatch,side):
    from test_champ_heartbeat import clear_lidar
    g,n,a,m=rig;client,fence,current,requests=connected(rig,monkeypatch)
    start=g.clock()
    def intrusion():
        scan=clear_lidar(g.clock)
        if g.clock()-start>90_000_000:scan['scan']['ranges']=[.1]*80
        return scan
    m.lidar_reader=intrusion
    out=client.motion(linear_y=side,duration=.5,dispatch_guard=lambda:True,native_collision_authority=True)
    assert out['state']=='interrupted' and not out['completed_progress_credit']
    assert out['evidence_valid'] and out['lidar_safety']['permitted'] is False
    assert not g.last['active'] and g.last['gait_zero']


@pytest.mark.parametrize('yaw', [.80, -.80, .60, -.60])
def test_nonsearch_demo_cannot_use_search_speed_permission(rig, monkeypatch, yaw):
    g,n,a,m=rig
    client,fence,current,requests=connected(rig,monkeypatch)
    out=client.motion(angular_z=yaw,duration=1.,dispatch_guard=lambda:True,
        native_collision_authority=True,supervised_apriltag_demo=True)
    assert out['error']=='unsupported_demo_command'
    assert not requests and not n.messages


def test_unmarked_040_remains_collision_protected(rig, monkeypatch):
    g,n,a,m=rig
    client,fence,current,requests=connected(rig,monkeypatch)
    m.lidar_reader=m.lidar_admission_reader=lambda:dict(available=False)
    out=client.motion(angular_z=.80,duration=1.,dispatch_guard=lambda:True,
        native_collision_authority=True)
    assert not out['ok'] and out['state']=='refused'
    assert out['reason'].startswith('active_lidar_')
    assert not any(p['operation']==START for p in n.messages)
