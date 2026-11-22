"""Real client, Bridge decoder and pinned native guard; all I/O fake."""
import pytest
from test_bridge_active_lidar_ownership import connected
from test_champ_heartbeat import gate, rig
from champ_heartbeat import START, EMERGENCY

ALIGN = 'find_marvin_apriltag_alignment_supervised'


@pytest.mark.parametrize('yaw', [.40, -.40])
def test_alignment_context_native_completion_expiry_and_stop(rig, monkeypatch, yaw):
    g, node, _, manager = rig
    client, fence, _, requests = connected(rig, monkeypatch)
    contexts=[]
    execute=manager.execute
    def capture(*args, **kw):
        contexts.append(kw.get('motion_context'))
        return execute(*args, **kw)
    monkeypatch.setattr(manager, 'execute', capture)
    manager.lidar_reader=manager.lidar_admission_reader=lambda:pytest.fail('Demo queried LiDAR')
    out=client.motion(angular_z=yaw, duration=.5, dispatch_guard=lambda:True,
        native_collision_authority=True, supervised_apriltag_demo=True,
        supervised_apriltag_alignment=True)
    assert out['ok'] and out['evidence_valid'] and out['completed_progress_credit'], out
    assert out['controller_gait_zero'] and out['stop_certificate']['last_request_accepted']
    starts=[p for p in node.messages if p['operation']==START]
    assert len(starts)==1 and starts[0]['angular_z']==yaw
    assert starts[0]['deadline_ns']-starts[0]['start_ns']==500_000_000
    assert not g.last['active'] and g.last['gait_zero']
    assert contexts == [ALIGN] and requests == [('POST','/motion')]
    assert client.stop()['ok'] and not fence.status()['pending_forward']


@pytest.mark.parametrize('fault', ['no_demo','no_native','both','forward','strafe','search_speed','old_speed','long','unmarked','no_guard'])
def test_alignment_cannot_borrow_unrelated_authorization(rig,monkeypatch,fault):
    g,node,_,manager=rig;client,_,_,requests=connected(rig,monkeypatch)
    kw=dict(angular_z=.4,duration=.5,dispatch_guard=lambda:True,native_collision_authority=True,
        supervised_apriltag_demo=True,supervised_apriltag_alignment=True)
    if fault=='no_demo':kw['supervised_apriltag_demo']=False
    elif fault=='no_native':kw['native_collision_authority']=False
    elif fault=='both':kw['supervised_apriltag_search']=True
    elif fault=='forward':kw.update(linear_x=.15,angular_z=0)
    elif fault=='strafe':kw.update(linear_y=.08,angular_z=0)
    elif fault=='search_speed':kw['angular_z']=.8
    elif fault=='old_speed':kw['angular_z']=.25
    elif fault=='long':kw['duration']=.5001
    elif fault=='unmarked':kw['supervised_apriltag_alignment']=False
    else:kw['dispatch_guard']=None
    assert not client.motion(**kw)['ok'] and not requests and not node.messages


def test_stop_preempts_alignment_without_later_nonzero_commands(rig,monkeypatch):
    g,node,_,manager=rig;client,_,_,requests=connected(rig,monkeypatch)
    def stop(p):
        if p['operation']==START:
            node.hook=None
            assert client.stop()['ok']
    node.hook=stop
    out=client.motion(angular_z=.4,duration=.5,dispatch_guard=lambda:True,
        native_collision_authority=True,supervised_apriltag_demo=True,supervised_apriltag_alignment=True)
    assert not out['ok'] and not out['completed_progress_credit']
    assert node.messages[-1]['operation']==EMERGENCY and g.last['gait_zero']


@pytest.mark.parametrize('yaw', [.4, -.4])
def test_alignment_through_existing_flask_motion_route(rig, monkeypatch, yaw):
    import app as bridge
    import io, json, urllib.error
    from types import SimpleNamespace
    from test_bridge_active_lidar_ownership import Reply
    g,node,_,manager=rig
    client,_,_,_=connected(rig,monkeypatch)
    monkeypatch.setattr(bridge,'ros_ready',True)
    monkeypatch.setattr(bridge,'publisher_node',SimpleNamespace(champ_commands=manager))
    local=bridge.app.test_client()
    bodies=[]
    def transport(req, **kw):
        assert req.method=='POST' and req.full_url=='http://offline.invalid/motion'
        payload=json.loads(req.data);bodies.append(payload)
        response=local.post('/motion',json=payload)
        if response.status_code!=200:
            raise urllib.error.HTTPError(req.full_url,response.status_code,'offline Flask',{},io.BytesIO(response.data))
        return Reply(response.data)
    monkeypatch.setattr('urllib.request.urlopen',transport)
    out=client.motion(angular_z=yaw,duration=.5,dispatch_guard=lambda:True,
        native_collision_authority=True,supervised_apriltag_demo=True,supervised_apriltag_alignment=True)
    assert out['ok'] and out['evidence_valid'] and out['completed_progress_credit'],out
    assert bodies==[dict(linear_x=0.,angular_z=yaw,duration=.5,motion_context=ALIGN)]
    assert len([p for p in node.messages if p['operation']==START])==1
    assert g.last['gait_zero'] and not g.last['active']
