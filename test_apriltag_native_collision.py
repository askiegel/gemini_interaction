"""Actual pinned Bridge + serialized ROS types + isolated C++ watchdog.

No ROS initialization or hardware/network transport; the CLI is a pure process.
"""
import copy
import pytest

pytest.importorskip('champ_heartbeat', reason='requires pinned offline Bridge fixtures')
from test_bridge_active_lidar_ownership import connected
from test_champ_heartbeat import gate, rig, clear_lidar
from champ_heartbeat import START, STOP

AXES=[(.15,0.,0.),(-.1,0.,0.),(0.,.08,0.),(0.,-.08,0.),(0.,0.,.25),(0.,0.,-.25)]

def move(client,axes):
    return client.motion(linear_x=axes[0],linear_y=axes[1],angular_z=axes[2],duration=1.,
        dispatch_guard=lambda:True,native_collision_authority=True)

@pytest.mark.parametrize('axes',AXES)
@pytest.mark.parametrize('local_fault',['stale','missing','session'])
def test_fresh_native_guard_owns_motion_despite_old_http_sample(rig,monkeypatch,axes,local_fault):
    g,node,_,manager=rig
    client,fence,current,requests=connected(rig,monkeypatch)
    if local_fault=='stale':current.update(valid=False,reason='stale',effective_age_seconds=.36)
    elif local_fault=='missing':current.update(available=False,valid=False)
    else:current['producer_session']='retired'
    fence.refresh()
    for _ in range(2):
        result=move(client,axes)
        assert result['ok'] and result['evidence_valid'] and result['completed_progress_credit'],result
        assert result['controller_gait_zero'] and not g.last['active']
    assert sum(p['operation']==START for p in node.messages)==2
    assert sum(path=='/motion'for _,path in requests)==2
    assert not fence.status()['pending_forward']

@pytest.mark.parametrize('axes',AXES)
@pytest.mark.parametrize('fault',['intrusion','stale','frozen','missing','invalid','coverage'])
@pytest.mark.parametrize('active',[False,True])
def test_native_unsafe_scan_still_refuses_or_interrupts_every_axis(rig,monkeypatch,axes,fault,active):
    g,node,_,manager=rig
    client,fence,current,requests=connected(rig,monkeypatch)
    current.update(valid=False,reason='stale',effective_age_seconds=.36);fence.refresh()
    start=g.clock();frozen=clear_lidar(g.clock)
    def read():
        sample=clear_lidar(g.clock)
        if active and g.clock()-start<90_000_000:return sample
        if fault=='intrusion':sample['scan']['ranges']=[.10]*80
        elif fault=='stale':sample['age_seconds']=.301
        elif fault=='missing':sample['available']=False
        elif fault=='invalid':sample['scan']['frame_id']='untrusted-frame'
        elif fault=='coverage':sample['scan']['ranges']=[None]*80
        else:
            sample=copy.deepcopy(frozen)
            sample['age_seconds']=g.clock()/1e9-sample['received_monotonic_seconds']
            if not active:sample['age_seconds']=.301
        return sample
    manager.lidar_reader=read
    result=move(client,axes)
    assert not result['ok'] and result['evidence_valid'] and not result['completed_progress_credit'],result
    assert result['delivery_uncertain'] is False and not g.last['active'] and g.last['gait_zero']
    assert result['state']==('interrupted'if active else 'refused')
    starts=[p for p in node.messages if p['operation']==START]
    assert len(starts)==int(active)
    if active:assert node.messages[-1]['operation']==STOP and result['stop_certificate']['gait_zero']

def test_native_emergency_stop_preempts_opt_in_without_completion_credit(rig,monkeypatch):
    g,node,_,manager=rig
    client,_,_,_=connected(rig,monkeypatch)
    def cancel(packet):
        if packet['operation']==START:
            node.hook=None
            assert client.stop()['ok']
    node.hook=cancel
    result=move(client,AXES[0])
    assert not result['ok'] and not result['completed_progress_credit']
    assert not g.last['active'] and g.last['gait_zero']
