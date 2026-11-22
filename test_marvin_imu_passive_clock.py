"""Offline transport-freshness tests: no ROS, sockets, clocks or service access."""
import copy
from datetime import datetime, timezone
from types import SimpleNamespace

import pytest

from marvin_imu_yaw import HostClockOffset, ImuYawObserver

BASE=1_000_000_000_000_000_000
ENDPOINT='http://synthetic/telemetry/lidar'


def iso(ns):
    return datetime.fromtimestamp(ns/1e9,timezone.utc).isoformat()


def raw(t, *, offset=0., age=.02, rate=.5, **kw):
    wall=BASE+round(t*1e9)
    s=dict(source_stamp_ns=wall+round((offset-age)*1e9),
        received_monotonic_seconds=100.+t,received_wall_ns=wall,
        source_age_seconds=age-offset,receiver_clock_matches_wall=True,
        angular_velocity=[0.,0.,rate],angular_velocity_covariance=[0.]*9,
        producer='/imu_interface:gid:helper',publisher_count=1,frame_id='imu_link')
    s.update(kw)
    return s


def telemetry(o,t,*,rtt=.195,offset=0.,session='bridge-cache',worker='worker',
              wall_step=0.,fault=None,server_fraction=.5):
    wall=BASE+round(t*1e9)
    payload=dict(ok=True,service='mini_pupper_robot_bridge',topic='/scan',
        timestamp=iso(wall+round((offset+rtt*server_fraction)*1e9)),
        telemetry=dict(producer_session=session))
    if fault=='timezone':payload['timestamp']=payload['timestamp'][:-6]
    elif fault=='service':payload['service']='other'
    elif fault=='topic':payload['topic']='/other'
    elif fault=='invalid':payload['timestamp']='not-a-time'
    elif fault=='unavailable':payload['ok']=False
    o.record_telemetry_clock(payload,endpoint=ENDPOINT,worker_session=worker,
        sent_wall_ns=wall,received_wall_ns=wall+round((rtt+wall_step)*1e9),
        sent_monotonic=100.+t,received_monotonic=100.+t+rtt)


def observer(offset=0.,rtt=.195):
    o=ImuYawObserver()
    for t in (-.8,-.5,-.2):telemetry(o,t,offset=offset,rtt=rtt)
    assert o.clock.snapshot(100.)['ready']
    return o


def feed(o,ts,**kw):
    for t in ts:o.record_transport_sample(raw(t,**kw),now=100.+t)


@pytest.mark.parametrize('offset',[-.08,0.,.08])
@pytest.mark.parametrize('rtt',[.031,.05,.1,.195,.25])
def test_existing_response_bounds_account_for_asymmetry_without_fast_probe(offset,rtt):
    o=ImuYawObserver()
    for t in (-1.,-.65,-.3):telemetry(o,t,offset=offset,rtt=rtt)
    feed(o,[k*.01 for k in range(11)],offset=offset)
    s=o.integrator.snapshot(now=100.1)
    assert s['integration_valid'] and s['signed_rotation_rad']==pytest.approx(.04)
    assert s['clock_evidence']['basis']=='existing_bridge_telemetry_response'
    assert s['clock_evidence']['round_trip_seconds']==pytest.approx(rtt)
    assert not s['coverage_eligible'] and s['uncertainty_bound_rad'] is None


def test_no_independent_clock_never_accepts_recent_but_delayed_or_future_stream():
    for age in (.02,.4,-.4):
        o=ImuYawObserver()
        feed(o,[k*.01 for k in range(10)],offset=age-.02,age=age)
        assert o.integrator.samples==0 and not o.integrator.faults


@pytest.mark.parametrize('age',[.31,.8,-.3])
def test_receipt_freshness_never_replaces_source_freshness(age):
    o=observer();feed(o,[k*.01 for k in range(5)])
    angle=o.integrator.angle
    feed(o,[.05],age=age)
    assert o.integrator.angle==angle and not o.integrator.snapshot(now=100.05)['integration_valid']
    assert 'imu_source_stale_or_future' in o.integrator.faults


def test_wide_clock_uncertainty_cannot_accept_near_expired_sample():
    o=observer(rtt=.195);feed(o,[k*.01 for k in range(5)],age=.25)
    assert not o.integrator.intervals


@pytest.mark.parametrize('fault',['duplicate','backward','gap','publisher','identity',
    'timestamp_source','nan','local_ros_clock','helper_stale','helper_future'])
def test_transport_faults_reject_without_repair(fault):
    o=observer();feed(o,[k*.01 for k in range(5)])
    s=raw(.05);now=100.05
    if fault=='duplicate':s['source_stamp_ns']=o.integrator.last['source_stamp_ns']
    elif fault=='backward':s['source_stamp_ns']-=100_000_000
    elif fault=='gap':s=raw(.5);now=100.5
    elif fault=='publisher':s['producer']='/imu_interface:other:helper'
    elif fault=='identity':s['publisher_count']=2
    elif fault=='timestamp_source':s['frame_id']='wrong_frame'
    elif fault=='nan':s['angular_velocity'][2]=float('nan')
    elif fault=='local_ros_clock':s['receiver_clock_matches_wall']=False
    elif fault=='helper_stale':now+=.301
    elif fault=='helper_future':now-=.001
    angle=o.integrator.angle
    o.record_transport_sample(s,now=now)
    assert o.integrator.angle==angle and o.integrator.faults
    assert not o.integrator.snapshot(now=now)['integration_valid']


@pytest.mark.parametrize('fault',['offset','local_step','bridge_session','worker_session',
    'timezone','service','topic','invalid','unavailable'])
def test_authoritative_clock_fault_discards_history_and_invalidates_epoch(fault):
    o=observer();feed(o,[k*.01 for k in range(5)])
    kw={}
    if fault=='offset':kw['offset']=.4
    elif fault=='local_step':kw['wall_step']=.01
    elif fault=='bridge_session':kw['session']='new-bridge'
    elif fault=='worker_session':kw['worker']='new-worker'
    else:kw['fault']=fault
    telemetry(o,.1,**kw)
    assert not o.clock_history
    feed(o,[.3])
    assert not o.integrator.snapshot(now=100.3)['integration_valid']


@pytest.mark.parametrize('offset',[-.8,.8])
def test_offset_policy_is_not_relaxed(offset):
    o=ImuYawObserver()
    for t in (-.8,-.5,-.2):telemetry(o,t,offset=offset)
    feed(o,[0.,.01,.02,.03])
    assert not o.integrator.samples and o.clock.reason=='clock_offset_out_of_policy'


def test_native_clock_drift_updates_bounds_but_not_source_interval():
    o=observer(rtt=.031)
    for k in range(501):
        t=k*.01;offset=.001*t
        if k%50==0 and k:telemetry(o,t-.1,offset=.001*(t-.1),rtt=.031)
        feed(o,[t],offset=offset)
    s=o.integrator.snapshot(now=105.)
    assert s['integration_valid']
    assert s['signed_rotation_rad']==pytest.approx(.5*4.98*1.001)


def test_slow_probes_do_not_extend_expiry_and_missing_telemetry_stays_unavailable():
    o=observer();feed(o,[0.,.01,.02,.03])
    stamp=o.clock.last['measured_monotonic_seconds']
    for t in (.1,.6,1.1,1.6,2.1):telemetry(o,t,rtt=.3)
    assert o.clock.last['measured_monotonic_seconds']==stamp
    assert not o.clock.snapshot(102.4)['ready']
    feed(o,[2.4]);assert 'imu_clock_untrusted_or_expired' in o.integrator.faults


def test_clock_never_uses_a_response_that_postdates_sensor_receipt():
    o=observer(rtt=.031)
    old=copy.deepcopy(o.clock_history[-1])
    feed(o,[0.,.01,.02])
    telemetry(o,.1,rtt=.031)
    o.record_transport_sample(raw(.05),now=100.15)
    assert o.integrator.clock_evidence['measured_monotonic_seconds']==old['measured_monotonic_seconds']


def test_unknown_publisher_discovery_waits_for_existing_strict_continuity():
    o=observer()
    feed(o,[0.,.01],producer=None,publisher_count=0)
    assert not o.integrator.samples and not o.integrator.faults
    feed(o,[.02,.03,.04,.05])
    assert o.integrator.snapshot(now=100.05)['integration_valid']


def test_runtime_fetch_preserves_one_get_timeout_and_exact_response(monkeypatch):
    import runtime
    events=[]
    payload=dict(ok=True,timestamp='not-used-by-this-spy')
    class Client:
        def __init__(self,base_url,timeout):
            assert timeout==.25;self.base_url=base_url
        def _request(self,method,path):
            events.append((method,path));return payload
    clock_calls=[]
    rt=SimpleNamespace(robot_client=SimpleNamespace(base_url='http://synthetic'),
        lidar_worker=SimpleNamespace(session='worker'),
        marvin_search_yaw=SimpleNamespace(record_telemetry_clock=lambda *a,**kw:clock_calls.append((a,kw))))
    monkeypatch.setattr(runtime,'RobotBridgeClient',Client)
    assert runtime.CognitiveRuntime._fetch_lidar_with_imu_clock(rt) is payload
    assert events==[('GET','/telemetry/lidar')] and len(clock_calls)==1
    assert clock_calls[0][0][0] is payload
    rt.marvin_search_yaw.record_telemetry_clock=lambda *a,**kw:(_ for _ in ()).throw(RuntimeError('diagnostic failure'))
    assert runtime.CognitiveRuntime._fetch_lidar_with_imu_clock(rt) is payload
    assert len(events)==2


def test_runtime_fetch_preserves_original_transport_exception(monkeypatch):
    import runtime
    error=RuntimeError('original transport failure')
    class Client:
        def __init__(self,**kw):pass
        def _request(self,*a):raise error
    monkeypatch.setattr(runtime,'RobotBridgeClient',Client)
    rt=SimpleNamespace(robot_client=SimpleNamespace(base_url='http://synthetic'))
    with pytest.raises(RuntimeError) as e:runtime.CognitiveRuntime._fetch_lidar_with_imu_clock(rt)
    assert e.value is error


def test_default_runtime_reuses_existing_worker_fetch_without_starting_it(tmp_path):
    from test_runtime_lidar_lifecycle import make_runtime
    rt=make_runtime(tmp_path)
    assert rt.lidar_worker._fetch.__self__ is rt
    assert rt.lidar_worker._fetch.__func__ is rt._fetch_lidar_with_imu_clock.__func__
    assert not rt.lidar_worker.running and rt.lidar_worker.sequence==0
    assert rt.marvin_search_yaw._thread is None


def test_blocked_existing_telemetry_get_cannot_delay_runtime_stop(tmp_path,monkeypatch):
    import runtime
    import threading
    from test_runtime_stop_preemption import create_runtime,FakeRobotClient,PersistentBehavior
    robot=FakeRobotClient()
    rt=create_runtime(str(tmp_path/'world.json'),robot,PersistentBehavior())
    entered,release=threading.Event(),threading.Event()
    class Client:
        base_url='http://synthetic'
        def __init__(self,**kw):pass
        def _request(self,*a):
            entered.set()
            assert release.wait(2.)
            return {}
    monkeypatch.setattr(runtime,'RobotBridgeClient',Client)
    thread=threading.Thread(target=rt._fetch_lidar_with_imu_clock)
    thread.start()
    try:
        assert entered.wait(1.)
        rt.submit_text('Stop')
        assert robot.stop_count==1 and not release.is_set()
        assert rt.get_status()['runtime_state']=='STOPPED'
    finally:
        release.set();thread.join(2.)
    assert not thread.is_alive()


@pytest.mark.parametrize('server_fraction',[.01,.99])
@pytest.mark.parametrize('offset',[-.08,.08])
def test_asymmetric_network_bounds_contain_independent_offset(server_fraction,offset):
    o=ImuYawObserver()
    for t in (-1.,-.65,-.3):
        telemetry(o,t,rtt=.195,offset=offset,server_fraction=server_fraction)
    proof=o.clock.snapshot(100.)
    assert proof['ready'] and proof['offset_lower_seconds']<=offset<=proof['offset_upper_seconds']
    feed(o,[k*.01 for k in range(5)],offset=offset)
    assert o.integrator.snapshot(now=100.04)['integration_valid']


def test_helper_cannot_supply_its_own_clock_authority():
    o=ImuYawObserver()
    forged=observer().clock.snapshot(100.)
    feed(o,[0.,.01,.02,.03],clock_evidence=forged)
    assert not o.integrator.samples
    assert o.integrator.startup_wait_reason=='imu_waiting_for_bounded_clock'
