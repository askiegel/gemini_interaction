"""Offline clock-domain, discovery and delivery tests; synthetic clock bounds."""
import copy
import importlib.util
import json
from pathlib import Path

import pytest

from marvin_imu_yaw import HostClockOffset, ImuYawIntegrator, ImuYawObserver
from test_marvin_imu_yaw import sample

SOURCE = ('http://synthetic/status', 'bridge-test', 'controller-test')


def probe(clock, t, offset=.08, rtt=.004, source=SOURCE, wall_step=0.):
    wall = 1_000_000_000_000+round(t*1e9)
    clock.record(server_wall_ns=wall+round((offset+rtt/2)*1e9), sent_wall_ns=wall,
        received_wall_ns=wall+round((rtt+wall_step)*1e9), sent_monotonic=100.+t,
        received_monotonic=100.+t+rtt, source=source)


def ready_clock(offset=.08):
    c=HostClockOffset()
    for t in (-1.5,-1.,-.5):probe(c,t,offset)
    return c


def cross_sample(t, offset=.08, age=.02, *, clock=None, **kw):
    s=sample(t)
    raw=age-offset
    s.update(source_age_seconds=raw, received_wall_ns=s['source_stamp_ns']+round(raw*1e9),
        clock_evidence=(clock or ready_clock(offset)).snapshot(100.+t))
    s.update(kw)
    return s


@pytest.mark.parametrize('offset',[-.08,0.,.08])
def test_independent_bounded_offsets_do_not_change_native_integral(offset):
    i=ImuYawIntegrator(cross_host=True)
    for k in range(11):i.record(cross_sample(k*.01,offset))
    s=i.snapshot(now=100.10)
    assert s['integration_valid'] and s['samples']==9
    assert s['signed_rotation_rad']==pytest.approx(.5*.08)
    assert s['freshness_basis']=='bounded_bridge_wall_clock'
    assert s['raw_cross_host_age_seconds']==pytest.approx(.02-offset)
    assert .02 <= s['source_age_seconds'] < .03
    assert not s['coverage_eligible'] and s['uncertainty_bound_rad'] is None


@pytest.mark.parametrize('fault',['duplicate','backward','gap','future','stale','nan','publisher',
    'unknown_after_start','multiple_publishers','clock_missing','clock_expired','clock_source',
    'clock_false','clock_nan','clock_inverted','clock_wide','clock_future','clock_unstable',
    'local_wall_step','ros_sim_clock'])
def test_cross_host_faults_never_repair_or_certify(fault):
    i=ImuYawIntegrator(cross_host=True)
    for k in range(5):i.record(cross_sample(k*.01))
    angle=i.angle
    bad=cross_sample(.05)
    if fault=='duplicate':bad=cross_sample(.04)
    elif fault=='backward':bad=cross_sample(.03)
    elif fault=='gap':bad=cross_sample(.5)
    elif fault=='future':bad=cross_sample(.05,age=-.02)
    elif fault=='stale':bad=cross_sample(.05,age=.31)
    elif fault=='nan':bad['angular_velocity'][1]=float('nan')
    elif fault=='publisher':bad['producer']='/imu_interface:other:epoch'
    elif fault=='unknown_after_start':bad['producer']='_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_:gid:epoch'
    elif fault=='multiple_publishers':bad['publisher_count']=2
    elif fault=='clock_missing':bad.pop('clock_evidence')
    elif fault=='clock_expired':bad['clock_evidence']['measured_monotonic_seconds']-=3
    elif fault=='clock_source':bad['clock_evidence']['source']=('http://synthetic/status','new-bridge','new-controller')
    elif fault=='clock_false':bad['clock_evidence']['ready']=False
    elif fault=='clock_nan':bad['clock_evidence']['offset_upper_seconds']=float('nan')
    elif fault=='clock_inverted':bad['clock_evidence']['offset_lower_seconds']=.3
    elif fault=='clock_wide':bad['clock_evidence']['offset_upper_seconds']=.2
    elif fault=='clock_future':bad['clock_evidence']['measured_monotonic_seconds']=101.
    elif fault=='clock_unstable':bad['clock_evidence']['stable_probes']=1
    elif fault=='local_wall_step':
        bad['received_wall_ns']+=10_000_000;bad['source_age_seconds']+=.01
    elif fault=='ros_sim_clock':bad['receiver_clock_matches_wall']=False
    i.record(bad)
    assert i.angle==angle
    for k in range(51,61):i.record(cross_sample(k*.01))
    s=i.snapshot(now=100.6)
    assert s['fault_reasons'] and not s['integration_valid'] and not s['coverage_eligible']


def test_clock_requires_three_brackets_and_expires_without_new_data():
    c=HostClockOffset()
    for k in range(3):
        probe(c,k*.5)
        assert c.snapshot(100.+k*.5+.004)['ready'] is (k==2)
    assert c.snapshot(103.1)['ready'] is False


@pytest.mark.parametrize('fault',['jump','source','local_step','expired','reverse','untrusted'])
def test_untrusted_or_changing_clock_restarts_stability(fault):
    c=ready_clock()
    if fault=='jump':probe(c,0.,offset=.14)
    elif fault=='source':probe(c,0.,source=('http://synthetic/status','other','other'))
    elif fault=='local_step':probe(c,0.,wall_step=.01)
    elif fault=='expired':probe(c,3.)
    elif fault=='reverse':probe(c,-.6)
    elif fault=='untrusted':probe(c,0.,source=('not-a-proof',None,None))
    assert not c.snapshot(100.004)['ready']
    assert c.snapshot(100.004)['rejected_probes']==1


def test_slow_probe_preserves_exact_trusted_evidence_and_its_expiry():
    c=ready_clock();trusted=copy.deepcopy(c.last)
    before=c.snapshot(100.1)
    probe(c,0.,rtt=.099)
    after=c.snapshot(100.1)
    assert c.last==trusted and c.stable==3
    assert after['ready'] and after['reason']=='clock_slow_probe_ignored'
    assert after['rejected_probes']==1
    for key in ('source','measured_monotonic_seconds','offset_lower_seconds',
                'offset_upper_seconds','round_trip_seconds','estimate_age_seconds'):
        assert after[key]==before[key]


def test_multiple_slow_probes_never_extend_bounds_or_revive_expired_clock():
    c=ready_clock();trusted=copy.deepcopy(c.last)
    expiry=trusted['measured_monotonic_seconds']+2.
    for t in (0.,.5,1.,1.5,2.,2.5):
        probe(c,t,rtt=.1)
        now=100.+t+.1
        assert c.last==trusted
        assert c.snapshot(now)['ready'] is (now<=expiry)
    assert c.rejected==6 and not c.snapshot(103.)['ready']


def test_only_a_trusted_replacement_can_refresh_expiry():
    c=ready_clock();old_stamp=c.last['measured_monotonic_seconds']
    probe(c,0.,rtt=.1);probe(c,.5,rtt=.1)
    assert c.last['measured_monotonic_seconds']==old_stamp
    probe(c,1.)
    assert c.last['measured_monotonic_seconds']==pytest.approx(101.004)
    assert c.snapshot(102.9)['ready'] and not c.snapshot(103.01)['ready']


@pytest.mark.parametrize('fault',['jump','source','local_step','invalid_time'])
def test_slow_probe_does_not_hide_independent_clock_or_source_failure(fault):
    c=ready_clock()
    if fault=='jump':probe(c,0.,offset=.3,rtt=.1)
    elif fault=='source':probe(c,0.,rtt=.1,source=('http://synthetic/status','changed','changed'))
    elif fault=='local_step':probe(c,0.,rtt=.1,wall_step=.01)
    elif fault=='invalid_time':probe(c,0.,rtt=.1,wall_step=-.2)
    assert c.last is None and not c.snapshot(100.1)['ready']
    assert c.reason!='clock_slow_probe_ignored'


@pytest.mark.parametrize('rtt',[.05,.050000001])
def test_fifty_millisecond_probe_acceptance_limit_is_unchanged(rtt):
    c=ready_clock();trusted=copy.deepcopy(c.last)
    probe(c,0.,rtt=rtt)
    assert c.snapshot(100.+rtt)['ready']
    if rtt==.05:assert c.last['measured_monotonic_seconds']==pytest.approx(100.05)
    else:assert c.last==trusted and c.rejected==1


def test_gyro_integration_uses_only_native_samples_through_ignored_slow_probes():
    c=ready_clock();i=ImuYawIntegrator(cross_host=True)
    for k in range(61):
        if k in (10,30,50):probe(c,k*.01-.1,rtt=.1)
        i.record(cross_sample(k*.01,clock=c))
    s=i.snapshot(now=100.6)
    assert s['integration_valid'] and not s['fault_reasons']
    assert s['signed_rotation_rad']==pytest.approx(.5*(.6-.02))
    assert s['clock_evidence']['rejected_probes']==3 and not s['coverage_eligible']


def test_cached_yaw_expires_without_needing_another_imu_callback():
    c=HostClockOffset()
    for t in (-1.,-.5,0.):probe(c,t)
    i=ImuYawIntegrator(cross_host=True)
    for k in range(5):i.record(cross_sample(1.9+k*.01,clock=c))
    last=copy.deepcopy(i.last)
    before=i.snapshot(now=102.003);after=i.snapshot(now=102.005)
    assert before['integration_valid'] and before['clock_evidence_current']
    assert after['fresh'] and not after['integration_valid'] and not after['clock_evidence_current']
    assert after['reason']=='imu_clock_untrusted_or_expired'
    assert i.last==last
    i.record(cross_sample(2.01,clock=c))
    assert 'imu_clock_untrusted_or_expired' in i.faults


def test_unknown_publisher_waits_and_stable_discovery_starts_new_baseline():
    o=ImuYawObserver()
    for k in range(3):o.record(cross_sample(k*.01,producer='_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_:gid:epoch'))
    assert o.snapshot()['samples']==0 and not o.snapshot()['fault_reasons']
    for k in range(3,6):o.record(cross_sample(k*.01))
    assert o.integrator.samples==1 and o.integrator.intervals==0
    o.record(cross_sample(.06))
    s=o.integrator.snapshot(now=100.06)
    assert s['integration_valid'] and s['signed_rotation_rad']==pytest.approx(.005)
    assert s['startup_wait_samples']==5


def test_initial_clock_unavailable_waits_without_inventing_offset_or_poisoning_epoch():
    i=ImuYawIntegrator(cross_host=True)
    for k in range(5):i.record(cross_sample(k*.01,clock_evidence=None))
    assert not i.faults and i.samples==0
    for k in range(5,9):i.record(cross_sample(k*.01))
    assert i.snapshot(now=100.08)['integration_valid']


def test_discovery_requires_consecutive_authoritative_identity():
    i=ImuYawIntegrator(cross_host=True)
    i.record(cross_sample(0.));i.record(cross_sample(.01))
    i.record(cross_sample(.02,producer=None,publisher_count=0))
    i.record(cross_sample(.03));i.record(cross_sample(.04))
    assert i.samples==0 and not i.faults
    i.record(cross_sample(.05));i.record(cross_sample(.06))
    assert i.snapshot(now=100.06)['integration_valid']


@pytest.mark.parametrize('gap',[.3,.300000001])
def test_native_three_hundred_millisecond_gap_boundary_is_preserved(gap):
    i=ImuYawIntegrator(cross_host=True)
    for t in (0.,.01,.02,.02+gap):i.record(cross_sample(t))
    assert i.snapshot(now=100.02+gap)['integration_valid'] is (gap==.3)
    assert bool(i.faults) is (gap>.3)


def test_missing_stream_stales_corrected_age_and_clock_bound_remains_separate():
    i=ImuYawIntegrator(cross_host=True)
    for k in range(5):i.record(cross_sample(k*.01))
    assert not i.snapshot(now=100.4)['fresh']
    assert i.snapshot(now=100.4)['clock_evidence']['ready']


def test_clock_failure_invalidates_running_epoch_and_does_not_hide_behind_new_probes():
    c=ready_clock();i=ImuYawIntegrator(cross_host=True)
    for k in range(5):i.record(cross_sample(k*.01,clock=c))
    c.reject('untrusted')
    i.record(cross_sample(.05,clock=c))
    assert 'imu_clock_untrusted_or_expired' in i.faults


def load_helper():
    spec=importlib.util.spec_from_file_location('offline_clock_helper',Path(__file__).parent/'scripts'/'marvin_imu_yaw_observer.py')
    helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)
    return helper


def test_sensor_helper_has_no_clock_http_poller_or_extra_thread():
    import ast
    tree=ast.parse((Path(__file__).parent/'scripts'/'marvin_imu_yaw_observer.py').read_text())
    imports=[n.names[0].name for n in ast.walk(tree) if isinstance(n,(ast.Import,ast.ImportFrom))]
    assert not any(x in ('threading','Request','urlopen','HostClockOffset') for x in imports)
    assert not hasattr(load_helper(),'poll_clock')
