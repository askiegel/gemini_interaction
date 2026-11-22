"""Offline staleness recovery; source/clock faults never restart a segment."""
import math

import pytest

from marvin_imu_yaw import ImuYawIntegrator, turn_evidence
from test_marvin_imu_passive_clock import observer, raw, feed, telemetry
from test_marvin_imu_segments import start_gap
from test_marvin_imu_yaw import model


def stale(o, t=.4):
    # Match the deployed conservative age, retaining the independent clock
    # interval. Source time still advances; this is not a timestamp rollback.
    proof = next(p for p in reversed(o.clock_history)
        if p['measured_monotonic_seconds'] <= 100.+t)
    hi = proof['offset_upper_seconds']+.005*(100.+t-proof['evaluated_monotonic_seconds'])
    s = raw(t, age=.3306947962352209-hi)
    o.record_transport_sample(s, now=100.+t)
    return s


def begin_stale(o):
    feed(o,[0.,.01,.02,.03,.04])
    before = o.integrator.snapshot(now=100.04)
    rejected = stale(o)
    assert o._next_segment is not None and o.discontinuity_count == 1
    assert o.closed_segments[0]['last_valid_measurement'] == before
    assert o.integrator.angle == before['signed_rotation_rad']
    assert not o.integrator.snapshot(now=100.4)['integration_valid']
    return before, rejected


def test_one_expired_sample_requires_three_fresh_discovery_samples_and_new_interval():
    o=observer(rtt=.031);before,rejected=begin_stale(o)
    for t in (.41,.42,.43):
        feed(o,[t])
        assert o._next_segment is not None
        assert not o.integrator.snapshot(now=100.+t)['integration_valid']
    feed(o,[.44])
    after=o.integrator.snapshot(now=100.44)
    assert after['integration_valid'] and after['source'] != before['source']
    assert after['integrated_seconds'] == pytest.approx(.01)
    assert after['signed_rotation_rad'] == pytest.approx(.005)
    event=o.closed_segments[0]['discontinuity']
    assert event['reason']=='imu_source_stale' and event['missing_rotation_rad'] is None
    assert event['max_rejected_age_seconds']==pytest.approx(.3306947962352209)
    assert event['rejected_stale_observations']==1
    assert rejected['source_stamp_ns'] not in [s['source_stamp_ns'] for s in o.integrator.history]
    result=o.measure_turn(before,after,commanded_angle_rad=2*math.pi,
        stopped_monotonic_seconds=100.435)
    assert result['measured_signed_angle_rad'] is None and not result['coverage_eligible']
    assert result['discontinuities']==[event]


def test_repeated_staleness_discards_discovery_without_latching_or_extending_rotation():
    o=observer(rtt=.031);before,_=begin_stale(o)
    for t in (.41,.42,.43,.44):stale(o,t)
    assert o.discontinuity_count==1
    assert o.closed_segments[0]['discontinuity']['rejected_stale_observations']==5
    assert o.integrator.angle==before['signed_rotation_rad']
    assert o._next_segment.last is None and o._next_segment.discovery_samples==0
    feed(o,[.45,.46,.47,.48])
    assert o.integrator.snapshot(now=100.48)['integration_valid']
    assert o.integrator.elapsed==pytest.approx(.01)


def test_stale_sample_during_gap_revalidation_resets_fresh_discovery():
    o=observer(rtt=.031);before,t=start_gap(o)
    # Retain a continuous timestamp advance despite delayed delivery.
    stale(o,t+.3)
    assert o._next_segment is not None and o._next_segment.discovery_samples==0
    feed(o,[t+.31,t+.32,t+.33])
    assert not o.integrator.snapshot(now=100.+t+.33)['integration_valid']
    feed(o,[t+.34])
    assert o.integrator.snapshot(now=100.+t+.34)['integration_valid']
    assert o.integrator.source!=before['source']
    assert o.discontinuity_count==1


@pytest.mark.parametrize('fault',['publisher','unknown','clock_expired','clock_jump',
    'duplicate','backward','wall_jump','future','invalid','stop','ros_clock','cancel'])
def test_genuine_fault_during_stale_revalidation_remains_latched(fault):
    o=observer(rtt=.031);before,rejected=begin_stale(o)
    s=raw(.41)
    if fault=='publisher':s['producer']='/imu_interface:other:helper'
    elif fault=='unknown':s['producer']=None
    elif fault=='clock_expired':s=raw(2.5)
    elif fault=='clock_jump':telemetry(o,.40,rtt=.001,offset=.4)
    elif fault=='duplicate':s['source_stamp_ns']=rejected['source_stamp_ns'];s['source_age_seconds']=(s['received_wall_ns']-s['source_stamp_ns'])/1e9
    elif fault=='backward':s['source_stamp_ns']=rejected['source_stamp_ns']-1;s['source_age_seconds']=(s['received_wall_ns']-s['source_stamp_ns'])/1e9
    elif fault=='wall_jump':s['received_wall_ns']+=10_000_000;s['source_age_seconds']+=.01
    elif fault=='future':s=raw(.41,age=-.05)
    elif fault=='invalid':s['angular_velocity'][2]=float('nan')
    elif fault=='stop':o.stop()
    elif fault=='ros_clock':s['receiver_clock_matches_wall']=False
    elif fault=='cancel':o.record(None)  # Existing cancellation on invalid helper input.
    now=s['received_monotonic_seconds']
    o.record_transport_sample(s,now=now)
    assert o._next_segment is None
    # Clock replacement cannot repair an authoritative fault in this epoch.
    for t in (2.7,3.,3.3):telemetry(o,t,rtt=.031)
    feed(o,[3.4,3.41,3.42,3.43,3.44])
    assert not o.integrator.snapshot(now=103.44)['integration_valid']
    assert o.integrator.source==before['source']


@pytest.mark.parametrize('fault',['publisher','duplicate','backward','wall_jump','future'])
def test_stale_label_cannot_hide_an_authoritative_fault(fault):
    o=observer(rtt=.031);feed(o,[0.,.01,.02,.03,.04])
    s=raw(.4,age=.31)
    if fault=='publisher':s['producer']='/imu_interface:other:helper'
    elif fault in ('duplicate','backward'):
        s['source_stamp_ns']=o.integrator.last['source_stamp_ns']-(1 if fault=='backward' else 0)
        s['source_age_seconds']=(s['received_wall_ns']-s['source_stamp_ns'])/1e9
    elif fault=='wall_jump':s['received_wall_ns']+=10_000_000;s['source_age_seconds']+=.01
    elif fault=='future':s=raw(.4,age=-.05)
    o.record_transport_sample(s,now=100.4)
    assert o._next_segment is None
    feed(o,[.41,.42,.43,.44,.45])
    assert not o.integrator.snapshot(now=100.45)['integration_valid']


def test_gap_during_discovery_requires_new_contiguous_fresh_observations():
    o=observer(rtt=.031);begin_stale(o)
    feed(o,[.41,.42,.8,.81,.82])
    assert o._next_segment is not None
    assert not o.integrator.snapshot(now=100.82)['integration_valid']
    feed(o,[.83])
    assert o.integrator.snapshot(now=100.83)['integration_valid']
    assert o.integrator.elapsed==pytest.approx(.01)


def test_separate_half_turns_never_form_full_circle_after_staleness():
    o=observer(rtt=.031);o.integrator=ImuYawIntegrator(error_bound=model(),cross_host=True)
    for k in range(401):
        t=k*.01
        if k and k%50==0:telemetry(o,t-.1,rtt=.031)
        feed(o,[t],rate=math.pi/4)
    before=o.integrator.snapshot(now=104.)
    stale(o,4.35)
    for k in range(401):
        t=4.36+k*.01
        if k%50==0:telemetry(o,t-.1,rtt=.031)
        feed(o,[t],rate=math.pi/4)
    after=o.integrator.snapshot(now=108.36)
    assert after['integration_valid'] and before['signed_rotation_rad']+after['signed_rotation_rad']>6.
    assert after['angular_extent_rad']<math.pi
    result=turn_evidence(before,after,commanded_angle_rad=2*math.pi,stopped_monotonic_seconds=108.3)
    assert not result['coverage_eligible'] and result['measured_signed_angle_rad'] is None
