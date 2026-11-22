"""Offline regression of retained-timeout handling and discontinuous yaw segments."""
import copy
import math

import pytest

from marvin_imu_yaw import ImuYawIntegrator, turn_evidence
from robot_bridge.http_response import transport_error
from test_marvin_imu_passive_clock import observer, raw, feed, telemetry, BASE, ENDPOINT
from test_marvin_imu_yaw import model


def failure(o,t,*,kind='timeout',wall_step=0.,endpoint=ENDPOINT,worker='worker',body_timeout=False):
    payload=transport_error(TimeoutError() if kind=='timeout' else ConnectionRefusedError(111,'offline'))
    if body_timeout:payload.update(http_status=200,http_response_received=True)
    wall=BASE+round(t*1e9)
    o.record_telemetry_clock(payload,endpoint=endpoint,worker_session=worker,
        sent_wall_ns=wall,received_wall_ns=wall+round((.259+wall_step)*1e9),
        sent_monotonic=100.+t,received_monotonic=100.+t+.259)


@pytest.mark.parametrize('kind',['timeout','connection'])
@pytest.mark.parametrize('body_timeout',[False,True])
def test_transport_failure_keeps_exact_bound_and_original_expiry(kind,body_timeout):
    o=observer();feed(o,[0.,.01,.02,.03])
    last=copy.deepcopy(o.clock.last);history=copy.deepcopy(o.clock_history)
    failure(o,.04,kind=kind,body_timeout=body_timeout)
    assert o.clock.last==last and o.clock_history==history and o.clock.stable==3
    assert o.clock.snapshot(100.299)['ready']
    assert o.clock.reason=='clock_transport_failure_ignored'
    for t in (.4,.8,1.2,1.6,2.):failure(o,t,kind=kind,body_timeout=body_timeout)
    assert o.clock.last==last and o.clock_history==history
    assert not o.clock.snapshot(102.259)['ready']
    o.record_transport_sample(raw(2.3),now=102.3)
    assert not o.integrator.snapshot(now=102.3)['integration_valid']
    assert 'imu_clock_untrusted_or_expired' in o.integrator.faults


def test_failed_transport_does_not_prevent_new_trusted_replacement():
    o=observer();old=o.clock.last['measured_monotonic_seconds']
    failure(o,.01)
    telemetry(o,.3,rtt=.04)
    assert o.clock.last['measured_monotonic_seconds']>old
    assert o.clock.snapshot(102.2)['ready']


@pytest.mark.parametrize('fault',['endpoint','worker','wall_step'])
def test_transport_failure_cannot_hide_local_clock_or_source_fault(fault):
    o=observer();feed(o,[0.,.01,.02,.03])
    kw={}
    if fault=='endpoint':kw['endpoint']='http://other/telemetry/lidar'
    elif fault=='worker':kw['worker']='other'
    else:kw['wall_step']=.01
    failure(o,.04,**kw)
    assert o.clock.last is None and not o.clock_history
    assert 'imu_clock_untrusted_or_expired' in o.integrator.faults
    assert not o.integrator.snapshot(now=100.3)['integration_valid']


@pytest.mark.parametrize('fault',['offset','bridge_session','worker_session','timezone','invalid'])
def test_authoritative_fault_invalidates_even_before_next_sensor_sample(fault):
    o=observer();feed(o,[0.,.01,.02,.03])
    kw={'offset':.4} if fault=='offset' else {'session':'other'} if fault=='bridge_session' else {'worker':'other'} if fault=='worker_session' else {'fault':fault}
    telemetry(o,.04,**kw)
    assert not o.integrator.snapshot(now=100.3)['integration_valid']
    assert 'imu_clock_untrusted_or_expired' in o.integrator.faults


def start_gap(o, gap=.385):
    feed(o,[0.,.01,.02,.03,.04])
    before=o.integrator.snapshot(now=100.04)
    t=.04+gap
    feed(o,[t])
    assert o.discontinuity_count==1 and o._next_segment is not None
    assert not o.integrator.snapshot(now=100.+t)['integration_valid']
    assert o.closed_segments[0]['last_valid_measurement']==before
    return before,t


@pytest.mark.parametrize('gap',[.300000001,.308,.385,.387])
def test_gap_is_unknown_rotation_then_new_epoch_starts_at_zero(gap):
    o=observer();before,t=start_gap(o,gap)
    event=o.closed_segments[0]['discontinuity']
    assert event['source_gap_seconds']==pytest.approx(gap)
    assert event['missing_rotation_rad'] is None and not event['interval_valid']
    assert o.integrator.angle==before['signed_rotation_rad']
    feed(o,[t+.01,t+.02])
    assert o._next_segment is not None and o._next_segment.intervals==0
    feed(o,[t+.03])
    after=o.integrator.snapshot(now=100.+t+.03)
    assert after['integration_valid'] and o._next_segment is None
    assert before['source']!=after['source']
    assert after['signed_rotation_rad']==pytest.approx(.005)
    assert after['integrated_seconds']==pytest.approx(.01)
    assert len(o.integrator.history)>=len(o.closed_segments)+4
    result=o.measure_turn(before,after,commanded_angle_rad=7.,stopped_monotonic_seconds=100.+t+.02)
    assert not result['interval_valid'] and not result['coverage_eligible']
    assert result['measured_signed_angle_rad'] is None and result['discontinuities']==[event]
    assert {tuple(s['source']) for s in result['gyro_samples']}=={tuple(before['source']),tuple(after['source'])}


def test_exact_300ms_gap_does_not_split_or_relax_limit():
    o=observer();feed(o,[0.,.01,.02,.03,.04,.34])
    assert not o.discontinuity_count and not o.integrator.faults
    assert o.integrator.snapshot(now=100.34)['integration_valid']


@pytest.mark.parametrize('fault',['publisher','unknown','clock','duplicate','stale','invalid','local_queue','ros_clock'])
def test_failed_segment_revalidation_never_reauthorizes(fault):
    o=observer();before,t=start_gap(o)
    s=raw(t+.01)
    if fault=='publisher':s['producer']='/imu_interface:other:epoch'
    elif fault=='unknown':s['producer']=None
    elif fault=='clock':o.clock.reject('offline_auth_fault')
    elif fault=='duplicate':s['source_stamp_ns']=raw(t)['source_stamp_ns']
    elif fault=='stale':s=raw(t+.01,age=.4)
    elif fault=='invalid':s=None
    elif fault=='ros_clock':s['receiver_clock_matches_wall']=False
    now=100.+t+.01+(.301 if fault=='local_queue' else 0)
    o.record_transport_sample(s,now=now)
    assert o._next_segment is None
    feed(o,[t+.02,t+.03,t+.04,t+.05])
    assert not o.integrator.snapshot(now=100.+t+.05)['integration_valid']
    assert o.integrator.source==before['source']


def test_stop_cancels_pending_segment_and_late_samples_never_resume():
    o=observer();before,t=start_gap(o)
    o.stop();feed(o,[t+.01,t+.02,t+.03,t+.04])
    assert o._next_segment is None and o.integrator.source==before['source']
    assert not o.integrator.snapshot(now=100.+t+.04)['integration_valid']
    assert 'imu_subscriber_stopped' in o.integrator.faults


def test_disconnected_half_turns_never_certify_full_circle_even_with_test_error_model():
    o=observer(rtt=.031)
    o.integrator=ImuYawIntegrator(error_bound=model(),cross_host=True)
    for k in range(401):
        t=k*.01
        if k and k%50==0:telemetry(o,t-.1,rtt=.031)
        feed(o,[t],rate=math.pi/4)
    before=o.integrator.snapshot(now=104.)
    assert before['signed_rotation_rad']>3.
    for k in range(401):
        t=4.385+k*.01
        if k%50==0:telemetry(o,t-.1,rtt=.031)
        feed(o,[t],rate=math.pi/4)
    after=o.integrator.snapshot(now=108.385)
    assert after['integration_valid'] and after['signed_rotation_rad']<math.pi
    assert before['signed_rotation_rad']+after['signed_rotation_rad']>6.
    measured=turn_evidence(before,after,commanded_angle_rad=2*math.pi,stopped_monotonic_seconds=108.3)
    assert not measured['coverage_eligible'] and measured['measured_signed_angle_rad'] is None


@pytest.mark.parametrize('status',[503,500])
def test_failed_http_response_without_server_time_cannot_renew_or_clear_bound(status):
    from robot_bridge.http_response import server_error
    o=observer();trusted=copy.deepcopy(o.clock.last)
    wall=BASE+100_000_000
    o.record_telemetry_clock(server_error(status),endpoint=ENDPOINT,worker_session='worker',
        sent_wall_ns=wall,received_wall_ns=wall+40_000_000,
        sent_monotonic=100.1,received_monotonic=100.14)
    assert o.clock.last==trusted and o.clock.stable==3
    assert not o.clock.snapshot(102.1)['ready']


@pytest.mark.parametrize('field',['timestamp','service','telemetry'])
def test_transport_label_never_hides_a_claim_of_bad_authoritative_timing(field):
    o=observer();feed(o,[0.,.01,.02,.03])
    body=transport_error(TimeoutError());body[field]='bad-authority'
    wall=BASE+100_000_000
    o.record_telemetry_clock(body,endpoint=ENDPOINT,worker_session='worker',
        sent_wall_ns=wall,received_wall_ns=wall+40_000_000,
        sent_monotonic=100.1,received_monotonic=100.14)
    assert o.clock.last is None and not o.clock_history
    assert not o.integrator.snapshot(now=100.14)['integration_valid']
