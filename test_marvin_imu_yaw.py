"""Pure offline gyro integration and fake Runtime/ROS adapter tests."""
import copy
import math
import time

import pytest

from marvin_imu_yaw import ImuYawIntegrator, ImuYawObserver, YawErrorBound, turn_evidence
from marvin_apriltag_search import SearchCoverage
from test_marvin_apriltag import offline


def model(**kw):
    args=dict(reference='SYNTHETIC TEST MODEL ONLY',bias_rad_s=0.,rate_error_rad_s=0.,
        acceleration_rad_s2=0.,timestamp_error_seconds=0.,maximum_physical_rate_rad_s=1.)
    args.update(kw)
    return YawErrorBound(**args)


def sample(t,rate=.5,**kw):
    d=dict(source_stamp_ns=1_000_000_000_000+round(t*1e9),received_monotonic_seconds=100.+t,
        source_age_seconds=.01,frame_id='imu_link',publisher_count=1,
        producer='/imu_interface:synthetic-gid:reader-1',angular_velocity=[0.,0.,rate],
        angular_velocity_covariance=[0.]*9,
        received_wall_ns=1_000_010_000_000+round(t*1e9), receiver_clock_matches_wall=True,
        clock_evidence=dict(ready=True, source=('http://synthetic/status','bridge-test','controller-test'),
            measured_monotonic_seconds=100.+t, evaluated_monotonic_seconds=100.+t,
            offset_lower_seconds=-.001, offset_upper_seconds=.001,
            round_trip_seconds=.002, stable_probes=3))
    d.update(kw)
    return d


def run_trace(integrator, duration,rate, *, start=0.,dt=.01):
    n=math.ceil(duration/dt)
    for k in range(n+1):
        t=start+min(k*dt,duration)
        integrator.record(sample(t,rate))
    return integrator.snapshot(now=100.+start+duration)


@pytest.mark.parametrize('rate',[.5,-.5])
@pytest.mark.parametrize('turns',[1.,2.])
def test_continuous_signed_rotation_passes_pi_and_two_pi_without_wrapping(rate,turns):
    i=ImuYawIntegrator(error_bound=model())
    s=run_trace(i,turns*math.tau/abs(rate),rate)
    assert s['integration_valid'] and s['coverage_eligible']
    assert s['signed_rotation_rad']==pytest.approx(math.copysign(turns*math.tau,rate))
    assert s['angular_extent_rad']==pytest.approx(turns*math.tau)
    assert abs(s['wrapped_yaw_rad'])<1e-9  # Integer-nanosecond input quantization.
    assert s['coverage_lower_bound_rad']==pytest.approx(turns*math.tau)


def test_oscillation_does_not_accumulate_absolute_noise_as_coverage():
    i=ImuYawIntegrator(error_bound=model());t=0.
    i.record(sample(t,0.))
    for k in range(2000):
        t+=.01;i.record(sample(t,.5 if k//50%2==0 else -.5))
    s=i.snapshot(now=100.+t)
    assert abs(s['signed_rotation_rad'])<.01
    assert s['angular_extent_rad']<.26<math.tau
    assert s['coverage_lower_bound_rad']<.26


def test_partial_reverse_retraces_coverage_instead_of_adding_to_it():
    i=ImuYawIntegrator(error_bound=model());t=0.;i.record(sample(0.,.5))
    for k in range(1,401):
        t=k*.01;i.record(sample(t,.5 if k<=300 else -.5))
    s=i.snapshot(now=104.)
    assert s['signed_rotation_rad']==pytest.approx(1.005)
    assert s['angular_extent_rad']==pytest.approx(1.5)


@pytest.mark.parametrize('fault',['missing','delayed','duplicate','reverse_clock','receipt_clock',
 'future','stale','wrong_frame','producer','multiple_publishers','bool_count','nan','infinity',
 'bool_rate','overspeed','covariance_unavailable','covariance_nan','stamp_bool','missing_covariance'])
def test_faults_are_sticky_and_never_certify_a_full_circle(fault):
    i=ImuYawIntegrator(error_bound=model());i.record(sample(0.));i.record(sample(.01))
    bad=sample(.02)
    if fault=='missing':bad=None
    elif fault=='delayed':bad=sample(.5)
    elif fault=='duplicate':bad=sample(.01)
    elif fault=='reverse_clock':bad=sample(.005)
    elif fault=='receipt_clock':bad['received_monotonic_seconds']=99.
    elif fault=='future':bad['source_age_seconds']=-.001
    elif fault=='stale':bad['source_age_seconds']=.301
    elif fault=='wrong_frame':bad['frame_id']='base_link'
    elif fault=='producer':bad['producer']='/imu_interface:new-gid:reader-1'
    elif fault=='multiple_publishers':bad['publisher_count']=2
    elif fault=='bool_count':bad['publisher_count']=True
    elif fault=='nan':bad['angular_velocity'][2]=float('nan')
    elif fault=='infinity':bad['angular_velocity'][0]=float('inf')
    elif fault=='bool_rate':bad['angular_velocity'][2]=True
    elif fault=='overspeed':bad['angular_velocity'][2]=1.01
    elif fault=='covariance_unavailable':bad['angular_velocity_covariance'][0]=-1.
    elif fault=='covariance_nan':bad['angular_velocity_covariance'][3]=float('nan')
    elif fault=='stamp_bool':bad['source_stamp_ns']=True
    elif fault=='missing_covariance':bad.pop('angular_velocity_covariance')
    i.record(bad)
    for k in range(51,151):i.record(sample(k*.01))
    s=i.snapshot(now=101.5)
    assert s['fault_reasons'] and not s['integration_valid'] and not s['coverage_eligible']
    assert s['coverage_lower_bound_rad'] is None


def test_missing_stream_becomes_stale_without_waiting_for_another_message():
    i=ImuYawIntegrator(error_bound=model());i.record(sample(0.));i.record(sample(.01))
    assert i.snapshot(now=100.01)['coverage_eligible']
    assert not i.snapshot(now=100.31)['fresh']
    assert not i.snapshot(now=100.31)['coverage_eligible']


def test_no_model_or_unknown_covariance_cannot_fabricate_a_confidence_bound():
    i=ImuYawIntegrator()
    s=run_trace(i,14.,.5)
    assert s['integration_valid'] and s['signed_rotation_rad']>math.tau
    assert s['gyro_covariance_unknown'] and not s['coverage_eligible']
    assert s['uncertainty_bound_rad'] is None and s['coverage_lower_bound_rad'] is None
    assert s['observed_stationary_drift_rad'] is None


def test_positive_covariance_alone_is_not_a_validated_error_model():
    i=ImuYawIntegrator()
    i.record(sample(0.,angular_velocity_covariance=[.001,0,0,0,.001,0,0,0,.001]))
    i.record(sample(.01,angular_velocity_covariance=[.001,0,0,0,.001,0,0,0,.001]))
    s=i.snapshot(now=100.01)
    assert not s['gyro_covariance_unknown'] and not s['coverage_eligible']


def test_validated_error_budget_includes_drift_interpolation_and_timestamp_terms():
    i=ImuYawIntegrator(error_bound=model(rate_error_rad_s=.002,acceleration_rad_s2=1.,timestamp_error_seconds=.01))
    s=run_trace(i,1.,.5)
    assert s['uncertainty_bound_rad']==pytest.approx(.002+.005+.010+.020)
    assert s['coverage_lower_bound_rad']==pytest.approx(.5-2*.037)


def test_known_stationary_drift_is_reported_without_automatic_zeroing():
    i=ImuYawIntegrator(known_stationary=True)
    s=run_trace(i,30.,.01)
    assert s['observed_stationary_drift_rad']==pytest.approx(.3)
    assert s['signed_rotation_rad']==pytest.approx(.3)
    assert s['observed_mean_raw_rate_rad_s']==pytest.approx(.01)
    assert not s['coverage_eligible']
    calibrated=ImuYawIntegrator(error_bound=model(bias_rad_s=.01),known_stationary=True)
    c=run_trace(calibrated,1.,.01)
    assert c['signed_rotation_rad']==pytest.approx(0.)
    assert c['observed_stationary_drift_rad']==pytest.approx(.01)


def test_gap_is_not_filled_by_commanded_speed():
    i=ImuYawIntegrator();i.record(sample(0.));i.record(sample(.01));angle=i.angle
    i.record(sample(1.))
    assert i.angle==angle and i.max_gap==pytest.approx(.99)
    assert i.snapshot(now=101.)['fault_reasons']==['imu_timestamp_gap_or_clock_jump']


def test_reader_snapshots_are_bounded_and_do_not_share_mutable_fault_lists():
    i=ImuYawIntegrator();run_trace(i,30.,0.)
    assert len(i.history)==2048
    s=i.snapshot(now=130.);s['fault_reasons'].append('invented')
    assert not i.faults


def test_turn_evidence_separates_commanded_from_measured_and_post_stop_brackets():
    i=ImuYawIntegrator();i.record(sample(0.));i.record(sample(.01));before=i.snapshot(now=100.01)
    i.record(sample(.02,.25));after=i.snapshot(now=100.02)
    e=turn_evidence(before,after,commanded_angle_rad=.5,stopped_monotonic_seconds=100.03)
    assert e['measured_signed_angle_rad']==pytest.approx(.00375)
    assert e['commanded_angle_rad']==.5 and e['post_stop_sample_pending']
    assert e['interval_valid'] and not e['coverage_eligible']
    e['before']['fault_reasons'].append('unshared')
    assert not before['fault_reasons']


def test_read_only_observer_does_no_io_by_default(monkeypatch):
    monkeypatch.delenv('MARVIN_IMU_SEARCH_DIAGNOSTICS_ENABLED',raising=False)
    o=ImuYawObserver();o.start()
    assert o._thread is None and not o.snapshot()['coverage_eligible']
    o.stop()


def test_observer_retains_first_post_stop_sample_without_blocking(monkeypatch):
    o=ImuYawObserver();o.record(sample(0.));o.record(sample(.01));o.record(sample(.02))
    assert o.first_after(100.01)['source_stamp_ns']==sample(.02)['source_stamp_ns']
    assert o.first_after(101.) is None


def test_old_amcl_reader_is_gone_and_cached_gyro_reader_never_calls_bridge(tmp_path,monkeypatch):
    from test_apriltag_display_only_mission import demo_bundle
    rt,*_=demo_bundle(tmp_path,monkeypatch)
    rt.robot_client._request=lambda *a,**k:pytest.fail('IMU cache read contacted Bridge')
    rt.marvin_search_yaw.record(sample(0.));rt.marvin_search_yaw.record(sample(.01))
    out=rt._marvin_search_yaw_sample()
    assert out['measurement_kind']=='imu_gyro_integral' and not out['coverage_eligible']


def test_default_runtime_search_stays_point_two_five_and_never_relocates(tmp_path,monkeypatch):
    from test_apriltag_display_only_mission import demo_bundle
    from test_find_marvin_closed_loop import motions
    import runtime
    assert runtime.FULL_SEARCH_MOTION_ENABLED is False
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    rt._active_localization_lidar_is_current=lambda:pytest.fail('Measurement mode evaluated relocation')
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    out=rt.run_once()
    assert out['state']=='SEARCH_EXHAUSTED' and out['search_turns']==26
    assert all(m==('turn','LEFT',.25,1.) for m in motions(events))
    assert out['completed_strafe_actions']==0 and out['completed_forward_actions']==0
    assert out['apriltag_search']['motion_measurement_only']
    assert out['apriltag_search']['relocations_completed']==0
    assert all('search_yaw_measurement' in row['result'] for row in out['history'])


def test_relocation_executor_is_hard_disabled_in_measurement_candidate(tmp_path,monkeypatch):
    from test_apriltag_display_only_mission import demo_bundle
    rt,*_=demo_bundle(tmp_path,monkeypatch)
    rt.robot_client.motion=lambda **k:pytest.fail('Disabled strafe reached motion')
    out=rt._execute_apriltag_motion(kind='STRAFE_LEFT',source_frame_stamp_ns=1,dispatch_guard=lambda:True)
    assert out['reason']=='apriltag_relocation_not_enabled_measurement_only'


@pytest.mark.parametrize('point',['gyro_sample','gyro_snapshot'])
def test_stop_preempts_before_next_search_command(tmp_path,monkeypatch,point):
    from test_apriltag_display_only_mission import demo_bundle
    from test_find_marvin_closed_loop import motions
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    original=rt._marvin_search_yaw_sample
    def preempt():
        if point=='gyro_sample':rt.marvin_search_yaw.record(sample(0.))
        out=original();rt.submit_intent(dict(intent='STOP'));return out
    rt._marvin_search_yaw_sample=preempt
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='STOPPED' and result['behavior']=='STOP'
    assert not motions(events) and rt.get_status()['active_mission'] is None


def test_actual_mission_retains_sample_brackets_and_separate_command_angle(tmp_path,monkeypatch):
    from test_apriltag_display_only_mission import demo_bundle
    from test_marvin_apriltag import image,frame
    from test_find_marvin_closed_loop import motions
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    origin=clock[0];observer=rt.marvin_search_yaw
    def record(mono,rate):
        d=sample(mono-100.,rate)
        observer.record(d)
    # Production diagnostics preflight establishes publisher/clock continuity
    # before a mission; emulate that stationary sensor warm-up explicitly.
    for k in range(4):record(time.monotonic()-.04+k*.01,0.)
    request=rt.robot_client._request
    def transport(method,path,payload=None):
        start=time.monotonic()
        out=request(method,path,payload)
        if path=='/motion':
            for k in range(1,101):record(start+k*.01,payload['angular_z'])
        return out
    rt.robot_client._request=transport
    select=b.set_marvin_target_mode
    def mode(value):
        select(value)
        if value=='apriltag':
            def fetch():
                clock[0]+=50_000_000;record(time.monotonic(),0.)
                return frame(image(size=160) if motions(events) else image(None),stamp=clock[0])
            b._marvin_apriltag_observer.fetch_frame=fetch
    b.set_marvin_target_mode=mode
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert motions(events)==[('turn','LEFT',.25,1.)]
    m=result['history'][0]['result']['search_yaw_measurement']
    assert m['commanded_angle_rad']==.25 and m['measured_signed_angle_rad']>0
    assert m['interval_valid'] and not m['coverage_eligible']
    assert not m['post_stop_sample_pending']
    assert m['after']['source_stamp_ns']>m['before']['source_stamp_ns']
    assert m['after']['uncertainty_bound_rad'] is None
    assert m['gyro_samples'] and all('angular_velocity' in s for s in m['gyro_samples'])
    assert result['progress_diagnostics']['actions'][0]['search_yaw_measurement']==m


def test_imu_subscriber_has_only_sensor_subscription_and_serializes_invalid_samples(monkeypatch,capsys):
    import sys
    from types import SimpleNamespace
    import importlib.util
    from pathlib import Path
    spec=importlib.util.spec_from_file_location('offline_imu_helper',Path(__file__).parent/'scripts'/'marvin_imu_yaw_observer.py')
    helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)
    callbacks=[];events=[]
    class Node:
        def __init__(self,*a,**k):pass
        def create_subscription(self,kind,topic,cb,qos):
            assert topic=='/imu/data';callbacks.append(cb)
        def get_publishers_info_by_topic(self,topic):
            return [SimpleNamespace(node_namespace='/',node_name='imu_interface',endpoint_gid=bytes(24))]
        def get_clock(self):return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10**12))
        def destroy_node(self):events.append('destroy')
    def spin(node):
        def message(value):
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1000,nanosec=0),frame_id='imu_link'),
                angular_velocity=SimpleNamespace(x=0.,y=0.,z=value),angular_velocity_covariance=[0.]*9)
        callbacks[0](message(.25));callbacks[0](message(float('nan')))
    monkeypatch.setitem(sys.modules,'rclpy',SimpleNamespace(init=lambda:None,spin=spin,shutdown=lambda:events.append('shutdown')))
    monkeypatch.setitem(sys.modules,'rclpy.node',SimpleNamespace(Node=Node))
    monkeypatch.setitem(sys.modules,'rclpy.qos',SimpleNamespace(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules,'sensor_msgs',SimpleNamespace())
    monkeypatch.setitem(sys.modules,'sensor_msgs.msg',SimpleNamespace(Imu=object))
    helper.main()
    import json
    rows=[json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert rows[0]['angular_velocity']==[0.,0.,.25] and rows[1]['angular_velocity'] is None
    assert rows[0]['producer'].startswith('/imu_interface:') and events==['destroy','shutdown']


def test_runtime_shutdown_requests_controller_stop_before_imu_cleanup(tmp_path,monkeypatch):
    from test_apriltag_display_only_mission import demo_bundle
    rt,*_=demo_bundle(tmp_path,monkeypatch)
    order=[]
    rt.forward_interlock.stop=lambda:order.append('controller_stop')
    rt.marvin_search_yaw.stop=lambda:order.append('imu_cleanup')
    rt.stop()
    assert order.index('controller_stop')<order.index('imu_cleanup')


def test_missing_ros_helper_remains_unavailable_without_motion_or_io():
    observer=ImuYawObserver()
    # The offline launcher denies Popen. Exercise the actual failure path.
    observer._read_ros()
    assert observer.status=='imu_subscriber_unavailable'
    assert not observer.snapshot()['coverage_eligible']


def test_integer_source_stamp_differences_preserve_nanosecond_precision():
    i=ImuYawIntegrator();a=sample(0.);a['source_stamp_ns']=1_792_632_600_123_456_789
    b=copy.deepcopy(a);b['source_stamp_ns']+=1;b['received_monotonic_seconds']+=1e-9
    i.record(a);i.record(b)
    assert i.angle==pytest.approx(.5e-9,abs=1e-20)
    s=i.snapshot(now=b['received_monotonic_seconds'])
    assert s['source_stamp_ns_decimal']==str(b['source_stamp_ns'])
    s['angular_velocity'][2]=999.
    assert i.snapshot(now=b['received_monotonic_seconds'])['angular_velocity'][2]==.5
