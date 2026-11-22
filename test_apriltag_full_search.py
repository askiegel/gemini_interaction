"""Offline search/relocation replays: synthetic pose, scans, decoded camera pairs.

No claim of measured physical rotation or clearance is made by these fixtures.
"""
import copy
import math
import time

import pytest

from marvin_apriltag_search import (SearchCoverage, select_relocation,
    RELOCATION_SPEED, RELOCATION_SECONDS)
from test_apriltag_display_only_mission import demo_bundle
from test_marvin_apriltag import offline, frame, image
from test_find_marvin_closed_loop import motions
from test_local_motion_safety_envelope import state, geometry_with_point


def pose(yaw=0., stamp=1., source=('IMU', 'synthetic-session-1'), sigma=0.):
    return dict(measurement_kind='imu_gyro_integral', integration_valid=True,
        source_stamp_ns=round(stamp*1e9), source=source, signed_rotation_rad=yaw,
        uncertainty_bound_rad=2*sigma, coverage_eligible=True,
        maximum_physical_rate_rad_s=1., received_monotonic_seconds=time.monotonic())


@pytest.mark.parametrize('rate', [.50, .18, -.50])
def test_full_physical_circle_counts_measured_underrotation_not_26_commands(rate):
    c = SearchCoverage(); angle = 0.; stamp = 1.
    while c.next_duration() is not None:
        duration = c.next_duration()
        before = pose(angle, stamp)
        angle += rate*duration; stamp += duration
        c.completed_turn(before, pose(angle, stamp), duration=duration)
    assert c.complete and c.measured_radians >= math.tau
    assert c.turns == (35 if abs(rate)==.18 else 13)
    assert abs(angle) < math.tau+.06  # No unnecessary extra revolution.
    if abs(rate)==.18:
        assert c.turns > 26 and c.commanded_radians > math.tau


def test_retraced_headings_and_covariance_do_not_inflate_coverage():
    c=SearchCoverage(); angle=0.
    for i in range(20):
        previous=angle; angle += .5 if i%2==0 else -.5
        c.completed_turn(pose(previous, i+1, sigma=.02), pose(angle, i+2, sigma=.02), duration=1.)
    assert c.commanded_radians==10. and c.measured_radians==pytest.approx(.42)
    assert not c.complete


@pytest.mark.parametrize('fault', ['missing', 'source', 'stamp', 'jump', 'gap'])
def test_broken_yaw_provenance_never_certifies_a_circle(fault):
    c=SearchCoverage(); before=pose(); after=pose(.5,2.)
    if fault=='missing': after=None
    elif fault=='source': after['source']=('other',)
    elif fault=='stamp': after['source_stamp_ns']=1_000_000_000
    elif fault=='jump': after['signed_rotation_rad']=2.
    elif fault=='gap':
        c.completed_turn(before,after,duration=1.)
        before=pose(1.5,3.);after=pose(2.,4.)
    c.completed_turn(before,after,duration=1.)
    assert not c.verified and not c.complete


def test_old_amcl_orientation_cannot_certify_imu_coverage():
    c=SearchCoverage()
    c.completed_turn(dict(yaw=0.,stamp=1.,source='AMCL'),dict(yaw=.5,stamp=2.,source='AMCL'),duration=1.)
    assert not c.verified and not c.complete


def clearance(*, point=None, age=0.):
    s=state(age=age)
    s.update(acquisition_sequence=20,received_monotonic_seconds=time.monotonic())
    if point:s['local_motion_geometry']=geometry_with_point(*point)
    return s


@pytest.mark.parametrize('point,direction',[((0.,.47),'RIGHT'),((0.,-.47),'LEFT'),
    ((0.,.8),'RIGHT'),((0.,-.8),'LEFT')])
def test_relocation_prefers_greater_verified_clearance(point,direction):
    s=clearance(point=point); out=select_relocation(s,s['producer_session'])
    assert out['available'] and out['direction']==direction
    assert out['commanded_distance_bound_m']==pytest.approx(.04)


@pytest.mark.parametrize('fault',['missing','stale','empty','partial','obstructed','session','sequence'])
def test_clearance_absence_is_never_permission_to_strafe(fault):
    s=clearance(); session=s['producer_session']
    if fault=='missing':s=None
    elif fault=='stale':s['received_monotonic_seconds']-=1.
    elif fault=='empty':s['local_motion_geometry']['points']=[]
    elif fault=='partial':s['local_motion_geometry']['sectors']['left']['valid_sample_count']=0
    elif fault=='obstructed':s['local_motion_geometry']=geometry_with_point(0.,.2)
    elif fault=='session':session='retired'
    elif fault=='sequence':s['acquisition_sequence']=None
    assert not select_relocation(s,session)['available']


def search_bundle(tmp_path, monkeypatch, *, rate=.5, clear=True, stop_on=None, target_after=None):
    # Exercise retained future policy only with an explicit offline test patch.
    # Runtime defaults to the deployed .25rad/s/26-turn policy; no env flag enables it.
    monkeypatch.setattr('runtime.FULL_SEARCH_MOTION_ENABLED',True)
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    status=robot.status
    def capable():
        out=status();out['motion_capabilities']=dict(linear_y=True,max_linear_y=.08)
        return out
    robot.status=capable
    request=rt.robot_client._request; angle=[0.]; payloads=[]; inflight=[False]
    def transport(method,path,payload=None,**kw):
        if path!='/motion':return request(method,path,payload)
        assert not inflight[0]; inflight[0]=True
        try:
            payloads.append(copy.deepcopy(payload))
            out=request(method,path,payload)
            payloads[-1]['completed_source_ns']=clock[0]
            angle[0]+=payload['angular_z']*payload['duration']*rate/.5
            kind='strafe' if payload.get('linear_y') else 'turn' if payload['angular_z'] else 'forward'
            if stop_on==kind:rt.submit_intent(dict(intent='STOP'))
            return out
        finally:inflight[0]=False
    rt.robot_client._request=transport
    rt._marvin_search_yaw_sample=lambda:pose(angle[0],clock[0]/1e9)
    rt._active_localization_lidar_is_current=lambda:('mayday-session',clearance(point=(0.,.8)) if clear else None)
    native=b.set_marvin_target_mode
    def select(mode):
        native(mode)
        if mode=='apriltag' and target_after is not None:
            def fetch():
                clock[0]+=50_000_000
                found=len(payloads)>=target_after
                # A centered near tag stops at preserved visual arrival.
                return frame(image(size=160) if found else image(None),stamp=clock[0])
            b._marvin_apriltag_observer.fetch_frame=fetch
    b.set_marvin_target_mode=select
    return rt,events,clock,payloads


def run(rt):
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    return rt.run_once()


def test_full_scan_relocate_and_second_scan_are_finite_and_accounted(tmp_path,monkeypatch):
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch)
    out=run(rt)
    assert out['state']=='SEARCH_EXHAUSTED',out['reason']
    s=out['apriltag_search']
    assert s['relocations_completed']==1 and len(s['locations'])==2
    assert all(p['full_circle_verified'] for p in s['locations'])
    assert out['search_turns']==26 and out['completed_strafe_actions']==1
    assert out['actions_executed']==27 and out['completed_forward_actions']==0
    assert [m[0] for m in motions(events)]==['turn']*13+['strafe']+['turn']*13
    strafe=payloads[13]
    assert strafe['linear_y']==-.08 and strafe['duration']==.5 and 'motion_context' not in strafe
    assert all(p['motion_context']=='find_marvin_apriltag_search_supervised' and abs(p['angular_z'])==.5
        and 0<p['duration']<=1. for p in payloads if not p.get('linear_y'))
    assert out['stop_result']['ok']
    for previous,row in zip(payloads,out['history'][1:]):
        support=row['observation']['apriltag_support']
        assert all(p['source_frame_stamp_ns']>previous['completed_source_ns'] for p in support)


def test_measured_search_continues_past_old_26_turn_limit(tmp_path,monkeypatch):
    # Slower synthetic physical yaw. Fast observations keep this replay within
    # the unchanged 120s supervisor ceiling; normal 3s absence waits may not.
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch,rate=.18,clear=False)
    rt.behavior_manager.MARVIN_POST_TURN_FRAME_TIMEOUT_SECONDS=.30
    out=run(rt)
    assert out['search_turns']>26,out['reason']
    assert out['state']=='RELOCATION_UNAVAILABLE'
    assert out['apriltag_search']['locations'][0]['full_circle_verified']


def test_no_clearance_refuses_stationary_after_verified_circle(tmp_path,monkeypatch):
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch,clear=False)
    out=run(rt)
    assert out['state']=='RELOCATION_UNAVAILABLE' and len(payloads)==13
    assert out['completed_strafe_actions']==0 and out['stop_result']['ok']


@pytest.mark.parametrize('count',[1,13,14,17])
def test_valid_id_pair_immediately_ends_search_or_new_location_scan(tmp_path,monkeypatch,count):
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch,target_after=count)
    out=run(rt)
    assert out['state']=='SAFE_APPROACH_COMPLETE',out['reason']
    assert len(payloads)==count and out['safe_approach_evidence']['safe_approach_complete']
    assert len(out['safe_approach_evidence']['visual_frames'])==3


@pytest.mark.parametrize('kind',['turn','strafe'])
def test_stop_preempts_search_and_relocation_without_replay(tmp_path,monkeypatch,kind):
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch,stop_on=kind)
    out=run(rt)
    assert out['state']=='STOPPED'
    assert len(payloads)==(1 if kind=='turn' else 14)
    assert out['behavior']=='STOP' and events.count('stop')>=2
    assert rt.get_status()['active_mission'] is None
    assert not rt.forward_interlock.status()['pending_forward']


def test_global_deadline_stops_slow_unfinished_circle(tmp_path,monkeypatch):
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch,rate=.18)
    out=run(rt)
    assert out['state']=='SEARCH_DEADLINE_EXCEEDED',out['reason']
    assert out['apriltag_search']['relocations_completed']==0
    assert out['stop_result']['ok'] and not any(p.get('linear_y') for p in payloads)


@pytest.mark.parametrize('fault',['stale','blocked','direction','sequence','session'])
def test_changed_clearance_at_dispatch_refuses_relocation(tmp_path,monkeypatch,fault):
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch)
    original=rt._active_localization_lidar_is_current; calls=[0]
    def changed():
        session,s=original();calls[0]+=1
        if calls[0]>1:
            if fault=='stale':s['received_monotonic_seconds']-=1.
            elif fault=='blocked':s['local_motion_geometry']=geometry_with_point(0.,.2)
            elif fault=='direction':s['local_motion_geometry']=geometry_with_point(0.,-.8)
            elif fault=='sequence':s['acquisition_sequence']=19
            elif fault=='session':session='other'
        return session,s
    rt._active_localization_lidar_is_current=changed
    out=run(rt)
    assert out['state']=='BLOCKED' and len(payloads)==13
    assert out['completed_strafe_actions']==0 and out['stop_result']['ok']


def test_global_deadline_is_not_reset_at_second_location(tmp_path,monkeypatch):
    rt,events,clock,payloads=search_bundle(tmp_path,monkeypatch,rate=.25)
    out=run(rt)
    assert out['state']=='SEARCH_DEADLINE_EXCEEDED',out['reason']
    assert out['apriltag_search']['relocations_completed']==1
    first,second=out['apriltag_search']['locations']
    assert first['full_circle_verified'] and not second['full_circle_verified']
    assert out['completed_strafe_actions']==1 and out['stop_result']['ok']
