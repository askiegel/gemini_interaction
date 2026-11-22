"""Offline production JIT veto transitions; no robot, HTTP or services."""
import copy
import json
import math
from pathlib import Path
import socket
import time

import pytest

from marvin_bypass_episode import end_bypass_episode, MAX_BYPASS_EPISODE_STEPS
from marvin_jit_replan import jit_replan_candidate, MAX_JIT_REPLANS_PER_MISSION
from marvin_local_obstacle_avoidance import select_marvin_escape_action, MAX_LOCAL_AVOIDANCE_ACTIONS
from marvin_route_obstruction import evaluate_marvin_route
from test_find_marvin_closed_loop import run, motions
from test_marvin_jit_veto_blocked_wait import evidence_bundle
from test_marvin_lateral_avoidance import strafe_runtime
from test_marvin_local_bypass import scene_plan
from test_marvin_bypass_continuation import neutral_case
from test_marvin_live_proof_continuation import initial, arm, step, complete


@pytest.fixture(autouse=True)
def offline_only(monkeypatch):
    def forbidden(*a, **kw):
        raise AssertionError('JIT-replan tests cannot access robot/network/services')
    monkeypatch.setattr(socket, 'socket', forbidden)
    monkeypatch.setattr('subprocess.Popen', forbidden)


def candidate(state, old, *, vetoed='BYPASS_FORWARD', remaining=1, history=(), association=None):
    association = association or {'target_bearing_degrees': 0., 'verified_marvin_distance_m': 1.2}
    return jit_replan_candidate({'snapshot': state, 'association': association},
        expected_session=old['producer_session'], previous_selection=old,
        vetoed_action_type=vetoed, remaining_avoidance_actions=remaining,
        allow_strafe=True, history=history)


def recovery_case():
    state, old = neutral_case()
    old = end_bypass_episode(old, 'marvin_local_bypass_jit_veto')
    for point in state['local_motion_geometry']['points']:
        if .4 < point['x_m'] < 1.: point['y_m'] = -.14496778174072023
    return state, old


def reconstructed_scan(selection):
    """Synthetic cloud reproducing retained route aggregates, not a raw scan.

    The nearest point, extent, minimum side separation, count and max overlap
    constrain this reconstruction. Unretained obstacle shape remains unknown.
    """
    route = selection['route']; a = selection['target_association']
    theta = math.radians(a['target_bearing_degrees']); c, s = math.cos(theta), math.sin(theta)
    gap = .45-route['corridor_overlap_m']
    min_y = -route['blocking_obstacle_minimum_side_separation_m']
    min_x = (gap+c*min_y)/s
    points = [(route['blocking_obstacle_x_m'],route['blocking_obstacle_y_m']),
              (min_x,min_y), (route['blocking_obstacle_longitudinal_extent_m'],-.17)]
    points += [(.59+i*.0003,-.16) for i in range(route['route_occupancy']-3)]
    state, _ = scene_plan(points, association=a)
    state.update(producer_session=selection['producer_session'],
                 acquisition_sequence=selection['acquisition_sequence'])
    names=('front','front_left','left','rear_left','rear','rear_right','right','front_right')
    for name in names:
        if name in ('front_left','left','rear_left'):
            state['local_motion_geometry']['sectors'][name]['minimum_distance_from_base_m']=selection['left_clearance_m']
        if name in ('front_right','right','rear_right'):
            state['local_motion_geometry']['sectors'][name]['minimum_distance_from_base_m']=selection['right_clearance_m']
    return state


def live_case():
    f=json.loads((Path(__file__).parent/'test_fixtures/marvin_031fe9af_jit_replan.json').read_text())
    old=copy.deepcopy(f['previous_selection']);post=f['first_post_action_bypass_progress']
    old['bypass_step_completion']['source_frame_stamp_ns']=int(old['bypass_step_completion']['source_frame_stamp_ns'])
    progress={k:v for k,v in post.items() if k not in {'route','target_association','progress_improved',
        'actual_route_occupancy','actual_max_overlap_m','actual_blocker_centerline_clearance_m'}}
    old['first_post_action_bypass_progress']=progress
    old['bypass_step_outcome']=dict(progress=copy.deepcopy(progress), producer_session=old['producer_session'],
        action_acquisition_sequence=old['acquisition_sequence'], acquisition_sequence=post['target_association']['acquisition_sequence'])
    planned=reconstructed_scan(f['planned_selection']); jit=reconstructed_scan(f['jit_selection'])
    return f,planned,jit,old


def test_retained_veto_state_replays_natural_continuation_then_recovery():
    f,planned,jit,old=live_case();a=f['planned_selection']['target_association']
    chosen=select_marvin_escape_action(planned,a,expected_session=old['producer_session'],
        allow_strafe=True,previous_selection=old,remaining_avoidance_actions=1)
    assert chosen['action_type']=='BYPASS_FORWARD' and chosen['bypass_continuation']
    assert chosen['acquisition_sequence']==7567
    assert not chosen['meaningful_progress']
    route=evaluate_marvin_route(jit,f['jit_selection']['target_association'],expected_session=old['producer_session'])
    for key in ('route_occupancy','corridor_overlap_m','blocking_obstacle_x_m','blocking_obstacle_y_m',
                'blocking_obstacle_longitudinal_extent_m','blocking_obstacle_centerline_clearance_m'):
        assert route[key]==pytest.approx(f['jit_selection']['route'][key])
    ended=end_bypass_episode(old,'marvin_local_bypass_jit_veto')
    replan=candidate(jit,ended,association=f['jit_selection']['target_association'])
    assert replan['eligible'] and replan['alternative_action_type']=='STRAFE_LEFT'
    assert replan['selection']['post_bypass_lateral_recovery_selected']
    assert 'BYPASS_FORWARD' in replan['selection']['ineffective_action_types']
    assert f['avoidance_count']==5 and f['bypass_count']==2
    assert replan['acquisition_sequence']==7568 and not replan['motion_authority']
    assert replan['selection']['options']['STRAFE_LEFT']['predicted_route']['route_to_marvin_obstructed']


def test_one_fresh_replan_is_advisory_and_does_not_spend_a_slot():
    state,old=recovery_case();before=copy.deepcopy(old)
    r=candidate(state,old)
    assert r['eligible'] and r['alternative_action_type']=='STRAFE_LEFT'
    assert r['motion_authority'] is False and old==before
    assert old['bypass_episode']['active'] is False
    assert 'BYPASS_FORWARD' in old['ineffective_action_types']


@pytest.mark.parametrize('advance',['sequence','camera_only','one_return','small_overlap','worsening'])
def test_equivalent_or_nonimproving_epochs_cannot_spin(advance):
    state,old=recovery_case();first=candidate(state,old)
    state['acquisition_sequence']+=1
    if advance=='camera_only':old['source_frame_stamp_ns']=1791513460608223383
    if advance=='one_return':first['route']['route_occupancy']+=1
    if advance=='small_overlap':first['route']['corridor_overlap_m']+=.005
    if advance=='worsening':first['route']['corridor_overlap_m']-=.02
    second=candidate(state,old,history=[first])
    assert not second['eligible'] and second['reason']=='equivalent_jit_veto_epoch'


def test_newer_material_improvement_can_establish_new_replan_epoch():
    state,old=recovery_case();first=candidate(state,old)
    first['route']['corridor_overlap_m']+=.02
    state['acquisition_sequence']+=1
    assert candidate(state,old,history=[first])['eligible']


def test_new_material_geometry_still_has_finite_mission_replan_bound():
    state,old=recovery_case();history=[candidate(state,old)]*MAX_JIT_REPLANS_PER_MISSION
    state['acquisition_sequence']+=1
    assert candidate(state,old,history=history)['reason']=='jit_replan_limit_reached'


@pytest.mark.parametrize('fault',['no_budget','used_recovery','unsafe','no_alternative','stale','session','coverage','invalid'])
def test_no_legal_alternative_rejects_immediate_replan(fault):
    state,old=recovery_case();remaining=1
    if fault=='no_budget':remaining=0
    if fault=='used_recovery':old['post_bypass_lateral_recovery_used']=True
    if fault=='unsafe':state['local_motion_geometry']['points'].append({'x_m':0.,'y_m':.3})
    if fault=='no_alternative':
        for p in state['local_motion_geometry']['points']:
            if .4<p['x_m']<1.:p['x_m']=.4; p['y_m']=0.
    if fault=='stale':state['received_monotonic_seconds']-=1.
    if fault=='session':state['producer_session']='other'
    if fault=='coverage':state['local_motion_geometry']['sectors']['rear']['valid_sample_count']=0
    if fault=='invalid':state['valid']=False
    assert not candidate(state,old,remaining=remaining)['eligible']


def test_shared_selector_cannot_offer_retry_of_vetoed_primitive():
    state,old=recovery_case()
    assert not candidate(state,old,vetoed='STRAFE_LEFT')['eligible']


@pytest.mark.parametrize('fault',['uncertain','transport','stop','bridge_nonzero','ros','session','stale','owner','pending','coverage'])
def test_runtime_negative_certificate_and_stop_gates_are_reused(fault,tmp_path,monkeypatch):
    bundle,result,admit=evidence_bundle(tmp_path,monkeypatch);r,_,robot,_,_=bundle
    guard=lambda:True
    if fault=='uncertain':result['delivery_uncertain']=True
    if fault=='transport':result['transport_attempted']=True
    if fault=='stop':result['stop_result']={'ok':False}
    if fault in ('bridge_nonzero','ros'):
        status=robot.status
        def bad():
            v=status()
            if fault=='bridge_nonzero':v['motion']['linear_y']=.08
            else:v['ros_ready']=False
            return v
        robot.status=bad
    if fault=='session':result['pre_transport_jit_veto']['lidar_snapshot']['producer_session']='other'
    if fault=='stale':result['pre_transport_jit_veto']['lidar_snapshot']['received_monotonic_seconds']-=1.
    if fault=='owner':guard=lambda:False
    if fault=='pending':r.forward_interlock.status=lambda:dict(active_forward=False,pending_forward=True)
    if fault=='coverage':result['pre_transport_jit_veto']['lidar_snapshot']['local_motion_geometry']['sectors']['rear']['valid_sample_count']=0
    assert admit(guard=guard) is None and not motions(bundle[3])


def mission_bundle(tmp_path,monkeypatch,*,clear=False,repeat_veto=False,old_camera=False,fault=None):
    # Independent synthetic stopped scenes, not integration of commanded travel.
    scenes=[[(.63,-.04)],[(.63,-.09)],[(.63,-.14)],[(.63,-.18)],
            [(.58,-.18)],[(.58,-.18)],None if clear else [(.58,-.22)]]
    b,_,_=strafe_runtime(tmp_path,monkeypatch,[(0,1.1)]*40,scenes)
    r,behavior,robot,events,clock=b;flags={'veto':None,'semantic':0,'recovery':None}
    approach=behavior.execute_single_marvin_approach_step
    def bypass(**kw):
        if kw.get('local_selection_validator') and len(motions(events))==5:
            scenes[5]=[(.58,-.14496778174072023)]
        value=approach(**kw)
        if value.get('reason')=='marvin_local_bypass_jit_veto':
            flags['veto']=copy.deepcopy(value)
            if fault=='transport':value['transport_attempted']=True
            if fault=='uncertain':value['delivery_uncertain']=True
            if fault=='stop':robot.stop=lambda:{'ok':False}
            if fault=='session':value['pre_transport_jit_veto']['lidar_snapshot']['producer_session']='other'
            if fault=='stale':value['pre_transport_jit_veto']['lidar_snapshot']['received_monotonic_seconds']-=1.
            if fault=='bridge':
                status=robot.status
                robot.status=lambda:dict(status(),motion=dict(status()['motion'],linear_y=.08))
        return value
    behavior.execute_single_marvin_approach_step=bypass
    lateral=behavior.execute_guarded_marvin_lateral_step
    def recovery(**kw):
        if len(motions(events))==5 and repeat_veto:
            scenes[5].append((0.,.50)) # outside direct route, inside lateral swept capsule
        value=lateral(**kw)
        if len(motions(events))>=5:flags['recovery']=copy.deepcopy(value)
        return value
    behavior.execute_guarded_marvin_lateral_step=recovery
    def semantic(*,minimum_source_frame_stamp_ns):
        if flags['veto'] is None:
            behavior._clear_marvin_v2_tracker_episode()
            value=behavior.observe_find_marvin_v2()
            value['preview_result']['strict_tracker_episode']={'initialized_this_observation':True,'continued_existing_tracker':False}
            return value
        flags['semantic']+=1
        assert not flags['veto']['motion_executed']
        assert minimum_source_frame_stamp_ns in r._marvin_alignment_consumed_source_frame_stamps
        assert r._marvin_alignment_observation is None
        assert not r.forward_interlock.status()['active_forward']
        events.append('jit_replan_semantic')
        behavior._clear_marvin_v2_tracker_episode()
        if old_camera:behavior.repeat_camera=True
        value=behavior.observe_find_marvin_v2()
        value['preview_result']['strict_tracker_episode']={'initialized_this_observation':True,'continued_existing_tracker':False}
        return value
    behavior.reacquire_find_marvin_v2=semantic
    behavior.source_offset_ns=1791513460608223382-clock[0]
    if clear:
        behavior.specs=iter([(0,1.1)]*8+[(0,1.05-i*.05) for i in range(12)]+[(0,.5)]*5)
    return b,flags


def test_production_veto_naturally_replans_with_new_authority_and_jit(tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch);r,_,robot,events,_=b;result=run(r)
    assert motions(events)==[('strafe',.08,1.)]*3+[('forward',.1,.5)]*2+[('strafe',.08,1.)]
    assert result['local_avoidance_actions']==6 and result['local_bypass_actions']==2
    assert result['reason']=='find_marvin_local_avoidance_exhausted'
    assert result['blocked_wait_recheck_count']==0 and flags['semantic']==1
    veto=result['history'][5];recovery=result['history'][6]
    assert not veto['motion_executed'] and veto['result']['actions_executed']==0
    assert flags['veto'].get('source_stamp_consumed') is None # primitive does not export consumption
    assert veto['result']['source_stamp_consumed'] # runtime owns exact stamp consumption
    assert veto['source_frame_stamp_ns'] in r._marvin_alignment_consumed_source_frame_stamps
    replan=result['jit_replan_history'][0]
    assert replan['avoidance_actions']==5 and replan['source_stamp_consumed']
    assert type(veto['source_frame_stamp_ns']) is int
    assert veto['source_frame_stamp_ns']<recovery['observation']['identity_source_frame_stamp_ns']<recovery['source_frame_stamp_ns']
    assert recovery['result']['source_stamp_consumed'] and recovery['result']['full_step_completed']
    assert recovery['result']['local_detour']['post_bypass_lateral_recovery_selected']
    assert recovery['action_lidar_evidence'][1]>replan['acquisition_sequence']
    assert result['lidar_wait_history'][-1]['snapshot']['acquisition_sequence']>recovery['action_lidar_evidence'][1]
    assert recovery['result']['stop_result']['ok'] and robot.status()['motion']['linear_y']==0
    assert 'BYPASS_FORWARD' in recovery['result']['local_detour']['ineffective_action_types']
    assert MAX_BYPASS_EPISODE_STEPS==3 and MAX_LOCAL_AVOIDANCE_ACTIONS==6
    assert events[events.index(('strafe',.08,1.), events.index('jit_replan_semantic'))+1]=='stop'


def test_route_clear_after_synthetic_last_slot_recovery_permits_ordinary_forward(tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch,clear=True);result=run(b[0])
    assert result['local_avoidance_actions']==6 and result['local_bypass_actions']==2
    assert result['state']=='ARRIVED' and len(motions(b[3]))>6
    forward=result['history'][7]
    assert forward['state']=='ADVANCING' and forward['result']['motion_executed']
    assert forward['observation']['arrival']['route']['route_to_marvin_obstructed'] is False
    assert not result['local_bypass_active']
    assert result['stop_result']['ok']


def test_replanned_action_veto_enters_wait_and_does_not_spin(tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch,repeat_veto=True);result=run(b[0])
    assert len(result['jit_replan_history'])==1 and flags['semantic']==1
    assert result['reason']=='find_marvin_blocked_wait_exhausted'
    assert result['blocked_wait_reason']=='marvin_local_detour_jit_veto'
    assert result['local_avoidance_actions']==5 and len(motions(b[3]))==5
    assert result['blocked_wait_recheck_count']==12
    assert result['blocked_wait_interval_seconds']==2.


def test_old_camera_cannot_authorize_alternative(tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch,old_camera=True);result=run(b[0])
    assert result['state']=='REVERIFY_REQUIRED' and len(motions(b[3]))==5
    assert len(result['jit_replan_history'])==1
    assert result['stop_result']['ok']


@pytest.mark.parametrize('fault',['transport','uncertain','stop','bridge','session','stale'])
def test_production_uncertain_or_unhealthy_veto_never_replans(fault,tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch,fault=fault);result=run(b[0])
    assert result['state']=='BLOCKED' and not result['jit_replan_history']
    assert flags['semantic']==0 and len(motions(b[3]))==5
    assert result['blocked_wait_recheck_count']==0


def test_proof_veto_remains_human_gated(tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch)
    first=initial(b);complete(b,first,0)
    for count in (1,2,3,4):
        assert arm(b[0])['ok'];v=step(b[0]);complete(b,v,count)
    assert arm(b[0])['ok'];veto=step(b[0])
    controller=veto['controller_result']
    assert controller['state']=='BLOCKED' and controller['reason']=='marvin_local_bypass_jit_veto'
    assert not controller['jit_replan_history'] and flags['semantic']==0
    assert controller['local_avoidance_actions']==5
    assert len(motions(b[3]))==5 and not step(b[0])['execution_authorized']


def test_alignment_does_not_renew_geometry_epoch_or_spend_avoidance_credit():
    state,old=recovery_case();first=candidate(state,old)
    # Rotation changes bearing, but preserves route occupancy/overlap.
    a={'target_bearing_degrees':0.,'verified_marvin_distance_m':1.2}
    state['acquisition_sequence']+=2
    old['alignment_count']=4
    assert candidate(state,old,history=[first],association=a)['reason']=='equivalent_jit_veto_epoch'


def test_reconstructed_budget_analysis_does_not_claim_measured_recovery():
    f,_,jit,old=live_case();a=f['jit_selection']['target_association']
    old=end_bypass_episode(old,'marvin_local_bypass_jit_veto')
    selected=candidate(jit,old,association=a)['selection']
    forecast=selected['options']['STRAFE_LEFT']['predicted_route']
    assert forecast['route_to_marvin_obstructed']
    assert forecast['blocking_obstacle_centerline_clearance_m']<.45
    assert selected['options']['STRAFE_LEFT']['nominal_lateral_displacement_m']==.08
    # An independently specified +0.08 m separation SCENARIO still has a
    # blocked route. It is hypothetical geometry, not observed displacement.
    after=copy.deepcopy(jit);after['acquisition_sequence']+=1
    for p in after['local_motion_geometry']['points']:
        if .4<p['x_m']<.8:p['y_m']-=.08
    route=evaluate_marvin_route(after,a,expected_session=old['producer_session'])
    assert route['route_to_marvin_obstructed']
    exhausted=select_marvin_escape_action(after,a,expected_session=old['producer_session'],
        allow_strafe=True,previous_selection=selected,remaining_avoidance_actions=0)
    assert exhausted['action_type'] is None and exhausted['reason']=='find_marvin_local_avoidance_exhausted'


def test_unconsumed_first_stage_veto_is_retired_before_new_observation(tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch);r=b[0]
    admit=r._marvin_jit_veto_wait_evidence
    def first_stage(result, **kw):
        # Model the earlier executor return BEFORE its stamp-consumption gate.
        r._marvin_alignment_consumed_source_frame_stamps.discard(kw['stamp'])
        result['source_stamp_consumed']=False
        return admit(result, **kw)
    r._marvin_jit_veto_wait_evidence=first_stage
    result=run(r)
    assert flags['semantic']==1 and result['local_avoidance_actions']==6
    assert result['jit_replan_history'][0]['source_stamp_consumed']
    assert result['history'][5]['source_frame_stamp_ns'] in r._marvin_alignment_consumed_source_frame_stamps


@pytest.mark.parametrize('fault',['old_identity','continued_tracker','missing_episode','unmatched','low_quality','wrong_tracker_stamp'])
def test_new_strict_identity_tracker_is_required(fault,tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch);behavior=b[1]
    reacquire=behavior.reacquire_find_marvin_v2
    def corrupt(**kw):
        v=reacquire(**kw);p=v['preview_result'];t=p['opencv_tracker']
        if fault=='old_identity':p['identity_source_frame_stamp_ns']=kw['minimum_source_frame_stamp_ns']
        if fault=='continued_tracker':p['strict_tracker_episode']['continued_existing_tracker']=True
        if fault=='missing_episode':p.pop('strict_tracker_episode')
        if fault=='unmatched':t['matched']=False
        if fault=='low_quality':t['quality']=.79
        if fault=='wrong_tracker_stamp':t['source_frame_stamp_ns']-=1
        return v
    behavior.reacquire_find_marvin_v2=corrupt
    result=run(b[0])
    assert len(motions(b[3]))==5 and result['state'] in {'BLOCKED','REVERIFY_REQUIRED'}
    assert result['stop_result']['ok']


def test_regressed_lidar_cannot_replace_newest_veto_planning_evidence(tmp_path,monkeypatch):
    b,flags=mission_bundle(tmp_path,monkeypatch);behavior=b[1]
    reacquire=behavior.reacquire_find_marvin_v2
    def regress(**kw):
        v=reacquire(**kw)
        behavior.sequence=flags['veto']['pre_transport_jit_veto']['lidar_snapshot']['acquisition_sequence']
        behavior.freeze_lidar=True
        return v
    behavior.reacquire_find_marvin_v2=regress
    result=run(b[0])
    assert result['reason'] in {'find_marvin_jit_replan_newer_lidar_required','find_marvin_lidar_acquisition_sequence_invalid'}
    assert len(motions(b[3]))==5 and result['local_avoidance_actions']==5
    assert result['stop_result']['ok']
