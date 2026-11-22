"""Offline ordinary-mission steering and real stopped-reacquisition regressions."""
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS
import socket
import pytest

from test_find_marvin_closed_loop import make_runtime, run, motions
from test_find_marvin_reacquisition import recovery_runtime


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def denied(*args, **kwargs):
        raise AssertionError('Offline only: no service, network or robot process')
    monkeypatch.setattr(socket.socket, 'connect', denied)
    monkeypatch.setattr('subprocess.Popen', denied)


@pytest.mark.parametrize('width', [320, 640, 1280])
@pytest.mark.parametrize('fraction,decision', [(-.40,'TURN_LEFT'),(-.30,'FORWARD'),
    (-.20,'FORWARD'),(0.,'FORWARD'),(.20,'FORWARD'),(.30,'FORWARD'),(.40,'TURN_RIGHT')])
def test_horizontal_band_uses_actual_width(tmp_path,monkeypatch,width,fraction,decision):
    rt,_,_,_,_=make_runtime(tmp_path,monkeypatch,[(120,.8)])
    observation=rt.observe_find_marvin_v2()
    tracker=observation['opencv_tracker'];center=width*(.5+fraction)
    tracker.update(image_width=width,image_height=480,
        bbox={'x1':center-width*.05,'x2':center+width*.05,'y1':100,'y2':300})
    # Selection-only resized synthetic geometry; no dispatch or clearance claim.
    rt._reset_marvin_alignment_consensus()
    result=rt._prefer_visible_marvin_forward(observation)
    assert result['controller']['decision']==decision
    assert result['controller']['center_tolerance_pixels']==pytest.approx(.30*width)
    assert result['controller']['normalized_horizontal_error']==pytest.approx(fraction)


def real_loss_bundle(tmp_path,monkeypatch,error,*,remaining=None):
    bundle=recovery_runtime(tmp_path,monkeypatch,
        [(error,.8),(error,.76),'absent',*(remaining or [(0,.7),(0,.5)])])
    behavior=bundle[1]
    behavior.semantic_vision.select_marvin_coverage_candidate=lambda frame,candidates: {
        'target':'marvin','confirmed':False,'candidate_index':-1,
        'source':'gemini_marvin_candidate_selection'}
    return bundle


@pytest.mark.parametrize('error,side',[(-180,'LEFT'),(180,'RIGHT')])
def test_real_negative_reacquisition_can_search_then_resume(tmp_path,monkeypatch,error,side):
    bundle=real_loss_bundle(tmp_path,monkeypatch,error)
    result=run(bundle[0])
    assert result['state']=='ARRIVED',result['reason']
    moves=motions(bundle[3]);assert moves[0]==('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)
    assert moves[1]==('turn',side,.25,1.)
    assert moves[2:]==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]
    assert result['search_turns']==1 and result['actions_executed']==3
    search=next(row for row in result['history']if row['state']=='SEARCHING')
    negative=search['observation'];memory=negative['last_verified_bearing']
    assert memory['direction']==side
    assert negative['target_absence_confirmed'] is True
    assert negative['received_monotonic_seconds'] is not None
    assert negative['source_frame_stamp_ns']>negative['identity_source_frame_stamp_ns']>memory['source_frame_stamp_ns']
    assert negative['received_monotonic_seconds'] > result['history'][0]['observation']['received_monotonic_seconds']
    assert negative['opencv_tracker']['bbox'] is None


@pytest.mark.parametrize('error,side',[(-180,'LEFT'),(180,'RIGHT')])
def test_real_absence_after_search_continues_bounded_direction(tmp_path,monkeypatch,error,side):
    bundle=real_loss_bundle(tmp_path,monkeypatch,error,remaining=['absent','absent',(0,.7),(0,.5)])
    result=run(bundle[0])
    assert result['state']=='ARRIVED',result['reason']
    assert [m for m in motions(bundle[3])if m[0]=='turn']==[('turn',side,.25,1.)]*3
    searches=[r for r in result['history']if r['state']=='SEARCHING']
    assert len(searches)==3
    assert all(b['source_frame_stamp_ns']>a['source_frame_stamp_ns']for a,b in zip(searches,searches[1:]))


@pytest.mark.parametrize('uncertain',[None,{}, {'confirmed':False,'candidate_index':-1},
    {'target':'marvin','source':'gemini_marvin_candidate_selection','confirmed':False,'candidate_index':None}])
def test_uncertain_identity_is_not_confirmed_absence(tmp_path,monkeypatch,uncertain):
    bundle=real_loss_bundle(tmp_path,monkeypatch,180,remaining=['absent']*4)
    bundle[1].semantic_vision.select_marvin_coverage_candidate=lambda *a:uncertain
    result=run(bundle[0])
    assert result['mission_outcome']=='safe_incomplete'
    assert motions(bundle[3])==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]
    assert result['search_turns']==0


def test_real_negative_reacquisition_keeps_existing_26_turn_budget(tmp_path,monkeypatch):
    bundle=real_loss_bundle(tmp_path,monkeypatch,180,remaining=['absent']*32)
    result=run(bundle[0])
    assert result['state']=='SEARCH_EXHAUSTED',result['reason']
    assert result['search_turns']==26
    assert motions(bundle[3])==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]+[('turn','RIGHT',.25,1.)]*26
    assert result['actions_executed']==27


@pytest.mark.parametrize('fault',['cached_semantic','cached_during_gemini','unavailable'])
def test_negative_reacquisition_requires_truly_new_camera(tmp_path,monkeypatch,fault):
    bundle=real_loss_bundle(tmp_path,monkeypatch,180,remaining=['absent']*4)
    b=bundle[1]
    b.on_semantic=lambda:setattr(b,'refresh_mode',fault)if b.current_spec=='absent'else None
    result=run(bundle[0])
    assert result['mission_outcome']=='safe_incomplete'
    assert motions(bundle[3])==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]


def test_real_negative_without_direction_stays_stationary(tmp_path,monkeypatch):
    bundle=real_loss_bundle(tmp_path,monkeypatch,0,remaining=['absent']*4)
    result=run(bundle[0])
    assert result['reason']=='find_marvin_semantic_reacquisition_exhausted'
    assert motions(bundle[3])==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]


def test_stop_during_negative_search_frame_preempts(tmp_path,monkeypatch):
    bundle=real_loss_bundle(tmp_path,monkeypatch,180,remaining=['absent']*4)
    rt,b,_,events,_=bundle
    b.on_refresh=lambda:rt.submit_intent({'intent':'STOP','speech':'Offline STOP'})if b.current_spec=='absent'else None
    run(rt)
    assert motions(events)==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]
    assert rt.last_result['behavior']=='STOP'
    assert rt.mission_manager.get_active_mission()is None


@pytest.mark.parametrize('side,offset',[('LEFT',-35),('RIGHT',35)])
def test_small_image_recenter_still_uses_existing_turn_gate(tmp_path,monkeypatch,side,offset):
    rt,_,_,_,_=make_runtime(tmp_path,monkeypatch,[(0,.8)])
    observation=rt.observe_find_marvin_v2();tracker=observation['opencv_tracker']
    tracker.update(image_width=100,image_height=480,
        bbox={'x1':50+offset-5,'x2':50+offset+5,'y1':100,'y2':300})
    result=rt._prefer_visible_marvin_forward(observation)
    assert result['controller']['decision']=='TURN_'+side
    assert result['geometry_continuity']['accepted'] is True
    assert rt._marvin_alignment_observation['controller_decision']=='TURN_'+side


def test_recenter_stops_when_new_frame_enters_band(tmp_path,monkeypatch):
    bundle=make_runtime(tmp_path,monkeypatch,[(250,.8),(180,.7),(0,.5)])
    result=run(bundle[0])
    assert result['state']=='ARRIVED'
    assert motions(bundle[3])==[('turn','RIGHT',.25,.5),('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]


@pytest.mark.parametrize('fault',['camera','identity','quality','geometry'])
def test_outside_band_never_turns_on_invalid_tracking(tmp_path,monkeypatch,fault):
    rt,_,_,_,_=make_runtime(tmp_path,monkeypatch,[(250,.8)])
    value=rt.observe_find_marvin_v2()
    if fault=='camera':value['received_monotonic_seconds']-=2
    if fault=='identity':value['identity_confirmed']=False
    if fault=='quality':value['opencv_tracker']['quality']=.79
    if fault=='geometry':value['opencv_tracker']['image_width']=None
    result=rt._prefer_visible_marvin_forward(value)
    assert result['controller']['decision']=='BLOCKED'
    assert rt._marvin_alignment_observation is None


@pytest.mark.parametrize('fault',['old_identity','uncertain','bbox_visible'])
def test_search_cannot_continue_on_invalid_negative(tmp_path,monkeypatch,fault):
    from test_marvin_visible_pursuit import loss_bundle
    bundle=loss_bundle(tmp_path,monkeypatch,180,remaining=['absent',(0,.5)])
    rt,b,_,events,_=bundle;observe=b.observe_find_marvin_v2
    def invalid():
        value=observe()
        if len([m for m in motions(events)if m[0]=='turn'])>=1:
            preview=value['preview_result']
            if fault=='old_identity':preview['identity_source_frame_stamp_ns']=b.stamps[-2]  # Previous search frame cannot be a new semantic verdict.
            if fault=='uncertain':preview['target_absence_confirmed']=False
            if fault=='bbox_visible':preview['opencv_tracker']={'bbox':{'x1':2,'x2':20,'y1':2,'y2':20}}
        return value
    b.observe_find_marvin_v2=invalid
    result=run(rt)
    assert result['mission_outcome']=='safe_incomplete'
    assert motions(events)==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS),('turn','RIGHT',.25,1.)]


@pytest.mark.parametrize('fault',['blocked_lidar','stale_lidar','cancel','stop_uncertain','ownership'])
def test_real_search_preserves_motion_and_stop_gates(tmp_path,monkeypatch,fault):
    bundle=real_loss_bundle(tmp_path,monkeypatch,180,remaining=['absent']*30)
    rt,b,robot,events,_=bundle
    def fault_at_absence():
        if b.current_spec!='absent':return
        if fault=='blocked_lidar':b.unsafe_turn=True
        if fault=='stale_lidar':b.invalid_lidar=True
        if fault=='cancel':rt.mission_manager.cancel_active_mission(speech='Offline cancellation')
        if fault=='ownership':rt._control_generation+=1
    b.on_semantic=fault_at_absence
    if fault=='stop_uncertain':
        original=robot.stop
        robot.stop=lambda:({'ok':False}if motions(events) and b._marvin_v2_tracker_episode is None else original())
    result=run(rt)
    assert motions(events)==[('forward',FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS)]
    if isinstance(result,dict)and result.get('behavior')=='FIND_OBJECT':
        assert result['mission_outcome']==('safe_failure' if fault=='stop_uncertain' else 'safe_incomplete')
        assert result['search_turns']==0


@pytest.mark.parametrize('positive_frames',[1,2,3])
def test_fresh_absence_directly_or_after_blocked_wait_can_search(tmp_path,monkeypatch,positive_frames):
    from test_marvin_blocked_wait import mission_bundle
    bundle,flags=mission_bundle(tmp_path,monkeypatch,
        specs=[(180,.6)]*positive_frames+['absent']*2+[(0,.5)])
    rt,b,robot,events,_=bundle
    # Camera confirmation at BLOCKED_WAIT now requires authoritative zero,
    # even when the historical open-space association mode is disabled.
    from test_marvin_continuous_lidar_recovery import stationary_status
    status=robot.status
    robot.status=lambda: dict(status(),guarded_controller=stationary_status(),controller_status_round_trip_seconds=.001)
    interlock=rt.forward_interlock.status
    rt.forward_interlock.status=lambda: dict(interlock(),stop_pending=False,last_stop_error=None)
    original=b.reacquire_find_marvin_v2
    def reacquire(**kwargs):
        kwargs.pop('allow_tracker_continuity',None)  # Legacy fake observer always uses semantics.
        if flags['waiting']:
            # The target remains visible while stopped. New camera-only
            # checks must not consume the scripted post-resume absence frames.
            pending=b.specs
            b.specs=iter([(180,.6)])
            try:return original(**kwargs)
            finally:b.specs=pending
        if not motions(events):return original(**kwargs)
        b._clear_marvin_v2_tracker_episode()
        return b.observe_find_marvin_v2()
    b.reacquire_find_marvin_v2=reacquire
    result=run(rt)
    assert result['state']=='ARRIVED',result['reason'] # Existing synthetic arrival oracle.
    assert result['search_turns']==2
    assert [m for m in motions(events)if m[0]=='turn']==[('turn','RIGHT',.25,1.)]*2
    assert (flags['resume_count']>0)==(positive_frames>1)
    assert result['completed_forward_actions']==positive_frames  # No historical0.60m target-distance cap.
    assert result['actions_executed']==len(motions(events))
