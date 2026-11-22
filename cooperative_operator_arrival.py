"""Explicit human evidence at the existing cooperative follower STOP handoff.

No motion, audio, lease renewal, sensor range or automatic target claim is made.
Views are JPEG responses, not payloads in the control/World Model history.
"""
import copy
import hashlib
import json
import secrets
import threading
import time
from concurrent.futures import ThreadPoolExecutor

STOP_KEYS=('controller_session','bridge_epoch','generation','sequence','last_operation',
           'last_request_generation','last_request_sequence','last_request_issued_ns')


class OperatorArrivalComplete(Exception):
    def __init__(self,result):self.result=copy.deepcopy(result)


def _require(value,reason):
    if not value:raise ValueError('operator_arrival.'+reason)


def _scope(fleet,parent_id,child_id):
    run=fleet.job
    _require(run is not None,'no_active_cooperative_mission')
    child=run.children.get(('jackie','join'))
    _require(run.parent.robot_id=='both' and run.parent.mission_id==parent_id
        and child is not None and child.mission_id==child_id
        and child.parent_mission_id==parent_id and child.robot_id=='jackie'
        and run.leader=='mayday' and run.follower=='jackie'
        and run.phase=='FOLLOWER_HOMING'
        and run.current('mayday') and run.current('jackie','join'),'current_parent_and_follower')
    _require(getattr(run,'homing_ready',False)is True,'follower_handoff_not_ready')
    signal=run.signal or {};leader=signal.get('verified_result') or {}
    _require(signal.get('state')=='MARVIN_FOUND' and signal.get('leader_robot_id')=='mayday'
        and leader.get('safe_approach_complete') is True
        and signal.get('parent_mission_id')==parent_id,'verified_Mayday_arrival')
    _require(time.monotonic()<getattr(run,'operator_arrival_deadline',0.),'mission_deadline')
    ticket=run.ownership_verification
    _require(ticket is None or ticket.get('verified') is True,'ownership_recovery_pending')
    _require(run.ownership_confirmed() and fleet.cooperative_authorization_current(run.parent)
        and not any(fleet.stop_pending.values()),'current_ownership_and_Live_Motion')
    context=fleet.context('jackie');completion=getattr(context,'_cooperative_completion',None)
    _require(completion is not None and completion.mission is child
        and not completion.retired,'current_completion_scope')
    return run,child,context,completion


def _stop_scope(run,child,completion):
    proof=completion.last_verified_stop
    record=run.nonmotion_stops.get('jackie')
    _require(record is not None and isinstance(proof,dict) and proof.get('ok') is True
        and proof.get('native_operation')=='STOP' and proof.get('robot_id')=='jackie'
        and proof.get('child_mission_id')==child.mission_id
        and proof.get('parent_mission_id')==run.parent.mission_id,'verified_scoped_STOP')
    from robot_bridge.http_response import _controller_fields
    certificate=_controller_fields(proof.get('stop_certificate'),stopped=True)
    _require(record.certificate==certificate and all(certificate.get(k)==v
        for k,v in run.native_bindings['jackie'].items()),'STOP_binding')
    _require(not completion.inflight and not completion.stop_inflight,'movement_or_STOP_in_flight')
    return copy.deepcopy(proof),{k:certificate[k] for k in STOP_KEYS}


def view(fleet,parent_mission_id,follower_mission_id):
    run,_,_,_=_scope(fleet,parent_mission_id,follower_mission_id)
    _require(run.operator_arrival_view_gate.acquire(blocking=False),'view_acquisition_pending')
    try:return _view(fleet,parent_mission_id,follower_mission_id)
    finally:run.operator_arrival_view_gate.release()


def _view(fleet,parent_mission_id,follower_mission_id):
    """Read-only current JPEG + opaque, bounded mission/frame/STOP capability."""
    from cooperative_leader_vision import LeaderCamera,LeaderCameraEvidenceError,frame_current
    run,child,context,completion=_scope(fleet,parent_mission_id,follower_mission_id)
    with completion.condition:
        _require(not completion.operator_arrival_pending and completion.operator_arrival_receipt is None,'confirmation_pending_or_complete')
        proof,stop_scope=_stop_scope(run,child,completion)
    # One camera reader, its original cache and source advancement semantics.
    with run.lock:
        if not hasattr(run,'operator_arrival_reader'):run.operator_arrival_reader=LeaderCamera('jackie')
        reader=run.operator_arrival_reader
    try:frame=reader.read()
    except LeaderCameraEvidenceError as error:
        if str(error)=='leader_camera_source_changed':
            with run.lock:
                run.operator_arrival_views.clear()
                del run.operator_arrival_reader
        raise
    _require(frame_current(frame,'jackie',time.monotonic()),'fresh_camera_required')
    _scope(fleet,parent_mission_id,follower_mission_id)
    with run.lock:
        _,actual=_stop_scope(run,child,completion)
        _require(actual==stop_scope and not completion.operator_arrival_pending
            and completion.operator_arrival_receipt is None,'STOP_changed_during_capture')
        raw=frame['frame'].data
        # Same frame identity never receives a new local freshness origin.
        metadata={k:frame[k] for k in ('robot_id','hostname','domain_id','source_session',
            'publisher_gid','source_frame_stamp_ns','received_monotonic_seconds',
            'source_age_at_receipt_bound_seconds')}
        metadata.update(image_sha256=hashlib.sha256(raw).hexdigest(),width=frame['frame'].width,
            height=frame['frame'].height)
        token=secrets.token_hex(32)
        run.operator_arrival_views[token]=dict(frame=frame,metadata=metadata,stop_scope=stop_scope,
            parent_mission_id=parent_mission_id,follower_mission_id=follower_mission_id)
        while len(run.operator_arrival_views)>4:run.operator_arrival_views.pop(next(iter(run.operator_arrival_views)))
        info=dict(view_token=token,parent_mission_id=parent_mission_id,follower_mission_id=follower_mission_id,
            frame=copy.deepcopy(metadata),stop_scope=copy.deepcopy(stop_scope),
            age_seconds=metadata['source_age_at_receipt_bound_seconds']+time.monotonic()-metadata['received_monotonic_seconds'])
        return raw,info


def _authorized(fleet,session,authorization):
    owner=fleet.commissioning
    _require(type(session) is str and type(authorization) is str,'operator_credentials_required')
    with owner.lock:
        _require(owner._attested(authorization,scope='both')
            and owner.attestation.get('session')==session,'operator_session_authorization')


def confirm(fleet,*,parent_mission_id,follower_mission_id,view_token,operator_session,
            authorization,confirm_mayday_and_arrival):
    from cooperative_leader_vision import frame_current,MAX_AGE
    from stationary_nonmotion import continuation
    _require(confirm_mayday_and_arrival is True,'explicit_confirmation_required')
    _authorized(fleet,operator_session,authorization)
    run,child,context,completion=_scope(fleet,parent_mission_id,follower_mission_id)
    with completion.condition:
        _require(completion.operator_arrival_receipt is None,'confirmation_already_consumed')
        _require(not completion.operator_arrival_pending,'confirmation_pending')
        _,stop_scope=_stop_scope(run,child,completion)
        offered=run.operator_arrival_views.get(view_token) if type(view_token)is str else None
        _require(offered is not None and offered['parent_mission_id']==parent_mission_id
            and offered['follower_mission_id']==follower_mission_id
            and offered['stop_scope']==stop_scope,'stale_or_wrong_view_scope')
        _require(all(offered['frame'].get(k)==v for k,v in offered['metadata'].items() if k in offered['frame'])
            and hashlib.sha256(offered['frame']['frame'].data).hexdigest()==offered['metadata']['image_sha256'],'displayed_frame_identity_changed')
        _require(frame_current(offered['frame'],'jackie',time.monotonic()),'displayed_camera_expired')
        completion.operator_arrival_pending=True  # Atomic with actual motion entry.
    try:
        frame=offered['frame'];records=dict(run.nonmotion_stops)
        _require(set(records)=={'mayday','jackie'},'both_scoped_STOP_records_required')
        end=min(run.operator_arrival_deadline,frame['received_monotonic_seconds']+MAX_AGE-frame['source_age_at_receipt_bound_seconds'])
        def read(robot):
            remaining=end-time.monotonic();_require(remaining>0,'verification_deadline')
            c=fleet.context(robot)
            status=c._marvin_bridge_ready_and_stopped(timeout=remaining)
            _require(c._marvin_interruption_stationary(status,status.get('guarded_controller')or{}),'native_STOP_'+robot)
            return status,time.monotonic()
        # Existing read-only interfaces. No motion or new STOP is issued by a click.
        with ThreadPoolExecutor(max_workers=2)as pool:
            futures={r:pool.submit(read,r) for r in ('mayday','jackie')}
            statuses={r:f.result() for r,f in futures.items()}
        with fleet.runtime._state_lock,fleet.commissioning.lock,run.lock,completion.condition:
            _authorized(fleet,operator_session,authorization)
            _scope(fleet,parent_mission_id,follower_mission_id)
            proof,current_stop=_stop_scope(run,child,completion)
            _require(current_stop==stop_scope,'STOP_generation_changed')
            _require(frame_current(frame,'jackie',time.monotonic()) and time.monotonic()<end,'displayed_camera_expired')
            for robot,(status,received)in statuses.items():
                _require(run.nonmotion_stops.get(robot)is records[robot],'STOP_scope_changed')
                _require(run.stationary(dict(ok=status.get('ok'),robot_id=robot,guarded_controller=status.get('guarded_controller')),robot,run.native_bindings.get(robot)),'native_stationary_'+robot)
                c=fleet.context(robot)
                _require(fleet.bridge_identity_current(robot,status,dict(ok=True,robot_id=robot,
                    guarded_controller=status.get('guarded_controller')),run.native_bindings[robot]),'native_identity_'+robot)
                continuation(records[robot],status,robot_id=robot,parent_mission_id=parent_mission_id,
                    child_mission_id=records[robot].child_mission_id,binding=run.native_bindings[robot],
                    interlock=c.forward_interlock.status(),received_monotonic=received,
                    decision_monotonic=time.monotonic(),supervised_audio=True)
            _authorized(fleet,operator_session,authorization)
            _scope(fleet,parent_mission_id,follower_mission_id)
            _require(frame_current(frame,'jackie',time.monotonic()) and time.monotonic()<end,'displayed_camera_expired')
            receipt=dict(confirmation_id=secrets.token_hex(16),method='OPERATOR_CONFIRMED',sensor_verified=False,
                parent_mission_id=parent_mission_id,follower_mission_id=follower_mission_id,
                robot_id='jackie',operator_session_sha256=hashlib.sha256(operator_session.encode()).hexdigest(),
                frame=copy.deepcopy(offered['metadata']),stop_scope=stop_scope,
                confirmed_monotonic_seconds=time.monotonic(),confirmed_at=time.time(),
                operator_identified_Mayday=True,operator_accepted_position=True,
                automatic_tracking_required=False,lidar_required=False)
            result=dict(ok=True,completed=True,state='LEADER_REACHED',robot_id='jackie',leader_id='mayday',
                mission_id=follower_mission_id,parent_mission_id=parent_mission_id,reason=None,
                arrival_source='OPERATOR_CONFIRMED',completion_method='OPERATOR_CONFIRMED',
                sensor_verified=False,associated_range_m=None,visual_proximity_met=False,
                operator_confirmation=receipt,stop_result=proof)
            completion.operator_arrival_receipt=receipt
            run.operator_arrival_receipt=result
            run.operator_arrival_views.clear()
            run.recovery_event.set()
        # Reuse the existing bounded asynchronous writer; a dropped diagnostic
        # cannot change the explicit assertion or native STOP outcome.
        from cooperative_arrival_evidence import retain
        reference=retain(run,child,[frame],[dict(offered['metadata'],operator_confirmation=receipt)],
            dict(primary_arrival='OPERATOR_CONFIRMED',visual_approach={}),
            'OPERATOR_CONFIRMED',proof,evaluated=receipt['confirmed_monotonic_seconds'])
        if reference is not None:
            result['arrival_evidence']=reference
        return dict(ok=True,accepted=True,mission_submitted=False,movement_dispatched=False,
            completion_pending=True,completion_method='OPERATOR_CONFIRMED',confirmation_id=receipt['confirmation_id'],
            parent_mission_id=parent_mission_id,follower_mission_id=follower_mission_id)
    finally:
        with completion.condition:
            completion.operator_arrival_pending=False
            completion.condition.notify_all()


def checkpoint(run):
    """Return only through the live follower worker, never from the API thread."""
    if getattr(run,'operator_arrival_thread',None)!=threading.get_ident():return
    context=run.fleet.context('jackie')
    completion=getattr(context,'_cooperative_completion',None)
    if completion is None:return
    while True:
        # Never acquire Runtime's state lock while holding the dispatch gate.
        # STOP/cancellation can proceed independently of a camera/status GET.
        if not run.current('jackie','join'):return
        with completion.condition:
            if not completion.operator_arrival_pending:
                result=getattr(run,'operator_arrival_receipt',None)
                break
            remaining=getattr(run,'operator_arrival_deadline',0.)-time.monotonic()
            if remaining<=0:return
            completion.condition.wait(min(.05,remaining))
    if result is not None and run.current('jackie','join'):
        raise OperatorArrivalComplete(result)


def terminal_valid(result,run,child):
    """A recorded explicit assertion, not a forged visual/range certificate."""
    try:
        original=run.operator_arrival_receipt
        receipt=result['operator_confirmation'];stop=result['stop_result']
        return bool(original is not None and original['operator_confirmation']==receipt
            and original['stop_result']==stop and result.get('sensor_verified')is False
            and result.get('visual_proximity_met')is False and result.get('associated_range_m')is None
            and result.get('ok')is True and result.get('completed')is True and result.get('state')=='LEADER_REACHED'
            and result.get('robot_id')==run.follower=='jackie'and run.leader=='mayday'
            and result.get('parent_mission_id')==run.parent.mission_id
            and result.get('mission_id')==child.mission_id
            and run.children.get(('jackie','join'))is child
            and run.phase=='FOLLOWER_HOMING' and run.current('mayday')and run.current('jackie','join')
            and run.ownership_confirmed()and run.fleet.cooperative_authorization_current(run.parent)
            and not any(run.fleet.stop_pending.values()))
    except (KeyError,TypeError,AttributeError):return False
