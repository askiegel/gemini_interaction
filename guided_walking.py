"""Existing cooperative motion strategy: bounded native handoffs, no gait/service.

Sensor observers and arrival classifiers stay in their existing modules. This
adapter owns one walking episode, source/authority deadlines and final STOP.
"""
import copy,hashlib,json,math,time,uuid
from concurrent.futures import ThreadPoolExecutor
from marvin_apriltag import MAX_SOURCE_AGE_SECONDS,tag_identity_valid
from marvin_imu_yaw import CLOCK_MAX_AGE_SECONDS,CLOCK_SLEW_BOUND,CLOCK_STABLE_PROBES

def digest(value):return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':')).encode()).hexdigest()

def evidence_deadline(context,value,now=None):
    """Original source age + residence + independent verified source-clock bound."""
    requested_now=now
    validation_now=time.monotonic()if now is None else now
    robot=context.robot_id
    if robot=='mayday':
        if not tag_identity_valid(value,now=validation_now):raise ValueError('guided_apriltag_identity_or_source_invalid')
        rows=value['apriltag_support'];proof=rows[-1]['source_provenance']
    else:
        from cooperative_leader_vision import frame_current
        if not frame_current(value,robot,validation_now):raise ValueError('guided_camera_source_invalid')
        rows=[value];proof=value
    clock=context._marvin_camera_clock_evidence()
    now=time.monotonic()if requested_now is None else requested_now
    evaluated=clock.get('evaluated_monotonic_seconds')
    measured=clock.get('measured_monotonic_seconds');upper=clock.get('offset_upper_seconds')
    if (clock.get('ready')is not True or clock.get('robot_id')!=robot
            or clock.get('domain_id')!=(42 if robot=='mayday'else 43)
            or clock.get('stable_probes',0)<CLOCK_STABLE_PROBES
            or type(measured)not in(int,float)or not 0<=now-measured<=CLOCK_MAX_AGE_SECONDS
            or type(evaluated)not in(int,float)or not 0<=now-evaluated<=CLOCK_MAX_AGE_SECONDS
            or type(upper)not in(int,float)or not math.isfinite(upper)):
        raise ValueError('guided_source_clock_unavailable')
    remaining=[]
    for row in rows:
        stamp=row['source_frame_stamp_ns'];received=row['received_monotonic_seconds']
        age=row['source_age_at_receipt_bound_seconds']+now-received
        mapped=(time.time_ns()-stamp)/1e9+upper+CLOCK_SLEW_BOUND*(now-evaluated)
        if not 0<=age<MAX_SOURCE_AGE_SECONDS or not 0<=mapped<MAX_SOURCE_AGE_SECONDS:
            raise ValueError('guided_camera_source_expired')
        remaining.append(MAX_SOURCE_AGE_SECONDS-max(age,mapped))
    session=proof.get('source_session');publisher=proof.get('publisher_gid')
    if not session or not publisher:raise ValueError('guided_camera_producer_missing')
    return now+min(remaining),digest([session,publisher]),int(value['source_frame_stamp_ns'])


def diagnostic(context,kind,*,value=None,**fields):
    # Existing bounded mission evidence sink; no new IO, service or authority.
    try:
        sink=getattr(context,'_retain_marvin_diagnostic',None)
        if not callable(sink):return
        completion=getattr(context,'_cooperative_completion',None);mission=getattr(completion,'mission',None)
        fields.update(mission_id=getattr(mission,'mission_id',None),child_mission_id=getattr(mission,'mission_id',None),
            parent_mission_id=getattr(mission,'parent_mission_id',None),robot_id=context.robot_id)
        now=time.monotonic();rows=(value.get('apriltag_support',[])if context.robot_id=='mayday'else[value])if isinstance(value,dict)else[]
        fields.update(evaluated_monotonic_seconds=now,frames=[dict(
            source_frame_stamp_ns=r.get('source_frame_stamp_ns'),received_monotonic_seconds=r.get('received_monotonic_seconds'),
            source_age_at_receipt_bound_seconds=r.get('source_age_at_receipt_bound_seconds'),
            source_age_at_evaluation_bound_seconds=r['source_age_at_receipt_bound_seconds']+now-r['received_monotonic_seconds'])
            for r in rows if isinstance(r,dict)and type(r.get('source_age_at_receipt_bound_seconds'))in(int,float)
                and type(r.get('received_monotonic_seconds'))in(int,float)])
        sink('record_evidence',kind,fields)
    except Exception:pass # Diagnostics cannot change the decision.


def role_current(context,mission,run):
    robot=context.robot_id
    if robot=='mayday':
        return (run.leader=='mayday' and run.phase=='LEADER_APPROACHING'
            and run.children.get(('mayday','search'))is mission)
    signal=run.signal or{}
    return (run.follower=='jackie' and run.leader=='mayday' and run.phase=='FOLLOWER_HOMING'
        and getattr(mission,'cooperative_target_kind',None)=='leader_homing'
        and run.children.get(('jackie','join'))is mission
        and signal.get('state')=='MARVIN_FOUND'
        and (signal.get('verified_result')or{}).get('safe_approach_complete')is True)

def navigation_valid(context,value,row,velocity):
    vx,yaw=velocity
    if not(0<=vx<=.15 and abs(yaw)<=.4)or(vx==0 and yaw==0):return False
    if context.robot_id=='mayday':
        decision=(value.get('controller')or{}).get('decision')
        return bool((decision=='FORWARD'if vx else decision in('TURN_LEFT','TURN_RIGHT'))
            and not context._marvin_visual_arrival_evidence(value).get('candidate'))
    from cooperative_leader_vision import mayday_navigation_identity_current
    return bool(isinstance(row,dict) and row.get('acquired')is True
        and row.get('role_identity_confirmed')is True and row.get('leader_id')=='mayday'
        and row.get('follower_id')=='jackie'
        and all(row.get(k)==value.get(k)for k in ('source_frame_stamp_ns','source_session','publisher_gid'))
        and row.get('decision')in('ALIGNED','TURN_LEFT','TURN_RIGHT')
        and (not vx or row['decision']=='ALIGNED')
        and (not row.get('roi_truncated')or mayday_navigation_identity_current(value,row.get('navigation_identity'))))


def pending_permit(completion,query):
    """Read-only introspection of the one already-authorized pending update."""
    with completion.condition:
        pending=getattr(completion,'guidance_pending',None)
        if not pending or any(pending['scope'].get(k)!=v for k,v in query.items()):
            return dict(ok=False,reason='guided_no_current_pending_update')
        scope=copy.deepcopy(pending['scope']);value=pending['value'];budget=pending['deadline']
    context=completion.context;run=context.cooperative_run()
    stage='join'if context.robot_id=='jackie'else'search'
    if (run is None or not completion.lease()or completion.retired
            or not run.motion_authorized(context.robot_id,stage)
            or not role_current(context,completion.mission,run)
            or not navigation_valid(context,value,pending.get('navigation'),
                (scope['velocity']['linear_x'],scope['velocity']['angular_z']))):
        return dict(ok=False,reason='guided_authority_not_current')
    try:source_end,producer,stamp=evidence_deadline(context,value)
    except (ValueError,KeyError,TypeError):
        diagnostic(context,'guided_permit',value=value,request_id=scope.get('request_id'),episode_id=scope.get('episode_id'),accepted=False,reason='guided_source_not_current')
        return dict(ok=False,reason='guided_source_not_current')
    now=time.monotonic();auth=run.fleet.commissioning.authorization_status()
    remote=run.fleet.commissioning.remote
    ack=(remote.renewal_evidence()or{}).get('ack')or{}
    owner_end=ack.get('confirmed_until_monotonic',now)
    bounds=dict(camera=source_end-now,mission=budget-now,live_motion=auth.get('remaining_seconds',0),ownership=owner_end-now,native_command=1.)
    limiting=min(bounds,key=bounds.get);remaining=bounds[limiting]
    if (producer!=scope['producer_digest']or stamp!=int(scope['source_frame_stamp_ns'])
            or not 0<remaining<=MAX_SOURCE_AGE_SECONDS):
        return dict(ok=False,reason='guided_source_or_authority_expired')
    with completion.condition:
        if completion.guidance_pending is not pending:return dict(ok=False,reason='guided_pending_superseded')
        # Retain this process's own validated grant while the scoped POST is
        # in flight. A duplicate introspection may only tighten this bound.
        ns=int(remaining*1e9)
        pending['issued_remaining_ns']=min(pending.get('issued_remaining_ns',ns),ns)
    diagnostic(context,'guided_permit',value=value,request_id=scope.get('request_id'),episode_id=scope.get('episode_id'),
        accepted=True,remaining_seconds=remaining,limiting_bound=limiting,source_deadline_monotonic=source_end)
    return dict(ok=True,service='mini_pupper_cognitive_runtime',authority_created=False,
        scope=scope,remaining_seconds=remaining,limiting_bound=limiting)


def native_deadline_lower_bound(post_started,remaining_at_response,issued_remaining_ns=None):
    """Map the EXISTING native deadline conservatively by message causality.

    Bridge permit-start follows this POST's start; native end is that Bridge
    start plus our issued grant. Thus POST-start + issued grant is a lower
    bound on native end. Charge the existing clock slew bound on the interval.
    Response remaining is sampled later, so anchoring it to POST-start charges
    permit/ACK residence again. It remains a safe fallback if no grant survives.
    No native deadline, evidence age or authority is extended by this mapping.
    """
    old=post_started+remaining_at_response
    if type(issued_remaining_ns)is not int or not 0<issued_remaining_ns<=750_000_000:return old
    return max(old,post_started+issued_remaining_ns/1e9/(1+CLOCK_SLEW_BOUND))


class Episode:
    """The existing owned command stream as one explicit STOP-to-STOP episode."""
    def __init__(self,context,mission,*,deadline,remaining_actions):
        self.context,self.mission=context,mission;self.completion=context._cooperative_completion
        self.started=time.monotonic();self.deadline=min(deadline,self.started+remaining_actions)
        self.remaining_actions=remaining_actions
        self.episode=uuid.uuid4().hex;self.accepted=[];self.native_accepted=[];self.dispatch_uncertain=False;self.last_stamp=-1;self.last_producer=None
        self.last_source_end=None;self.ended=False;self.navigation_evidence=None;self.transport_attempted=False
        proof=context._marvin_cooperative_final_stop()
        if proof.get('ok')is not True:raise ValueError('guided_initial_scoped_STOP_required')
        self.entry_stop_proof=copy.deepcopy(proof)
        diagnostic(context,'guided_entry_STOP',episode_id=self.episode,stop_certificate=proof.get('stop_certificate'))
        cert=proof['stop_certificate'];self.generation=cert['generation']
        self.binding={k:cert[k]for k in ('controller_session','bridge_epoch')}
        self.entry_stop={k:cert[k]for k in ('generation','sequence','last_request_issued_ns')}
    def current(self):
        run=self.context.cooperative_run();stage='join'if self.context.robot_id=='jackie'else'search'
        return bool(not self.ended and time.monotonic()<self.deadline and self.completion.lease()
            and not self.completion.retired and not self.completion.operator_arrival_pending
            and self.completion.operator_arrival_receipt is None and run and run.motion_authorized(self.context.robot_id,stage)and role_current(self.context,self.mission,run))
    def update(self,value,velocity):
        if not self.current():raise ValueError('guided_authority_or_deadline_lost')
        if not navigation_valid(self.context,value,self.navigation_evidence,velocity):raise ValueError('guided_navigation_identity_or_alignment_invalid')
        end,producer,stamp=evidence_deadline(self.context,value)
        if stamp<=self.last_stamp or self.last_producer not in(None,producer):
            raise ValueError('guided_source_not_advancing_or_session_changed')
        scope=dict(version=1,robot_id=self.context.robot_id,parent_mission_id=self.mission.parent_mission_id,
            child_mission_id=self.mission.mission_id,request_id=uuid.uuid4().hex,episode_id=self.episode,
            previous_generation=self.generation,entry_stop=self.entry_stop,source_frame_stamp_ns=str(stamp),producer_digest=producer,
            scope_digest=digest([self.mission.parent_mission_id,self.mission.mission_id,self.episode]),
            velocity=dict(linear_x=velocity[0],linear_y=0.,angular_z=velocity[1]),**self.binding)
        c=self.completion
        with c.condition:
            if c.inflight or c.stop_inflight or c.retired:raise ValueError('guided_dispatch_fenced')
            c.inflight=True;c.guidance_active=True;c.guidance_episode=self.episode
            c.guidance_entry_proof=copy.deepcopy(self.entry_stop_proof)
            c.guidance_entry_refused=False
            c.guidance_pending=dict(scope=scope,value=copy.deepcopy(value),navigation=copy.deepcopy(self.navigation_evidence),deadline=self.deadline)
        result=None;issued_remaining_ns=None
        try:
            self.transport_attempted=True;post_started=time.monotonic()
            result=self.context.robot_client._request('POST','/motion',dict(streaming=True,
                duration=1.,guidance=scope,**scope['velocity']))
        finally:
            response_received=time.monotonic();response=result if isinstance(result,dict)else{}
            with c.condition:
                pending=c.guidance_pending
                if isinstance(pending,dict)and pending.get('scope')==scope:
                    issued_remaining_ns=pending.get('issued_remaining_ns')
                # Only a definite pre-native refusal can retain the entry STOP.
                # A timeout, malformed ACK or failed native handoff cannot use it.
                c.guidance_entry_refused=bool(not self.native_accepted and isinstance(result,dict)
                    and result.get('pre_native_refusal')is True
                    and result.get('native_dispatch_attempted') is False
                    and result.get('delivery_uncertain') is False)
                self.source_refusal=bool(isinstance(result,dict)
                    and result.get('native_dispatch_attempted') is False
                    and (result.get('permit_reason')=='guided_source_not_current'
                        or result.get('source_reacquisition_required')is True))
                self.dispatch_uncertain=self.dispatch_uncertain or not(isinstance(result,dict)and(
                    result.get('pre_native_refusal')is True or(result.get('ok')is True
                        and result.get('response_origin')=='guided_active_ACK')))
                diagnostic(self.context,'guided_update_response',value=value,request_id=scope['request_id'],episode_id=self.episode,
                    dispatch_started_monotonic=post_started,response_received_monotonic=response_received,
                    http_status=response.get('http_status'),reason=response.get('reason'),
                    native_dispatch_attempted=response.get('native_dispatch_attempted'),
                    refusal_proof=response.get('refusal_proof'),ack=response.get('ack'),
                    source_deadline_at_dispatch_monotonic=end,
                    remaining_seconds_at_Bridge_response=response.get('remaining_seconds'),
                    issued_permit_remaining_ns=issued_remaining_ns)
                c.guidance_pending=None;c.inflight=False;c.condition.notify_all()
        if (not isinstance(result,dict)or result.get('ok')is not True or result.get('state')!='ACTIVE'
                or result.get('completed')is not False or result.get('completed_progress_credit')is not False
                or result.get('episode_id')!=self.episode
                or any(result.get(k)!=v for k,v in self.binding.items())
                or type(result.get('generation'))is not int or result['generation']<=self.generation
                or (result.get('ack')or{}).get('last_operation')!=5
                or (result.get('ack')or{}).get('last_request_accepted')is not True):
            raise ValueError('guided_update_or_native_ACK_refused:'+str((result or{}).get('reason',(result or{}).get('error'))))
        # A real accepted operation5 remains execution evidence even if its
        # source budget expired in transit. It grants NO fresh/completed credit.
        self.native_accepted.append(dict(source_frame_stamp_ns=stamp,generation=result['generation'],
            ack_received_monotonic=response_received,velocity=velocity,deadline_ns=result['deadline_ns'],
            ack=copy.deepcopy(result['ack']),completed=False,completed_progress_credit=False))
        self.generation=result['generation'];self.last_stamp=stamp;self.last_producer=producer
        if not self.current():raise ValueError('guided_authority_lost_after_ACK')
        if time.monotonic()>=end:raise ValueError('guided_camera_source_expired_after_ACK')
        self.last_source_end=min(end,native_deadline_lower_bound(
            post_started,result['remaining_seconds'],issued_remaining_ns))
        if time.monotonic()>=self.last_source_end:raise ValueError('guided_camera_source_expired_after_ACK')
        self.accepted.append(dict(source_frame_stamp_ns=stamp,accepted_monotonic=time.monotonic(),
            velocity=velocity,generation=self.generation,source_expires_monotonic=end,motion_expires_monotonic=self.last_source_end,deadline_ns=result['deadline_ns']))
    def walk(self,initial,*,observe,plan):
        value=initial;reason=None;fault=None;source_refusal=False;pool=ThreadPoolExecutor(max_workers=1)
        try:
            # Entry STOP validation consumes source lifetime. Acquire through the
            # same observer afterward; never refresh the old frame's timestamp.
            if self.current():
                value=observe()
                diagnostic(self.context,'guided_entry_acquisition',value=value,episode_id=self.episode)
            while self.current():
                velocity,reason=plan(value)
                if reason:break
                # Prepare the next evidence while the current request waits for
                # its ACK. Only this thread dispatches, after that ACK verifies
                # the predecessor; the observer creates no motion authority.
                diagnostic(self.context,'guided_successor_scheduled',episode_id=self.episode,
                    previous_generation=self.generation)
                pending=pool.submit(observe)
                self.update(value,velocity)
                while not pending.done():
                    if not self.current():raise ValueError('guided_authority_or_mission_expired')
                    if time.monotonic()>=self.last_source_end:raise ValueError('guided_camera_source_expired')
                    time.sleep(.005)
                value=pending.result()
            if reason is None:reason='guided_authority_or_mission_expired'
        except (TimeoutError,OSError)as exc:
            reason='guided_transport_uncertain:'+type(exc).__name__ if self.dispatch_uncertain else str(exc)
            if self.dispatch_uncertain:fault=reason
        except ValueError as exc:
            reason=str(exc)
            if reason.startswith('guided_update_or_native_ACK_refused:'):
                source_refusal=getattr(self,'source_refusal',False)
                if not source_refusal:fault=reason
        except Exception as exc:fault=type(exc).__name__+':'+str(exc);reason='guided_observer_exception'
        finally:
            self.ended=True
            proof=self.context._marvin_cooperative_final_stop()
            # STOP is completed BEFORE a slow camera request is drained.
            stopped_at=time.monotonic()
            if proof.get('ok')is not True:
                reason=proof.get('reason','guided_final_scoped_STOP_unverified');fault=fault or reason
            native_fault=((proof.get('stop_result')or{}).get('fault'))
            if native_fault and native_fault not in ('guided_camera_deadline_expired','guided_authority_deadline_expired'):
                fault=native_fault;reason=native_fault
            pool.shutdown(wait=True,cancel_futures=True)
        elapsed=max(0.,stopped_at-self.started)
        used=min(self.remaining_actions,math.ceil(elapsed))if self.transport_attempted else 0
        return dict(ok=proof.get('ok')is True and fault is None,reason=reason,
            guided_episode=True,accepted_updates=self.accepted,native_accepted_updates=self.native_accepted,actions_consumed=used,
            motion_executed=bool(self.native_accepted),transport_attempted=self.transport_attempted,
            dispatch_uncertain=self.dispatch_uncertain,
            delivery_uncertain=bool(fault and self.transport_attempted),stop_result=proof,
            last_observation={k:value[k]for k in ('robot_id','source_frame_stamp_ns','source_session','publisher_gid',
                'received_monotonic_seconds','source_age_at_receipt_bound_seconds','identity_confirmed')if k in value},
            fault=fault,stopped=True,source_reacquisition_required=source_refusal)


def leader_velocity(context,value):
    if context._marvin_visual_arrival_evidence(value).get('candidate'):return (0.,0.),'arrival_candidate'
    decision=(value.get('controller')or{}).get('decision')
    if decision not in ('FORWARD','TURN_LEFT','TURN_RIGHT'):return (0.,0.),'target_or_alignment_lost'
    tracker=value.get('opencv_tracker')or{};width=tracker.get('image_width',640)
    error=tracker.get('center_x',width/2)-width/2
    yaw=max(-.4,min(.4,-.4*error/(width/2)))
    speed=.15 if decision=='FORWARD'else 0.
    # Existing calibrated apparent-size arrival reference supplies the scale;
    # smooth speed reduction adds no new arrival threshold.
    tag=value.get('apriltag')or{};ref=tag.get('arrival_reference')or{}
    reference=ref.get('operator_arrival_reference')or{}
    threshold=reference.get('minimum_normalized_area')
    if speed and threshold:
        area=tag.get('apparent_area_pixels_squared',0)/(tag.get('image_width',640)*tag.get('image_height',480))
        speed*=max(0.,min(1.,1-area/threshold))
    if speed==0 and yaw==0:return (0.,0.),'arrival_or_alignment_stationary_required'
    return (speed,yaw),None


def follower_walk(context,mission,run,*,initial,row,reader,track,profile,range_adapter,
                  identity_detector,deadline,remaining_actions):
    """Reuse the same follower visual tracker and reflector association in motion.

    Moving range is only a speed/STOP cue. It cannot certify arrival. Existing
    stationary three-pair+tag+STOP verification runs after this episode exits.
    """
    from cooperative_leader_vision import mayday_navigation_identity,mayday_navigation_identity_current,frame_current
    from cooperative_camera_lidar import live_source_binding
    episode=Episode(context,mission,deadline=deadline,remaining_actions=remaining_actions)
    prior_stamp=initial['source_frame_stamp_ns'];last_row=row
    def plan(value):
        nonlocal prior_stamp,last_row
        now=time.monotonic()
        if not frame_current(value,'jackie',now):return (0.,0.),'leader_camera_stale'
        if value['source_frame_stamp_ns']!=prior_stamp:
            last_row=track.observe(value);prior_stamp=value['source_frame_stamp_ns']
        r=last_row
        if (not r.get('acquired')or not r.get('role_identity_confirmed')or r.get('leader_id')!='mayday'):
            return (0.,0.),'leader_visual_identity_lost'
        if r.get('roi_truncated') and identity_detector is not None:
            identity=mayday_navigation_identity(value,r,identity_detector)
            if not mayday_navigation_identity_current(value,identity):return (0.,0.),'leader_visual_identity_lost'
            r['navigation_identity']=identity
        decision=r.get('decision')
        if decision not in('ALIGNED','TURN_LEFT','TURN_RIGHT'):return (0.,0.),'leader_alignment_lost'
        speed=.15 if decision=='ALIGNED'else 0.
        width=r.get('image_width',640);error=r.get('horizontal_error_pixels',0)
        yaw=max(-.4,min(.4,-.4*error/(width/2)))
        worker=getattr(context,'lidar_worker',None)
        if range_adapter is not None and worker is not None and hasattr(worker,'arrival_observation_for_frame'):
            scan=worker.arrival_observation_for_frame(value,expected_session=worker.session)
            scope=dict(parent_mission_id=run.parent.mission_id,mission_id=mission.mission_id,
                control_generation=run.generation,native_generation=episode.generation,guided_active=True,**episode.binding)
            proximity=range_adapter.observe(value,r,scan,scope,evidence_use='stop_candidate')
            if proximity is not None:
                if proximity['at_boundary']:return (0.,0.),'associated_endpoint_STOP_candidate'
                threshold=range_adapter.p['reflector_arrival']['components']['image_right_pole']['upper_boundary_m']
                speed*=min(1.,max(0.,(proximity['median_range_m']-threshold)/threshold))
        if speed==0 and yaw==0:return (0.,0.),'leader_alignment_or_endpoint_requires_STOP'
        episode.navigation_evidence=copy.deepcopy(r)
        return (speed,yaw),None
    return episode.walk(initial,observe=reader.read,plan=plan)


def bounded_leader_yaw(tag):
    """Same image/yaw convention as alignment, capped for forward arcs."""
    width, center = tag.get('image_width'), tag.get('center_x')
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (width, center))
            or width <= 0 or not 0 <= center < width or abs(center-width/2) > .30*width):
        return None
    return max(-.20, min(.20, -.40*(center-width/2)/(.30*width)))


def _planning_motion_gate(gate):
    # Navigation/ranging stays active. Only the explicitly disabled supervised
    # obstacle envelope stops being a fresh-scan prerequisite for visual motion.
    from robot_bridge.http_response import navigation_lidar_context
    if navigation_lidar_context(dict(lidar_safety=gate,last_verified_lidar=None)):
        return True
    age = gate.get('effective_age_seconds')
    return (gate.get('permitted') is True and gate.get('mode') != 'display_only'
        and gate.get('protected_radius_m') == .30 and type(age) in (int,float)
        and math.isfinite(age) and 0 <= age <= .30)


def select_bounded_leader_duration(preview, yaw, *, near_target=False):
    """Planning only. Preserve the caller's near-target duration and native limits."""
    if not isinstance(preview, dict) or preview.get('ok') is not True or preview.get('authority_created') is not False:
        return None
    rows = preview.get('proposals')
    if not isinstance(rows, list):
        return None
    for seconds in ((.5,) if near_target else (1.5, 1., .5)):
        for row in rows:
            if not isinstance(row, dict) or not isinstance(row.get('lidar_safety'), dict):
                continue
            gate = row['lidar_safety']
            if (tuple(row.get(k) for k in ('linear_x','linear_y','angular_z','duration')) == (.15,0.,yaw,seconds)
                    and _planning_motion_gate(gate)):
                return seconds
    return None


def select_bounded_forward_duration(preview, maximum):
    if (not isinstance(preview,dict)or preview.get('ok')is not True
            or preview.get('authority_created')is not False or type(maximum)not in(int,float)
            or not math.isfinite(maximum)or not 0<maximum<=1.5):return None
    selected=[]
    for row in preview.get('proposals')or[]:
        if not isinstance(row,dict):continue
        gate=row.get('lidar_safety')or{};d=row.get('duration')
        if (tuple(row.get(k)for k in('linear_x','linear_y','angular_z'))==(.15,0.,0.)
                and type(d)in(int,float)and math.isfinite(d)and 0<d<=maximum
                and _planning_motion_gate(gate)):selected.append(d)
    return max(selected)if selected else None
