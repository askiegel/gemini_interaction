"""Fleet Find Marvin branch of the existing Runtime and MissionManager.

HTTP Bridges are identity-bound; no cross-domain ROS publishers or subscribers.
Audio is a coarse hint. Follower motion requires identified fresh visual and
metric stopping evidence through the existing guarded native interface.
"""
import copy
import json
import math
import sys
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import urlparse

from mission_types import create_mission
from marvin_apriltag import tag_identity_valid, visual_reference_valid, calibration_valid
from robot_bridge.client import RobotBridgeClient
from robot_bridge.status_observation import SOURCE_SAMPLE_SECONDS

IDS = ('mayday', 'jackie')


def transient_observation_failure(value):
    """Classify observations only; an HTTP refusal never creates authority."""
    if isinstance(value, BaseException):
        from marvin_apriltag import camera_read_timed_out
        from cooperative_leader_vision import LeaderCameraEvidenceError
        from urllib.error import URLError, HTTPError
        if isinstance(value, LeaderCameraEvidenceError):
            return str(value) in ('leader_camera_stale','leader_camera_upstream_jpeg_body_timeout','leader_camera_upstream_unavailable')
        if isinstance(value, HTTPError):
            return False
        if camera_read_timed_out(value) or isinstance(value, (TimeoutError, ConnectionError)):
            return True
        if isinstance(value, URLError):
            return isinstance(value.reason, (OSError, TimeoutError))
        return isinstance(value, ValueError) and str(value) in (
            'apriltag_new_camera_frame_timeout','new_camera_source_frame_unavailable',
            'leader_camera_stale','leader_camera_upstream_jpeg_body_timeout','leader_camera_upstream_unavailable','follower_camera_reacquisition_nonadvancing',
            'follower_camera_reacquisition_not_post_STOP') or (
                isinstance(value, ValueError) and str(value).startswith(
                    'Two fresh Jackie camera source frames required within preparation window'))
    if not isinstance(value, dict):
        return False
    raw=value.get('rejected_bridge_status') or value
    observation=raw.get('_find_marvin_status_observation') or {}
    if raw.get('http_response_received') is True and raw.get('ok') is not True:
        return False
    if raw.get('error') in ('bridge_response_timeout','bridge_connection_failed'):
        return True
    if observation.get('failed_predicate') in ('native_unavailable','source_sample_expired',
            'native_not_advancing','request_deadline_exceeded'):
        return True
    native=raw.get('guarded_controller') or {}
    return bool(raw.get('ok') is True and native.get('available') is False
        and set(native)<= {'available','protocol_version','effective_age_seconds'}
        and native.get('protocol_version',1)==1)


def selected(target):
    if target == 'both':
        return IDS
    if target not in IDS:
        raise ValueError('unknown_robot')
    return (target,)


def validate_config(config):
    if set(config) != set(IDS):
        raise ValueError('fleet_requires_exact_robot_identities')
    for robot, domain in (('mayday', 42), ('jackie', 43)):
        entry = config[robot]
        bridge, camera = urlparse(entry['bridge_url']), urlparse(entry['camera_url'])
        if (type(entry.get('domain_id')) is not int or entry['domain_id'] != domain
                or bridge.scheme != 'http' or camera.scheme != 'http'
                or bridge.hostname != camera.hostname or not bridge.hostname
                or bridge.port != 8090 or camera.port != 8091
                or bridge.username or camera.username or bridge.query or camera.query):
            raise ValueError('robot_camera_bridge_domain_binding_invalid')
    if urlparse(config['mayday']['bridge_url']).hostname == urlparse(config['jackie']['bridge_url']).hostname:
        raise ValueError('robot_hosts_must_be_independent')
    return config


class CooperativeRun:
    """One parent mission, ordered election, separate search/join leases.

    This is Runtime state, not another MissionManager. Unsupported native
    handoffs fail closed; no browser flag can commission them.
    """
    TERMINAL = {'BLOCKED', 'CANCELLED', 'JOIN_BLOCKED', 'BOTH_ARRIVED', 'AUDIO_VISUAL_COMPLETE', 'PARTIAL_COMPLETE', 'AUDIO_TURN_TEST_COMPLETE'}

    def __init__(self, fleet, parent, generation):
        self.fleet, self.parent, self.generation = fleet, parent, generation
        self.lock = threading.RLock()
        self.cancelled = {r: threading.Event() for r in IDS}
        self.search_stopped = {r: threading.Event() for r in IDS}
        self.search_ready = {r: threading.Event() for r in IDS}
        self.done = {r: threading.Event() for r in IDS}
        self.children = {}
        self.leader = self.follower = self.acquisition = None
        self.phase = 'SEARCHING'
        self.follower_stop = None
        self.results = {}
        self.robot_states = {r: 'SEARCHING' for r in IDS}
        self.signal = None
        self.reason = None
        self.event_order = 0
        self.election_candidates = {}
        self.comparison_observations = {}
        self.election_started = None
        self.election_window = None
        self.election_deadline = None
        self.election_changed = threading.Event()
        self.native_bindings = {}
        self.nonmotion_stops = {}  # Strictly verified STOP records; never motion authority.
        self.acoustic_request = None
        self.acoustic_result = None
        self.visual_result = None
        self.arrival_evidence = None
        self._sensor_arrival_receipt = None
        self.angular_approval = None
        self.angular_event = threading.Event()
        self.angular_result = None
        self.pause_requested = None
        self.pause_info = None
        self.recovery_lock = threading.Lock()
        self.recovery_event = threading.Event()
        self.recovery_history = []
        self.recovery_generation = 0
        self.recovery_observations = None
        self.bounded_failure_recovery = None
        self.ownership_verification = None
        self.operator_arrival_view_gate = threading.Lock()
        self.operator_arrival_views = {}
        self.operator_arrival_receipt = None

    def current(self, robot, stage='search'):
        runtime = self.fleet.runtime
        with runtime._state_lock:
            active = runtime.mission_manager.get_active_mission()
            return bool(runtime.running and runtime._control_generation == self.generation
                and self.fleet.job is self and not self.cancelled[robot].is_set()
                and active is self.parent and (self.parent.robot_id != 'both' or self.phase not in self.TERMINAL)
                and (stage != 'search' or not self.search_stopped[robot].is_set())
                and (self.parent.robot_id != 'both'
                    or self.fleet.commissioning.mission_current(self.parent)))

    def ownership_confirmed(self):
        remote=self.fleet.commissioning.remote
        confirmed=getattr(remote,'renewal_current',None)
        return not callable(confirmed)or confirmed()

    def motion_authorized(self, robot, stage='search'):
        return bool(self.current(robot,stage) and self.pause_requested is None
            and self.pause_info is None and self.fleet.cooperative_authorization_current(self.parent)
            and self.ownership_confirmed())

    def request_pause(self, reason, robot=None):
        with self.lock:
            if self.phase in self.TERMINAL:
                return
            if self.pause_requested is None:
                self.pause_requested = dict(reason=reason,robot=robot,
                    requested_monotonic=time.monotonic())
            self.recovery_event.set()

    def observation_boundary(self, robot, *, deadline=None):
        from cooperative_operator_arrival import checkpoint
        checkpoint(self)
        remote=self.fleet.commissioning.remote
        confirmed=getattr(remote,'renewal_current',None)
        if (callable(confirmed)and remote.ready.is_set()and not remote.closing.is_set()
                and not confirmed()):
            end=min(time.monotonic()+remote.client.timeout,
                getattr(self.parent,'_marvin_apriltag_admitted_monotonic_seconds',time.monotonic())+660.)
            if deadline is not None:end=min(end,deadline)
            if self.request_ownership_verification(remote,end)is None:
                raise RuntimeError('cooperative_ownership_verification_unavailable')
        if self.pause_requested is not None or not self.fleet.cooperative_authorization_current(self.parent):
            return self.recover(robot,'authorization_required',deadline=deadline)
        return None

    def request_ownership_verification(self,remote,deadline):
        with self.fleet.runtime._state_lock,self.lock:
            owner=self.fleet.commissioning
            if (owner.remote is not remote or not self.current('jackie','join')
                    or not self.fleet.cooperative_authorization_current(self.parent)):
                return None
            pending=self.ownership_verification
            if pending is not None:
                if pending['remote']is not remote:return None
                if not pending['verified']:return pending
                # Sensor recovery may span multiple renewal cycles. An ACKed
                # ticket no longer owns a verification deadline; supersede it
                # for this same owner's new uncertainty, without resuming motion.
            bound=getattr(remote,'recovery_deadline',None)
            if callable(bound):
                try:deadline=bound(deadline)
                except OSError:return None
            if time.monotonic()>=deadline:return None
            ticket=dict(remote=remote,deadline=deadline,done=threading.Event(),verified=False,
                requested_monotonic=time.monotonic())
            self.ownership_verification=ticket
            self.request_pause('ownership_renewal_transport',robot='jackie')
            self._ownership_recovery_evidence(ticket,'requested')
            # A child may be blocked in observation I/O. Give this one ticket
            # a caller of the EXISTING STOP-gated recovery; the monitor must
            # remain free to renew after its acknowledged ownership handoff.
            threading.Thread(target=self._drive_ownership_recovery,args=(ticket,),
                name='cooperative-ownership-recovery',daemon=True).start()
            return ticket

    def _ownership_recovery_evidence(self,ticket,stage):
        try:
            self.fleet.control_diagnostics.record_evidence('ownership_recovery_ticket',dict(
                mission_id=self.parent.mission_id,parent_mission_id=self.parent.mission_id,
                stage=stage,requested_monotonic=ticket['requested_monotonic'],
                deadline_monotonic=ticket['deadline'],observed_monotonic=time.monotonic(),
                verified=ticket['verified'],failure_type=ticket.get('failure_type'),
                failure_code=ticket.get('failure_code'),
                renewal_evidence=ticket['remote'].renewal_evidence()))
        except Exception:pass

    def _drive_ownership_recovery(self,ticket):
        self._ownership_recovery_evidence(ticket,'worker_started')
        try:
            self.recover('jackie','ownership_renewal_transport',ownership_ticket=ticket)
        except Exception as exc:
            # The existing monitor retains the initiating renewal failure.
            # A failed stationary/ACK proof never verifies this ticket.
            code=str(exc)
            ticket.update(failure_type=type(exc).__name__,failure_code=(code
                if len(code)<=160 and all(c.isalnum()or c in'_.:-'for c in code)
                else 'ownership_recovery_failed'))
            # Before ACK, the waiting monitor cancels an unverified ticket.
            # After ACK it has resumed heartbeats; this caller must propagate
            # failed final evidence through the existing cancellation/STOP path.
            stop=False
            with self.fleet.runtime._state_lock,self.lock:
                if (ticket['verified'] and self.ownership_verification is ticket
                        and self.current('jackie','join')):
                    from marvin_progress_diagnostics import cooperative_control_origin, cooperative_control_event
                    with cooperative_control_origin('CooperativeRun.ownership_recovery',reason_code='keepalive_failed'):
                        cooperative_control_event(self.fleet,'cooperative_cancel_requested',action='invalidate',
                            reason_code='keepalive_failed',robot_scope='both',initiating=True,
                            detail=dict(failed_predicate='ownership_recovery.final_evidence',
                                error_type=ticket['failure_type'],error_reason=ticket['failure_code'],
                                renewal_acknowledged=True,deadline_monotonic=ticket['deadline']))
                        self.invalidate(ticket['failure_code'],'BLOCKED')
                    stop=True
            if stop:self.fleet.stop('both')
        finally:
            ticket['done'].set()
            self._ownership_recovery_evidence(ticket,'worker_finished')

    def _retain_stopped_recovery(self, robot, *, response=None, **details):
        """Existing bounded mission diagnostics; never retain arbitrary wire keys."""
        try:
            def scalar(value):
                if value is None or type(value)in(bool,int):return value
                if type(value)is float:return value if math.isfinite(value)else None
                return value[:128]if type(value)is str else None
            fields=('controller_session','host_boot_id','bridge_epoch','generation','sequence','deadline_ns',
                'evaluated_ns','last_operation','last_request_generation','last_request_sequence',
                'last_request_issued_ns','last_request_accepted','available','active','gait_zero',
                'command_pending','admission_quarantined','linear_x','linear_y','angular_z','effective_age_seconds')
            previous=copy.deepcopy((self.angular_result or{}).get('recovery_evidence')or{})
            if response is not None or details.get('stage')=='response_received':
                payload={k:scalar(response[k])for k in ('ok','recovered','native_operation','robot_id',
                    'motion_authority_created','retained_stop','recovery_state','reason','error',
                    'http_status','http_response_received','response_origin')if isinstance(response,dict)and k in response}
                if isinstance(response,dict) and response.get('recovery_evidence') is not None:
                    from robot_bridge.http_response import recovery_diagnostics
                    payload['recovery_evidence']=recovery_diagnostics(response['recovery_evidence'])
                for key in ('guarded_controller','stop_certificate'):
                    value=response.get(key)if isinstance(response,dict)else None
                    payload[key]=({k:scalar(value[k])for k in fields if k in value}if isinstance(value,dict)else None)
                previous['response']=payload
            completion=self.fleet.context(robot)._cooperative_completion
            raw=completion.response or{}
            failed=raw.get('transport_result',raw)
            if details.get('accepted')is False and 'first_rejection'not in previous:
                previous['first_rejection']={k:copy.deepcopy(details[k])for k in ('failed_predicate','expected','observed','status_samples')if k in details}
            if isinstance(details.get('expected_STOP'),dict):
                details['expected_STOP']={k:scalar(details['expected_STOP'][k])for k in fields if k in details['expected_STOP']}
            for key in ('expected','observed'):
                if key in details:details[key]=scalar(details[key])
            previous.update(parent_mission_id=self.parent.mission_id,child_mission_id=completion.mission.mission_id,
                robot_id=robot,failed_generation=failed.get('generation'),
                failed_deadline_ns=failed.get('deadline_ns'),
                original_STOP=completion.stopped_heartbeat_failure(),validated_monotonic=time.monotonic(),**details)
            self.angular_result['recovery_evidence']=previous
            from marvin_progress_diagnostics import cooperative_control_event
            cooperative_control_event(self.fleet,'cooperative_stop_verification',action='stationary_recovery',
                robot_scope=robot,detail=previous,affected_parent_id=self.parent.mission_id)
        except Exception:
            pass  # Diagnostic retention never changes refusal/continuation.

    def _recover_stopped_action(self, robot, completion, deadline):
        """Obtain zero-only receipt; existing recovery polls fresh STOP evidence."""
        certificate = completion.stopped_heartbeat_failure()
        if (certificate is None or robot != self.follower or not self.current(robot, 'join')
                or not self.fleet.cooperative_authorization_current(self.parent) or not self.ownership_confirmed()):
            self._retain_stopped_recovery(robot,stage='entry_refused',accepted=False,
                failed_predicate='recovery.failed_action_or_authority')
            raise RuntimeError('cooperative_recovery_failed_action_not_stationary_or_authorized')
        context = self.fleet.context(robot)
        interlock = context.forward_interlock
        ticket = dict(robot_id=robot, completion=completion, certificate=certificate)
        with self.lock:
            self.bounded_failure_recovery = ticket
        try:
            fence = interlock.recovery_fence()
            started = time.monotonic()
            remaining = min(context.robot_client.timeout, deadline-started)
            if remaining <= 0:
                raise RuntimeError('cooperative_recovery_acquisition_deadline')
            response = context.robot_client._request('POST', '/safety/recover',
                dict(robot_id=robot, verify_stop=True), timeout=remaining)
            received = time.monotonic()
            self._retain_stopped_recovery(robot,response=response,stage='response_received',accepted=None,
                requested_monotonic=started,received_monotonic=received,request_timeout_seconds=remaining,
                recovery_deadline_monotonic=deadline,expected_interlock_generation=fence)
            recovered = (response.get('stop_certificate') or {}) if isinstance(response, dict) else {}
            check={}
            def refused(predicate,expected=None,observed=None):
                self._retain_stopped_recovery(robot,stage='response_refused',accepted=False,
                    failed_predicate=predicate,expected=expected,observed=observed)
                raise RuntimeError('cooperative_recovery_failed_action_STOP_unverified')
            if not self.current(robot,'join'):
                refused('recovery.active_child',True,False)
            if not self.fleet.cooperative_authorization_current(self.parent)or not self.ownership_confirmed():
                refused('recovery.authority_current',True,False)
            from robot_bridge.http_response import stationary_recovery_response
            if not stationary_recovery_response(response,robot=robot,
                    evidence_seconds=time.monotonic()-received,diagnostics=check):
                self._retain_stopped_recovery(robot,validation=check,
                    evidence_kind=('missing_response'if transient_observation_failure(response)else
                        'expired_response'if check.get('failed_predicate')=='recovery.source_sample_current'else'rejected_response'))
                refused(check.get('failed_predicate','recovery.response_unverified'),
                    check.get('expected'),check.get('observed'))
            for key in ('controller_session','bridge_epoch'):
                if recovered.get(key)!=certificate[key]:
                    refused('recovery.original_scope.'+key,certificate[key],recovered.get(key))
            if recovered.get('generation',-1)<certificate['generation']:
                refused('recovery.generation_floor',certificate['generation'],recovered.get('generation'))
            if not interlock.accept_stationary_recovery(response,robot=robot,expected_generation=fence,
                    request_seconds=received-started,received_monotonic=received,
                    request_timeout=remaining,diagnostics=check):
                refused(check.get('failed_predicate','recovery.response_unverified'),
                    check.get('expected'),check.get('observed'))
            with completion.condition:
                if completion.stopped_heartbeat_failure() != certificate:
                    self._retain_stopped_recovery(robot,stage='response_refused',accepted=False,
                        failed_predicate='recovery.failed_action_unchanged',expected=True,observed=False)
                    raise RuntimeError('cooperative_recovery_failed_action_changed')
                completion.recovery_stop = copy.deepcopy(response)
            self._retain_stopped_recovery(robot,stage='response_accepted',accepted=None,validation=check,
                expected_STOP=copy.deepcopy(recovered),waiting_for='fresh_status_and_camera')
            # No synchronous stop_proof here: a transient GET would recursively
            # enter recover while its lock is held. The existing acquisition
            # loop below verifies the exact STOP with a source-progression floor.
            return response
        finally:
            with self.lock:
                if self.bounded_failure_recovery is ticket:
                    self.bounded_failure_recovery = None

    def recover(self, robot, reason, *, deadline=None, source_floor=None, ownership_ticket=None):
        """Suspend existing worker stacks; no mission, action or lease is recreated."""
        with self.lock:
            # An existing child may already have completed the shared handoff.
            # A delayed caller must not pause it again with a retired ticket.
            if ownership_ticket is not None and (self.ownership_verification is not ownership_ticket
                    or ownership_ticket['verified']):return None
            self.request_pause(reason,robot)
        # Only one existing worker polls recovery. Peers wait without HTTP work.
        gate_deadline=getattr(self.parent,'_marvin_apriltag_admitted_monotonic_seconds',time.monotonic())+660.
        if deadline is not None:gate_deadline=min(gate_deadline,deadline)
        while True:
            from cooperative_operator_arrival import checkpoint,OperatorArrivalComplete
            checkpoint(self)
            # A sensing worker may acknowledge this ticket while its driver
            # waits for the same recovery lock. Retire the redundant waiter;
            # an already acknowledged renewal cannot time out here again.
            if ownership_ticket is not None:
                with self.lock:
                    if (self.ownership_verification is not ownership_ticket
                            or ownership_ticket['verified']):return None
            gate_end=(min(gate_deadline,ownership_ticket['deadline'])
                if ownership_ticket is not None else gate_deadline)
            remaining=gate_end-time.monotonic()
            if remaining<=0:raise RuntimeError('cooperative_recovery_acquisition_deadline')
            if self.recovery_lock.acquire(timeout=min(.2,remaining)):break
            if self.phase in self.TERMINAL or not self.current(robot,'join'):
                raise RuntimeError('cooperative_recovery_cancelled')
            if self.pause_requested is None and self.pause_info is None:
                return None
        try:
            if ownership_ticket is not None and (self.ownership_verification is not ownership_ticket
                    or ownership_ticket['verified']):return None
            if self.pause_requested is None and self.pause_info is None:
                return None
            from runtime import CognitiveRuntime
            from robot_bridge.status_observation import StatusObservations
            from cooperative_leader_vision import LeaderCamera
            admitted=getattr(self.parent,'_marvin_apriltag_admitted_monotonic_seconds',time.monotonic())
            recovery_deadline=admitted+660.
            if deadline is not None:
                recovery_deadline=min(recovery_deadline,deadline)
            mission_recovery_deadline=recovery_deadline
            ticket=self.ownership_verification
            if ticket is not None and not ticket['verified']:
                recovery_deadline=min(recovery_deadline,ticket['deadline'])
            contexts={r:self.fleet.context(r) for r in IDS}
            failed_action = reason == 'bounded_action_native_failure'
            if failed_action:
                completion = getattr(contexts[robot], '_cooperative_completion', None)
                if completion is None:
                    raise RuntimeError('cooperative_recovery_failed_action_missing')
                self._recover_stopped_action(robot, completion, recovery_deadline)
            expected_stops={}
            from robot_bridge.http_response import completed_response, certified_active_lidar_interruption
            for r,c in contexts.items():
                completion=getattr(c,'_cooperative_completion',None)
                if completion is not None:
                    with completion.condition:
                        if not completion.condition.wait_for(
                                lambda:not completion.inflight and not completion.stop_inflight,
                                timeout=min(c.robot_client.timeout,max(0.,recovery_deadline-time.monotonic()))):
                            raise RuntimeError('cooperative_recovery_inflight_STOP_unverified:'+r)
                    # A cached context may still hold the previous parent's
                    # drained completion before this run registers its children.
                    # Its receipt cannot authorize or obstruct this run's STOP
                    # proof; fresh native zero/identity are still required below.
                    if (completion.mission.parent_mission_id != self.parent.mission_id
                            or not any(child is completion.mission for (robot, _), child
                                in self.children.items() if robot == r)):
                        completion = None
                # A pause during initial preparation may precede this child's
                # first scoped STOP. Reuse its existing zero-only STOP path;
                # never infer a STOP certificate from stationary velocities.
                if (completion is not None and r not in self.nonmotion_stops
                        and completion.response is None):
                    if completion.stop_proof(recovery_deadline=recovery_deadline).get('ok') is not True:
                        raise RuntimeError('cooperative_recovery_inflight_STOP_unverified:'+r)
                record=self.nonmotion_stops.get(r)
                if record is not None:expected_stops[r]=record.certificate
                response=getattr(completion,'response',None)
                if response is not None:
                    if not isinstance(response,dict):
                        raise RuntimeError('cooperative_recovery_native_completion_invalid:'+r)
                    checked=completed_response(response.get('http_status'),response,
                        {k:response.get(k) for k in ('linear_x','linear_y','angular_z','duration')})
                    if checked.get('ok')is not True:
                        # A certified interrupted movement has no completion
                        # credit, but its child-owned scoped STOP may support
                        # this same stationary pause. Revalidate exact current
                        # STOP/identity below; never normalize movement success.
                        if (getattr(completion, 'recovery_stop', None) is None
                                and certified_active_lidar_interruption(response) is None):
                            raise RuntimeError('cooperative_recovery_native_completion_invalid:'+r)
                        recovery=getattr(completion,'recovery_stop',None)
                        if recovery is not None:
                            from robot_bridge.http_response import stationary_recovery_response
                            if not stationary_recovery_response(recovery,robot=r,evidence_seconds=0.):
                                raise RuntimeError('cooperative_recovery_native_completion_invalid:'+r)
                            # Receipt identity is historical proof only. The same
                            # bounded loop must obtain current exact STOP status.
                            expected_stops[r]=recovery['stop_certificate']
                        else:
                            stopped = completion.stop_proof()
                            if stopped.get('ok') is not True:
                                raise RuntimeError('cooperative_recovery_native_completion_invalid:'+r)
                            expected_stops[r] = stopped['stop_certificate']
                    else:
                        expected_stops[r]=checked['stop_certificate']
            observations={r:StatusObservations(native_baseline=expected_stops.get(r)) for r in IDS}
            camera=LeaderCamera(robot)
            floor=source_floor
            confirmed_stationary=False
            started=time.monotonic()
            event=dict(reason=(self.pause_requested or{}).get('reason',reason),robot=robot,
                started_monotonic=started,status_reads=0,camera_reads=0,resumed=False,
                last_observation_failure=None,completed_monotonic=None,source_stamp_ns=None,
                completed_actions_preserved=False,status_evaluated_ns={},status_samples=[],
                camera_received_monotonic=None,camera_source_age_seconds=None)
            self.recovery_history.append(event)
            del self.recovery_history[:-16]
            # One read per sensor in flight. A peer response never owns another
            # robot's receipt clock; retain only still-current, same-STOP data.
            pool=ThreadPoolExecutor(max_workers=3)
            pending={};captured_status={};retry_after={};acquisition_epoch=0
            def current_deadline():
                ticket=self.ownership_verification
                return (min(mission_recovery_deadline,ticket['deadline'])
                    if ticket is not None and not ticket['verified'] else mission_recovery_deadline)
            def read(r):
                c=contexts[r]
                remaining=min(c.robot_client.timeout,current_deadline()-time.monotonic())
                if remaining<=0:raise TimeoutError('cooperative_recovery_acquisition_deadline')
                return CognitiveRuntime._marvin_bridge_ready_and_stopped(c,
                    timeout=remaining,status_observations=observations[r])
            def read_camera():
                remaining=min(2.,current_deadline()-time.monotonic())
                if remaining<=0:raise TimeoutError('cooperative_recovery_acquisition_deadline')
                return camera.read(timeout_seconds=remaining)
            def collect():
                from robot_bridge.status_observation import validate
                while self.current(robot,'join'):
                    now=time.monotonic();end=current_deadline()
                    if now>=end:raise RuntimeError('cooperative_recovery_acquisition_deadline')
                    self.recovery_event.clear()
                    changed=False;frame=None
                    # Observe completions individually, including a genuine
                    # refusal, without waiting for an unrelated pending GET.
                    for sensor,(future,epoch) in tuple(pending.items()):
                        if not future.done():continue
                        del pending[sensor]
                        if epoch!=acquisition_epoch:
                            # Pre-ACK reads cannot become post-ACK proof.
                            try:future.result()
                            except Exception:pass
                            continue
                        changed=True
                        if sensor=='camera':event['camera_reads']+=1
                        else:event['status_reads']+=1
                        value=future.result()
                        if sensor=='camera':frame=value
                        else:captured_status[sensor]=value
                    if changed:return dict(captured_status),frame
                    # Expiry does not discard a fresh sibling. Requests whose
                    # samples are unavailable at receipt retain the existing
                    # bounded backoff; local residence expiry retries at once.
                    wake=end
                    for r,status in tuple(captured_status.items()):
                        valid,predicate=validate(status,now=now)
                        if not valid and (transient_observation_failure(status) or predicate in
                                ('source_sample_expired','native_not_advancing')):
                            raw=status.get('rejected_bridge_status') or status
                            observed=raw.get('_find_marvin_status_observation') or {}
                            if observed.get('advanced')is not True:retry_after[r]=now+.25
                            del captured_status[r]
                        elif valid:
                            observed=status['_find_marvin_status_observation']
                            age=status['guarded_controller']['effective_age_seconds']
                            wake=min(wake,observed['received_monotonic']+SOURCE_SAMPLE_SECONDS-age)
                    for r in IDS:
                        if r not in captured_status and r not in pending:
                            due=retry_after.get(r,now)
                            if now>=due:
                                future=pool.submit(read,r)
                                pending[r]=(future,acquisition_epoch)
                                future.add_done_callback(lambda _:self.recovery_event.set())
                            else:wake=min(wake,due)
                    if confirmed_stationary and auth and 'camera' not in pending:
                        future=pool.submit(read_camera)
                        pending['camera']=(future,acquisition_epoch)
                        future.add_done_callback(lambda _:self.recovery_event.set())
                    # Polling this existing pause event does no HTTP work. STOP
                    # and a shortened ticket deadline are checked independently.
                    self.recovery_event.wait(max(0.,min(.05,wake-time.monotonic())))
                raise RuntimeError('cooperative_recovery_cancelled')
            while self.current(robot,'join') and time.monotonic()<mission_recovery_deadline:
                checkpoint(self)
                ticket=self.ownership_verification
                recovery_deadline=current_deadline()
                if time.monotonic()>=recovery_deadline:
                    raise RuntimeError('cooperative_ownership_verification_deadline')
                self.recovery_event.clear()
                auth=self.fleet.cooperative_authorization_current(self.parent)
                if failed_action and (not auth or not self.ownership_confirmed()):
                    raise RuntimeError('cooperative_recovery_failed_action_authority_lost')
                try:
                    captured,frame=collect()
                except Exception as exc:
                    if not transient_observation_failure(exc):raise
                    event['last_observation_failure']=type(exc).__name__
                    self.recovery_event.wait(min(.25,max(0.,current_deadline()-time.monotonic())))
                    continue
                checkpoint(self)
                # A monitor may join while status requests are in flight.
                # Re-read the ticket before applying the older status budget.
                ticket=self.ownership_verification
                recovery_deadline=current_deadline()
                if ticket is not None:
                    event.update(ownership_verification_requested_monotonic=ticket['requested_monotonic'],
                        ownership_verification_deadline_monotonic=recovery_deadline)
                valid=set(captured)==set(IDS)
                decision=time.monotonic()
                if decision>=recovery_deadline:
                    raise RuntimeError('cooperative_recovery_mission_deadline_exhausted')
                # Bounded metadata from the samples already acquired; no new
                # requests or raw credential-bearing status payloads.
                samples={}
                for r,status in captured.items():
                    raw=status.get('rejected_bridge_status') or status
                    observed=raw.get('_find_marvin_status_observation') or {}
                    native=raw.get('guarded_controller') or {}
                    age=native.get('effective_age_seconds');receipt=observed.get('received_monotonic')
                    samples[r]=dict(observation={k:observed.get(k) for k in (
                        'request_id','request_started_monotonic','received_monotonic',
                        'request_duration_seconds','request_timeout_seconds','advanced','failed_predicate')},
                        native={k:native.get(k) for k in ('controller_session','bridge_epoch',
                            'evaluated_ns','generation','sequence','last_operation','last_request_accepted',
                            'active','command_pending','gait_zero','admission_quarantined',
                            'linear_x','linear_y','angular_z','effective_age_seconds')},
                        effective_age_at_decision_seconds=(age+decision-receipt
                            if type(age)in(int,float)and type(receipt)in(int,float)else None))
                event['status_samples'].append(dict(decision_monotonic=decision,robots=samples))
                del event['status_samples'][:-4]
                for r,status in captured.items():
                    if transient_observation_failure(status):
                        event['last_observation_failure']=r+':observation_unavailable_or_stale'
                        valid=False
                        continue
                    native=status.get('guarded_controller') or {}
                    proof=dict(ok=True,robot_id=r,guarded_controller=native)
                    check={}
                    if not self.fleet.bridge_identity_current(r,status,proof,self.native_bindings.get(r),
                            diagnostics=check):
                        predicate=check.get('failed_predicate','native_stationary_unverified')
                        if predicate in ('native.age_under_500ms','status_observation.source_sample_expired',
                                'status_observation.native_not_advancing'):
                            valid=False
                            event['last_observation_failure']=r+':'+predicate
                            continue
                        raise RuntimeError('cooperative_recovery_safety_refusal:'+r+':'+predicate)
                    c=contexts[r]
                    if not c._marvin_interruption_stationary(status,native):
                        raise RuntimeError('cooperative_recovery_STOP_or_interlock_refused:'+r)
                    if native.get('last_operation') not in (3,4):
                        raise RuntimeError('cooperative_recovery_native_STOP_required:'+r)
                    remote=self.fleet.commissioning.remote
                    if r=='jackie' and remote is not None and remote.ready.is_set():
                        lease=status.get('commissioning_admission') or {}
                        if (status.get('motion_admission')!='ENABLED' or lease.get('active') is not True
                                or lease.get('attempt_id')!=self.fleet.commissioning.attempt['attempt_id']):
                            raise RuntimeError('cooperative_recovery_ownership_invalid:jackie')
                        if ticket is not None and (ticket['remote']is not remote
                                or not remote.ownership_matches(status)):
                            raise RuntimeError('cooperative_recovery_ownership_binding_changed:jackie')
                    if r in expected_stops:
                        certificate=expected_stops[r]
                        keys=('controller_session','bridge_epoch','generation','sequence','last_operation',
                            'last_request_generation','last_request_sequence','last_request_issued_ns')
                        if any(native.get(k)!=certificate.get(k) for k in keys):
                            raise RuntimeError('cooperative_recovery_STOP_continuity_lost:'+r)
                        if native.get('evaluated_ns',0)<certificate.get('evaluated_ns',0):
                            valid=False
                            event['last_observation_failure']=r+':native_before_STOP_verification'
                    from robot_bridge.status_observation import validate
                    accepted,predicate=validate(status,now=decision)
                    if not accepted:
                        valid=False
                        event['last_observation_failure']=r+':'+str(predicate)
                if valid:
                    confirmed_stationary=True
                    publish_pause=False
                    with self.fleet.runtime._state_lock,self.lock:
                        if not self.current(robot,'join'):
                            raise RuntimeError('cooperative_recovery_cancelled')
                        if self.pause_info is None:
                            publish_pause=True
                            self.pause_info=dict(reason=event['reason'],robot=robot,
                                previous_phase=self.phase,started_monotonic=started,
                                stationary_verified=True,waiting_for='EVIDENCE')
                            self.fleet.runtime.mission_manager.pause_active_mission(self.parent,event['reason'])
                            for child in self.children.values():
                                if child.status=='ACTIVE':child.status='PAUSED_WAITING_FOR_RECOVERY'
                        waiting_for='EVIDENCE' if auth else 'AUTHORIZATION'
                        publish_pause=publish_pause or self.pause_info['waiting_for']!=waiting_for
                        self.pause_info['waiting_for']=waiting_for
                        self.parent.pause_reason=self.pause_info['reason'] if auth else 'Live Motion authorization required'
                    if publish_pause:self.fleet.publish(self)
                    if ticket is not None and not ticket['verified']:
                        if (not auth or not self.fleet.cooperative_authorization_current(self.parent)
                                or not self.current(robot,'join')):
                            raise RuntimeError('cooperative_ownership_verification_authority_lost')
                        remaining=min(ticket['deadline'],mission_recovery_deadline)-time.monotonic()
                        if remaining<=0:raise RuntimeError('cooperative_ownership_verification_deadline')
                        # Publishing/policy work cannot freeze proof age.
                        from robot_bridge.status_observation import validate
                        if not all(validate(status,now=time.monotonic())[0] for status in captured.values()):
                            continue
                        ticket['remote'].reverify(timeout=remaining)
                        if (time.monotonic()>=ticket['deadline']or not self.current(robot,'join')
                                or not self.fleet.cooperative_authorization_current(self.parent)):
                            raise RuntimeError('cooperative_ownership_verification_authority_or_deadline_lost')
                        event['ownership_renewal_acknowledged']=True
                        ticket['verified']=True
                        ticket['done'].set() # Existing monitor resumes its 400ms cadence.
                        acquisition_epoch+=1;captured_status.clear();retry_after.clear()
                        # Pending old-epoch GETs drain without overlapping them;
                        # their late results cannot become post-ACK evidence.
                        continue
                    if auth and frame is not None:
                        stamp=frame['source_frame_stamp_ns']
                        if floor is not None and stamp>floor:
                            # Native evidence and camera retain their actual clocks.
                            from cooperative_leader_vision import frame_current
                            if frame_current(frame,robot,time.monotonic()):
                                with self.fleet.runtime._state_lock,self.lock:
                                    if not self.current(robot,'join') or not self.fleet.cooperative_authorization_current(self.parent):
                                        continue
                                    pending_ticket=self.ownership_verification
                                    if pending_ticket is not None and not pending_ticket['verified']:continue
                                    from robot_bridge.status_observation import validate
                                    if not all(validate(status,now=time.monotonic())[0] for status in captured.values()):
                                        continue
                                    if not self.ownership_confirmed():
                                        raise RuntimeError('cooperative_ownership_verification_authority_or_deadline_lost')
                                    self.fleet.runtime.mission_manager.resume_active_mission(self.parent)
                                    for child in self.children.values():
                                        if child.status=='PAUSED_WAITING_FOR_RECOVERY':child.status='ACTIVE'
                                    self.pause_info=None
                                    self.pause_requested=None
                                    self.ownership_verification=None
                                    self.recovery_generation+=1
                                    self.recovery_observations=observations
                                    event.update(resumed=True,completed_monotonic=time.monotonic(),
                                        source_stamp_ns=stamp,completed_actions_preserved=True,
                                        status_evaluated_ns={r:s['guarded_controller']['evaluated_ns'] for r,s in captured.items()},
                                        camera_received_monotonic=frame['received_monotonic_seconds'],
                                        camera_source_age_seconds=frame['source_age_at_receipt_bound_seconds']
                                            +time.monotonic()-frame['received_monotonic_seconds'])
                                # Live getters see resume immediately. The next
                                # existing STOP/result publication persists it;
                                # presentation I/O must not age returned evidence.
                                world=self.fleet.runtime.world_model
                                with world._thread_lock:
                                    world.robot_state.update(runtime_state='EXECUTING',mission=self.parent.to_dict())
                                if failed_action:
                                    self._retain_stopped_recovery(robot,stage='fresh_status_accepted',accepted=True,
                                        failed_predicate=None,status_samples=event['status_samples'],
                                        completed_progress_credit=False)
                                self.recovery_event.set()
                                return captured
                        floor=max(floor or 0,stamp)
                # A renewal ticket can join an already-running observation recovery.
                # Its existing absolute budget governs that shared handoff;
                # an older status retry window must not terminate it early.
                # The ticket bounds the unverified ACK only. After that ACK,
                # the existing monitor enforces renewal validity while fresh
                # post-ACK evidence uses the unchanged caller/mission deadline.
                elif (not confirmed_stationary and ticket is None
                        and time.monotonic()-started>=min(c.robot_client.timeout for c in contexts.values())):
                    raise RuntimeError('cooperative_recovery_stationary_verification_failed')
                # collect() waits only for missing/expired observations; no
                # all-robot retry delay after a healthy receipt ages locally.
            raise RuntimeError('cooperative_recovery_cancelled' if self.phase in self.TERMINAL
                else 'cooperative_recovery_mission_deadline_exhausted')
        except OperatorArrivalComplete:
            if 'event' in locals():
                event.update(completion_method='OPERATOR_CONFIRMED',completed_monotonic=time.monotonic(),
                    resumed=False,continuation='EXPLICIT_ARRIVAL_NOT_OBSERVATION_RECOVERY')
            raise
        except Exception as exc:
            if locals().get('failed_action'):
                code=str(exc)
                if not(code.startswith('cooperative_')and all(c.isalnum()or c in '_.:'for c in code)):
                    code=type(exc).__name__
                self._retain_stopped_recovery(robot,stage='fresh_status_refused',accepted=False,
                    failed_predicate=code,status_samples=event.get('status_samples',[])if 'event'in locals()else [])
            if 'event' in locals():
                event.update(failure_reason=str(exc),completed_monotonic=time.monotonic())
            raise
        finally:
            if 'pool' in locals():
                # No STOP/cancellation waits for a peer's read-only HTTP body.
                # Running reads have their original finite deadlines and no
                # continuation callback; late results are private and discarded.
                pool.shutdown(wait=False,cancel_futures=True)
            ticket=self.ownership_verification
            if ticket is not None and not ticket['done'].is_set():ticket['done'].set()
            self.recovery_lock.release()
            self.recovery_event.set()

    def register(self, robot, child, stage='search'):
        with self.lock:
            if child.robot_id != robot or child.parent_mission_id != self.parent.mission_id:
                raise ValueError('cooperative_child_identity_mismatch')
            if (robot, stage) in self.children:
                raise ValueError('cooperative_child_already_registered')
            self.children[robot, stage] = child

    def invalidate(self, reason='cooperative_cancelled', state='CANCELLED'):
        from marvin_progress_diagnostics import cooperative_control_event
        recovery=(self.recovery_history[-1] if self.recovery_history
            and self.recovery_history[-1].get('failure_reason')==reason else None)
        cooperative_control_event(self.fleet, 'cooperative_cancel_requested', action='invalidate',
            reason_code=reason, robot_scope=self.parent.robot_id, initiating=True,
            detail=(dict(failed_predicate=recovery.get('last_observation_failure'),
                recovery_reason=recovery.get('reason'),
                recovery_started_monotonic=recovery.get('started_monotonic'),
                recovery_completed_monotonic=recovery.get('completed_monotonic'),
                recovery_status_sample_count=len(recovery.get('status_samples',[])),
                recovery_evidence='recovery_history/status_samples') if recovery else None),
            affected_parent_id=self.parent.mission_id)
        for event in self.cancelled.values():
            event.set()
        self.recovery_event.set()
        self.election_changed.set()
        with self.lock:
            self.phase = 'STOPPED' if self.parent.robot_id != 'both' and state == 'CANCELLED' else state
            self.reason = reason
            if self.acoustic_request is not None:
                self.acoustic_request['active'] = False
            if self.angular_approval and self.angular_approval['state']!='USED':
                self.angular_approval['state']='CANCELLED'
            self.angular_event.set()

    @staticmethod
    def stationary(proof, robot, owner=None, *, diagnostics=None):
        g = proof.get('guarded_controller') or {}
        age = g.get('effective_age_seconds')
        def reject(predicate):
            if diagnostics is not None:diagnostics['failed_predicate']=predicate
            return False
        if proof.get('ok') is not True:return reject('proof.ok')
        if proof.get('robot_id') != robot:return reject('proof.robot_id')
        if g.get('available') is not True:return reject('native.available')
        if g.get('gait_zero') is not True:return reject('native.gait_zero')
        if g.get('active') is not False:return reject('native.inactive')
        if g.get('command_pending') is not False:return reject('native.no_pending_command')
        if g.get('admission_quarantined') is not False:return reject('native.not_quarantined')
        if type(age) not in (int,float):return reject('native.age_numeric')
        if not math.isfinite(age):return reject('native.age_finite')
        if not 0<=age<SOURCE_SAMPLE_SECONDS:return reject('native.age_under_500ms')
        if not all(g.get(k)==0 for k in ('linear_x','linear_y','angular_z')):return reject('native.zero_axes')
        if not g.get('controller_session'):return reject('native.controller_session_nonempty')
        if not g.get('bridge_epoch'):return reject('native.bridge_epoch_nonempty')
        if owner is not None and not all(g.get(k)==owner.get(k) for k in ('controller_session','bridge_epoch')):
            return reject('native.matches_owner_identity')
        return True

    def compare_observation(self, robot, child, observation):
        """Existing camera pair, same Runtime clock, exact SEARCH scope only."""
        if (not self.current(robot) or self.children.get((robot,'search')) is not child
                or child.robot_id!=robot or child.parent_mission_id!=self.parent.mission_id
                or observation.get('target_mode')!='apriltag'):
            return
        support=observation.get('apriltag_support')or[]
        now=time.monotonic()
        if (len(support)!=2 or not all(type(x.get('source_frame_stamp_ns'))is int
                and type(x.get('received_monotonic_seconds'))in(int,float)
                and math.isfinite(x['received_monotonic_seconds'])
                and 0<=now-x['received_monotonic_seconds']<=1. for x in support)
                or support[0]['source_frame_stamp_ns']>=support[1]['source_frame_stamp_ns']):
            return
        positive=tag_identity_valid(observation,now=now)
        absent=(observation.get('target_absence_confirmed')is True
            and all(x.get('decode_completed')is True and x.get('reason')=='apriltag_id0_absent'
                for x in support))
        if not(positive or absent):return
        with self.lock:
            prior=self.comparison_observations.get(robot)or{}
            if (prior.get('observation')or{}).get('source_frame_stamp_ns',-1)>=observation.get('source_frame_stamp_ns',-1):return
            self.comparison_observations[robot]=dict(observation=copy.deepcopy(observation),
                observed_at=now,positive=positive)
            if positive:self.election_candidates[robot]=copy.deepcopy(observation)
            else:self.election_candidates.pop(robot,None)
            self.election_changed.set()

    def acquire(self, robot, child, observation, current):
        # The unchanged behavior calls this after its strict two-frame gate.
        support = observation.get('apriltag_support') or []
        now = time.monotonic()
        if (not current() or not self.current(robot)
                or self.children.get((robot, 'search')) is not child
                or child.parent_mission_id != self.parent.mission_id or child.robot_id != robot
                or not tag_identity_valid(observation)
                or not all(type(x.get('received_monotonic_seconds')) in (int, float)
                    and math.isfinite(x['received_monotonic_seconds'])
                    and 0 <= now-x['received_monotonic_seconds'] <= 1.0 for x in support)):
            return False
        self.compare_observation(robot,child,observation)
        # A 200ms race is shorter than the retained 582ms delivery interval.
        # Wait for Mayday's actual fresh pair, not an arbitrary camera race.
        # This sensing-only budget includes one existing 1s bounded search step
        # and two measured pair intervals, capped by the existing 3s camera window.
        with self.lock:
            if self.election_started is None:
                receipts=[x['received_monotonic_seconds']for x in support]
                interval=max(0.,receipts[-1]-receipts[0])
                self.election_started=time.monotonic()
                self.election_window=min(3.,max(1.,1.+2*interval))
                admitted=getattr(self.parent,'_marvin_apriltag_admitted_monotonic_seconds',self.election_started)
                self.election_deadline=min(self.election_started+self.election_window,admitted+660.)
        while self.leader is None:
            if not self.current(robot) or not current():return False
            self.observation_boundary(robot)
            if time.monotonic()>=self.election_deadline:
                self.recover(robot,'leader_comparison_fresh_pair_unavailable')
                self.election_deadline=min(time.monotonic()+self.election_window,
                    getattr(self.parent,'_marvin_apriltag_admitted_monotonic_seconds',time.monotonic())+660.)
                latest=self.fleet.context(robot).refresh_election_observation(
                    observation.get('source_frame_stamp_ns',0),self.election_deadline)
                observation=latest.get('preview_result') or latest
                self.compare_observation(robot,child,observation)
                continue
            with self.fleet.runtime._state_lock,self.lock:
                if self.leader is not None:break
                if not self.current(robot) or not current():return False
                accepted_at=time.monotonic()
                if accepted_at>=self.election_deadline:
                    continue
                eligible=[r for r in IDS if r in self.election_candidates
                    and tag_identity_valid(self.election_candidates[r],now=accepted_at)
                    and all(0<=accepted_at-x['received_monotonic_seconds']<=1.
                        for x in self.election_candidates[r].get('apriltag_support',[]))]
                compared=self.comparison_observations.get('mayday')or{}
                pair=(compared.get('observation')or{}).get('apriltag_support')or[]
                negative=(compared.get('positive')is False
                    and compared.get('observed_at',0)>=self.election_started
                    and len(pair)==2 and all(0<=accepted_at-x['received_monotonic_seconds']<=1.0 for x in pair))
                chosen='mayday'if'mayday'in eligible else'jackie'if'jackie'in eligible and negative else None
                if chosen and not all(self.search_ready[r].is_set()for r in IDS):
                    chosen=None  # The other owned STOP handler must exist before handoff.
                if chosen:
                    self.leader=chosen
                    self.follower=next(r for r in IDS if r!=chosen)
                    evidence=self.election_candidates[chosen]
                    self.event_order+=1
                    self.acquisition=dict(robot_id=chosen,
                        child_mission_id=self.children[chosen,'search'].mission_id,
                        source_frame_stamp_ns=evidence['source_frame_stamp_ns'],
                        identity_source_frame_stamp_ns=evidence['identity_source_frame_stamp_ns'],
                        accepted_event_order=self.event_order,accepted_monotonic_seconds=accepted_at,
                        arbitration_seconds=self.election_window,
                        comparison_policy='fresh_mayday_pair_before_jackie_selection',
                        fresh_candidates=eligible,tie_priority='mayday')
                    self.phase='TARGET_ACQUIRED'
                    self.robot_states[chosen]='TARGET_ACQUIRED'
                    self.search_stopped[self.follower].set()
                    self.election_changed.set()
                    break
            # A waiting positive must refresh through its own existing observer;
            # otherwise a slow peer could cause selection from an expired pair.
            latest=self.election_candidates.get(robot)or observation
            receipt=min(x['received_monotonic_seconds']for x in latest['apriltag_support'])
            if time.monotonic()-receipt>.4:
                context=self.fleet.context(robot)
                refresh=getattr(context,'refresh_election_observation',None)
                if callable(refresh):
                    refresh(latest['source_frame_stamp_ns'],self.election_deadline)
                    continue
            self.election_changed.wait(.02)
            self.election_changed.clear()
        if robot != self.leader:
            return False  # Runtime finalizes this exact child with genuine STOP.
        if self.phase != 'TARGET_ACQUIRED':
            return self.phase == 'LEADER_APPROACHING' and self.current(robot)
        self.fleet.publish(self)
        stop = self.fleet.coordination_stop(self.follower)
        # Retirement and the child finalizer share one cached native receipt.
        # Drain the worker even if the first status verification was transiently
        # unavailable. Only a genuine, completed child STOP permits revalidation;
        # coordination_stop then checks that SAME receipt against fresh status.
        drained = self.done[self.follower].wait(5.0)
        first_stop = copy.deepcopy(stop)
        if drained and self.current(robot) and stop.get('ok') is not True:
            child = self.children.get((self.follower, 'search'))
            result = self.results.get(self.follower) or {}
            proof = result.get('stop_result') or {}
            if (child is not None and result.get('ok') is True
                    and result.get('state') == 'STOPPED' and proof.get('ok') is True
                    and proof.get('native_operation') == 'STOP'
                    and proof.get('child_mission_id') == child.mission_id
                    and proof.get('parent_mission_id') == self.parent.mission_id):
                stop = self.fleet.coordination_stop(self.follower)
        def summary(proof):
            return {k:copy.deepcopy(proof.get(k)) for k in
                ('ok','reason','native_operation','child_mission_id','parent_mission_id','stop_certificate')}
        self.acquisition['follower_stop_handoff'] = dict(
            first_verification=summary(first_stop), child_drained=drained,
            final_verification=summary(stop))
        if (stop.get('ok') is not True or stop.get('native_operation') != 'STOP'
                or not drained or not self.current(robot)):
            if self.phase not in self.TERMINAL:
                self.invalidate('follower_normal_stop_unverified', 'BLOCKED')
            return False
        stopped = self.fleet.certify_zero(self.follower)
        if not self.stationary(stopped, self.follower):
            self.invalidate('follower_stationary_identity_unverified', 'BLOCKED')
            return False
        with self.fleet.runtime._state_lock, self.lock:
            if not self.current(robot):
                return False
            self.follower_stop = copy.deepcopy(dict(stop, zero=stopped))
            self.robot_states[self.follower] = 'FOLLOWER_WAITING'
            self.robot_states[robot] = self.phase = 'LEADER_APPROACHING'
        self.fleet.publish(self)
        return True

    def verified_arrival(self, robot, child, result, stage='search'):
        evidence = result.get('safe_approach_evidence') or {}
        frames = evidence.get('visual_frames') or []
        from marvin_apriltag import required_arrival_observations
        expected_frames=required_arrival_observations(evidence)
        stop = result.get('stop_result') or {}
        native = stop.get('stop_result') or {}
        if (not self.current(robot, stage)
                or self.children.get((robot, stage)) is not child
                or child.robot_id != robot or child.parent_mission_id != self.parent.mission_id
                or result.get('robot_id') != robot or result.get('mission_id') != child.mission_id
                or result.get('parent_mission_id') != self.parent.mission_id
                or result.get('ok') is not True or result.get('completed') is not True
                or result.get('state') != 'SAFE_APPROACH_COMPLETE'
                or result.get('safe_approach_complete') is not True
                or evidence.get('ok') is not True or expected_frames is None or len(frames) != expected_frames
                or stop.get('ok') is not True or stop.get('delivery_uncertain') not in (None, False)
                or native.get('ok') is not True or native.get('controller_gait_zero') is not True
                or native.get('delivery_uncertain') not in (None, False)):
            return False
        # Runtime already validated/calibrated the mission-scoped confirmation.
        # Do not re-age its frames after successful final STOP.
        stamps = [frame.get('source_frame_stamp_ns') for frame in frames]
        if (not all(type(stamp) is int for stamp in stamps)
                or not all(a<b for a,b in zip(stamps,stamps[1:]))):
            return False
        owner = evidence.get('controller_owner') or {}
        if not owner.get('controller_session') or not owner.get('bridge_epoch'):
            return False
        return self.stationary(self.fleet.certify_zero(robot), robot, owner)

    def found(self, result):
        if self.phase in self.TERMINAL:
            return False
        robot = self.leader
        child = self.children.get((robot, 'search'))
        if not robot or not self.follower_stop or not self.verified_arrival(robot, child, result):
            self.invalidate('leader_arrival_or_native_stop_unverified', 'BLOCKED')
            return False
        with self.fleet.runtime._state_lock, self.lock:
            if not self.current(robot):
                return False
            self.results[robot] = copy.deepcopy(result)
            self.robot_states[robot] = 'MARVIN_FOUND'
            self.phase = 'MARVIN_FOUND'
            self.verified_arrival_monotonic_ns=time.monotonic_ns()
            self.signal = dict(state='MARVIN_FOUND', leader_robot_id=robot,
                mission_id=child.mission_id, parent_mission_id=self.parent.mission_id,
                verified_result=copy.deepcopy(result))
        self.fleet.publish(self)
        return True

    def join(self):
        """Existing join child, native guarded motion and independently verified arrival."""
        if not self.signal or self.phase != 'MARVIN_FOUND' or not self.current(self.leader):
            self.invalidate('cooperative_parent_authority_lost','BLOCKED')
            return False
        prepared = self.fleet.prepare_cooperative_join(self)
        self.acquisition['follower_join_preparation'] = copy.deepcopy(prepared)
        if prepared.get('ok') is not True:
            self.invalidate(prepared.get('reason', 'fresh_follower_authority_unverified'), 'BLOCKED')
            return False
        child = create_mission('FIND_OBJECT', target=self.leader)
        child.robot_id, child.parent_mission_id = self.follower, self.parent.mission_id
        child.cooperative_target_kind = 'leader_homing'
        child.cooperative_leader_id = self.leader
        self.register(self.follower, child, 'join')
        self.phase = 'FOLLOWER_HOMING'
        self.robot_states[self.follower] = 'FOLLOWER_WAITING'
        self.fleet.publish(self)
        result = self.fleet.context(self.follower).execute_child(
            child, lambda: self.current(self.follower, 'join'))
        self.results[self.follower] = result
        self.visual_result = result.get('leader_visual')
        from cooperative_leader_vision import homing_terminal_valid
        if not homing_terminal_valid(result, self, child):
            self.invalidate(result.get('reason') or 'follower_arrival_or_stop_unverified', 'BLOCKED')
            return False
        with self.fleet.runtime._state_lock, self.lock:
            if not self.current(self.leader) or not self.current(self.follower, 'join'):
                return False  # STOP/cancellation cannot be overwritten by success.
            partial=result.get('state')=='MOTION_LIMIT_REACHED'
            if (result.get('final_reassessment')is not None or getattr(self,'_sensor_arrival_receipt',None) is not None) and not self.motion_authorized(self.follower,'join'):
                self.invalidate('follower_terminal_authorization_withdrawn','BLOCKED')
                return False
            located=result.get('state')=='LEADER_VISUALLY_LOCATED'
            self.robot_states[self.follower] = 'MOTION_LIMIT_REACHED'if partial else'LEADER_VISUALLY_LOCATED'if located else'ARRIVED'
            self.phase = 'PARTIAL_COMPLETE'if partial else'AUDIO_VISUAL_COMPLETE'if located else'BOTH_ARRIVED'
            self.reason = result['reason']if partial else None
            if result.get('arrival_source')=='OPERATOR_CONFIRMED':
                self.pause_requested=None;self.pause_info=None
        self.fleet.publish(self)
        return True


class FindMarvinFleet:
    ANGULAR_WAIT_SECONDS=30.0
    ANGULAR_APPROVAL_SECONDS=5.0
    def __init__(self, runtime, *, config=None, context_factory=None):
        self.runtime = runtime
        self.config = validate_config(config if config is not None else json.loads(
            (Path(__file__).parent/'config/find_marvin_robots.json').read_text()))
        self.context_factory = context_factory
        self.contexts = {}
        self.lock = threading.RLock()
        self.job = None
        self.last = None
        self.stop_workers = []
        self.submission_generation = {r: 0 for r in IDS}
        self.process_nonce = uuid.uuid4().hex
        self.stop_pending = {r: 0 for r in IDS}
        self._prepared_audio_turn_test=None
        from jackie_commissioning import JackieCommissioning
        self.commissioning = JackieCommissioning(self,ordinary=True)
        from marvin_progress_diagnostics import MarvinProgressDiagnostics
        self.control_diagnostics = MarvinProgressDiagnostics()
        self.control_diagnostics.begin('cooperative-control')

    def context(self, robot):
        selected(robot)
        with self.lock:
            if robot not in self.contexts:
                from marvin_robot_context import FindMarvinExecutionContext
                factory = self.context_factory or FindMarvinExecutionContext
                self.contexts[robot] = factory(self.runtime, robot, self.config[robot])
                self.contexts[robot].start_sensing()
            context = self.contexts[robot]
            context.running = self.runtime.running
            return context

    def authorization(self, target):
        robots = selected(target)
        with self.runtime._state_lock:
            return ':'.join([self.process_nonce, target, str(self.runtime._control_generation)] +
                [str(self.submission_generation[r]) for r in robots])

    def readiness(self, target):
        robots = selected(target)
        token = self.authorization(target)
        reasons = []
        snapshots = {}
        with self.runtime._state_lock:
            if any(self.stop_pending[r] for r in robots):
                reasons.append('Native STOP acknowledgment pending')
            if self.runtime.world_model.robot_state.get('runtime_state') != 'IDLE':
                reasons.append('Runtime is not IDLE')
            if self.runtime.last_error is not None:
                reasons.append('Runtime reports an error')
        with ThreadPoolExecutor(max_workers=len(robots)) as pool:
            work = {r: pool.submit(self._robot_readiness, r) for r in robots}
            for robot, future in work.items():
                try:
                    snapshots[robot] = future.result()
                    snapshots[robot]['control_token'] = self.authorization(robot)
                except Exception as exc:
                    snapshots[robot] = dict(available=False, reasons=[type(exc).__name__])
                reasons.extend(f'{robot}: {reason}' for reason in snapshots[robot]['reasons'])
        if target == 'both':
            reasons.extend(self.cooperative_blockers())
            if not self.commissioning._attested(scope='both'):
                reasons.append('Cooperative Live Motion authorization required')
        return dict(ok=True, available=not reasons, admission_ready=not reasons, control_token=token,
                    reasons=reasons, robots=snapshots, state=self.state(), mission_submitted=False)

    def _robot_readiness(self, robot):
        context = self.runtime if robot == 'mayday' else self.context(robot)
        commissioning = self.commissioning.eligibility() if robot == 'jackie' else None
        snapshot = ((commissioning or {}).get('checks') or {}).get('admission_snapshot')
        if snapshot is None:
            snapshot = context.get_find_marvin_admission_snapshot()
        admission = snapshot.get('apriltag_admission') or {}
        reasons = list(admission.get('reasons') or [])
        native = snapshot.get('native_stationary') or {}
        predicate = (native.get('diagnostics') or {}).get('failed_predicate')
        if predicate:
            detail = (str(predicate) + '; native age=' + str((native.get('guarded_controller') or {}).get('effective_age_seconds'))
                + 's; request=' + str(native.get('controller_status_round_trip_seconds')) + 's')
            reasons = [reason + ': ' + detail if reason == 'native stationary ownership unverified' else reason for reason in reasons]
        if admission.get('admission_ready') is not True and not reasons:
            reasons.append('native mission admission unavailable')
        # Reuse the exact status read used by the gate for identity/admission.
        bridge = snapshot.get('robot_binding_status') or {}
        if robot == 'jackie':
            if bridge.get('robot_id') != robot or self.config[robot]['domain_id'] != 43:
                reasons.append('Jackie Bridge identity/domain 43 unverified')
            ordinary=getattr(self.commissioning,'ordinary',False)
            if bridge.get('motion_admission') not in (('DISABLED','ENABLED') if ordinary else ('ENABLED',)):
                reasons.append('Jackie guarded motion admission is DISABLED or unverified')
            cfg = self.config[robot]
            cal = cfg.get('apriltag_calibration') or {}
            if not ordinary and not (cfg.get('solo_commissioned') is True and cfg.get('commissioning_reference')):
                reasons.append('Jackie supervised Find Marvin commissioning at baseline speeds not verified')
            if not (cal.get('robot_id') == robot and cal.get('camera_url') == cfg['camera_url']
                    and (visual_reference_valid(cal, cal.get('image_width'), cal.get('image_height'))
                        or calibration_valid(cal, cal.get('image_width'), cal.get('image_height')))):
                reasons.append('Jackie camera-specific AprilTag ID 0 approach/arrival calibration unverified')
        result = dict(available=not reasons, reasons=reasons, admission_snapshot=snapshot)
        if robot == 'jackie':
            result['commissioning'] = commissioning
        return result

    def cooperative_blockers(self):
        return ([] if getattr(self.commissioning, 'ordinary', False) else
            ['Cooperative missions require the existing ordinary resident admission model'])

    def bridge_identity_current(self, robot, status, zero, binding=None, *, diagnostics=None, supervised_search=False):
        """Check the existing trusted scoped mapping and raw native identity.

        Mayday's legacy schema has no robot_id. It is not added to that response.
        Explicit contradictory IDs, wrong routes and owner/currentness fail closed.
        """
        from network.robot_address_resolver import is_expected_robot_bridge
        context=self.context(robot);cfg=self.config[robot]
        def reject(predicate):
            if diagnostics is not None:
                diagnostics['failed_predicate']=predicate
            return False
        if getattr(context,'robot_id',None)!=robot:return reject('context.robot_id')
        if getattr(context,'robot_config',None)!=cfg:return reject('context.robot_config')
        if context.robot_client.base_url.rstrip('/')!=cfg['bridge_url'].rstrip('/'):return reject('context.bridge_route')
        if not is_expected_robot_bridge(status):return reject('bridge.service_and_robot_identity')
        if status.get('controller')!='/quadruped_controller_node':return reject('bridge.controller_name')
        if status.get('status')!='READY':return reject('bridge.ready')
        if status.get('ros_ready') is not True:return reject('bridge.ros_ready')
        if 'robot_id' in status and status['robot_id']!=robot:return reject('bridge.robot_id')
        if robot=='jackie' and status.get('robot_id')!='jackie':return reject('bridge.jackie_robot_id')
        if not CooperativeRun.stationary(zero,robot,binding,diagnostics=diagnostics):
            return False
        raw=status.get('guarded_controller') or {}
        proof=zero.get('guarded_controller') or {}
        age=raw.get('effective_age_seconds')
        rtt=status.get('controller_status_round_trip_seconds',0.)
        fields=('controller_session','bridge_epoch','linear_x','linear_y','angular_z','gait_zero',
                'active','command_pending','admission_quarantined')
        if raw.get('available') is not True:return reject('native.available')
        if type(age) not in (int,float):return reject('native.age_numeric')
        if not math.isfinite(age):return reject('native.age_finite')
        if not 0<=age<SOURCE_SAMPLE_SECONDS:return reject('native.age_under_500ms')
        if type(rtt) not in (int,float):return reject('bridge.rtt_numeric')
        if not math.isfinite(rtt):return reject('bridge.rtt_finite')
        if rtt<0:return reject('bridge.rtt_nonnegative')
        from robot_bridge.status_observation import validate as validate_status_observation
        if supervised_search:
            from cooperative_leader_vision import supervised_search_freshness_scope
            from robot_bridge.status_observation import SUPERVISED_COOPERATIVE_SEARCH_SOURCE_SECONDS
            run=self.job
            child=run.children.get((run.follower,'join'))if run is not None else None
            if not supervised_search_freshness_scope(self.context(run.follower),child,run):
                return reject('policy.supervised_search_scope')
            observed,predicate=validate_status_observation(status,now=time.monotonic(),
                max_age_seconds=SUPERVISED_COOPERATIVE_SEARCH_SOURCE_SECONDS)
        else:
            observed,predicate=validate_status_observation(status,now=time.monotonic())
        if not observed:return reject('status_observation.'+predicate)
        if any(raw.get(key)!=proof.get(key) for key in fields):return reject('native.matches_stationary_proof')
        peer=next(r for r in IDS if r!=robot)
        other=(self.job.native_bindings.get(peer) if self.job is not None else None) or {}
        if any(other.get(k) and other[k]==raw.get(k) for k in ('controller_session','bridge_epoch')):
            return reject('native.distinct_peer_identity')
        return True

    def cooperative_authorization_current(self, parent):
        return bool(self.commissioning.owns(parent) and self.commissioning.current(parent))

    def coordination_stop(self, robot):
        run = self.job
        child = run.children.get((robot, 'search')) if run is not None else None
        if (run is None or child is None or not run.search_stopped[robot].is_set()
                or not self.cooperative_authorization_current(run.parent)):
            return dict(ok=False, robot_id=robot, reason='search_handoff_not_owned')
        # No new native operation: drain the already owned /motion request to
        # its ordinary operation-3 completion, then validate exact current zero.
        context = self.contexts.get(robot)
        if context is None:
            return dict(ok=False, robot_id=robot, reason='search_context_not_started')
        return context.retire_cooperative_search(child.mission_id)

    def _retain_acoustic_permit(self, run, evaluation, accepted, predicate,
                                *, robot=None, detail=None):
        # Metadata only. Sink failures never affect the permit decision.
        try:
            from marvin_progress_diagnostics import cooperative_control_event
            cooperative_control_event(self, 'cooperative_acoustic_permit',
                action='acoustic_permit', robot_scope=robot or 'both',
                affected_parent_id=run.parent.mission_id if run is not None else None,
                detail=dict(evaluation, accepted=accepted,
                    failed_predicate=predicate,
                    evaluated_monotonic_seconds=time.monotonic(),
                    checked_robot=robot, evidence=detail))
        except Exception:
            pass

    def acoustic_status(self, *, control_only=False):
        """Post-STOP audio-only evidence. No motion/STOP/admission rules change."""
        from stationary_nonmotion import continuation, local_boot_id
        from network.robot_address_resolver import is_expected_robot_bridge
        caller = sys._getframe(1)
        evaluation = dict(permit_check_id=time.monotonic_ns(),
            request_started_monotonic_seconds=time.monotonic(), request_id=None,
            caller_component=caller.f_globals.get('__name__'), caller_function=caller.f_code.co_name)
        del caller
        run = self.job
        def failed(predicate, robot=None, detail=None):
            self._retain_acoustic_permit(run, evaluation, False, predicate, robot=robot, detail=detail)
            return dict(ok=False, reason=predicate, motion_authority_created=False)
        if run is None or run.acoustic_request is None:
            return failed('acoustic_request.present')
        with run.lock:
            request = copy.deepcopy(run.acoustic_request)
            records = dict(run.nonmotion_stops)
        evaluation['request_id'] = request.get('request_id')
        def current():
            return bool(self.job is run and request.get('active') is True
                and run.acoustic_request == request and run.phase in ('MARVIN_FOUND', 'FOLLOWER_HOMING','AUDIO_ORIENTATION_TEST')
                and request.get('native_bindings') == run.native_bindings
                and request.get('leader') == run.leader and request.get('follower') == run.follower
                and run.current(run.leader) and run.current(run.follower, 'join')
                and run.ownership_confirmed()
                and time.monotonic() < request['expires_monotonic'])
        if not current():
            return failed('acoustic_request_no_longer_current')
        signal = run.signal or {}
        result = signal.get('verified_result') or {}
        leader_child = run.children.get((run.leader, 'search'))
        test=run.parent.target=='audio_turn_test'
        if (leader_child is None or signal.get('state') != ('STATIONARY_AUDIO_TEST'if test else'MARVIN_FOUND')
                or signal.get('leader_robot_id') != run.leader
                or signal.get('parent_mission_id') != run.parent.mission_id
                or signal.get('mission_id') != leader_child.mission_id
                or request.get('leader_mission_id') != leader_child.mission_id
                or (test and result.get('state')!='STATIONARY_STOP_VERIFIED')
                or (not test and (result.get('state')!='SAFE_APPROACH_COMPLETE'
                    or result.get('safe_approach_complete')is not True))
                or request.get('native_bindings') != run.native_bindings
                or not run.follower_stop
                or run.robot_states.get(run.follower) != 'FOLLOWER_WAITING'
                or run.robot_states.get(run.leader) != ('FOLLOWER_WAITING'if test else'MARVIN_FOUND')):
            return failed('nonmotion.verified_arrival_scope')
        snapshots = {}
        sources = {}
        for robot in IDS:
            context = self.contexts.get(robot)
            child = (run.children.get((robot, 'join')) if robot == run.follower else None) or run.children.get((robot, 'search'))
            record = records.get(robot)
            if context is None or child is None or record is None:
                return failed('nonmotion.stop_record_missing', robot)
            sources[robot] = (context, child, record)
        if control_only:
            # A veto-only control read while the full native GET is in flight.
            # No permit/evidence/deadline is issued or renewed by this response.
            for robot, (context, child, record) in sources.items():
                command = request.get('stationary_commands', {}).get(robot)
                interlock = context.forward_interlock.status()
                if (record is not run.nonmotion_stops.get(robot)
                        or record.robot_id != robot or record.parent_mission_id != run.parent.mission_id
                        or record.child_mission_id != child.mission_id
                        or not isinstance(command, dict)
                        or any(record.certificate.get(k) != v for k, v in command.items())
                        or set(command) != {'controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns'}
                        or not all(record.certificate.get(k) == run.native_bindings.get(robot, {}).get(k)
                            for k in ('controller_session', 'bridge_epoch'))
                        or context.robot_id != robot or context.robot_config != self.config[robot]
                        or context.robot_client.base_url.rstrip('/') != self.config[robot]['bridge_url'].rstrip('/')
                        or any(interlock.get(k) is not False
                            for k in ('active_forward','pending_forward','stop_pending'))
                        or interlock.get('last_stop_error') is not None
                        or not current()):
                    return failed('nonmotion.control_scope_changed', robot)
            request.pop('expires_monotonic')
            return dict(ok=True, control_only=True, host_boot_id=local_boot_id(), request=request,
                        motion_authority_created=False)
        # Progress belongs to this one audio transaction. Dashboard readiness
        # reads share the robot client and can consume a newer/equal publication
        # before this response arrives; their history must not veto an otherwise
        # advancing audio observation. Each stream starts at its verified STOP,
        # keeps its own strictly advancing source history and is never reset by
        # a refusal or renewed permit. All original identity/state checks follow.
        from robot_bridge.status_observation import StatusObservations
        with run.lock:
            if not current():
                return failed('acoustic_request_no_longer_current')
            scoped = getattr(run, 'acoustic_observations', None)
            if scoped is None or scoped[0] != request['request_id']:
                scoped = (request['request_id'], {robot: StatusObservations(
                    native_baseline=sources[robot][2].certificate) for robot in IDS})
                run.acoustic_observations = scoped
            observations = scoped[1]
        # Use the existing smallest robot-client request budget for both
        # parallel native reads; a short consumer poll is not a native deadline.
        native_deadline = time.monotonic() + min(source[0].robot_client.timeout for source in sources.values())
        native_deadline = min(native_deadline, request['expires_monotonic'])
        def read_stationary(robot):
            # Existing bounded GET. Capture receipt in its worker,
            # not after waiting for the peer. Both proofs still age to ONE
            # common decision below under the retained STOP's source contract.
            remaining = native_deadline - time.monotonic()
            if remaining <= 0:raise TimeoutError('nonmotion_native_request_budget_expired')
            bridge = sources[robot][0]._marvin_bridge_ready_and_stopped(
                timeout=remaining, status_observations=observations[robot])
            return bridge, time.monotonic()
        # Acquire together and keep real receipts. Schema2 uses the deployed
        # source-progression contract; schema1 keeps its original RTT bound.
        # Neither evidence nor the fixed audio operation deadline is extended.
        with ThreadPoolExecutor(max_workers=len(IDS)) as pool:
            pending = {robot: pool.submit(read_stationary, robot) for robot in IDS}
            captured = {robot: future.result() for robot, future in pending.items()}
        def routed_snapshot(robot, captured):
            context, child, record = sources[robot]
            bridge, received = captured[robot]
            if not isinstance(bridge, dict) or not isinstance(bridge.get('guarded_controller'), dict):
                raise ValueError('nonmotion.native_status_shape')
            cfg = self.config[robot]
            native = bridge['guarded_controller']
            peer = run.native_bindings.get(next(r for r in IDS if r != robot)) or {}
            if (getattr(context, 'robot_id', None) != robot or context.robot_config != cfg
                    or context.robot_client.base_url.rstrip('/') != cfg['bridge_url'].rstrip('/')
                    or cfg['domain_id'] != (42 if robot == 'mayday' else 43)
                    or not is_expected_robot_bridge(bridge)
                    or ('robot_id' in bridge and bridge['robot_id'] != robot)
                    or robot == 'jackie' and bridge.get('robot_id') != robot
                    or any(peer.get(k) and peer[k] == native.get(k) for k in ('controller_session', 'bridge_epoch'))):
                raise ValueError('nonmotion.robot_route_identity')
            return context, child, bridge, received, record
        for robot in IDS:
            try:
                snapshots[robot] = routed_snapshot(robot, captured)
            except ValueError as exc:
                return failed(str(exc), robot)
        def unavailable_jackie_status(robot, context, child, bridge, record):
            """Recognize the Bridge's empty snapshot, never certify it as zero."""
            native = bridge['guarded_controller']
            if (robot != run.follower or robot != 'jackie'
                    or len(native) != 1 or native.get('available') is not False
                    or bridge.get('status') != 'MOTION_INHIBITED'
                    or bridge.get('ros_ready') is not True
                    or bridge.get('controller') != '/quadruped_controller_node'
                    or bridge.get('motion_admission') != 'ENABLED'
                    or record.verification_schema != 2 or not record.host_boot_id
                    or record is not run.nonmotion_stops.get(robot)
                    or (record.robot_id, record.parent_mission_id, record.child_mission_id)
                        != (robot, run.parent.mission_id, child.mission_id)):
                return False
            observation = bridge.get('_find_marvin_status_observation') or {}
            admission = bridge.get('commissioning_admission') or {}
            owner = bridge.get('ownership_admission') or {}
            motion = bridge.get('motion') or {}
            interlock = context.forward_interlock.status()
            certificate = record.certificate
            command = request.get('stationary_commands', {}).get(robot) or {}
            return bool(observation.get('failed_predicate') == 'native_protocol_invalid'
                and admission.get('active') is True
                and admission.get('attempt_id') == (self.commissioning.attempt or {}).get('attempt_id')
                and owner.get('state') == 'ACTIVE' and owner.get('robot_id') == robot
                and owner.get('boot_id') == record.host_boot_id
                and all(owner.get(k) == certificate[k] == run.native_bindings[robot].get(k)
                        for k in ('controller_session', 'bridge_epoch'))
                and set(command) == {'controller_session', 'bridge_epoch', 'generation', 'sequence',
                                    'last_operation', 'last_request_issued_ns'}
                and all(certificate[k] == value for k, value in command.items())
                and motion.get('streaming') is False
                and all(type(motion.get(k)) in (int, float) and motion[k] == 0
                        for k in ('linear_x', 'linear_y', 'angular_z'))
                and all(interlock.get(k) is False
                        for k in ('active_forward', 'pending_forward', 'stop_pending'))
                and interlock.get('last_stop_error') is None)

        # A fast peer can age during the other GET. Jackie can also return the
        # exact unavailable sentinel without a native sample. Use the existing
        # single refresh slot and original shared deadline in either case.
        repair = []
        unavailable = []
        pair_received = time.monotonic()
        for robot, (context, child, bridge, received, record) in snapshots.items():
            if unavailable_jackie_status(robot, context, child, bridge, record):
                unavailable.append(robot)
                evaluation['native_unavailable_refresh'] = dict(robot=robot,
                    received_monotonic_seconds=received,
                    status_observation=copy.deepcopy(bridge['_find_marvin_status_observation']))
                continue
            try:
                proof = continuation(record, bridge, robot_id=robot,
                    parent_mission_id=run.parent.mission_id, child_mission_id=child.mission_id,
                    binding=run.native_bindings.get(robot), interlock=context.forward_interlock.status(),
                    received_monotonic=received, decision_monotonic=received, supervised_audio=True)
            except (ValueError, TypeError, KeyError) as exc:
                return failed(str(exc), robot, dict(native_status=bridge.get('guarded_controller'),
                    status_observation=bridge.get('_find_marvin_status_observation'),
                    request_rtt_seconds=bridge.get('controller_status_round_trip_seconds'),
                    received_monotonic_seconds=received, decision_monotonic_seconds=received))
            if proof['valid_until_monotonic'] <= pair_received:
                repair.append(robot)
        if repair:
            evaluation['peer_wait_refresh'] = dict(robots=repair,
                pair_received_monotonic_seconds=pair_received,
                native_deadline_monotonic_seconds=native_deadline,
                original_receipts_monotonic_seconds={robot: snapshots[robot][3] for robot in repair})
        # Refresh the coherent pair: repairing one peer can expire the other
        # after a nested recovery/camera wait (8126bdf5). Same single slot/deadline.
        repair = list(sources) if repair or unavailable else []
        if repair:
            if (not current() or any(run.nonmotion_stops.get(robot) is not record
                                    for robot, (_, _, _, _, record) in snapshots.items())):
                return failed('acoustic_request_no_longer_current')
            if time.monotonic() >= native_deadline:
                return failed('nonmotion.native_request_budget_expired')
            try:
                with ThreadPoolExecutor(max_workers=len(repair)) as pool:
                    pending = {robot: pool.submit(read_stationary, robot) for robot in repair}
                    captured.update({robot: future.result() for robot, future in pending.items()})
            except Exception as exc:
                return failed('nonmotion.native_reacquisition_failed', detail=dict(error_type=type(exc).__name__))
            for robot in repair:
                try:
                    snapshots[robot] = routed_snapshot(robot, captured)
                except ValueError as exc:
                    return failed(str(exc), robot)
                if robot in unavailable and snapshots[robot][2]['guarded_controller'] == {'available': False}:
                    return failed('nonmotion.native_status_unavailable_after_refresh', robot)
        auth_started = time.monotonic()
        auth = self.commissioning.authorization_status()  # Read-only; never renew.
        decision = time.monotonic()
        if (auth.get('fresh') is not True or auth.get('live_motion') is not True
                or auth.get('supervised') is not True
                or type(auth.get('remaining_seconds')) not in (int, float)
                or not math.isfinite(auth['remaining_seconds']) or auth['remaining_seconds'] <= 0):
            return failed('nonmotion.authorization_expired')
        deadlines = [request['expires_monotonic'], auth_started + auth['remaining_seconds']]
        evidence_deadlines = []
        for robot, (context, child, bridge, received, record) in snapshots.items():
            try:
                proof = continuation(record, bridge, robot_id=robot,
                    parent_mission_id=run.parent.mission_id, child_mission_id=child.mission_id,
                    binding=run.native_bindings.get(robot), interlock=context.forward_interlock.status(),
                    received_monotonic=received, decision_monotonic=decision, supervised_audio=True)
                expected_command=request.get('stationary_commands',{}).get(robot)
                if (not isinstance(expected_command,dict)or any(bridge['guarded_controller'].get(k)!=v for k,v in expected_command.items())
                        or set(expected_command)!={'controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns'}):
                    return failed('nonmotion.cue_stationary_command_changed',robot)
                evidence_deadlines.append(proof['valid_until_monotonic'])
                self._retain_acoustic_permit(run, evaluation, True, None, robot=robot,
                    detail=dict(nonmotion_age_bound_seconds=proof['age_bound_seconds'],
                        native_age_seconds=(bridge.get('guarded_controller') or {}).get('effective_age_seconds'),
                        request_rtt_seconds=bridge.get('controller_status_round_trip_seconds'),
                        received_monotonic_seconds=received,decision_monotonic_seconds=decision))
            except (ValueError, TypeError, KeyError) as exc:
                return failed(str(exc), robot, dict(native_status=bridge.get('guarded_controller'),
                    request_rtt_seconds=bridge.get('controller_status_round_trip_seconds'),
                    received_monotonic_seconds=received,decision_monotonic_seconds=decision))
        if (not current() or any(run.nonmotion_stops.get(robot) is not record
                                for robot, (_, _, _, _, record) in snapshots.items())):
            return failed('nonmotion.cancelled_or_stop_record_changed')
        # Fresh native evidence admits one fixed, bounded playback transaction.
        # Evidence expiry is retained independently; it is not the audio lease.
        # Every monitoring response still verifies fresh STOP continuity. The
        # operator/mission scope and the consumer's immutable playback deadline
        # govern audio, and any failed monitor response revokes it.
        evidence_expires = min(evidence_deadlines)
        scope_expires = min(deadlines)
        try:
            boot = local_boot_id()
        except (OSError, ValueError):
            return failed('nonmotion.local_boot_identity_missing')
        issued_ns = time.monotonic_ns()
        evidence_expires_ns = math.floor(evidence_expires * 1000000000)
        scope_expires_ns = math.floor(scope_expires * 1000000000)
        expires_ns = min(scope_expires_ns, issued_ns + 10000000000)
        if evidence_expires_ns <= issued_ns or expires_ns <= issued_ns:
            return failed('nonmotion.evidence_expired_before_delivery')
        request.pop('expires_monotonic')
        self._retain_acoustic_permit(run, evaluation, True, None)
        # The permit consumer needs identity/result, not megabytes of retained
        # mission diagnostics. The full original signal remains in Runtime.
        signal_view = {key: signal[key] for key in ('state','leader_robot_id','mission_id','parent_mission_id')}
        signal_view['verified_result'] = (dict(state='STATIONARY_STOP_VERIFIED')if test else dict(state='SAFE_APPROACH_COMPLETE', safe_approach_complete=True))
        return dict(ok=True, request=request, marvin_found=signal_view,
            motion_authority_created=False,
            nonmotion_permit=dict(schema=3, purpose='cooperative_acoustic_playback',
                control_monitor='v1',
                host_boot_id=boot, request_id=request['request_id'], parent_mission_id=run.parent.mission_id,
                issued_monotonic_ns=issued_ns, expires_monotonic_ns=expires_ns,
                evidence_expires_monotonic_ns=evidence_expires_ns,
                scope_expires_monotonic_ns=scope_expires_ns,
                playback_budget_ns=10000000000, maximum_playbacks=1,
                playback_robot_id=request['leader'], playback_operation_id=request['request_id'],
                playback_format='chirp-700-3000-three-v1',
                motion_authority_created=False))

    def acoustic_rendezvous(self, run):
        from cooperative_acoustics import rendezvous
        return rendezvous(self, run)

    def observe_cooperative_leader(self, run):
        from cooperative_leader_vision import observe_leader
        return observe_leader(self,run)

    @staticmethod
    def _physical_turn_evidence(evidence):
        flags=('full_turn_envelope_clear','stable_supported_stance','camera_orientation_confirmed',
               'microphone_orientation_confirmed','emergency_stop_ready')
        fields=set(flags)|{'reference','heading_method','heading_reference','heading_before_degrees'}
        if not isinstance(evidence,dict) or set(evidence)!=fields or any(evidence[k] is not True for k in flags):
            return False
        angle=evidence['heading_before_degrees']
        return bool(evidence['heading_method']=='external_reference'
            and type(angle) in (int,float) and math.isfinite(angle) and 0<=angle<360
            and all(isinstance(evidence[k],str) and 0<len(evidence[k].strip())<=240
                    for k in ('reference','heading_reference')))

    def _angular_native_and_clearance(self, run, direction, frozen=None, *, dispatching=False):
        from guarded_turn_policy import validate_guarded_turn,ROTATIONAL_SWEPT_FOOTPRINT
        from robot_bridge.status_observation import validate as validate_status_observation
        if (self.job is not run or not run.signal or not run.current(run.leader)
                or not run.current(run.follower,'join')):
            return dict(ok=False,reason='angular_parent_not_current')
        snapshots={}
        for robot in IDS:
            context=self.context(robot)
            if dispatching and robot==run.follower:
                # RobotBridgeClient has reserved this one dispatch locally,
                # before HTTP. A full stationary certificate was required before
                # reservation. Recheck actual native zero and frozen command
                # identity here without misreading our own reservation as a
                # previously pending command or falsifying interlock evidence.
                from robot_bridge.http_response import _controller_fields
                status=context._marvin_bridge_ready_and_stopped()
                raw=status.get('guarded_controller') or {}
                try:_controller_fields(raw,stopped=True)
                except (ValueError,TypeError):return dict(ok=False,reason='angular_native_stop_certificate_invalid')
                rtt=status.get('controller_status_round_trip_seconds');age=raw.get('effective_age_seconds')
                interlock=context.forward_interlock.status()
                if (type(rtt) not in (int,float) or type(age) not in (int,float)
                        or not math.isfinite(rtt) or not math.isfinite(age) or rtt<0 or age<0
                        or not validate_status_observation(status,now=time.monotonic())[0]
                        or raw.get('protocol_version')!=1 or interlock.get('configured') is not True
                        or interlock.get('bounded_active_lidar_owner')!='robot_bridge'
                        or interlock.get('pending_forward') is not True
                        or any(interlock.get(k) is not False for k in ('active_forward','stop_pending'))
                        or interlock.get('last_stop_error') is not None):
                    return dict(ok=False,reason='angular_reserved_dispatch_native_or_interlock_unverified')
                zero=dict(ok=True,robot_id=robot,guarded_controller=raw)
            else:
                zero=self.certify_zero(robot);status=context._marvin_bridge_ready_and_stopped()
            if not self.bridge_identity_current(robot,status,zero,run.native_bindings.get(robot)):
                return dict(ok=False,reason='angular_native_identity_zero_or_quarantine_unverified')
            g=status['guarded_controller'];snapshots[robot]={k:g.get(k) for k in
                ('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns')}
            if frozen is not None and snapshots[robot]!=frozen.get(robot):
                return dict(ok=False,reason='angular_native_command_or_owner_changed')
        context=self.context(run.follower);worker=getattr(context,'lidar_worker',None)
        if worker is None or worker.running is not True or not worker.session:
            return dict(ok=False,reason='angular_turn_geometry_unavailable')
        state=context.world_model.get_lidar_obstacles(expected_session=worker.session)
        clearance=validate_guarded_turn(direction,.25,.25,state,expected_session=worker.session,
            target_directed=True,safety_mode=ROTATIONAL_SWEPT_FOOTPRINT)
        if clearance.get('permitted') is not True:
            return dict(ok=False,reason='angular_turn_envelope_unverified',clearance=clearance)
        return dict(ok=True,snapshots=snapshots,clearance=clearance)

    def authorize_follower_turn(self,robot,*,parent_mission_id,control_token,motion_authorization,direction,physical_evidence):
        """Explicit one-shot use of existing both-scope Live Motion authority.

        Physical confirmations are authenticated operator attestations, not
        sensor-derived facts. The existing rotational validator independently
        checks fresh complete geometry. No motion/admission operation here.
        """
        run=self.job
        if (robot not in IDS or run is None or robot!=run.follower or run.phase!='FOLLOWER_WAITING'
                or run.parent.mission_id!=parent_mission_id or direction not in ('LEFT','RIGHT')
                or control_token!=self.authorization(robot)
                or not isinstance(motion_authorization,str)
                or not self.commissioning._attested(motion_authorization,scope='both')
                or not self.cooperative_authorization_current(run.parent)):
            return dict(ok=False,accepted=False,reason='angular_operator_parent_authority_unverified')
        signal=run.signal or {};result=signal.get('verified_result') or {}
        if (not isinstance(run.follower_stop,dict) or run.follower_stop.get('ok') is not True
                or run.follower_stop.get('native_operation')!='STOP'
                or signal.get('state')!='MARVIN_FOUND' or signal.get('leader_robot_id')!=run.leader
                or signal.get('parent_mission_id')!=parent_mission_id
                or result.get('ok') is not True or result.get('state')!='SAFE_APPROACH_COMPLETE'):
            return dict(ok=False,accepted=False,reason='angular_verified_leader_arrival_or_follower_stop_missing')
        if not self._physical_turn_evidence(physical_evidence):
            return dict(ok=False,accepted=False,reason='angular_physical_clearance_heading_or_orientation_unverified')
        proof=self._angular_native_and_clearance(run,direction)
        if not proof.get('ok'):return dict(proof,accepted=False)
        with self.runtime._state_lock,run.lock:
            if (self.job is not run or run.phase!='FOLLOWER_WAITING' or run.angular_approval is not None
                    or not run.current(robot,'join')
                    or control_token!=self.authorization(robot)
                    or not self.commissioning._attested(motion_authorization,scope='both')):
                return dict(ok=False,accepted=False,reason='angular_request_already_used_or_cancelled')
            now=time.monotonic()
            run.angular_approval=dict(robot=robot,parent_mission_id=parent_mission_id,direction=direction,
                physical_evidence=copy.deepcopy(physical_evidence),snapshots=proof['snapshots'],
                operator_session=self.commissioning.attestation['session'],issued=now,
                expires=now+self.ANGULAR_APPROVAL_SECONDS,state='APPROVED',native_call_started=False)
            run.angular_event.set()
        self.publish(run)
        return dict(ok=True,accepted=True,robot_id=robot,parent_mission_id=parent_mission_id,
                    scope='one_angular_only_request',translation_authorized=False,motion_dispatched_by_handler=False)

    def angular_turn_readiness(self,run,*,dispatching=False):
        approval=run.angular_approval
        if (approval is None or approval['state']!=('DISPATCHING' if dispatching else 'APPROVED')
                or approval['robot']!=run.follower or approval['parent_mission_id']!=run.parent.mission_id
                or not 0<=time.monotonic()-approval['issued']<self.ANGULAR_APPROVAL_SECONDS
                or approval['operator_session']!=(self.commissioning.attestation or {}).get('session')
                or dispatching and approval.get('thread')!=threading.get_ident()
                or not self._physical_turn_evidence(approval['physical_evidence'])):
            return dict(ok=False,reason='angular_approval_missing_used_expired_or_heading_invalid')
        return self._angular_native_and_clearance(run,approval['direction'],approval['snapshots'],dispatching=dispatching)

    def wait_for_angular_authorization(self,run):
        until=time.monotonic()+self.ANGULAR_WAIT_SECONDS
        while time.monotonic()<until and run.current(run.leader) and run.current(run.follower,'join'):
            if run.angular_event.wait(min(.1,max(0,until-time.monotonic()))):
                return self.angular_turn_readiness(run).get('ok') is True
        return False

    def prepare_cooperative_turn(self,run):
        ready=self.angular_turn_readiness(run)
        if not ready.get('ok'):return ready
        prepared=self.prepare_cooperative_join(run) # existing authenticated live lease renewal only
        if not prepared.get('ok'):return prepared
        return self.angular_turn_readiness(run)

    def claim_angular_turn(self,run):
        ready=self.angular_turn_readiness(run)
        if not ready.get('ok'):return ready
        with self.runtime._state_lock,run.lock:
            if not run.current(run.follower,'join') or run.angular_approval['state']!='APPROVED':
                return dict(ok=False,reason='angular_request_cancelled_or_used')
            run.angular_approval.update(state='DISPATCHING',thread=threading.get_ident())
        return dict(ok=True,direction=run.angular_approval['direction'])

    def initial_child_stop_permit(self,robot,child_mission_id,request_id):
        """Read-only: attest only the exact existing in-flight STOP reservation."""
        if robot not in IDS:return dict(ok=False,reason='initial_stop_robot_unknown')
        context=self.contexts.get(robot)
        completion=getattr(context,'_cooperative_completion',None)
        scope=getattr(completion,'initial_scope',None)
        if (completion is None or not completion.stop_inflight or completion.transported
                or not completion.initial_attempted or not scope
                or scope.get('robot_id')!=robot or scope.get('child_mission_id')!=child_mission_id
                or scope.get('request_id')!=request_id
                or time.monotonic()>=getattr(completion,'initial_deadline',0)
                or not completion._initial_current()):
            return dict(ok=False,reason='initial_stop_child_or_authority_not_current')
        return dict(ok=True,service='mini_pupper_cognitive_runtime',scope=copy.deepcopy(scope),authority_created=False)

    def cooperative_join_readiness(self, run):
        return dict(ok=False, reason='legacy_angular_entry_not_used_by_supervised_visual_homing')

    def prepare_cooperative_join(self, run):
        if (self.job is not run or run.phase not in ('MARVIN_FOUND','FOLLOWER_WAITING') or not run.signal
                or not self.cooperative_authorization_current(run.parent)):
            return dict(ok=False, reason='cooperative_parent_authority_not_current')
        owner = self.commissioning
        remote = owner.remote
        if (remote is None or not remote.ready.is_set() or remote.closing.is_set()
                or remote.closed.is_set()):
            return dict(ok=False, reason='cooperative_resident_lease_not_current')
        observations = []
        # Preserve the prior maximum renew+native-read window, but allocate it
        # ONCE, before either stage. Recovery cannot restart this absolute budget.
        deadline=min(time.monotonic()+2*remote.client.timeout,
            getattr(run.parent,'_marvin_apriltag_admitted_monotonic_seconds',time.monotonic())+660.)
        try:
            run.observation_boundary(run.follower,deadline=deadline)
            from resident_admission import OwnershipTransportTimeout
            def ensure_owner():
                try:remote.ensure_current(deadline=deadline)
                except OwnershipTransportTimeout:
                    ticket=run.request_ownership_verification(remote,deadline)
                    if ticket is None:raise
                    run.recover(run.follower,'ownership_renewal_transport',deadline=deadline)
                    remote.ensure_current(deadline=deadline)
            ensure_owner()
            context = self.context(run.follower)
            # Same finite read-only preparation policy as initial child STOP:
            # a duplicate publication is not authority, but need not terminate
            # the parent before an advancing publication can be acquired.
            for sample in range(3):
                remaining = deadline - time.monotonic()
                if (remaining <= 0 or not self.cooperative_authorization_current(run.parent)
                        or remote.closing.is_set() or remote.closed.is_set()):
                    break
                status = context._marvin_bridge_ready_and_stopped(timeout=min(context.robot_client.timeout,remaining))
                native = status.get('guarded_controller') or {}
                check = {}; identity_check = {}
                stationary = context._marvin_interruption_stationary(status, native, diagnostics=check)
                zero = dict(ok=stationary, robot_id=run.follower, guarded_controller=native)
                identity = self.bridge_identity_current(run.follower, status, zero,
                    run.native_bindings.get(run.follower), diagnostics=identity_check)
                predicate = check.get('failed_predicate') or identity_check.get('failed_predicate')
                observations.append(dict(sample=sample+1, failed_predicate=predicate,
                    native={k:native.get(k) for k in ('controller_session','bridge_epoch','evaluated_ns',
                        'generation','sequence','last_operation','last_request_accepted','effective_age_seconds')},
                    observation=copy.deepcopy(status.get('_find_marvin_status_observation'))))
                bound = (bool(run.native_bindings.get(run.follower))
                    and all(native.get(key) == value for key,value in run.native_bindings[run.follower].items()))
                admitted = (status.get('motion_admission') != 'DISABLED' if run.follower == 'mayday' else
                    status.get('motion_admission') == 'ENABLED'
                    and (status.get('commissioning_admission') or {}).get('attempt_id') == owner.attempt['attempt_id']
                    and (status.get('commissioning_admission') or {}).get('active') is True)
                if not bound or not admitted:
                    break
                if stationary and identity:
                    if not remote.renewal_current():
                        ensure_owner()
                        continue  # Obtain a new native proof after any recovery.
                    if (time.monotonic() <= deadline and self.cooperative_authorization_current(run.parent)
                            and not remote.closing.is_set() and not remote.closed.is_set()):
                        return dict(ok=True, robot_id=run.follower, parent_mission_id=run.parent.mission_id,
                            native_binding=copy.deepcopy(native), observations=observations)
                    break
                interlock = context.forward_interlock.status()
                motion = status.get('motion') or {}
                if (predicate not in ('status_observation.native_not_advancing','status_observation.source_sample_expired')
                        or native.get('available') is not True or type(native.get('protocol_version')) is not int
                        or native['protocol_version'] != 1 or native.get('last_request_accepted') is not True
                        or native.get('last_operation') not in (3,4)
                        or any(type(native.get(k)) is not int or native[k] < 0 for k in
                            ('generation','sequence','last_request_generation','last_request_sequence',
                             'last_request_issued_ns','deadline_ns','evaluated_ns'))
                        or any(native.get(k) is not False for k in ('active','command_pending','admission_quarantined'))
                        or native.get('gait_zero') is not True or motion.get('streaming') is not False
                        or any(type(state.get(k)) not in (int,float) or state[k] != 0
                            for state in (native,motion) for k in ('linear_x','linear_y','angular_z'))
                        or any(interlock.get(k) is not False for k in ('active_forward','pending_forward','stop_pending'))
                        or interlock.get('last_stop_error') is not None):
                    break
            return dict(ok=False, reason='fresh_follower_admission_unverified', observations=observations)
        except Exception as exc:
            return dict(ok=False, reason='follower_admission_renew_failed', error_type=type(exc).__name__,
                error_reason=str(exc)[:160],ownership_renewal=remote.renewal_evidence(),
                observations=observations)

    def prepare_mayday(self):
        with self.runtime._state_lock:
            if (not self.runtime.running or self.runtime.mission_manager.get_active_mission() is not None
                    or self.runtime.mission_manager.get_queue()
                    or self.runtime._behavior_execution_generation is not None):
                return dict(ok=False, reason='runtime_not_idle')
        # Never hold Runtime state lock during native I/O; SYNC itself refuses
        # a busy controller and is incapable of publishing START/HEARTBEAT.
        return self.runtime.robot_client._request('POST', '/ownership/prepare', {})

    def prepare_audio_turn_test(self, *, control_token, operator_approval):
        # A hidden override of the ordinary Both button could disappear after
        # refusal. Retire that temporary entry instead of changing mission type.
        return dict(ok=False,prepared=False,motion_dispatched=False,mission_submitted=False,
            reason='legacy_hidden_turn_test_retired_Both_means_cooperative_Find_Marvin')

    def submit(self, target, *, execute=False, control_token=None, commissioning_authorization=None,motion_authorization=None):
        selected(target)
        if type(execute) is not bool:
            raise ValueError('execute_must_be_boolean')
        if not execute:
            return dict(ok=True, accepted=False, dry_run=True, mission_submitted=False)
        if target=='jackie' and getattr(self.commissioning,'ordinary',False):
            if commissioning_authorization is not None:
                return dict(ok=False,accepted=False,reasons=['Use the normal Live Motion Jackie command'])
            return self.commissioning.submit(motion_authorization,control_token)
        if target == 'both':
            with self.commissioning.lock:
                if (not getattr(self.commissioning,'ordinary',False)
                        or not isinstance(motion_authorization,str)
                        or not self.commissioning._attested(motion_authorization,scope='both')):
                    return dict(ok=False,accepted=False,reasons=['Fresh cooperative Live Motion authorization required'])
            if commissioning_authorization is not None:
                return dict(ok=False,accepted=False,reasons=['Use normal cooperative Live Motion authorization'])
            with self.runtime._state_lock:
                if control_token != self.authorization('both'):
                    return dict(ok=False,accepted=False,reasons=['stale_or_missing_control_token'])
            prepared = self.prepare_mayday()
            if prepared.get('ok') is not True:
                return dict(ok=False,accepted=False,reasons=[prepared.get('reason','mayday_ownership_prepare_failed')])
            ready = self.readiness('both')
            if not ready['available']:
                return dict(ok=False,accepted=False,reasons=ready['reasons'])
            return self.commissioning.submit(motion_authorization,control_token,scope='both')
        if motion_authorization is not None:
            return dict(ok=False,accepted=False,reasons=['Robot-scoped motion authorization is Jackie-only'])
        if commissioning_authorization is not None:
            if target != 'jackie':
                return dict(ok=False, accepted=False, reasons=['Commissioning is Jackie-only'])
            return self.commissioning.submit(commissioning_authorization, control_token)
        with self.runtime._state_lock:
            if not isinstance(control_token, str) or control_token != self.authorization(target):
                return dict(ok=False, accepted=False, reasons=['stale_or_missing_control_token'])
            generation = self.runtime._control_generation
            tokens = {r: self.submission_generation[r] for r in selected(target)}
        if target == 'mayday':
            prepared = self.prepare_mayday()
            if prepared.get('ok') is not True:
                return dict(ok=False, accepted=False, reasons=[prepared.get('reason', 'ownership_prepare_failed')])
        # No state lock over network I/O. Generation prevents STOP during reads
        # from authorizing delayed mission insertion.
        ready = self.readiness(target)
        if not ready['available']:
            return dict(ok=False, accepted=False, mission_submitted=False, reasons=ready['reasons'])
        with self.runtime._state_lock:
            if (generation != self.runtime._control_generation
                    or any(self.submission_generation[r] != token for r, token in tokens.items())
                    or any(self.stop_pending[r] for r in selected(target))
                    or self.runtime.mission_manager.get_active_mission() is not None
                    or self.runtime.mission_manager.get_queue()
                    or self.runtime._behavior_execution_generation is not None):
                return dict(ok=False, accepted=False, reasons=['runtime_busy_or_cancelled'])
            for robot in selected(target):
                self.submission_generation[robot] += 1
            if target == 'mayday':
                mission = self.runtime.submit_intent(dict(intent='FIND_OBJECT', target='marvin',
                    marvin_target_mode='apriltag', marvin_open_space_confirmed=True))
            else:
                mission = create_mission('FIND_MARVIN_FLEET', target='marvin',
                    marvin_target_mode='apriltag', marvin_open_space_confirmed=True)
                mission.robot_id = target
                mission._marvin_apriltag_admitted_monotonic_seconds = time.monotonic()
                mission = self.runtime.mission_manager.submit_mission(mission)
                self.runtime.world_model.update_robot_state(runtime_state='MISSION_ACCEPTED',
                    mission=mission.to_dict(), mission_queue=[])
            return dict(ok=True, accepted=True, mission_submitted=True, mission=mission.to_dict())

    def certify_zero(self, robot, *, diagnostics=None, timeout=None):
        context = self.context(robot)
        bridge = (context._marvin_bridge_ready_and_stopped() if timeout is None
            else context._marvin_bridge_ready_and_stopped(timeout=timeout))
        owner = bridge.get('guarded_controller') or {}
        bound = robot == 'mayday' or (bridge.get('robot_id') == robot and self.config[robot]['domain_id'] == 43)
        if diagnostics is None:
            ok = bound and context._marvin_interruption_stationary(bridge, owner)
        else:
            native_check = {}
            ok = bound and context._marvin_interruption_stationary(bridge, owner,
                diagnostics=native_check)
            try:
                from marvin_progress_diagnostics import acoustic_stationary_evidence
                diagnostics.update(acoustic_stationary_evidence(bridge, native_check,
                    bound=bound, accepted=bool(ok)))
            except Exception:
                pass
        return dict(ok=bool(ok), robot_id=robot, guarded_controller=owner)

    def stop_robot(self, robot):
        from marvin_progress_diagnostics import cooperative_control_event
        cooperative_control_event(self, 'cooperative_cleanup_stop', action='native_STOP',
            robot_scope=robot, initiating=False)
        # Never construct a context or hold its execution lock to dispatch STOP.
        client = (self.runtime.robot_client if robot == 'mayday' else
            RobotBridgeClient(base_url=self.config[robot]['bridge_url'], timeout=3.0))
        try:
            response = client.stop()
            proof = response.get('stop_result') or {}
            zero = self.certify_zero(robot)
            ok = (response.get('ok') is True and proof.get('ok') is True
                and proof.get('controller_gait_zero') is True and zero['ok'])
            return dict(ok=bool(ok), robot_id=robot, native_acknowledged=bool(
                response.get('ok') is True and proof.get('ok') is True
                and proof.get('controller_gait_zero') is True), controller_zero=zero['ok'],
                runtime_cancelled=True, robot_bridge=response, zero=zero)
        except Exception as exc:
            return dict(ok=False, robot_id=robot, runtime_cancelled=True,
                native_acknowledged=False, controller_zero=False, error_type=type(exc).__name__)

    def invalidate(self):
        from marvin_progress_diagnostics import cooperative_control_event
        cooperative_control_event(self, 'cooperative_cancel_requested', action='invalidate',
            reason_code='fleet_invalidated', robot_scope='both', initiating=True)
        self.commissioning.invalidate()
        self._prepared_audio_turn_test=None
        if self.job is not None:
            self.job.invalidate()

    def dispatch_stop(self, target):
        # Fire both native STOPs independently, with no join on the caller path.
        for robot in selected(target):
            thread = threading.Thread(target=self.stop_robot, args=(robot,), daemon=True)
            thread.start()
            self.stop_workers = [t for t in self.stop_workers if t.is_alive()] + [thread]

    def stop(self, target):
        robots = selected(target)
        runtime = self.runtime
        from marvin_progress_diagnostics import cooperative_control_event
        cooperative_control_event(self, 'cooperative_cancel_requested', action='STOP',
            reason_code='explicit_stop', robot_scope=target, initiating=True)
        with runtime._state_lock:
            active = runtime.mission_manager.get_active_mission()
            scope = getattr(active, 'robot_id', None) or 'mayday'
            if scope=='both':robots=IDS
            if 'jackie' in robots:
                self.commissioning.invalidate()
            for robot in robots:
                self.submission_generation[robot] += 1
            cancels = target == 'both' or scope == target or scope == 'both'
            if cancels:
                runtime._control_generation += 1
                runtime._invalidate_marvin_live_proof('robot_stop')
                runtime._reset_marvin_alignment_consensus()
                runtime._last_runtime_state = 'STOPPED'
                self.invalidate()
                runtime.mission_manager.cancel_all_missions('Find Marvin STOP')
                # Publish the cancelled state in memory immediately. Durable
                # recording follows independent native STOP dispatch, never before.
                runtime.world_model.robot_state.update(runtime_state='STOPPED', mission=None, mission_queue=[])
                runtime.last_result = dict(ok=True, completed=True, state='STOPPED', behavior='STOP')
                stop_generation = runtime._control_generation
                # Cancel the shared progression, but native STOP targets only
                # the explicitly requested robot(s); no implicit peer STOP.
            for robot in robots:
                self.stop_pending[robot] += 1
        with ThreadPoolExecutor(max_workers=len(robots)) as pool:
            work = {r: pool.submit(self.stop_robot, r) for r in robots}
            result = {r: f.result() for r, f in work.items()}
        with runtime._state_lock:
            runtime._stationary_recovery_pending=getattr(runtime,'_stationary_recovery_pending',set())|set(robots)
            for robot in robots:
                self.stop_pending[robot] -= 1
            if cancels and runtime._control_generation == stop_generation:
                runtime.last_result['ok'] = all(r['ok'] for r in result.values())
                runtime.world_model.update_robot_state(runtime_state=(
                    'IDLE' if runtime._behavior_execution_generation is None else 'STOPPED'),
                    mission=None, mission_queue=[], last_behavior_result=runtime.last_result)
        response = dict(ok=all(r['ok'] for r in result.values()), accepted=True, robots=result)
        cooperative_control_event(self, 'cooperative_cancel_result', action='STOP',
            robot_scope=target, detail=dict(accepted=True, ok=response['ok']))
        return response

    def execute_normal(self, mission, generation):
        """One robot-bound FIND_OBJECT through the shared normal controller.

        Keep the existing finite native ownership lease and STOP cleanup; no
        cooperative run, election, child mission, or executor for a solo task.
        """
        owner = self.commissioning
        if (mission.mission_type != 'FIND_OBJECT' or mission.robot_id != 'jackie'
                or not owner.ordinary or not owner.owns(mission) or not owner.current(mission)):
            return dict(ok=False, completed=True, state='OWNERSHIP_REJECTED',
                        reason='robot_normal_mission_ownership_unverified')
        def current():
            return (generation == self.runtime._control_generation and owner.current(mission))
        outcome = dict(ok=False, completed=True, state='FIND_MARVIN_FAILED',
                       reason='native_execution_preparation_incomplete')
        try:
            owner.begin(mission)
            reasons = self._execution_readiness(mission)
            if reasons:
                outcome = dict(ok=False, completed=True, state='ADMISSION_BLOCKED', reasons=reasons)
                return outcome
            outcome = self.context('jackie').execute_child(mission, current)
            return outcome
        except RuntimeError as exc:
            outcome = dict(ok=False, completed=True, state='FIND_MARVIN_FAILED',
                reason=str(exc), exception_type=type(exc).__name__)
            return outcome
        except Exception as exc:
            outcome = dict(ok=False, completed=True, state='FIND_MARVIN_FAILED', reason=str(exc))
            raise
        finally:
            stops = {'jackie': self.stop_robot('jackie')}
            if stops['jackie'].get('ok') is not True:
                if outcome.get('ok') is not True and outcome.get('reason'):
                    outcome['execution_failure_reason'] = outcome['reason']
                outcome.update(ok=False, state='FIND_MARVIN_FAILED', reason='native_stop_unverified')
            self.last = dict(mission_id=mission.mission_id, robot_id='jackie',
                state=outcome.get('state', 'FAILED'), results={'jackie': copy.deepcopy(outcome)},
                stops=stops, follower_homing_enabled=False)
            try:
                owner.finish(mission, outcome, stops)
            except RuntimeError as exc:
                # Failed native cleanup is a failed mission, not a permanent
                # Runtime execution exception that prevents zero-only recovery.
                outcome.setdefault('execution_failure_reason',outcome.get('reason'))
                outcome.update(ok=False,completed=True,state='FIND_MARVIN_FAILED',
                    reason='admission_cleanup_unverified',cleanup_error=str(exc)[:512])
                self.last.update(state=outcome['state'],results={'jackie':copy.deepcopy(outcome)})

    def execute(self, parent, generation):
        if parent.robot_id == 'both' and (self.cooperative_blockers()
                or not self.commissioning.mission_current(parent)):
            return dict(ok=False, completed=True, state='BLOCKED',
                reasons=self.cooperative_blockers() or ['Cooperative parent authority is not current'],
                mission_id=parent.mission_id)
        run = CooperativeRun(self, parent, generation)
        run.coordination_mode = 'leader_follower' if parent.robot_id=='both' else 'solo'
        self.job = run
        robots = selected(parent.robot_id)
        trial = self.commissioning.owns(parent)
        outcome = dict(ok=False, completed=True, state='COMMISSIONING_INTERRUPTED')
        startup_stage = 'jackie_preparation' if trial else 'execution_readiness'
        def one(robot):
            child = create_mission('FIND_OBJECT', target='marvin', marvin_target_mode='apriltag',
                marvin_open_space_confirmed=True)
            child.robot_id, child.parent_mission_id = robot, parent.mission_id
            child._marvin_apriltag_admitted_monotonic_seconds = getattr(parent,
                "_marvin_apriltag_admitted_monotonic_seconds", time.monotonic())
            run.register(robot, child)
            try:
                gate = (lambda mission, observation, current: run.acquire(robot, mission, observation, current)) if parent.robot_id == 'both' else None
                result = self.context(robot).execute_child(child, lambda: run.current(robot), gate)
                with run.lock:
                    run.results[robot] = result
                # Expected SEARCH retirement is not a failure. Every other
                # incomplete participant result blocks cooperative progression,
                # even when its final STOP happened to succeed.
                if parent.robot_id == 'both' and run.phase not in run.TERMINAL:
                    retired = (run.search_stopped[robot].is_set() and result.get('state') == 'STOPPED')
                    if result.get('state') != 'SAFE_APPROACH_COMPLETE' and not retired:
                        run.invalidate('participant_failed:' + robot + ':' + str(result.get('state')), 'BLOCKED')
                        self.dispatch_stop('both')
                return result
            except Exception as exc:
                from marvin_progress_diagnostics import cooperative_control_origin, cooperative_control_event, cooperative_exception_detail
                with cooperative_control_origin('FindMarvinFleet.execute.child', reason_code='participant_exception'):
                    cooperative_control_event(self, 'cooperative_cancel_requested', action='invalidate',
                        reason_code='participant_exception', robot_scope=robot, initiating=True,
                        detail=cooperative_exception_detail(exc))
                    run.invalidate()
                self.dispatch_stop(parent.robot_id)
                raise
            finally:
                run.done[robot].set()
        try:
            # Admission remains closed until this explicitly owned trial executes.
            if trial:
                self.commissioning.begin(parent)
            # Readiness is checked again at execution; never inherit stale admission.
            startup_stage = 'execution_readiness'
            ready = self._execution_readiness(parent)
            if ready:
                run.phase = 'ADMISSION_BLOCKED'
                if parent.robot_id == 'both':
                    run.reason = '; '.join(ready)
                    outcome = dict(ok=False, completed=True, state='ADMISSION_BLOCKED',
                        reasons=ready, reason=run.reason)
                    return outcome
                return dict(ok=False, completed=True, state='ADMISSION_BLOCKED', reasons=ready)
            startup_stage = None
            if parent.robot_id=='both':
                from cooperative_acoustics import prepare_rendezvous
                prepare_rendezvous(self,run)
            if parent.target=='audio_turn_test':
                outcome=self._execute_audio_turn_test(run)
                return outcome
            with ThreadPoolExecutor(max_workers=len(robots)) as pool:
                futures = {r: pool.submit(one, r) for r in robots}
                results = {r: f.result() for r, f in futures.items()}
            if parent.robot_id != 'both':
                run.phase = results[robots[0]].get('state', 'FAILED')
                outcome = dict(results[robots[0]], parent_mission_id=parent.mission_id)
                return outcome
            if run.phase not in run.TERMINAL:
                leader_result = results.get(run.leader) or {}
                if not run.found(leader_result):
                    if run.phase not in run.TERMINAL:
                        run.invalidate('leader_arrival_or_native_stop_unverified', 'BLOCKED')
                else:
                    # The join child establishes its genuine scoped STOP
                    # before requesting the beacon. No post-beacon STOP/SYNC
                    # may invalidate the cue's stationary command binding.
                    run.join()
            outcome = dict(ok=run.phase in ('BOTH_ARRIVED','AUDIO_VISUAL_COMPLETE','PARTIAL_COMPLETE'), completed=True, state=run.phase,
                mission_id=parent.mission_id, coordination_mode=run.coordination_mode, leader=run.leader, follower=run.follower,
                results=copy.deepcopy(run.results), marvin_found=copy.deepcopy(run.signal),
                arrived_at_marvin=run.phase == 'BOTH_ARRIVED', reason=run.reason,
                partial_completion=run.phase=='PARTIAL_COMPLETE',
                completion_kind='operator_confirmed'if run.phase=='BOTH_ARRIVED'and (run.results.get(run.follower)or{}).get('arrival_source')=='OPERATOR_CONFIRMED'else 'motion_limit_partial'if run.phase=='PARTIAL_COMPLETE'else('audio_to_visual'if run.phase=='AUDIO_VISUAL_COMPLETE'else'visual_proximity')
                    if run.phase in ('BOTH_ARRIVED','AUDIO_VISUAL_COMPLETE')else None,
                follower_homing_enabled=False, acoustic=copy.deepcopy(run.acoustic_result),
                leader_visual=copy.deepcopy(run.visual_result), angular_turn=copy.deepcopy(run.angular_result),
                arrival_evidence=copy.deepcopy(getattr(run,'arrival_evidence',None)))
            return outcome
        except RuntimeError as exc:
            # Admission/native/preemption failures terminate this parent. They
            # do not turn a verified later STOP into a permanent Runtime fault.
            run.invalidate(str(exc),'BLOCKED')
            outcome=dict(ok=False,completed=True,state='BLOCKED',reason=str(exc),
                exception_type=type(exc).__name__,mission_id=parent.mission_id,
                results=copy.deepcopy(run.results),coordination_mode=run.coordination_mode)
            return outcome
        except Exception as exc:
            if parent.robot_id == 'both' and startup_stage is not None:
                from marvin_progress_diagnostics import cooperative_control_event
                # Retain the site before cleanup, which can itself fail.
                # Exception text may contain transport credentials.
                source = exc.__traceback__
                while source.tb_next is not None:
                    source = source.tb_next
                frame = source.tb_frame
                detail = dict(stage=startup_stage, exception_type=type(exc).__name__,
                    module=frame.f_globals.get('__name__'), function=frame.f_code.co_name,
                    line=source.tb_lineno)
                reason = startup_stage + ':' + detail['exception_type']
                outcome.update(reason=reason, execution_failure_reason=reason,
                    startup_exception=detail)
                if run.reason is None:
                    run.reason = reason
                    run.phase = 'BLOCKED'
                cooperative_control_event(self, 'cooperative_startup_exception', action='refuse',
                    robot_scope='jackie' if startup_stage == 'jackie_preparation' else 'both',
                    affected_parent_id=parent.mission_id, detail=detail)
            raise
        finally:
            terminal_phase, terminal_reason = run.phase, run.reason
            from marvin_progress_diagnostics import cooperative_control_origin
            with cooperative_control_origin('FindMarvinFleet.execute.finally',
                    reason_code='cooperative_final_cleanup', initiating=False):
                run.invalidate()
            run.reason = terminal_reason  # Cleanup must not replace the first failure.
            # Routine handover never dispatches the emergency endpoint.
            # Successful workers already retained native final STOP; reread it.
            if parent.robot_id == 'both' and terminal_phase in {'MARVIN_FOUND', 'JOIN_BLOCKED', 'BOTH_ARRIVED', 'AUDIO_VISUAL_COMPLETE', 'PARTIAL_COMPLETE', 'AUDIO_TURN_TEST_COMPLETE', 'CANCELLED'}:
                stop_results = {r: self.certify_zero(r) for r in robots}
            else:
                # Existing safety-failure/emergency cleanup, never handover.
                with ThreadPoolExecutor(max_workers=len(robots)) as pool:
                    stops = {r: pool.submit(self.stop_robot, r) for r in robots}
                    stop_results = {r: f.result() for r, f in stops.items()}
            if parent.robot_id=='both' and not all(x.get('ok')is True for x in stop_results.values()):
                outcome.setdefault('execution_failure_reason',outcome.get('reason')or terminal_reason)
                outcome.update(ok=False,state='BLOCKED',cleanup_error='joint_final_stop_unverified',
                    reason=outcome.get('reason')or terminal_reason or'joint_final_stop_unverified',arrived_at_marvin=False)
                run.reason=outcome['reason']
            self.last = dict(parent_mission_id=parent.mission_id, coordination_mode=run.coordination_mode, leader=run.leader, follower=run.follower,
                acquisition=run.acquisition, results=copy.deepcopy(run.results), stops=stop_results,
                state=('BLOCKED' if parent.robot_id == 'both' else 'STOPPED') if not all(x['ok'] for x in stop_results.values()) else terminal_phase,
                follower_homing_enabled=False, robots=copy.deepcopy(run.robot_states),
                marvin_found=copy.deepcopy(run.signal), reason=run.reason,
                follower_stop=copy.deepcopy(run.follower_stop), acoustic=copy.deepcopy(run.acoustic_result),
                leader_visual=copy.deepcopy(run.visual_result), angular_turn=copy.deepcopy(run.angular_result),
                arrival_evidence=copy.deepcopy(getattr(run,'arrival_evidence',None)))
            if parent.robot_id != 'both':
                for key in ('robots', 'marvin_found', 'reason', 'follower_stop', 'acoustic', 'leader_visual', 'angular_turn'):
                    self.last.pop(key, None)
            run.phase = self.last['state']
            self.publish(run)
            self.job = None
            # Persist pinned first failures through the existing attempt ledger,
            # even when the child never returned a result. This runs after STOP.
            try:
                diagnostics=self.control_diagnostics.snapshot()
                failures={k:diagnostics[k] for k in
                    ('first_cooperative_cancellation','first_cooperative_stop_failure')
                    if diagnostics.get(k) is not None}
                if failures:outcome['failure_evidence']=failures
            except Exception:
                pass  # Diagnostic retention cannot alter cleanup or its result.
            if trial:
                try:
                    self.commissioning.finish(parent, outcome, stop_results)
                except RuntimeError as exc:
                    outcome.setdefault('execution_failure_reason',outcome.get('reason'))
                    outcome.update(ok=False,completed=True,state='BLOCKED',
                        reason='admission_cleanup_unverified',cleanup_error=str(exc)[:512])
                    self.last.update(state='BLOCKED',reason=outcome['reason'])
                    run.phase='BLOCKED'
                    self.publish(run)

    def _execute_audio_turn_test(self, run):
        """Stationary transmitter + one angular-only follower child.

        Reuses this parent's ordinary admission and native STOP receipts. This
        test does not assert visual arrival at Marvin or permit translation.
        """
        if run.parent.robot_id!='both'or run.parent.target!='audio_turn_test':
            return dict(ok=False,state='BLOCKED',reason='audio_turn_test_scope_invalid')
        run.leader,run.follower='mayday','jackie'
        run.phase='AUDIO_ORIENTATION_TEST';run.robot_states={r:'FOLLOWER_WAITING'for r in IDS}
        leader=create_mission('FIND_OBJECT',target='mayday')
        leader.robot_id='mayday';leader.parent_mission_id=run.parent.mission_id;leader.cooperative_target_kind='audio_wait'
        run.register('mayday',leader)
        stopped=self.context('mayday').execute_child(leader,lambda:run.current('mayday'))
        run.results['mayday']=stopped
        if stopped.get('ok')is not True:
            run.invalidate('test_transmitter_STOP_unverified','BLOCKED')
            return dict(ok=False,state='BLOCKED',reason=run.reason)
        run.signal=dict(state='STATIONARY_AUDIO_TEST',leader_robot_id='mayday',mission_id=leader.mission_id,
            parent_mission_id=run.parent.mission_id,verified_result=stopped)
        child=create_mission('FIND_OBJECT',target='mayday')
        child.robot_id='jackie';child.parent_mission_id=run.parent.mission_id
        child.cooperative_target_kind='leader_homing';child.cooperative_leader_id='mayday';child.cooperative_orientation_only=True
        run.register('jackie',child,'join');self.publish(run)
        result=self.context('jackie').execute_child(child,lambda:run.current('jackie','join'))
        run.results['jackie']=result;run.visual_result=result.get('leader_visual');run.angular_result=result
        if result.get('ok')is True and result.get('state')=='AUDIO_TURN_TEST_STOPPED':
            run.phase='AUDIO_TURN_TEST_COMPLETE';run.robot_states['jackie']='FOLLOWER_WAITING'
        else:run.invalidate(result.get('reason','audio_turn_test_failed'),'BLOCKED')
        return dict(ok=run.phase=='AUDIO_TURN_TEST_COMPLETE',completed=True,state=run.phase,
            mission_id=run.parent.mission_id,orientation_test=True,leader='mayday',follower='jackie',
            results=copy.deepcopy(run.results),acoustic=copy.deepcopy(run.acoustic_result),
            leader_visual=copy.deepcopy(run.visual_result),reason=run.reason,translation_authorized=False)

    def _execution_readiness(self, parent):
        reasons = self.cooperative_blockers() if parent.robot_id == 'both' else []
        for robot in selected(parent.robot_id):
            context=self.context(robot);zero=self.certify_zero(robot)
            if not zero['ok']:
                reasons.append(robot+': native stationary ownership unverified')
            if parent.robot_id=='both':
                status=context._marvin_bridge_ready_and_stopped()
                expected=(self.job.native_bindings.get(robot) if self.job is not None else None)
                if not self.bridge_identity_current(robot,status,zero,expected):
                    reasons.append(robot+': scoped Bridge identity/currentness unavailable')
                elif self.job is not None:
                    self.job.native_bindings[robot]={key:zero['guarded_controller'][key]
                        for key in ('controller_session','bridge_epoch')}
                if robot=='mayday' and status.get('motion_admission')=='DISABLED':
                    reasons.append('Mayday identity/admission unavailable')
            if robot=='jackie':
                status=context.robot_client.status()
                trial=self.commissioning.owns(parent) and self.commissioning.current(parent)
                if status.get('motion_admission')!='ENABLED' or not (self.config[robot]['solo_commissioned'] or trial):
                    reasons.append('Jackie motion admission/commissioning disabled')
        return reasons

    def publish(self, run):
        with run.lock:
            state = dict(parent_mission_id=run.parent.mission_id, generation=run.generation,
                state=run.phase, coordination_mode=getattr(run,'coordination_mode','leader_follower'), leader=run.leader, follower=run.follower,
                acquisition=copy.deepcopy(run.acquisition), follower_stop=copy.deepcopy(run.follower_stop),
                follower_homing_enabled=getattr(run,'homing_ready',False))
            if run.pause_info is not None:
                state.update(state='PAUSED_WAITING_FOR_RECOVERY',pause=copy.deepcopy(run.pause_info))
            elif run.pause_requested is not None:
                state.update(state='RECOVERY_STOPPING',pause=copy.deepcopy(run.pause_requested))
            state['recovery_history']=copy.deepcopy(run.recovery_history)
            if run.parent.robot_id == 'both':
                state.update(robots=copy.deepcopy(run.robot_states), marvin_found=copy.deepcopy(run.signal),
                    results=copy.deepcopy(run.results), reason=run.reason, acoustic=copy.deepcopy(run.acoustic_result),
                    leader_visual=copy.deepcopy(run.visual_result), angular_turn=copy.deepcopy(run.angular_result),
                arrival_evidence=copy.deepcopy(getattr(run,'arrival_evidence',None)))
        if run.parent.robot_id == 'both':
            from marvin_progress_diagnostics import cooperative_control_snapshot
            state['control_diagnostics'] = cooperative_control_snapshot(self)
        self.runtime.world_model.update_robot_state(cooperative_find_marvin=state,
            **(dict(runtime_state='PAUSED_WAITING_FOR_RECOVERY',mission=run.parent.to_dict())
                if run.pause_info is not None else {}))

    def state(self):
        capabilities=dict(follower_translation_supported=True,metric_distance_required=False,
            completion_policy='visual_proximity_or_stationary_audio_to_visual',homing_limitation=None)
        if self.job is not None:
            with self.job.lock:
                result = dict(parent_mission_id=self.job.parent.mission_id, state=self.job.phase, coordination_mode=getattr(self.job,'coordination_mode','leader_follower'),
                    leader=self.job.leader, follower=self.job.follower, follower_homing_enabled=getattr(self.job,'homing_ready',False))
                if self.job.parent.robot_id == 'both':
                    result.update(robots=copy.deepcopy(self.job.robot_states), marvin_found=copy.deepcopy(self.job.signal),
                        results=copy.deepcopy(self.job.results), reason=self.job.reason, acoustic=copy.deepcopy(self.job.acoustic_result),
                        leader_visual=copy.deepcopy(self.job.visual_result), angular_turn=copy.deepcopy(self.job.angular_result),
                        arrival_evidence=copy.deepcopy(getattr(self.job,'arrival_evidence',None)))
                child=self.job.children.get((self.job.follower,'join'))
                result['follower_mission_id']=child.mission_id if child is not None else None
                result.update(capabilities)
                if self.job.pause_info is not None:
                    result.update(state='PAUSED_WAITING_FOR_RECOVERY',pause=copy.deepcopy(self.job.pause_info))
                elif self.job.pause_requested is not None:
                    result.update(state='RECOVERY_STOPPING',pause=copy.deepcopy(self.job.pause_requested))
                result['recovery_history']=copy.deepcopy(self.job.recovery_history)
                from marvin_progress_diagnostics import cooperative_control_snapshot
                if self.job.parent.robot_id == 'both':
                    result['control_diagnostics'] = cooperative_control_snapshot(self)
                return result
        result = copy.deepcopy(self.last)
        if not result:
            # Presentation only: retain the latest terminal evidence across a
            # Runtime restart. Never restore a job, lease, active phase or owner.
            retained=getattr(getattr(self.runtime,'world_model',None),'robot_state',{}).get('cooperative_find_marvin')
            if (isinstance(retained,dict) and retained.get('parent_mission_id')
                    and retained.get('state')in CooperativeRun.TERMINAL):
                result=dict(copy.deepcopy(retained),retained_display_only=True,
                    follower_homing_enabled=False)
        result=result or dict(state='IDLE',follower_homing_enabled=False)
        result.update(capabilities)
        from marvin_progress_diagnostics import cooperative_control_snapshot
        evidence = cooperative_control_snapshot(self)
        if evidence and (result.get('parent_mission_id') == evidence.get('mission_id')
                or not result.get('robot_id') and evidence.get('first_cooperative_cancellation')):
            result['control_diagnostics'] = evidence
        return result

    def shutdown(self):
        self.invalidate()
        self.dispatch_stop('both')
        for context in self.contexts.values():
            context.shutdown_sensing()
