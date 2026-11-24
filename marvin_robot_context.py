"""Robot-bound execution resources within the one Cognitive Runtime.

No scheduler, provider, service, MissionManager or WorldModel is created here.
The existing Runtime controller methods are reused with independent resource
state. All execution leases originate in the parent Runtime's MissionManager.
"""
import copy
import threading
import time

from runtime import CognitiveRuntime
from robot_bridge.client import RobotBridgeClient
from marvin_apriltag import load_calibration
from robot_bridge.http_response import (
    _controller_fields, completed_response,
    certified_pre_start_collision_refusal, certified_pre_start_stale_refusal,
    certified_pre_start_cache_busy_refusal,
)


class _CooperativeCompletion:
    """Own this child's real bounded completion or initial native STOP receipt.

    Search retirement fences new calls and drains the at-most-one existing
    request. A never-moved child uses the scoped operation-3 Bridge endpoint;
    emergency /stop and another child's evidence never prove routine handoff.
    """
    def __init__(self, context, mission, lease, *, binding=None):
        self.context, self.mission, self.lease = context, mission, lease
        self.condition = threading.Condition()
        self.inflight = False
        self.retired = False
        self.response = None
        self.recovery_stop = None
        self.operator_arrival_pending = False
        self.operator_arrival_receipt = None
        self.last_verified_stop = None
        self.stop_inflight=False
        self.transported=False
        self.initial_attempted=False
        self.initial_response=None
        self.initial_preparation=[]
        self.initial_preparation_failure=None
        self.initial_scope=None
        self.binding=copy.deepcopy(binding if binding is not None else getattr(context,"_cooperative_binding",None))

    def guided_permit(self,query):
        from guided_walking import pending_permit
        return pending_permit(self,query)

    def guided_stop_proof(self, *, retire=False):
        """Episode exit contract: current actual operation3, no bounded credit."""
        with self.condition:
            if retire:self.retired=True
            self.guidance_pending=None
            if not self.condition.wait_for(lambda:not self.inflight,timeout=self.context.robot_client.timeout):
                return dict(ok=False,reason='guided_update_not_drained')
            episode=self.guidance_episode
            entry=(copy.deepcopy(getattr(self,'guidance_entry_proof',None))
                if getattr(self,'guidance_entry_refused',False) else None)
        if entry is not None:
            # No operation5 was published: retain ONLY the exact genuine entry
            # STOP if a fresh identity/zero read proves it is still latest.
            try:
                cert=_controller_fields(entry['stop_certificate'],stopped=True)
                bridge=self.context._marvin_bridge_ready_and_stopped()
                native=bridge.get('guarded_controller')or{}
                fleet=self.context.parent._find_marvin_fleet
                keys=('controller_session','bridge_epoch','generation','sequence','last_operation',
                    'last_request_generation','last_request_sequence','last_request_issued_ns')
                valid=bool(entry.get('ok') is True and cert['last_operation']==3
                    and entry.get('child_mission_id')==self.mission.mission_id
                    and entry.get('parent_mission_id')==self.mission.parent_mission_id
                    and all(cert.get(k)==v for k,v in self.binding.items())
                    and all(native.get(k)==cert.get(k)for k in keys)
                    and native.get('evaluated_ns',-1)>=cert['evaluated_ns']
                    and fleet.bridge_identity_current(self.context.robot_id,bridge,
                        dict(ok=True,robot_id=self.context.robot_id,guarded_controller=native),self.binding)
                    and self.context._marvin_interruption_stationary(bridge,cert))
            except (KeyError,TypeError,ValueError):valid=False
            if not valid:return dict(ok=False,reason='guided_entry_STOP_no_longer_current')
            proof=dict(entry,bridge_after_stop=bridge,
                entry_STOP_retained_after_pre_native_refusal=True,guided_episode_exit_id=episode)
            self._retain_nonmotion_stop(proof,time.monotonic())
            return proof
        result=self.context.robot_client._request('POST','/cooperative/guidance-stop',dict(episode_id=episode))
        from robot_bridge.http_response import guided_stop_response
        result=guided_stop_response(200,result,dict(episode_id=episode,
            parent_mission_id=self.mission.parent_mission_id,child_mission_id=self.mission.mission_id))
        try:
            cert=_controller_fields(result.get('stop_certificate'),stopped=True)
            bridge=self.context._marvin_bridge_ready_and_stopped()
            native=bridge.get('guarded_controller')or{}
            keys=('controller_session','bridge_epoch','generation','sequence','last_operation',
                'last_request_generation','last_request_sequence','last_request_issued_ns')
            valid=bool(result.get('ok')is True and cert['last_operation']==3
                and result.get('episode_id')==episode and all(cert.get(k)==v for k,v in self.binding.items())
                and all(native.get(k)==cert.get(k)for k in keys)
                and native.get('evaluated_ns',-1)>=cert['evaluated_ns']
                and self.context._marvin_interruption_stationary(bridge,cert))
        except (KeyError,TypeError,ValueError):valid=False
        if not valid:return dict(ok=False,reason='guided_final_scoped_STOP_unverified',stop_result=result)
        proof=dict(ok=True,robot_id=self.context.robot_id,native_operation='STOP',
            child_mission_id=self.mission.mission_id,parent_mission_id=self.mission.parent_mission_id,
            action='guided_episode_scoped_STOP',certificate_kind='guided_episode_stop_v1',episode_id=episode,
            stop_certificate=cert,bridge_after_stop=bridge,
            stop_result=result,guided_episode=True)
        self._retain_nonmotion_stop(proof,time.monotonic())
        return proof

    def _retain_nonmotion_stop(self, proof, received):
        # STOP has already passed its unchanged strict native verification.
        # This optional record grants no command/lease and cannot alter STOP.
        run = None
        try:
            from stationary_nonmotion import retain_verified_stop
            fleet = self.context.parent._find_marvin_fleet
            run = fleet.job
            if (run is None or run.parent.robot_id != 'both'
                    or run.children.get((self.context.robot_id, 'join' if getattr(self.mission,'cooperative_target_kind',None)=='leader_homing' else 'search')) is not self.mission
                    or self.mission.parent_mission_id != run.parent.mission_id):
                return
            interlock = self.context.forward_interlock.status()
            record = retain_verified_stop(proof, interlock=interlock,
                received_monotonic=received, checked_monotonic=time.monotonic())
            with run.lock:
                run.nonmotion_stops[self.context.robot_id] = record
                with self.condition:
                    self.last_verified_stop = copy.deepcopy(proof)
        except Exception:
            try:
                if run is not None:
                    with run.lock:
                        run.nonmotion_stops.pop(self.context.robot_id, None)
            except Exception:
                pass  # Retention cannot change native STOP behavior.

    def motion(self, original, *args, **kwargs):
        with self.condition:
            if getattr(self,'guidance_active',False):
                proof=self.guided_stop_proof()
                if not proof.get('ok'):return dict(ok=False,error='guided_exit_STOP_required')
                self.guidance_active=False
        with self.condition:
            if self.operator_arrival_pending or self.operator_arrival_receipt is not None:
                return dict(ok=False, forwarded=False, transport_attempted=False,
                    delivery_uncertain=False, error="operator_arrival_dispatch_fenced")
            if self.retired or self.inflight or self.stop_inflight or not self.lease():
                return dict(ok=False, forwarded=False, transport_attempted=False,
                    delivery_uncertain=False, error='cooperative_child_dispatch_retired')
            self.inflight = True
        response = None
        try:
            response = original(*args, **kwargs)
            return response
        finally:
            with self.condition:
                no_transport = (isinstance(response, dict)
                    and response.get('transport_attempted') is False
                    and response.get('delivery_uncertain') is False
                    and (response.get('forwarded') is False
                        or any(validate(response) is not None for validate in (
                            certified_pre_start_collision_refusal,
                            certified_pre_start_stale_refusal,
                            certified_pre_start_cache_busy_refusal))))
                # A certified pre-START veto can omit `forwarded`. It cannot
                # replace this child's actual STOP with a nonexistent bounded
                # completion. stop_proof still revalidates the retained receipt;
                # the refusal earns no movement credit or retry authority.
                if not no_transport:
                    self.transported=True
                    self.response = copy.deepcopy(response)
                    self.recovery_stop = None
                self.inflight = False
                self.condition.notify_all()

    def step_stop(self, native, expected):
        # Called by the existing per-step completion path. This evidence reuse
        # remains valid while retiring SEARCH, and grants no new motion lease.
        if not isinstance(native, dict):
            return None
        if (native.get('ok') is False and native.get('forwarded') is False
                and native.get('transport_attempted') is False
                and native.get('delivery_uncertain') is False
                and native.get('error') in {'cooperative_child_dispatch_retired','motion_dispatch_preempted'}):
            # A fenced, never-transmitted request earns no motion credit. Reuse
            # only an actual preceding STOP of this child, with fresh exact zero.
            proof = self.stop_proof()
            return proof if proof.get('ok') is True else None
        checked = completed_response(native.get('http_status'), native, expected)
        certificate = checked.get('stop_certificate') or {}
        with self.condition:
            response = self.response
            owned = (not self.inflight and isinstance(response, dict)
                and response.get('stop_certificate') == certificate)
        if (not owned or checked.get('ok') is not True
                or certificate.get('last_operation') != 3
                or certificate.get('last_request_issued_ns', 0) < checked.get('deadline_ns', 1)):
            return None
        binding = getattr(self.context, '_cooperative_binding', None) or {}
        if not binding or any(certificate.get(k) != v for k,v in binding.items()):
            return None
        return native

    def _initial_current(self):
        fleet=getattr(getattr(self.context,'parent',None),'_find_marvin_fleet',None)
        run=getattr(fleet,'job',None)
        if run is None or run.parent.robot_id!='both':return False
        remote=getattr(fleet.commissioning,'remote',None)
        if (remote is None or not remote.ready.is_set()or remote.closing.is_set()
                or remote.closed.is_set()or getattr(remote,'error',None)):
            return False
        robot=self.context.robot_id
        stage='join' if getattr(self.mission,'cooperative_target_kind',None) in ('yellow_leader','leader_homing') else 'search'
        if (run.children.get((robot,stage))is not self.mission
                or self.mission.robot_id!=robot or self.mission.parent_mission_id!=run.parent.mission_id
                or getattr(self.context,'_cooperative_completion',None)is not self
                or run.native_bindings.get(robot)!=self.binding):
            return False
        search_retired=(stage=='search'and robot==run.follower and run.search_stopped[robot].is_set())
        if self.retired or search_retired:
            # Child finalization can race the coordinator's retire=True call.
            # The existing run fence already retired SEARCH, and permits only
            # this STOP; motion still requires the now-false search lease.
            return bool(search_retired
                and run.phase in ('TARGET_ACQUIRED','LEADER_APPROACHING','MARVIN_FOUND','FOLLOWER_WAITING')
                and run.current(robot,'join')) # stop-only retirement, NEVER a renewed search lease
        return bool(self.lease()and run.current(robot,stage))

    def _initial_stop_proof(self):
        from robot_bridge.http_response import initial_child_stop_response
        def failed(reason, **evidence):return dict(ok=False,robot_id=self.context.robot_id,native_operation=None,reason=reason,
            preparation_observations=copy.deepcopy(self.initial_preparation),
            initial_stop_response=copy.deepcopy(self.initial_response),**evidence)
        if not self._initial_current():return failed('cooperative_initial_stop_child_scope_not_current')
        context=self.context;fleet=context.parent._find_marvin_fleet
        if self.initial_response is None:
            if self.initial_attempted:return failed('cooperative_initial_stop_attempt_failed_no_retry')
            if self.initial_preparation_failure is not None:
                return copy.deepcopy(self.initial_preparation_failure)
            # A refused GET is not an attempted STOP. Remain fenced/stationary
            # and reacquire status within one existing client timeout, at most
            # three reads. Never retry a STOP request or resurrect this mission.
            preparation_deadline=time.monotonic()+context.robot_client.timeout
            stationary=identity=False
            for sample in range(3):
                remaining=preparation_deadline-time.monotonic()
                if remaining<=0 or not self._initial_current():break
                bridge=context._marvin_bridge_ready_and_stopped(timeout=remaining)
                native=bridge.get('guarded_controller')or{}
                received=time.monotonic()
                stationary_check={};identity_check={}
                stationary=context._marvin_interruption_stationary(bridge,native,diagnostics=stationary_check)
                identity=fleet.bridge_identity_current(context.robot_id,bridge,
                    dict(ok=True,robot_id=context.robot_id,guarded_controller=native),self.binding,
                    diagnostics=identity_check)
                predicate=stationary_check.get('failed_predicate')or identity_check.get('failed_predicate')
                self.initial_preparation.append(dict(sample=sample+1,accepted=bool(stationary and identity),
                    failed_predicate=predicate,native_age_seconds=native.get('effective_age_seconds'),
                    request_rtt_seconds=bridge.get('controller_status_round_trip_seconds'),
                    controller_session=native.get('controller_session'),bridge_epoch=native.get('bridge_epoch'),
                    generation=native.get('generation'),sequence=native.get('sequence')))
                if not self._initial_current():return failed('cooperative_initial_stop_child_scope_not_current')
                if stationary and identity and received<=preparation_deadline:break
                interlock=context.forward_interlock.status()
                freshness_only=(stationary_check.get('failed_predicate')in('status_observation.native_not_advancing','status_observation.source_sample_expired')
                    and identity_check.get('failed_predicate')in('status_observation.native_not_advancing','status_observation.source_sample_expired')
                    and type(native.get('protocol_version'))is int and native['protocol_version']==1
                    and native.get('last_request_accepted')is True
                    and all(type(native.get(k))is int and native[k]>=0 for k in
                        ('generation','sequence','last_operation','last_request_generation',
                         'last_request_sequence','last_request_issued_ns','deadline_ns','evaluated_ns'))
                    and all(interlock.get(k)is False for k in ('active_forward','pending_forward','stop_pending'))
                    and interlock.get('last_stop_error')is None
                    and (bridge.get('motion')or{}).get('streaming')is False
                    and all(type((bridge.get('motion')or{}).get(k))in(int,float)
                        and bridge['motion'][k]==0 for k in ('linear_x','linear_y','angular_z')))
                if not freshness_only:break
            else:
                stationary=identity=False
            if (remaining<=0 or time.monotonic()>preparation_deadline
                    or not stationary or not identity):
                self.initial_preparation_failure=failed('cooperative_initial_stop_native_stationary_unverified')
                return copy.deepcopy(self.initial_preparation_failure)
            import uuid
            scope=dict(robot_id=context.robot_id,parent_mission_id=self.mission.parent_mission_id,
                child_mission_id=self.mission.mission_id,request_id=uuid.uuid4().hex,
                controller_session=native['controller_session'],bridge_epoch=native['bridge_epoch'])
            scope.update({target:native[source]for source,target in
                [('generation','expected_generation'),('sequence','expected_sequence'),('deadline_ns','expected_deadline_ns'),
                 ('last_operation','expected_last_operation'),('last_request_issued_ns','expected_last_request_issued_ns')]})
            self.initial_scope=scope
            self.initial_deadline=time.monotonic()+context.robot_client.timeout
            def current():
                from robot_bridge.status_observation import validate
                observed,_=validate(bridge,now=time.monotonic())
                interlock=context.forward_interlock.status()
                return bool(self._initial_current()and observed
                    and all(interlock.get(k)is False for k in ('active_forward','pending_forward','stop_pending'))
                    and interlock.get('last_stop_error')is None)
            self.initial_attempted=True  # One invocation at the actual STOP dispatch boundary.
            self.initial_response=context.robot_client.initial_child_stop(scope,dispatch_guard=current)
        checked=initial_child_stop_response(200,self.initial_response,self.initial_scope)
        if checked.get('ok')is not True:return failed(checked.get('reason','cooperative_initial_stop_receipt_invalid'),
            failed_predicate='initial_stop.receipt_validation',receipt_validation=copy.deepcopy(checked))
        if not self._initial_current():return failed('cooperative_initial_stop_child_expired_after_ack')
        certificate=checked['stop_certificate'];bridge=context._marvin_bridge_ready_and_stopped()
        nonmotion_received=time.monotonic()
        native=bridge.get('guarded_controller')or{}
        boot=(bridge.get('ownership_admission')or{}).get('boot_id')
        def post_refused(predicate, diagnostics=None):
            # Metadata only after refusal: preserve the original STOP response
            # and the exact rejected read. No retry or new authority is created.
            return failed('cooperative_initial_stop_zero_or_request_no_longer_current',
                failed_predicate=predicate,validation=copy.deepcopy(diagnostics),
                post_stop_observation=copy.deepcopy(bridge),
                expected_stop_certificate=copy.deepcopy(certificate))
        if boot is not None and boot!=checked['host_boot_id']:
            return post_refused('initial_stop.host_boot_id_matches_receipt')
        identity_check={}
        if not fleet.bridge_identity_current(context.robot_id,bridge,
                dict(ok=True,robot_id=context.robot_id,guarded_controller=native),self.binding,
                diagnostics=identity_check):
            return post_refused('initial_stop.identity.'+identity_check.get('failed_predicate','unverified'),identity_check)
        stationary_check={}
        if not context._marvin_interruption_stationary(bridge,certificate,diagnostics=stationary_check):
            return post_refused('initial_stop.stationary.'+stationary_check.get('failed_predicate','unverified'),stationary_check)
        if native.get('evaluated_ns',-1)<certificate['evaluated_ns']:
            return post_refused('initial_stop.native_evaluation_not_before_certificate')
        if any(native.get(k)!=certificate.get(k)for k in
                ('generation','sequence','last_operation','last_request_generation','last_request_sequence','last_request_issued_ns')):
            return post_refused('initial_stop.native_request_matches_certificate')
        proof=dict(ok=True,robot_id=context.robot_id,native_operation='STOP',
            action='verified_initial_child_stop',certificate_kind='initial_child_stop_v1',
            stop_result=checked,stop_certificate=certificate,bridge_after_stop=bridge,
            child_mission_id=self.mission.mission_id,parent_mission_id=self.mission.parent_mission_id,
            preparation_observations=copy.deepcopy(self.initial_preparation))
        self._retain_nonmotion_stop(proof, nonmotion_received)
        return proof

    def stop_proof(self, *, retire=False):
        local=self.context._cooperative_observation_flags
        previous=getattr(local,'stop_verification',False)
        local.stop_verification=True
        try:
            if getattr(self,'guidance_active',False):return self.guided_stop_proof(retire=retire)
            return self._stop_proof(retire=retire)
        finally:
            local.stop_verification=previous

    def _stop_proof(self, *, retire=False):
        with self.condition:
            if retire:self.retired=True
            if not self.condition.wait_for(lambda:not self.inflight and not self.stop_inflight,
                    timeout=self.context.robot_client.timeout):
                return dict(ok=False,reason='cooperative_bounded_request_not_drained')
            if self.transported or self.response is not None:
                return self._bounded_stop_proof(retire=retire)
            self.stop_inflight=True
        try:return self._initial_stop_proof()
        finally:
            with self.condition:
                self.stop_inflight=False;self.condition.notify_all()

    def stopped_heartbeat_failure(self):
        from robot_bridge.http_response import stopped_heartbeat_failure
        with self.condition:
            if self.retired or self.inflight or self.stop_inflight:
                return None
            certificate = stopped_heartbeat_failure(self.response)
            if certificate is None or any(certificate.get(k) != v for k, v in (self.binding or {}).items()):
                return None
            return certificate

    def _bounded_stop_proof(self, *, retire=False):
        response = bridge = None
        verification = {}
        def retain(accepted, predicate):
            sink = getattr(self.context, '_retain_marvin_diagnostic', None)
            if callable(sink):
                try:
                    def status_view(value):
                        if not isinstance(value,dict):return None
                        return {k:value.get(k) for k in ('ok','status','ros_ready','robot','robot_id',
                            'service','controller','motion','guarded_controller','controller_status_round_trip_seconds')}
                    rejected = bridge.get('rejected_bridge_status') if isinstance(bridge,dict) else None
                    sink('record_evidence','cooperative_stop_verification',dict(
                        mission_id=self.mission.mission_id, child_mission_id=self.mission.mission_id,
                        parent_mission_id=self.mission.parent_mission_id, robot_id=self.context.robot_id,
                        observed_monotonic_seconds=time.monotonic(), accepted=accepted,
                        failed_predicate=None if accepted else predicate, retired=self.retired,
                        original_native_stop_certificate=(response.get('stop_certificate')
                            if isinstance(response,dict) else None),
                        actual_verification_status=status_view(bridge),
                        rejected_verification_status=status_view(rejected),
                        verification={stage:{k:v for k,v in detail.items() if k in
                            ('failed_predicate','interlock_snapshot','interlock_status_error')}
                            for stage,detail in verification.items()}))
                except Exception:
                    pass
        def failed(reason, predicate=None):
            retain(False,predicate or reason)
            return dict(ok=False, robot_id=self.context.robot_id,
                native_operation=None, reason=reason)
        with self.condition:
            if retire:
                self.retired = True
            # Existing request timeout is the drain bound; no command deadline,
            # heartbeat or native watchdog is extended by waiting here.
            if not self.condition.wait_for(lambda: not self.inflight,
                    timeout=self.context.robot_client.timeout):
                return failed('cooperative_bounded_request_not_drained')
            response = copy.deepcopy(self.response)
            recovery = copy.deepcopy(getattr(self, 'recovery_stop', None))
        if recovery is not None:
            from robot_bridge.http_response import stationary_recovery_response
            if not stationary_recovery_response(recovery, robot=self.context.robot_id, evidence_seconds=0.):
                return failed('cooperative_stationary_recovery_STOP_invalid')
            # The failed movement stays unchanged in self.response. Only the
            # separate real operation-3 recovery receipt can supply STOP here.
            response = recovery
        elif (not isinstance(response, dict) or response.get('ok') is not True
                or response.get('evidence_valid') is not True
                or response.get('delivery_uncertain') is not False
                or response.get('controller_gait_zero') is not True
                or response.get('state') != 'completed'):
            return failed('cooperative_owned_bounded_stop_certificate_missing')
        try:
            certificate = _controller_fields(response.get('stop_certificate'), stopped=True)
        except (ValueError, TypeError):
            return failed('cooperative_native_stop_certificate_invalid')
        if (certificate['last_operation'] != 3
                or certificate['generation'] != certificate['last_request_generation']
                or certificate['sequence'] != certificate['last_request_sequence']):
            return failed('cooperative_native_stop_identity_mismatch')
        if recovery is None and (type(response.get('deadline_ns')) is not int
                or certificate['last_request_issued_ns'] < response['deadline_ns']
                or any(certificate[key] != response.get(key)
                    for key in ('controller_session', 'bridge_epoch', 'generation'))):
            return failed('cooperative_native_stop_identity_mismatch')
        if recovery is not None and any(certificate.get(key) != value for key, value in (self.binding or {}).items()):
            return failed('cooperative_native_stop_identity_mismatch')
        bridge = self.context._marvin_bridge_ready_and_stopped()
        from cooperative_find_marvin import transient_observation_failure
        if transient_observation_failure(bridge):
            run=self.context.cooperative_run()
            if run is not None and run.current(self.context.robot_id,'join'):
                recovered=run.recover(self.context.robot_id,'STOP_status_observation_unavailable')
                if recovered is not None:
                    bridge=recovered[self.context.robot_id]
        nonmotion_received=time.monotonic()
        native = bridge.get('guarded_controller') or {}
        fleet=getattr(getattr(self.context,'parent',None),'_find_marvin_fleet',None)
        identity=(fleet.bridge_identity_current(self.context.robot_id,bridge,
            dict(ok=True,robot_id=self.context.robot_id,guarded_controller=native),certificate,
                diagnostics=verification.setdefault('identity',{}))
            if fleet is not None else bridge.get('robot_id')==self.context.robot_id)
        reason='cooperative_stop_zero_or_generation_not_current'
        if not identity:
            return failed(reason,'identity.'+verification.get('identity',{}).get('failed_predicate','unverified'))
        stationary=verification.setdefault('stationary',{})
        if not self.context._marvin_interruption_stationary(bridge,certificate,diagnostics=stationary):
            return failed(reason,'stationary.'+stationary.get('failed_predicate','unverified'))
        if type(native.get('evaluated_ns')) is not int:
            return failed(reason,'native.evaluated_ns_integer')
        if native['evaluated_ns'] < certificate['evaluated_ns']:
            return failed(reason,'native.evaluated_not_before_stop_certificate')
        for key in ('generation','sequence','last_operation','last_request_generation',
                    'last_request_sequence','last_request_issued_ns'):
            if native.get(key) != certificate[key]:
                return failed(reason,'native.'+key+'_matches_stop_certificate')
        retain(True,None)
        # Retain the actual acknowledged bounded response. No fabricated native
        # STOP result, new packet or claim of physical stopping is introduced.
        proof = dict(ok=True, robot_id=self.context.robot_id, native_operation='STOP',
            action='verified_stationary_recovery_stop' if recovery is not None else 'verified_bounded_completion_stop', stop_result=response,
            stop_certificate=certificate, bridge_after_stop=bridge,
            child_mission_id=self.mission.mission_id,
            parent_mission_id=self.mission.parent_mission_id)
        if recovery is not None:
            proof['certificate_kind'] = 'stationary_recovery_stop_v1'
        self._retain_nonmotion_stop(proof, nonmotion_received)
        return proof


class RobotWorldView:
    """Scoped records and transient LiDAR in the authoritative WorldModel."""
    def __init__(self, world, robot):
        self.world, self.robot = world, robot
        self._lidar_lock = threading.Lock()
        self._lidar = None

    @property
    def robot_state(self):
        with self.world._thread_lock:
            return self.world.robot_state.setdefault('find_marvin_robots', {}).setdefault(
                self.robot, {'robot_id': self.robot, 'runtime_state': 'IDLE'})

    def update_robot_state(self, **updates):
        with self.world._thread_lock:
            self.robot_state.update(copy.deepcopy(updates))
            self.world.update_robot_state(find_marvin_robots=copy.deepcopy(
                self.world.robot_state['find_marvin_robots']))
            return self.robot_state

    def publish_lidar_obstacles(self, state):
        with self._lidar_lock:
            self._lidar = copy.deepcopy(state)

    def get_lidar_obstacles(self, *, expected_session, now=None):
        from lidar_perception import read_lidar_state
        with self._lidar_lock:
            state = copy.deepcopy(self._lidar)
        return read_lidar_state(state, expected_session=expected_session, now=now)


class FindMarvinExecutionContext(CognitiveRuntime):
    """Reuse the proven controller; never run a cognitive loop in this view."""
    def __init__(self, parent, robot, config):
        self.parent, self.robot_id, self.robot_config = parent, robot, config
        self.guided_walking_enabled=config.get('continuous_walking')is True
        # Legacy fleet work retains its native swept-footprint policy. Ordinary
        # FIND_OBJECT selects Mayday's existing AprilTag demo only while owned.
        self._marvin_native_collision_protected = robot == "jackie"
        self.lease = lambda: False
        super().__init__(provider=parent.provider, mission_manager=parent.mission_manager,
            world_model=RobotWorldView(parent.world_model, robot),
            robot_client=RobotBridgeClient(base_url=config['bridge_url'], timeout=3.0),
            marvin_camera_model={})
        self.behavior_manager.marvin_camera_url = config['camera_url']
        if robot == 'jackie':
            from jackie_fresh_camera import JackieFreshCamera
            self.behavior_manager.marvin_camera_frame_fetch = JackieFreshCamera().fetch_frame
        self.behavior_manager.marvin_apriltag_calibration = (
            load_calibration() if robot == 'mayday' else config.get('apriltag_calibration', {}))
        self.running = parent.running
        self._lease_mission_id = None
        self._cooperative_observation_flags = threading.local()

    def cooperative_run(self):
        fleet=getattr(self.parent,'_find_marvin_fleet',None)
        run=getattr(fleet,'job',None)
        return run if run is not None and run.parent.robot_id=='both' else None

    def _marvin_bridge_ready_and_stopped(self, **kwargs):
        status=super()._marvin_bridge_ready_and_stopped(**kwargs)
        run=self.cooperative_run()
        completion=getattr(self,'_cooperative_completion',None)
        if (run is not None and not getattr(self._cooperative_observation_flags,'stop_verification',False)
                and not getattr(self._cooperative_observation_flags,'guard_check',False)
                and not (completion is not None and (completion.inflight or completion.stop_inflight))):
            from cooperative_find_marvin import transient_observation_failure
            if transient_observation_failure(status):
                refreshed=run.recover(self.robot_id,'native_status_observation_unavailable')
                if refreshed is not None:
                    return refreshed[self.robot_id]
        return status

    def _observe_find_marvin_v2(self, *args, cooperative_recovery_deadline=None, **kwargs):
        run=self.cooperative_run()
        if run is None:
            return super()._observe_find_marvin_v2(*args,**kwargs)
        from cooperative_find_marvin import transient_observation_failure
        # Keep the caller's existing mission/approach budget distinct from its
        # one camera window. A pause cannot extend either mission authority or
        # the original approach deadline by resetting the local camera timeout.
        outer_deadline=(cooperative_recovery_deadline if cooperative_recovery_deadline is not None
            else run.parent._marvin_apriltag_admitted_monotonic_seconds+660.)
        while True:
            run.observation_boundary(self.robot_id,deadline=outer_deadline)
            try:
                value=super()._observe_find_marvin_v2(*args,**kwargs)
                # Runtime's response gate catches this observer ValueError and
                # returns a rejected observation. Preserve its original cause
                # into the SAME cooperative recovery used for raised timeouts.
                if (self.robot_id=='mayday'
                        and getattr(self.behavior_manager,'cooperative_camera_acquisition',False)
                        and value.get('reason')=='apriltag_detection_unverified'
                        and value.get('error_type')=='ValueError'
                        and value.get('error')=='apriltag_new_camera_frame_timeout'
                        and value.get('identity_confirmed')is False
                        and value.get('read_only')is True and value.get('executed')is False):
                    self._retain_marvin_diagnostic('record_evidence','cooperative_camera_pair_timeout',dict(
                        underlying_reason='apriltag_new_camera_frame_timeout',
                        source_floor=kwargs.get('reacquisition_source_floor'),
                        acquisition_deadline=kwargs.get('camera_deadline'),
                        recovery_deadline=outer_deadline,motion_issued_by_acquisition=False))
                    raise ValueError('apriltag_new_camera_frame_timeout')
                return value
            except Exception as exc:
                if not transient_observation_failure(exc):
                    raise
                floor=kwargs.get('reacquisition_source_floor')
                reason=('camera_observation:apriltag_new_camera_frame_timeout'
                    if isinstance(exc,ValueError)and str(exc)=='apriltag_new_camera_frame_timeout'
                    else 'camera_observation:'+type(exc).__name__)
                run.recover(self.robot_id,reason,deadline=outer_deadline,source_floor=floor)
                # Recovery has verified genuine STOP; retire the old observation
                # through the existing post-STOP barrier, not frame consumption.
                if type(floor)is int:
                    self.behavior_manager.mark_strict_v2_action_stopped(floor,time.monotonic())
                if 'camera_deadline' in kwargs:
                    kwargs['camera_deadline']=min(time.monotonic()+3.,outer_deadline)

    def _execute_apriltag_motion(self, **kwargs):
        run=self.cooperative_run()
        result=super()._execute_apriltag_motion(**kwargs)
        forward=(result.get('approach_result')or{}).get('forward_result')or{}
        refusal=forward.get('dispatch_guard_rejection')or{}
        # The cooperative pause can begin after source consumption, at the
        # final client guard. Proven no-POST refusal still uses this same
        # STOP-gated recovery; the consumed image stays retired, never replayed.
        late_pause=(result.get('source_stamp_consumed')is True
            and result.get('motion_executed')is False and result.get('actions_executed')==0
            and result.get('delivery_uncertain')is False
            and result.get('bridge_stop_confirmed')is True
            and (result.get('stop_result')or{}).get('ok')is True
            and forward.get('ok')is False and forward.get('error')=='motion_dispatch_preempted'
            and all(forward.get(k)is False for k in ('transport_attempted','delivery_uncertain','forwarded'))
            and refusal.get('version')==1 and refusal.get('transport_boundary')=='before_POST_motion'
            and refusal.get('reason')=='cooperative_motion_authorization_not_current'
            and all(refusal.get(k)is False for k in ('transport_attempted','delivery_uncertain')))
        if (run is not None and (late_pause or (not run.motion_authorized(self.robot_id)
                and result.get('source_stamp_consumed')is False
                and result.get('motion_executed')is False
                and all(result.get(k)is False for k in ('transport_attempted','delivery_uncertain','forwarded'))))):
            run.recover(self.robot_id,'authorization_required')
            return dict(result,execution_authorized=False,transport_attempted=False,
                delivery_uncertain=False,forwarded=False,
                camera_reacquisition_required=True,cooperative_pause_recovered=True,
                camera_expiry=dict(reason='authorization_restored_new_camera_required'))
        return result

    def _confirm_marvin_visual_arrival(self, *args, **kwargs):
        fleet=getattr(self.parent,'_find_marvin_fleet',None)
        run=getattr(fleet,'job',None)
        if (run is not None and run.parent.robot_id=='both' and run.leader==self.robot_id
                and run.current(self.robot_id)):
            with run.lock:run.robot_states[self.robot_id]='ARRIVAL_PENDING_VERIFICATION'
            try:fleet.publish(run)
            except Exception:pass  # A display update cannot affect arrival verification.
        result=super()._confirm_marvin_visual_arrival(*args, **kwargs)
        if (run is not None and run.parent.robot_id=='both'
                and result.get('reason')=='find_marvin_visual_arrival_confirmation_expired'):
            run.recover(self.robot_id,'arrival_camera_acquisition_deadline',
                deadline=kwargs.get('confirmation_deadline'))
            observation=self._observe_find_marvin_v2()
            return self._confirm_marvin_visual_arrival(observation,*args[1:],**kwargs)
        return result

    def run_forever(self):
        raise RuntimeError('execution_context_has_no_cognitive_loop')

    def submit_intent(self, intent):
        raise RuntimeError('missions_belong_to_parent_runtime')

    def _behavior_execution_is_current(self):
        return bool(self.lease() and super()._behavior_execution_is_current())

    def _marvin_motion_owner_is_current(self):
        # Parent ownership is checked by the non-renewable lease at every
        # dispatch boundary; local locks/generation/thread still fence actions.
        return bool(self.lease() and self._lease_mission_id is not None
            and self._behavior_execution_generation == self._control_generation
            and self._behavior_execution_thread_id == threading.get_ident())

    def _marvin_mission_context_is_current(self, mission, control_generation):
        return bool(self.lease() and self._lease_mission_id == mission.mission_id
            and control_generation == self._control_generation)

    def refresh_election_observation(self, minimum_stamp, deadline):
        # Same observer/guard/provenance rules as the existing search child.
        return self.behavior_manager._observe_marvin_apriltag(minimum_stamp,deadline=deadline)

    def execute_child(self, mission, lease, acquisition_gate=None):
        with self.parent._state_lock:
            active = self.parent.mission_manager.get_active_mission()
            solo = (active is mission and mission.mission_type == 'FIND_OBJECT'
                and mission.robot_id == self.robot_id == 'jackie' and acquisition_gate is None)
            child = (active is not None and active.mission_type == 'FIND_MARVIN_FLEET'
                and mission.parent_mission_id == active.mission_id
                and mission.robot_id == self.robot_id and active.robot_id in (self.robot_id, 'both'))
            if not (solo or child) or not lease():
                return dict(ok=False, completed=True, state='OWNERSHIP_REJECTED',
                            reason='robot_child_parent_ownership_unverified')
            cooperative = bool(child and active.robot_id == 'both')
            fleet = self.parent._find_marvin_fleet if cooperative else None
            binding = (fleet.job.native_bindings.get(self.robot_id)
                if fleet is not None and fleet.job is not None else None)
            if cooperative and not binding:
                return dict(ok=False, completed=True, state='OWNERSHIP_REJECTED',
                            reason='cooperative_native_owner_binding_missing')
        operator_arrival=(cooperative and mission.target=='marvin' and mission.marvin_target_mode=='apriltag'
                          and acquisition_gate is not None)
        operator_profile=None
        if operator_arrival:
            from marvin_apriltag import load_operator_arrival_reference
            try:operator_profile=copy.deepcopy(load_operator_arrival_reference())
            except (OSError,ValueError,TypeError):
                return dict(ok=False,completed=True,state='BLOCKED',reason='operator_arrival_reference_invalid')
        self.lease = lease
        self._lease_mission_id = mission.mission_id
        self._marvin_verified_acquisition = acquisition_gate
        self._behavior_execution_generation = self._control_generation
        self._behavior_execution_thread_id = threading.get_ident()
        self.world_model.update_robot_state(mission=mission.to_dict(), runtime_state='EXECUTING')
        previous_collision_policy = self._marvin_native_collision_protected
        previous_camera_acquisition=getattr(self.behavior_manager,'cooperative_camera_acquisition',False)
        self.behavior_manager.cooperative_camera_acquisition=cooperative
        original_motion = self.robot_client.motion
        completion = _CooperativeCompletion(self, mission, lease, binding=binding) if cooperative else None
        if completion is not None:
            self._cooperative_binding = dict(binding)
            self._cooperative_completion = completion
            self._marvin_cooperative_final_stop = completion.stop_proof
            self._marvin_cooperative_step_stop = completion.step_stop
            def owned_motion(*args,**kwargs):
                kind=getattr(mission,'cooperative_target_kind',None)
                if kind=='audio_wait':
                    return dict(ok=False,transport_attempted=False,delivery_uncertain=False,error='stationary_transmitter_scope')
                if kind=='leader_homing'and active.target=='audio_turn_test':
                    if (args or kwargs.get('linear_x',0.)!=0 or kwargs.get('linear_y',0.)!=0
                            or abs(kwargs.get('angular_z',0.))!=.25 or kwargs.get('duration')!=1.
                            or getattr(mission,'_audio_test_turn_used',False)):
                        return dict(ok=False,transport_attempted=False,delivery_uncertain=False,error='one_turn_no_translation_scope')
                    mission._audio_test_turn_used=True
                if kind=='leader_homing':
                    from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS,FIND_MARVIN_FORWARD_MAX_SECONDS
                    from cooperative_leader_vision import homing_turn_speed,homing_search_turn_speed
                    turn_speed=homing_turn_speed(self,mission,fleet.job)
                    search_speed=homing_search_turn_speed(self,mission,fleet.job)
                    axes=tuple(kwargs.get(k,0.)for k in ('linear_x','linear_y','angular_z'))
                    if (args or axes not in ((FIND_MARVIN_FORWARD_SPEED_MPS,0.,0.),(0.,0.,turn_speed),(0.,0.,-turn_speed),(0.,0.,search_speed),(0.,0.,-search_speed))
                            or kwargs.get('duration')!=(FIND_MARVIN_FORWARD_MAX_SECONDS if axes[0] else 1.) or kwargs.get('streaming')is not False
                            or kwargs.get('native_collision_authority')is not True
                            or not callable(kwargs.get('dispatch_guard'))
                            or any(kwargs.get(k)for k in ('supervised_apriltag_demo','supervised_apriltag_search','supervised_apriltag_alignment'))):
                        return dict(ok=False,transport_attempted=False,error='leader_homing_bounded_scope_invalid')
                    if follower_demo:
                        # Both robots use the proven supervised follower command contract.
                        kwargs['supervised_cooperative_follower']=True
                if getattr(mission,'cooperative_target_kind',None)=='yellow_leader':
                    run=fleet.job;approval=run.angular_approval if run is not None else None
                    def refused():
                        return dict(ok=False,forwarded=False,transport_attempted=False,
                            delivery_uncertain=False,error='angular_only_scope_or_one_shot_refused')
                    axes=(kwargs.get('linear_x',0.),kwargs.get('linear_y',0.),kwargs.get('angular_z',0.),kwargs.get('duration',.25))
                    if (args or not all(type(v) in (int,float) for v in axes)
                            or axes[:2]!=(0.,0.) or abs(axes[2])!=.25 or axes[3]!=.25
                            or kwargs.get('streaming',False) is not False
                            or kwargs.get('native_collision_authority') is not True
                            or any(kwargs.get(k) for k in ('supervised_apriltag_demo','supervised_apriltag_search','supervised_apriltag_alignment'))
                            or approval is None or not callable(kwargs.get('dispatch_guard'))):
                        return refused()
                    supplied=kwargs['dispatch_guard']
                    with run.lock:
                        if (approval['state']!='DISPATCHING' or approval.get('thread')!=threading.get_ident()
                                or approval['native_call_started'] or not lease()
                                or run.children.get((self.robot_id,'join')) is not mission
                                or axes[2]!=(.25 if approval['direction']=='LEFT' else -.25)):
                            return refused()
                        approval['native_call_started']=True
                    def final_guard():
                        ready=fleet.angular_turn_readiness(run,dispatching=True)
                        return bool(ready.get('ok') and lease() and supplied())
                    kwargs['dispatch_guard']=final_guard
                supplied=kwargs.get('dispatch_guard')
                run=fleet.job
                stage='join' if getattr(mission,'cooperative_target_kind',None) in ('leader_homing','yellow_leader','audio_wait') else 'search'
                def authorized_guard():
                    authorized_guard.decision={}
                    if not (run is not None and run.motion_authorized(self.robot_id,stage)
                            and callable(supplied)):
                        authorized_guard.decision=dict(reason='cooperative_motion_authorization_not_current')
                        return False
                    try:
                        return bool(supplied())
                    finally:
                        # Preserve the inner refusal through this authority
                        # fence. The client and stationary recovery need its
                        # exact reason; forwarding it creates no motion grant.
                        authorized_guard.decision=getattr(supplied,'decision',{})
                kwargs['dispatch_guard']=authorized_guard
                return completion.motion(original_motion,*args,**kwargs)
            self.robot_client.motion=owned_motion
        previous_arrival_calibration=getattr(self.behavior_manager,'marvin_apriltag_calibration',None)
        if operator_arrival:
            self.behavior_manager.marvin_apriltag_calibration=dict(previous_arrival_calibration or {},
                operator_arrival_reference=operator_profile)
            self.behavior_manager._marvin_apriltag_observer=None
        previous_observe=getattr(self.behavior_manager,'_observe_marvin_apriltag',None)
        if cooperative and acquisition_gate is not None:
            comparison_run=fleet.job
            def compared_observe(*args,**kwargs):
                value=previous_observe(*args,**kwargs)
                comparison_run.compare_observation(self.robot_id,mission,value.get('preview_result')or{})
                return value
            self.behavior_manager._observe_marvin_apriltag=compared_observe
        previous_camera_sink=getattr(self.behavior_manager,'marvin_diagnostic_observer',None)
        if cooperative:
            def camera_evidence(kind,metadata):
                self._retain_marvin_diagnostic('record_evidence',kind,dict(metadata,
                    mission_id=mission.mission_id,child_mission_id=mission.mission_id,
                    parent_mission_id=mission.parent_mission_id,robot_id=self.robot_id))
            self.behavior_manager.marvin_diagnostic_observer=camera_evidence
        independent_demo = (cooperative and getattr(fleet.job,'coordination_mode',None) in ('independent_apriltag','leader_follower'))
        if (solo or independent_demo) and mission.target == 'marvin' and mission.marvin_target_mode == 'apriltag':
            self._marvin_native_collision_protected = False
        follower_demo=bool(cooperative and fleet.job.coordination_mode=='leader_follower'
            and getattr(mission,'cooperative_target_kind',None)=='leader_homing'
            and self.robot_id==fleet.job.follower
            and {fleet.job.leader,fleet.job.follower}=={'mayday','jackie'}
            and fleet.job.parent.target=='marvin' and fleet.job.parent.robot_id=='both')
        if follower_demo:
            self._marvin_native_collision_protected=False
        try:
            if cooperative and acquisition_gate is not None:
                comparison_run.search_ready[self.robot_id].set()
                comparison_run.election_changed.set()
            if cooperative and getattr(mission,'cooperative_target_kind',None)=='audio_wait':
                proof=self._marvin_cooperative_final_stop()
                result=dict(ok=proof.get('ok')is True,completed=True,state='STATIONARY_STOP_VERIFIED',
                    stop_result=proof,actions_executed=0,translation_authorized=False)
            elif cooperative and getattr(mission,'cooperative_target_kind',None)=='leader_homing':
                if (mission.cooperative_leader_id != fleet.job.leader or self.robot_id != fleet.job.follower
                        or mission.target != fleet.job.leader or fleet.job.children.get((self.robot_id,'join')) is not mission):
                    return dict(ok=False,state='OWNERSHIP_REJECTED',reason='leader_homing_child_identity_mismatch')
                from cooperative_leader_vision import run_homing_child
                result = run_homing_child(self,mission,fleet.job,lease)
                if follower_demo:
                    result=dict(result,lidar_mode='display_only',
                        motion_safety_authority='native_bounded_command_and_verified_STOP')
            elif cooperative and getattr(mission,'cooperative_target_kind',None)=='yellow_leader':
                if (mission.cooperative_leader_id != fleet.job.leader
                        or self.robot_id != fleet.job.follower or mission.target != fleet.job.leader):
                    return dict(ok=False,state='OWNERSHIP_REJECTED',reason='leader_visual_child_identity_mismatch')
                from cooperative_leader_vision import run_leader_child
                result = run_leader_child(self,mission,fleet.job,lease)
            else:
                result = self._execute_normal_marvin_find_mission(
                    mission, control_generation=self._control_generation)
            if self._marvin_native_collision_protected:
                result = dict(result, lidar_mode='collision_protected', motion_safety_authority='robot_bridge')
            if solo:
                return dict(result, robot_id=self.robot_id)
            return dict(result, robot_id=self.robot_id, child_mission_id=mission.mission_id,
                        parent_mission_id=mission.parent_mission_id)
        finally:
            self.behavior_manager.cooperative_camera_acquisition=previous_camera_acquisition
            if operator_arrival:
                self.behavior_manager.marvin_apriltag_calibration=previous_arrival_calibration
                self.behavior_manager._marvin_apriltag_observer=None
            if previous_observe is not None:
                self.behavior_manager._observe_marvin_apriltag=previous_observe
            self.behavior_manager.marvin_diagnostic_observer=previous_camera_sink
            if completion is not None:
                self.robot_client.motion = original_motion
                self._marvin_cooperative_final_stop = None
                self._marvin_cooperative_step_stop = None
                self._cooperative_binding = None
            self._marvin_native_collision_protected = previous_collision_policy
            self.lease = lambda: False
            self._behavior_execution_generation = None
            self._behavior_execution_thread_id = None
            self.world_model.update_robot_state(mission=None, runtime_state='IDLE')

    def _marvin_interruption_stationary(self, bridge, interruption, **kwargs):
        binding = getattr(self, '_cooperative_binding', None)
        if binding and any((bridge.get('guarded_controller') or {}).get(key) != value
                for key,value in binding.items()):
            diagnostics=kwargs.get('diagnostics')
            if diagnostics is None:diagnostics={}
            diagnostics['cooperative_expected_binding']=dict(binding)
            # Missing status is not proof of a changed controller. Preserve
            # the rejected response/error as well as the expected identity;
            # the existing refusal remains False, with no extra status read.
            return self._record_marvin_stationary_refusal('cooperative.controller_binding',
                bridge,interruption,kwargs.get('interlock_status'),diagnostics)
        return super()._marvin_interruption_stationary(bridge, interruption, **kwargs)

    def retire_cooperative_search(self, mission_id):
        completion = getattr(self, '_cooperative_completion', None)
        if completion is None or completion.mission.mission_id != mission_id:
            return dict(ok=False, reason='cooperative_search_child_not_current')
        return completion.stop_proof(retire=True)

    def start_sensing(self):
        self._start_lidar()
        if self.forward_interlock is not None:
            self.forward_interlock.start()
        # No robot-side ROS process is started. Yaw is diagnostic only.

    def shutdown_sensing(self):
        self.lease = lambda: False
        self._stop_lidar()
        if self.forward_interlock is not None:
            self.forward_interlock.stop()
