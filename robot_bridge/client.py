import json
import math
import time
import urllib.request
import uuid
import urllib.error
import http.client

from robot_bridge.http_response import (
    MAX_ERROR_BODY_BYTES, decode_error_body, server_error, transport_error, completed_response,
)

LOCAL_FORWARD_TIMEOUT_SECONDS = 120.0
# HTTP response budget only: 277b4823 lost a verified STOP behind its 3s wait.
# Native command, ACK, STOP and ownership deadlines are independent/unchanged.
SUPERVISED_BOUNDED_RESPONSE_SECONDS = 4.0





class RobotBridgeClient:
    @staticmethod
    def certified_pre_http_refusal(result):
        """Recognize only a negative certificate from the local HTTP boundary."""
        if not isinstance(result, dict):
            return None
        certificate = result.get("pre_dispatch_refusal")
        if (result.get("response_origin") == "local_pre_http_refusal"
                and result.get("ok") is False and result.get("forwarded") is False
                and result.get("transport_attempted") is False and result.get("delivery_uncertain") is False
                and "http_status" not in result and result.get("http_response_received") is not True
                and isinstance(certificate, dict) and type(certificate.get("version")) is int
                and certificate["version"] == 1 and certificate.get("transport_boundary") == "before_POST_motion"
                and certificate.get("forwarded") is False
                and certificate.get("transport_attempted") is False and certificate.get("delivery_uncertain") is False
                and isinstance(certificate.get("reason"), str) and certificate["reason"]
                and certificate["reason"] == result.get("error")):
            return certificate
        return None

    @staticmethod
    def _pre_transport_guard_rejection(guard):
        """Negative dispatch certificate, issued only before the HTTP call.

        A boolean callback stays the admission boundary. Its bounded decision
        explains a refusal; it never changes that admission or grants authority.
        """
        fields = {
            "reason", "guard_stage", "evaluation_monotonic_seconds",
            "control_generation_current", "motion_owner_current",
            "mission_context_current", "watchdog_not_exhausted", "action_fits_deadline",
            "source_stamp", "source_receipt_monotonic_seconds", "source_age_seconds", "source_fresh",
            "producer_session", "acquisition_sequence", "local_selection_accepted",
            "local_evaluation_monotonic_seconds",
            "local_selection_reason", "local_safety_permitted", "local_safety_reason",
            "interlock_permitted", "interlock_reason",
            "requested_action_type", "requested_direction", "final_selected_action_type",
            "final_selected_direction", "planning_lidar_sequence", "final_jit_lidar_sequence",
            "selection_rejection_class",
        }
        decision = getattr(guard, "decision", None)
        certificate = {}
        if isinstance(decision, dict):
            for key in fields:
                value = decision.get(key)
                if value is None or type(value) in (bool, int):
                    certificate[key] = value
                elif type(value) is float and math.isfinite(value):
                    certificate[key] = value
                elif type(value) is str:
                    certificate[key] = value[:160]
        certificate.setdefault("reason", "UNKNOWN_FINAL_GUARD_FAILURE")
        if not certificate.get("reason"):
            certificate["reason"] = "UNKNOWN_FINAL_GUARD_FAILURE"
        certificate.update(version=1, transport_boundary="before_POST_motion",
            transport_boundary_monotonic_seconds=time.monotonic(),
            transport_attempted=False, delivery_uncertain=False)
        return certificate

    def __init__(
        self,
        base_url=None,
        timeout=3.0,
        config_manager=None,
        forward_interlock=None,
    ):
        if base_url is not None:
            self.config_manager = config_manager
            resolved_url = base_url
        else:
            if config_manager is None:
                from config.config_manager import (
                    ConfigurationManager,
                )

                config_manager = (
                    ConfigurationManager()
                )

            self.config_manager = config_manager
            resolved_url = (
                self.config_manager.robot_bridge_url
            )
        self.base_url = resolved_url.rstrip("/")
        self.timeout = timeout
        self.forward_interlock = forward_interlock
        from robot_bridge.status_observation import StatusObservations
        self._find_marvin_observations = StatusObservations()
        # Warm the metadata-only worker outside the verification window.
        from robot_bridge import status_timing
        try: self._status_timing_collector = status_timing.client_collector()
        except Exception: self._status_timing_collector = None

    @staticmethod
    def _admission_refusal_evidence(body, request_id):
        if (not isinstance(body,dict) or body.get('ok')is not False
                or body.get('accepted')is not False or body.get('motion_admission')!='DISABLED'
                or body.get('reason')!='mission_authority_required' or not request_id):
            return None
        raw=body.get('ownership_admission_refusal')
        reasons={'owner_absent','owner_not_active','lease_expired','heartbeat_expired',
            'lease_clock_invalid','native_evidence_invalid','native_evidence_unavailable',
            'owner_identity_mismatch','owner_token_mismatch'}
        if (not isinstance(raw,dict) or type(raw.get('version'))is not int or raw['version']!=1
                or raw.get('gate')!='reject_uncommissioned_control'
                or raw.get('request_id')!=request_id or raw.get('method')!='POST'
                or raw.get('path')!='/motion' or raw.get('robot_id')!='jackie'
                or type(raw.get('domain_id'))is not int or raw['domain_id']!=43 or raw.get('source_service')!='mini_pupper_robot_bridge'
                or raw.get('native_dispatch_attempted')is not False
                or raw.get('reason_code')not in reasons):
            return None
        import re
        if any(not isinstance(raw.get(k),str) or not re.fullmatch('[A-Za-z0-9_-]{1,64}',raw[k])
                for k in ('bridge_epoch','bridge_boot_id','bridge_instance_id')):return None
        top={'version','gate','robot_id','domain_id','source_service','bridge_epoch','bridge_boot_id',
            'bridge_instance_id','request_id','method','path','native_dispatch_attempted','diagnostic_only',
            'identity_match','controller_session_match','bridge_epoch_match','token_match','refused_at_ns',
            'failed_predicate','reason_code','bridge_command_active','bridge_command_state_snapshot'}
        lease={'owner_present','lease_revision','state','active','mission_id','attempt_id',
            'owner_request_generation','expected_controller_session','expected_bridge_epoch',
            'lease_deadline_ns','lease_expired','last_owner_seen_ns','heartbeat_age_ns','heartbeat_expired',
            'last_renewal_accepted_ns','last_renewal_age_ns','accepted_renewal_sequence','renewal_ack_scope'}
        native={'available','evaluated_at_ns','received_ns','receipt_age_ns','source_age_ns',
            'failed_predicate','classification','evaluation_role','error_type'}
        sample={'protocol_version','host_boot_id','controller_session','bridge_epoch','evaluated_ns',
            'generation','sequence','active','gait_zero','linear_x','linear_y','angular_z',
            'last_operation','last_request_generation','last_request_sequence',
            'last_request_issued_ns','last_request_accepted'}
        def fields(value,names):
            if not isinstance(value,dict):return {}
            return {k:v for k,v in value.items()if k in names and
                (v is None or type(v)in(bool,int) or type(v)is float and math.isfinite(v)
                    or type(v)is str and len(v)<=160)}
        def source(value):
            out=fields(value,native)
            if isinstance(value,dict):out['sample']=fields(value.get('sample'),sample)
            return out
        out=fields(raw,top)
        for key in ('lease','lease_at_token_check'):out[key]=fields(raw.get(key),lease)
        out['native_evidence']=source(raw.get('native_evidence'))
        out['bridge_command_identity']=fields(raw.get('bridge_command_identity'),
            {'controller_session','bridge_epoch','generation','sequence','start_ns','deadline_ns'})
        transition=raw.get('last_authority_transition')or{}
        out['last_authority_transition']=dict(fields(transition,{'reason_code','observed_ns'}),
            lease=fields(transition.get('lease'),lease),
            native_evidence=source((transition.get('native_evidence')or{}).get('native_evidence')))
        out['scope_validated_locally']=True
        return out

    def configure_forward_interlock(self, interlock):
        self.forward_interlock = interlock

    def ownership_prepare(self,payload,key,*,timeout=None,diagnostics=None,deadline=None):
        return self._request('POST','/ownership/prepare',payload,ownership_key=key,timeout=timeout,
            ownership_trace=diagnostics,ownership_deadline=deadline)

    def _request(self, method, path, payload=None, timeout=None,ownership_key=None,diagnostic_trace=None,ownership_trace=None,ownership_deadline=None):
        from robot_bridge.status_timing import client_mark
        trace=diagnostic_trace if method=='GET' and path=='/status' else None
        client_mark(trace,'request_build_start')
        url = f"{self.base_url}{path}"

        data = None
        headers = {}
        if trace is not None:
            headers.update({'X-Mayday-Status-Probe':'1',
                'X-Mayday-Status-Client-ID':trace['client_request_id'],
                'X-Mayday-Status-Mission-ID':trace['mission_id']})
        if ownership_key is not None:
            if method!='POST'or path!='/ownership/prepare':raise ValueError('Ownership credential route invalid')
            headers['X-Jackie-Ownership-Key']=ownership_key
        token = getattr(self, '_jackie_commissioning_token', None)
        if token is not None and method == 'POST' and path in ('/motion','/cooperative/initial-stop'):
            headers['X-Jackie-Commissioning-Token'] = token

        admission_request_id=None
        if token is not None and method=='POST'and path=='/motion':
            admission_request_id=uuid.uuid4().hex
            headers['X-Jackie-Admission-Request-ID']=admission_request_id
        if payload is not None:
            data = json.dumps(payload).encode("utf-8")
            headers["Content-Type"] = "application/json"

        if ownership_trace is not None:
            if ownership_key is None or path!='/ownership/prepare':raise ValueError('Ownership diagnostic route invalid')
            ownership_trace.update(request_started_monotonic=time.monotonic(),stage='connect_or_headers')
            headers['X-Jackie-Ownership-Request-ID']=ownership_trace['operation_id']
        request = urllib.request.Request(
            url,
            data=data,
            headers=headers,
            method=method,
        )

        try:
            client_mark(trace,'http_open_start')
            request_timeout=self.timeout if timeout is None else timeout
            if ownership_deadline is not None:
                request_timeout=min(request_timeout,ownership_deadline-time.monotonic())
                if request_timeout<=0:raise TimeoutError('ownership_request_deadline')
            with urllib.request.urlopen(request, timeout=request_timeout) as response:
                client_mark(trace,'response_headers_received')
                if ownership_trace is not None:
                    ownership_trace.update(response_headers_received_monotonic=time.monotonic(),
                        http_status=response.status,stage='body')
                if trace is not None:
                    rid=response.headers.get('X-Mayday-Status-Request-ID')
                    import re
                    trace['bridge_request_id']=(rid if isinstance(rid,str)
                        and re.fullmatch(r'[A-Za-z0-9-]{1,96}',rid) else None)
                    trace['http_status']=response.status
                try:
                    if method=='POST' and path=='/cooperative/initial-stop':
                        from robot_bridge.http_response import initial_child_stop_response
                        return initial_child_stop_response(response.status,decode_error_body(response.read(MAX_ERROR_BODY_BYTES+1)),payload)
                    if method == "POST" and path == "/motion":
                        result = decode_error_body(response.read(MAX_ERROR_BODY_BYTES + 1))
                        # This client targets the native guarded bounded route.
                        # A legacy success without its command certificate cannot
                        # establish completion under Bridge-owned protection.
                        if payload.get('streaming')is True and isinstance(payload.get('guidance'),dict):
                            from robot_bridge.http_response import guided_active_response
                            return guided_active_response(response.status,result,payload)
                        return completed_response(response.status, result, payload)
                    client_mark(trace,'body_read_start')
                    if ownership_deadline is not None:
                        body=bytearray()
                        while True:
                            remaining=ownership_deadline-time.monotonic()
                            if remaining<=0:raise TimeoutError('ownership_body_deadline')
                            sock=getattr(getattr(getattr(response,'fp',None),'raw',None),'_sock',None)
                            if sock is not None:sock.settimeout(remaining)
                            read=getattr(response,'read1',None)
                            chunk=(read(min(4096,MAX_ERROR_BODY_BYTES+1-len(body)))if callable(read)
                                else response.read(MAX_ERROR_BODY_BYTES+1-len(body)))
                            body.extend(chunk)
                            if len(body)>MAX_ERROR_BODY_BYTES:raise ValueError('ownership_response_size_invalid')
                            if not chunk or not callable(read):break
                        if time.monotonic()>=ownership_deadline:raise TimeoutError('ownership_body_deadline')
                        body=bytes(body)
                    else:body=response.read()
                    if ownership_trace is not None:
                        ownership_trace.update(body_received_monotonic=time.monotonic(),stage='json')
                    client_mark(trace,'body_read_end')
                    client_mark(trace,'json_decode_start')
                    result=json.loads(body.decode("utf-8"))
                    client_mark(trace,'json_decode_end')
                    return result
                except (ValueError, UnicodeError, RecursionError):
                    result = server_error(response.status)
                    result.update(error="bridge_response_invalid", response_origin="server_protocol_error")
                    return result
                except (OSError, http.client.HTTPException) as exc:
                    result = transport_error(exc)
                    result.update(http_status=response.status, http_response_received=True,
                                  transport_attempted=None, delivery_uncertain=True,
                                  response_origin="transport_uncertain")
                    return result

        except urllib.error.HTTPError as exc:
            if ownership_trace is not None:
                ownership_trace.update(response_headers_received_monotonic=time.monotonic(),
                    http_status=exc.code,stage='refusal_body')
            try:
                body = decode_error_body(exc.read(MAX_ERROR_BODY_BYTES + 1))
            except (ValueError, UnicodeError, OSError, http.client.HTTPException, RecursionError):
                body = None
            finally:
                try:
                    exc.close()
                except OSError:
                    pass  # Closing an unreadable error stream grants no authority.
            if path=='/motion' and isinstance(payload,dict) and payload.get('streaming')is True and isinstance(payload.get('guidance'),dict):
                from robot_bridge.http_response import guided_active_response
                return guided_active_response(exc.code,body,payload)
            if path=='/cooperative/initial-stop':
                from robot_bridge.http_response import initial_child_stop_response
                return initial_child_stop_response(exc.code,body,payload)
            if path=='/safety/recover':
                from robot_bridge.http_response import stationary_recovery_error
                return stationary_recovery_error(exc.code,body,robot=(payload or {}).get('robot_id'))
            if ownership_key is not None and path=='/ownership/prepare':
                # Ownership errors are not bounded-motion certificates. Keep
                # their actual refusal without asserting motion/STOP evidence.
                reason=body.get('reason')or body.get('error')if isinstance(body,dict)else None
                if isinstance(body,dict)and body.get('ok')is False and isinstance(reason,str):
                    return dict(ok=False,reason=reason[:512],http_status=exc.code,
                        http_response_received=True,response_origin='ownership_refusal')
            result=server_error(exc.code, body, endpoint=path)
            if admission_request_id and exc.code==423:
                refusal=self._admission_refusal_evidence(body,admission_request_id)
                if refusal is not None:
                    result.update(ownership_admission_refusal=refusal,native_dispatch_excluded=True)
            return result

        except (urllib.error.URLError, OSError, http.client.HTTPException, ValueError, UnicodeError, RecursionError) as exc:
            return transport_error(exc)
        finally:
            if ownership_trace is not None:ownership_trace['request_completed_monotonic']=time.monotonic()

    def local_forward(self):
        return self._request("POST", "/local-motion/forward", {}, timeout=LOCAL_FORWARD_TIMEOUT_SECONDS)

    def status(self, *, timeout=None):
        if timeout is None:
            return self._request("GET", "/status")
        return self._request("GET", "/status", timeout=timeout)

    def find_marvin_status(self, *, timeout=None, context=None, observations=None):
        """One bounded GET, native progression and source age; no RTT cutoff."""
        limit = self.timeout if timeout is None else timeout
        started = time.monotonic()
        result = (self.verification_status(context=context, timeout=limit) if context is not None
                  else self.status(timeout=limit))
        received = time.monotonic()
        recorder = self._find_marvin_observations if observations is None else observations
        return recorder.record(result, started=started,
                                                     received=received, timeout=limit)

    def verification_status(self, *, context, timeout=None):
        """Same one GET, timeout and decoder; no authority from diagnostics."""
        from robot_bridge import status_timing
        try: trace=status_timing.client_trace(context)
        except Exception: trace=None
        result=self._request('GET','/status',timeout=timeout,diagnostic_trace=trace)
        try:
            status_timing.client_mark(trace,'request_complete')
            if trace is not None:
                g=(result.get('guarded_controller')or{}) if isinstance(result,dict) else {}
                trace['native']={}
                for k in status_timing._NATIVE_FIELDS:
                    if k not in g: continue
                    v=g[k]
                    trace['native'][k]=(v if v is None or type(v)is bool
                        or type(v)is int and v.bit_length()<=64
                        or type(v)is float and math.isfinite(v)
                        or type(v)is str and len(v)<=128 else None)
                if isinstance(result,dict): result=dict(result,_status_timing=trace)
                status_timing.client_mark(trace,'verification_return')
                self._status_timing_collector.submit(trace)
        except Exception: pass
        return result

    def initial_child_stop(self,payload,*,dispatch_guard):
        if not callable(dispatch_guard) or dispatch_guard()is not True:
            return dict(ok=False,reason='initial_stop_dispatch_preempted',transport_attempted=False,delivery_uncertain=False)
        return self._request('POST','/cooperative/initial-stop',payload)

    def stop(self):
        result = self._request("POST", "/stop")
        if self.forward_interlock is not None:
            self.forward_interlock.stop_active()
        return result

    def leader_clearance(self, yaw, *, maximum=None, lidar_policy=None):
        if lidar_policy not in (None, 'both_find_marvin_navigation'):
            return dict(ok=False, error='unsupported_lidar_policy')
        return self._request('GET', '/motion/leader-clearance?angular_z='+str(yaw)
            +('&maximum_seconds='+str(maximum)if maximum is not None else'')
            +('&lidar_policy='+lidar_policy if lidar_policy else ''))

    def motion(
        self,
        linear_x=0.0,
        angular_z=0.0,
        duration=0.25,
        streaming=False,
        watchdog_timeout=0.50,
        linear_y=0.0,
        dispatch_guard=None,
        native_collision_authority=False,
        supervised_apriltag_demo=False,
        supervised_apriltag_search=False,
        supervised_apriltag_alignment=False,
        supervised_cooperative_follower=False,
        supervised_leader_steering=False, steering_evidence=None,
        supervised_cooperative_positioning=False,
        lidar_policy=None,
    ):
        if lidar_policy is not None and (lidar_policy != 'both_find_marvin_navigation'
                or not native_collision_authority or streaming
                or not any((supervised_apriltag_demo, supervised_apriltag_search,
                    supervised_apriltag_alignment, supervised_cooperative_follower,
                    supervised_leader_steering, supervised_cooperative_positioning))):
            return dict(ok=False, forwarded=False, transport_attempted=False,
                delivery_uncertain=False, error='unsupported_lidar_policy_scope')
        if supervised_cooperative_positioning and (supervised_cooperative_follower or supervised_apriltag_demo
                or supervised_apriltag_search or supervised_apriltag_alignment or supervised_leader_steering
                or not native_collision_authority):
            return {"ok":False,"forwarded":False,"error":"positioning_requires_exclusive_native_context"}
        if supervised_leader_steering and (supervised_cooperative_follower or supervised_apriltag_demo
                or supervised_apriltag_search or supervised_apriltag_alignment or not native_collision_authority):
            return {"ok": False, "forwarded": False, "error": "leader_steering_requires_exclusive_native_context"}
        if steering_evidence is not None and not supervised_leader_steering:
            return {"ok": False, "forwarded": False, "error": "unexpected_steering_evidence"}
        if supervised_cooperative_follower and (supervised_apriltag_demo
                or supervised_apriltag_search or supervised_apriltag_alignment
                or not native_collision_authority):
            return {"ok": False, "forwarded": False, "error": "cooperative_follower_requires_exclusive_native_context"}
        if supervised_apriltag_alignment and (not supervised_apriltag_demo or supervised_apriltag_search):
            return {"ok": False, "forwarded": False, "error": "alignment_requires_exclusive_demo_context"}
        if supervised_apriltag_search and not supervised_apriltag_demo:
            return {"ok": False, "forwarded": False, "error": "search_requires_explicit_demo_context"}
        if supervised_apriltag_demo and not native_collision_authority:
            return {"ok": False, "forwarded": False, "error": "demo_requires_native_bounded_transport"}
        if native_collision_authority and (streaming or not callable(dispatch_guard)
                or self.forward_interlock is None or not self.forward_interlock.bridge_guarded_bounded):
            return {"ok": False, "forwarded": False, "error": "native_bounded_collision_guard_unavailable"}
        if isinstance(linear_y, bool):
            return {"ok": False, "forwarded": False, "error": "invalid_lateral_parameters"}
        try:
            linear_y = float(linear_y)
        except (TypeError, ValueError, OverflowError):
            return {"ok": False, "forwarded": False, "error": "invalid_lateral_parameters"}
        if not math.isfinite(linear_y):
            return {"ok": False, "forwarded": False, "error": "invalid_lateral_parameters"}
        try:
            linear_x = float(linear_x)
            angular_z = float(angular_z)
            duration = float(duration)
        except (TypeError, ValueError, OverflowError):
            return {"ok": False, "forwarded": False, "error": "invalid_motion_parameters"}
        payload = {
            "linear_x": linear_x,
            "angular_z": angular_z,
            "duration": float(duration),
        }
        if lidar_policy is not None:
            payload['lidar_policy'] = lidar_policy
        if supervised_cooperative_positioning:
            if (not all(math.isfinite(v)for v in(linear_x,linear_y,angular_z,duration))
                    or not 0<duration<=1. or (linear_x,linear_y,angular_z)not in
                        ((-.10,0.,0.),(0.,.08,0.),(0.,-.08,0.))):
                return {"ok":False,"forwarded":False,"error":"unsupported_follower_positioning"}
            payload['motion_context']='find_marvin_cooperative_follower_positioning'
        if supervised_leader_steering:
            if (not all(math.isfinite(v) for v in (linear_x, linear_y, angular_z, duration))
                    or linear_x != .15 or linear_y != 0 or abs(angular_z) > .20
                    or duration not in (.5, 1., 1.5) or not isinstance(steering_evidence, dict)):
                return {"ok": False, "forwarded": False, "error": "unsupported_leader_steering_command"}
            payload.update(motion_context='find_marvin_leader_steering_supervised',
                steering_evidence=dict(steering_evidence))
        if supervised_cooperative_follower:
            if (not all(math.isfinite(v) for v in (linear_x, linear_y, angular_z, duration))
                    or linear_y != 0 or not 0 < duration <= 1.5
                    or not ((linear_x == .15 and angular_z == 0 and 0<duration<=1.5)
                        or (linear_x == 0 and abs(angular_z) == .40 and duration <= 1.)
                        or (linear_x == 0 and abs(angular_z) in (.20, .80) and duration == 1.))):
                return {"ok": False, "forwarded": False, "error": "unsupported_cooperative_follower_command"}
            payload['motion_context'] = 'find_marvin_cooperative_follower_supervised'
        if supervised_apriltag_demo:
            if (not all(math.isfinite(v) for v in (linear_x, linear_y, angular_z, duration))
                    or not 0 < duration <= 1. or linear_y != 0
                    or not ((linear_x == 0 and abs(angular_z) == .40 and duration <= .50)
                        if supervised_apriltag_alignment else
                        (linear_x == 0 and angular_z in (.80, .60)) if supervised_apriltag_search else
                        ((linear_x == .15 and angular_z == 0)
                            or (linear_x == 0 and abs(angular_z) == .25)))):
                return {"ok": False, "forwarded": False, "error": "unsupported_demo_command"}
            payload['motion_context'] = ('find_marvin_apriltag_alignment_supervised'
                if supervised_apriltag_alignment else 'find_marvin_apriltag_search_supervised'
                if supervised_apriltag_search else 'find_marvin_apriltag_supervised')

        if linear_y:
            if (not all(math.isfinite(v) for v in (linear_x, angular_z, float(duration)))
                    or linear_x != 0 or angular_z != 0 or abs(linear_y) > 0.08
                    or not 0 < float(duration) <= 1.00):
                return {"ok": False, "forwarded": False, "error": "invalid_lateral_parameters"}
            readiness = self.status()
            readiness = readiness if isinstance(readiness, dict) else {}
            capabilities = readiness.get("motion_capabilities")
            capabilities = capabilities if isinstance(capabilities, dict) else {}
            if (readiness.get("ok") is not True or readiness.get("ros_ready") is not True
                    or readiness.get("status") != "READY" or capabilities.get("linear_y") is not True
                    or type(capabilities.get("max_linear_y")) not in (int, float)
                    or not math.isfinite(capabilities["max_linear_y"])
                    or capabilities["max_linear_y"] < abs(linear_y)):
                return {"ok": False, "forwarded": False, "error": "bridge_lateral_support_unavailable"}
            payload["linear_y"] = linear_y

        if streaming:
            payload.update(
                {
                    "streaming": True,
                    "watchdog_timeout": float(
                        watchdog_timeout
                    ),
                }
            )

        translation_guard = linear_x > 0 or linear_y != 0
        # Share the existing STOP/completion fence for every bounded command.
        # Reverse/rotation cannot bypass an old translation's unresolved STOP.
        bounded_owner_guard = (not streaming and self.forward_interlock is not None
                               and (linear_x != 0 or linear_y != 0 or angular_z != 0))
        if translation_guard or bounded_owner_guard:
            if not streaming:
                if not math.isfinite(angular_z) or (translation_guard and angular_z != 0.0 and not supervised_leader_steering):
                    return {
                        "ok": False,
                        "forwarded": False,
                        "error": "bounded_forward_requires_zero_angular",
                    }
                if not math.isfinite(float(duration)) or float(duration) <= 0.0:
                    return {
                        "ok": False,
                        "forwarded": False,
                        "error": "invalid_bounded_forward_duration",
                    }
            if self.forward_interlock is None:
                return {"ok": False, "forwarded": False, "error": "forward_interlock_not_configured"}
            interlock = self.forward_interlock
            try:
                generation = interlock.begin_positive_dispatch(streaming=streaming,
                    **({"native_collision_authority": True} if native_collision_authority else {}))
            except PermissionError as exc:
                certificate = dict(getattr(exc, "pre_dispatch_refusal", {}))
                certificate.setdefault("gate", "RobotBridgeClient.motion.begin_positive_dispatch")
                certificate.update(version=1, reason=str(exc), transport_boundary="before_POST_motion",
                    forwarded=False, transport_attempted=False, delivery_uncertain=False)
                return {"ok": False, "forwarded": False, "error": str(exc),
                    "transport_attempted": False, "delivery_uncertain": False,
                    "response_origin": "local_pre_http_refusal", "pre_dispatch_refusal": certificate}
            result = None
            transport_attempted = False
            try:
                if dispatch_guard is not None and dispatch_guard() is not True:
                    result = {"ok": False, "forwarded": False, "error": "motion_dispatch_preempted",
                        "transport_attempted": False, "delivery_uncertain": False,
                        "dispatch_guard_rejection": self._pre_transport_guard_rejection(dispatch_guard)}
                    return result
                transport_attempted = True
                response_budget = (max(self.timeout, SUPERVISED_BOUNDED_RESPONSE_SECONDS)
                    if not streaming and payload.get('lidar_policy') == 'both_find_marvin_navigation'
                    else self.timeout)
                result = self._request("POST", "/motion", payload, timeout=response_budget)
                return result
            finally:
                dispatch_valid = interlock.finalize_positive_dispatch(
                    generation,
                    result,
                    transport_attempted=transport_attempted,
                )
                if not streaming:
                    interlock.stop_active()
                    outcome_reader = getattr(
                        interlock,
                        "dispatch_outcome",
                        None,
                    )
                    outcome = (
                        outcome_reader(generation)
                        if dispatch_valid is False
                        and callable(outcome_reader)
                        else None
                    )
                    if dispatch_valid is False and transport_attempted and isinstance(result, dict):
                        transport_result = dict(result)
                        result.clear()
                        result.update(transport_result)
                        result.update({
                            "ok": False,
                            "forwarded": bool(
                                transport_result.get(
                                    "forwarded",
                                    True,
                                )
                            ),
                            "confirmed_forwarded": False,
                            "completed_progress_credit": False,
                            "transport_attempted": True,
                            "bounded_forward_invalidated": linear_x > 0 and linear_y == 0,
                            "bounded_lateral_invalidated": linear_y != 0,
                            "bounded_command_invalidated": bounded_owner_guard,
                            "interlock_stop_succeeded": (
                                isinstance(outcome, dict) and outcome.get("stop_succeeded") is True),
                            "interlock_dispatch_outcome": outcome,
                            "transport_result": transport_result,
                            "error": ("bounded_lateral_invalidated" if linear_y else
                                      "bounded_forward_invalidated" if linear_x > 0 else
                                      "bounded_command_invalidated"),
                            "reason": (
                                outcome.get("reason")
                                if isinstance(outcome, dict)
                                else "forward_interlock_invalidated"
                            ),
                        })

        result = self._request("POST", "/motion", payload)
        if self.forward_interlock is not None:
            self.forward_interlock.stop_active()
        return result

    def streaming_motion(
        self,
        linear_x=0.0,
        angular_z=0.0,
        watchdog_timeout=0.50,
        linear_y=0.0,
    ):
        """
        Refresh a continuous velocity command.

        The Robot Bridge republishes the command until another streaming
        update arrives, STOP is requested, or the deadman watchdog expires.
        """
        return self.motion(
            linear_x=linear_x,
            angular_z=angular_z,
            duration=0.25,
            streaming=True,
            watchdog_timeout=watchdog_timeout,
            linear_y=linear_y,
        )

    def move_forward(self, speed=0.10, seconds=1.0, *, dispatch_guard=None):
        return self.motion(
            linear_x=speed,
            angular_z=0.0,
            duration=seconds,
            **({"dispatch_guard": dispatch_guard} if dispatch_guard is not None else {}),
        )

    def move_backward(self, speed=0.10, seconds=1.0):
        return self.motion(
            linear_x=-abs(speed),
            angular_z=0.0,
            duration=seconds,
        )

    def turn_left(self, speed=0.5, seconds=1.0):
        return self.motion(
            linear_x=0.0,
            angular_z=abs(speed),
            duration=seconds,
        )

    def turn_right(self, speed=0.5, seconds=1.0):
        return self.motion(
            linear_x=0.0,
            angular_z=-abs(speed),
            duration=seconds,
        )

    def move_lateral(self, *, speed, seconds, dispatch_guard=None):
        """Same bounded Bridge transport and freshness watchdog as forward."""
        return self.motion(linear_x=0.0, linear_y=speed, angular_z=0.0, duration=seconds, dispatch_guard=dispatch_guard)
