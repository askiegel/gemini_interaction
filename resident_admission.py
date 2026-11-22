"""Existing mission admission over resident Bridge ownership operations; no SSH/ROS."""
import copy,threading,time,math,uuid
from pathlib import Path

KEY_FILE=Path('/home/tkieg/robot_services/cognitive_deployed/.secrets/jackie-ownership.key')

class OwnershipTransportTimeout(OSError):
    """Unanswered renew; no ownership acknowledgment or permission is implied."""

class ResidentAdmission:
    def __init__(self,attempt,token,record,*,client,mission_id,current,key=None,state_lock=None):
        self.attempt=attempt;self.token=token;self.record=record;self.client=client
        self.mission_id=mission_id;self.current=current
        self.key=key if key is not None else KEY_FILE.read_text().strip()
        self.ready=threading.Event();self.closed=threading.Event();self.closing=threading.Event()
        self.lock=threading.RLock();self.payload=None;self.final=None;self.error=None;self.worker=None
        self.state_lock=state_lock or threading.RLock()
        self.owner_generation=None
        # One owner-scoped RPC, independent caller waits, and conservative local
        # proof bounds. Neither a pending request nor an ACK receipt extends TTL.
        self._renewal_epoch=0;self._renewal_sequence=0;self._renewal_op=None
        self._renewal_ack=None;self._ownership_deadline=None
        self._renewal_recovery_required=False;self._renewal_hard_error=None
        self._renewal_recovery_deadline=None
        self._reverification_calls=0
        self._renewal_condition=threading.Condition(self.lock)

    def _call(self,operation,payload=None,*,timeout=None,diagnostics=None,deadline=None):
        body=dict(payload if payload is not None else self.payload,operation=operation)
        if diagnostics is not None:
            result=self.client.ownership_prepare(body,self.key,timeout=timeout,
                diagnostics=diagnostics,deadline=deadline)
        else:
            result=(self.client.ownership_prepare(body,self.key) if timeout is None else
                self.client.ownership_prepare(body,self.key,timeout=timeout))
        if not isinstance(result,dict)or result.get('ok')is not True:
            reason=(result or{}).get('reason')or(result or{}).get('error')or'ownership_response_unverified'
            if (operation=='renew'and isinstance(result,dict)
                    and result.get('error')=='bridge_response_timeout'
                    and result.get('response_origin')=='transport_uncertain'
                    and result.get('delivery_uncertain')is True
                    and result.get('evidence_valid')is False):
                raise OwnershipTransportTimeout(str(reason))
            raise OSError(str(reason))
        return result

    def prepare(self):
        try:
            if self.closing.is_set()or not self.current():raise OSError('Mission authorization revoked before preparation')
            status=self.client.status();binding=status.get('ownership_admission')or{}
            if (status.get('robot_id')!='jackie'or binding.get('robot_id')!='jackie'
                    or binding.get('protocol_version')!=1 or not binding.get('controller_session')):
                raise OSError('Jackie resident ownership identity/currentness unverified')
            body={k:binding[k]for k in('robot_id','boot_id','instance_id','generation','bridge_epoch','controller_session')}
            body.update(mission_id=self.mission_id,attempt_id=self.attempt,token=self.token)
            with self.lock:
                if self.closing.is_set():raise OSError('Mission authorization revoked before preparation')
                self.payload=body
            if not self.current():raise OSError('Mission authorization revoked before preparation')
            prepare_started=time.monotonic()
            result=self._call('prepare')
            prepare_received=time.monotonic()
            # Follow Runtime -> admission lock order, also used by STOP.
            with self.state_lock:
                if not self.current():raise OSError('Mission authorization revoked during preparation')
                with self.lock:
                    if self.closing.is_set():raise OSError('Mission authorization revoked during preparation')
                    lease=result.get('commissioning_admission')or{}
                    if (result.get('motion_admission')!='ENABLED'or lease.get('attempt_id')!=self.attempt or lease.get('active')is not True
                            or result.get('controller_session')!=body['controller_session']or result.get('bridge_epoch')!=body['bridge_epoch']):
                        raise OSError('Resident preparation did not establish the owned admission')
                    self.ready.set()
                    self.owner_generation=lease.get('generation')
                    self._validate_ack(result,self.owner_generation)
                    self._ownership_deadline=prepare_started+720.
                    self._accept_ack(result,prepare_started,prepare_received,
                        operation_id=uuid.uuid4().hex,sequence=0,purpose='prepare')
            self.record(dict(type='ready',resident=True,attempt_id=self.attempt,mission_id=self.mission_id,status=result))
        except Exception as exc:
            self.error=str(exc);self.cancel();raise

    def _scope(self):
        p=self.payload or {}
        return tuple(p.get(k)for k in ('robot_id','boot_id','instance_id','generation',
            'bridge_epoch','controller_session','mission_id','attempt_id','token'))+(self.owner_generation,)

    @staticmethod
    def _validate_ack(result,generation):
        lease=result.get('commissioning_admission')or{}
        remaining=lease.get('remaining_seconds')
        if (result.get('ok')is not True or result.get('motion_admission')!='ENABLED'
                or lease.get('active')is not True or lease.get('state')!='ACTIVE'
                or type(generation)is not int or type(lease.get('generation'))is not int
                or lease['generation']!=generation
                or type(remaining)not in(int,float)or not math.isfinite(remaining)
                or not 0<remaining<=720.):
            raise OSError('ownership_reverification_ack_unverified')

    def _accept_ack(self,result,started,received,*,operation_id,sequence,purpose):
        # Caller holds state_lock -> admission lock. Bridge remaining is relative
        # to server evaluation AFTER request start: start+remaining is conservative
        # without subtracting clocks or granting receipt+TTL authority.
        self._validate_ack(result,self.owner_generation)
        lease=result['commissioning_admission']
        if (lease.get('attempt_id')!=self.attempt
                or any(k in result and result[k]!=(self.payload or{}).get(k)
                    for k in('robot_id','controller_session','bridge_epoch'))):
            raise OSError('ownership_reverification_ack_unverified')
        if received>=started+2.:raise OwnershipTransportTimeout('ownership_ack_not_current')
        absolute=min(self._ownership_deadline,started+lease['remaining_seconds'])
        until=min(started+2.,absolute)
        if received>=until:raise OwnershipTransportTimeout('ownership_ack_not_current')
        self._ownership_deadline=absolute
        self._renewal_ack=dict(operation_id=operation_id,sequence=sequence,
            epoch=self._renewal_epoch,scope=self._scope(),purpose=purpose,
            request_started_monotonic=started,response_received_monotonic=received,
            confirmed_until_monotonic=until,absolute_deadline_monotonic=absolute,
            lease={k:lease[k]for k in('active','state','attempt_id','generation','remaining_seconds')},
            owner_session_match=True,validated=True)
        if purpose=='reverify':
            self._renewal_recovery_required=False;self._renewal_recovery_deadline=None

    def _uncertain(self,now):
        self._renewal_recovery_required=True
        if self._renewal_recovery_deadline is None:
            ack=self._renewal_ack
            first=min(now,ack['confirmed_until_monotonic'])if ack else now
            self._renewal_recovery_deadline=min(first+self.client.timeout,
                self._ownership_deadline if self._ownership_deadline is not None else first)

    def renewal_current(self):
        with self.lock:
            ack=self._renewal_ack;now=time.monotonic()
            bound=bool(ack and ack['epoch']==self._renewal_epoch and ack['scope']==self._scope()
                and self.ready.is_set()and not self.closing.is_set()and not self.closed.is_set())
            if bound and now>=ack['confirmed_until_monotonic']:self._uncertain(now)
            valid=bool(bound and not self._renewal_hard_error
                and not self._renewal_recovery_required and now<ack['confirmed_until_monotonic'])
        return valid and self.current()

    def recovery_deadline(self,deadline):
        with self.lock:
            if self._renewal_hard_error:raise self._renewal_hard_error
            self._uncertain(time.monotonic())
            return min(deadline,self._renewal_recovery_deadline)

    def renewal_evidence(self):
        with self.lock:
            ack=self._renewal_ack
            fields=('operation_id','sequence','purpose','request_started_monotonic',
                'response_received_monotonic','confirmed_until_monotonic',
                'absolute_deadline_monotonic','lease','owner_session_match','validated')
            return dict(ack={k:copy.deepcopy(ack[k])for k in fields}if ack else None,
                pending=bool(self._renewal_op and not self._renewal_op['done'].is_set()),
                recovery_required=self._renewal_recovery_required,
                recovery_deadline_monotonic=self._renewal_recovery_deadline)

    def _renew_worker(self,op):
        result=None;error=None;trace=dict(operation_id=op['id'])
        try:
            result=self._call('renew',op['payload'],timeout=op['deadline']-op['started'],
                diagnostics=trace,deadline=op['deadline'])
        except (OSError,ValueError)as exc:error=exc
        except Exception:error=OSError('ownership_response_unverified')
        received=time.monotonic()
        # No I/O while holding either lock. STOP/cancel increments the fence and
        # wakes waiters immediately; it never joins this RPC worker.
        with self.state_lock:
            current=self.current()
            with self._renewal_condition:
                matches=bool(current and not self.closing.is_set()and not self.closed.is_set()
                    and self.ready.is_set()and op['epoch']==self._renewal_epoch
                    and op['scope']==self._scope()and self._renewal_op is op)
                if not matches:error=OSError('ownership_renewal_cancelled_or_owner_changed')
                elif received>=op['deadline']and(error is None or isinstance(error,OwnershipTransportTimeout)):
                    error=OwnershipTransportTimeout('ownership_renewal_operation_deadline')
                if matches and error is None:
                    try:self._accept_ack(result,op['started'],received,
                        operation_id=op['id'],sequence=op['sequence'],purpose=op['purpose'])
                    except (OSError,ValueError)as exc:error=exc
                if matches and error is not None:
                    self._uncertain(received)
                    if not isinstance(error,OwnershipTransportTimeout):self._renewal_hard_error=error
                op.update(result=result,error=error,received=received,diagnostics=trace,
                    ack=copy.deepcopy(self._renewal_ack)if matches and error is None else None)
                op['done'].set();self._renewal_condition.notify_all()
        # Credential-free request correlation, not a native/STOP certificate.
        row=dict(type='ownership_renewal',operation_id=op['id'],sequence=op['sequence'],
            purpose=op['purpose'],mission_id=self.mission_id,attempt_id=self.attempt,
            request_started_monotonic=op['started'],response_received_monotonic=received,
            deadline_monotonic=op['deadline'],owner_session_match=matches,
            validated=matches and error is None,error_type=type(error).__name__ if error else None,
            error_code=(str(error) if error and len(str(error))<=96
                and all(c.isalnum()or c in'_.:-'for c in str(error))else None),
            scope={k:op['payload'].get(k)for k in('robot_id','boot_id','instance_id','generation',
                'bridge_epoch','controller_session')},transport=trace,
            lease=copy.deepcopy(op['ack']['lease'])if op['ack']else None)
        try:self.record(row)
        except Exception:pass  # Presentation cannot hold STOP or grant authority.

    def _renew_operation(self,*,recovery=False,maintenance=False):
        # No request is launched with unverified owner state. A reverify call is
        # made only by the existing STOP-gated recovery, never motion dispatch.
        with self._renewal_condition:
            if self.closing.is_set()or self.closed.is_set():raise OSError('Resident admission closing')
            if self._renewal_hard_error:raise self._renewal_hard_error
            if not self.ready.is_set()or type(self.owner_generation)is not int:
                raise OSError('ownership_reverification_not_current')
            pending=self._renewal_op
            if pending is not None and not pending['done'].is_set():return pending
            now=time.monotonic()
            if self._renewal_ack and self._renewal_ack['scope']!=self._scope():
                raise OSError('ownership_renewal_owner_changed')
            if not recovery and (not self._renewal_ack
                    or now>=self._renewal_ack['confirmed_until_monotonic']
                    or self._renewal_recovery_required and not maintenance):
                self._uncertain(now);raise OwnershipTransportTimeout('ownership_confirmed_validity_exhausted')
            # _accept_ack cannot use a reply at or after start+2s. Do not let
            # an already unusable RPC hold the single-flight renewal slot
            # while the existing STOP-gated reverify is ready to proceed.
            end=min(now+self.client.timeout,now+2.,self._ownership_deadline)
            if end<=now:raise OSError('ownership_absolute_deadline_exhausted')
            self._renewal_sequence+=1
            op=dict(id=uuid.uuid4().hex,sequence=self._renewal_sequence,epoch=self._renewal_epoch,
                scope=self._scope(),payload=copy.deepcopy(self.payload),started=now,deadline=end,
                purpose='reverify'if recovery else'renew',done=threading.Event(),result=None,error=None)
            self._renewal_op=op
            threading.Thread(target=self._renew_worker,args=(op,),name='resident-owner-renewal',daemon=True).start()
            return op

    def _wait_renewal(self,op,deadline,*,recovery=False):
        while True:
            if not self.current():raise OSError('ownership_renewal_cancelled_or_owner_changed')
            with self._renewal_condition:
                if (self.closing.is_set()or self.closed.is_set()or op['epoch']!=self._renewal_epoch
                        or op['scope']!=self._scope()):
                    raise OSError('ownership_renewal_cancelled_or_owner_changed')
                now=time.monotonic()
                end=deadline
                if not recovery and self._renewal_ack:
                    end=min(end,self._renewal_ack['confirmed_until_monotonic'])
                if op['done'].is_set():
                    if op['error']is not None:raise op['error']
                    if now>=deadline:raise OwnershipTransportTimeout('ownership_renewal_wait_deadline')
                    return copy.deepcopy(op['result'])
                if now>=end:
                    if self._renewal_ack and now>=self._renewal_ack['confirmed_until_monotonic']:self._uncertain(now)
                    # A caller deadline never cancels or poisons the shared RPC.
                    raise OwnershipTransportTimeout('ownership_renewal_wait_deadline')
                self._renewal_condition.wait(min(.05,end-now))

    def keepalive(self,*,deadline=None):
        with self.lock:
            if self.closing.is_set():raise ValueError('Resident admission closing')
            if not self.ready.is_set():return None
        if not self.current():raise OSError('ownership_renewal_cancelled_or_owner_changed')
        end=time.monotonic()+self.client.timeout if deadline is None else deadline
        if time.monotonic()>=end:raise OwnershipTransportTimeout('ownership_renewal_wait_deadline')
        return self._wait_renewal(self._renew_operation(),end)

    def maintain_renewal(self):
        """Keep the SAME still-current owner alive; grant no motion/recovery proof.

        Only the existing lease monitor calls this during its ticket wait. A
        pending RPC remains single-flight; an expired ACK cannot start a new
        request. Bridge native-currentness/owner checks remain authoritative.
        """
        if not self.current():raise OSError('ownership_renewal_cancelled_or_owner_changed')
        with self._renewal_condition:
            # Once current STOP proof permits reverify, let it drain the old
            # RPC and own the post-STOP transaction without a scheduling race.
            if self._reverification_calls:return None
            op=self._renew_operation(maintenance=True)
            return op['started'] # Scheduling metadata, never an ACK/authority.

    def ensure_current(self,*,deadline):
        if time.monotonic()>=deadline:raise OwnershipTransportTimeout('ownership_renewal_wait_deadline')
        if self.renewal_current():
            # Still requires fresh native/ownership/STOP proof at the handoff.
            return self.renewal_evidence()
        return self.keepalive(deadline=deadline)

    def ownership_matches(self,status):
        """Fresh status is validated by the caller; this checks the owned binding."""
        with self.lock:
            p=copy.deepcopy(self.payload);generation=self.owner_generation
            if (not p or type(generation)is not int or not self.ready.is_set()
                    or self.closing.is_set()or self.closed.is_set()):return False
        binding=status.get('ownership_admission')or{}
        lease=status.get('commissioning_admission')or{}
        return bool(status.get('robot_id')=='jackie'
            and type(binding.get('protocol_version'))is int and binding['protocol_version']==1
            and all(binding.get(k)==p[k]for k in('robot_id','boot_id','instance_id','bridge_epoch','controller_session'))
            and type(binding.get('generation'))is int and binding['generation']==generation and binding.get('state')=='ACTIVE'
            and status.get('motion_admission')=='ENABLED'and lease.get('active')is True
            and lease.get('attempt_id')==self.attempt
            and type(lease.get('generation'))is int and lease['generation']==generation)

    def reverify(self,*,timeout):
        deadline=time.monotonic()+timeout
        if timeout<=0:raise OwnershipTransportTimeout('ownership_reverification_deadline')
        if not self.current():raise OSError('ownership_reverification_not_current')
        with self._renewal_condition:self._reverification_calls+=1
        try:
            with self.lock:pending=self._renewal_op
            # Drain a pre-pause RPC without overlapping it. Its uncertain outcome
            # cannot substitute for the one new post-STOP verification transaction.
            if pending is not None and not pending['done'].is_set()and pending['purpose']!='reverify':
                try:self._wait_renewal(pending,deadline,recovery=True)
                except OwnershipTransportTimeout:
                    if not pending['done'].is_set():raise
            op=self._renew_operation(recovery=True)
            result=self._wait_renewal(op,deadline,recovery=True)
            if not self.renewal_current():raise OSError('ownership_reverification_ack_unverified')
            return result
        finally:
            with self._renewal_condition:
                self._reverification_calls-=1
                self._renewal_condition.notify_all()

    def _release(self):
        try:
            with self.lock:payload=copy.deepcopy(self.payload)
            result=(self._call('release',payload)if payload is not None else
                dict(ok=True,admission_disabled=True,stop_result=None,reason='preparation_not_sent'))
            if result.get('admission_disabled')is not True:raise OSError('Resident admission revocation unverified')
            self.final=dict(result,type='closed',resident=True,attempt_id=self.attempt,mission_id=self.mission_id)
            self.record(self.final)
        except Exception as exc:self.error=str(exc)
        finally:self.closed.set()

    def cancel(self):
        with self.lock:
            if self.closing.is_set():return
            self.closing.set()
            self.ready.clear()
            self._renewal_epoch+=1;self._renewal_ack=None
            self._renewal_condition.notify_all()
            self.worker=threading.Thread(target=self._release,name='jackie-resident-revoke',daemon=True)
            self.worker.start()

    def finish(self):
        self.cancel();self.closed.wait(4.)
        if self.final is None or self.final.get('admission_disabled')is not True:
            # One final scoped cleanup operation; never a motion/preparation retry.
            self._release()
        if not self.final or self.final.get('admission_disabled')is not True:
            raise RuntimeError('Resident admission cleanup unverified: '+str(self.error))
        return self.final
