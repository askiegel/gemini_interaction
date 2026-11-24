"""Additional finite, token-bound admission for one Jackie commissioning lease.
Native protocol, command limits, deadlines and STOP implementation are unchanged.
"""
import hmac,re,time,threading,uuid,json,copy,math,socket,sys
from collections import deque
from pathlib import Path
class TrialAdmission:
    def __init__(self,environment,boot_id,clock=time.monotonic_ns):
        self.resident=environment.get('JACKIE_RESIDENT_ADMISSION')=='1'
        self.lock=threading.RLock();self.boot=boot_id;self.instance=uuid.uuid4().hex
        self.generation=0;self.owner=None;self.key=None;self.last_authority_transition=None
        self._transition_events=deque(maxlen=32);self._first_invalidation=None
        self._transition_sequence=0;self._transition_dropped=0;self._journal_dropped=0
        if self.resident:
            if environment.get('ROS_DOMAIN_ID')!='43':raise ValueError('Jackie resident admission requires ROS43')
            self.key=Path(environment['JACKIE_OWNERSHIP_KEY_FILE']).read_text().strip()
            if not re.fullmatch('[a-f0-9]{64}',self.key):raise ValueError('Invalid Jackie ownership credential')
        self.clock=clock;self.attempt_id=environment.get('JACKIE_TRIAL_ID')
        self.token=environment.get('JACKIE_TRIAL_TOKEN','');self.deadline=0;self.valid=False
        if self.resident:
            # Legacy helper environment can never restore resident authority.
            self.attempt_id=None;self.token='';return
        if self.attempt_id is None:return
        try:
            self.deadline=int(environment['JACKIE_TRIAL_DEADLINE_NS'])
            self.valid=bool(re.fullmatch('[a-f0-9]{32}',self.attempt_id)
                and re.fullmatch('[a-f0-9]{64}',self.token)
                and environment.get('JACKIE_TRIAL_BOOT')==boot_id
                and 0<self.deadline-self.clock()<=720_000_000_000)
        except (KeyError,ValueError,TypeError):pass
    @staticmethod
    def _diagnostic_value(value,depth=0):
        # Only existing identity/timing/native-result fields. Never serialize a
        # payload, supplied credential, arbitrary exception or command token.
        keys=set(('owner_present lease_revision state active mission_id attempt_id '
            'owner_request_generation expected_controller_session expected_bridge_epoch '
            'lease_deadline_ns lease_expired last_owner_seen_ns heartbeat_age_ns '
            'heartbeat_expired last_renewal_accepted_ns last_renewal_age_ns '
            'accepted_renewal_sequence renewal_ack_scope lease native_evidence '
            'available classification failed_predicate identity_match evaluated_at_ns '
            'received_ns receipt_age_ns source_age_ns sample protocol_version host_boot_id '
            'controller_session bridge_epoch evaluated_ns generation sequence gait_zero '
            'linear_x linear_y angular_z last_operation last_request_generation '
            'last_request_sequence last_request_issued_ns last_request_accepted '
            'reason recorded_ns start_ns deadline_ns controller_acceptance ok '
            'controller_gait_zero recovery_state first_failure').split())
        if value is None or type(value)in(bool,int):return value
        if type(value)is float:return value if math.isfinite(value)else None
        if type(value)is str:return value[:160]
        if type(value)is dict and depth<5:
            return {k:TrialAdmission._diagnostic_value(v,depth+1)
                for k,v in value.items()if k in keys}
        return None

    def _record_transition(self,kind,reason,previous,new,*,lease=None,manager=None,result=None,origin=None):
        # Caller already owns the admission RLock. No native reads, foreign
        # locks, threads, files or blocking log writer on a STOP/control path.
        try:
            prior=self.last_authority_transition if kind=='invalidation'else None
            now=prior['observed_ns']if prior else self.clock()
            lease=copy.deepcopy(lease if lease is not None else self._lease_evidence(now))
            self._transition_sequence+=1
            caller=sys._getframe(2 if kind=='invalidation'else 1)
            event=dict(schema=1,event='ownership_transition',sequence=self._transition_sequence,
                kind=kind,observed_ns=now,robot_id='jackie',domain_id=43,
                bridge_boot_id=self.boot,bridge_instance_id=self.instance,
                mission_id=lease.get('mission_id'),attempt_id=lease.get('attempt_id'),
                ownership_generation=self.generation,previous_state=previous,new_state=new,
                reason_code=reason[:160],origin=origin,caller=caller.f_code.co_name,caller_line=caller.f_lineno,
                lease=self._diagnostic_value(lease),
                heartbeat_deadline_ns=(lease['last_owner_seen_ns']+2_000_000_000
                    if type(lease.get('last_owner_seen_ns'))is int else None),
                native_evidence=self._diagnostic_value(prior.get('native_evidence'))if prior else None,
                native_cached=self._diagnostic_value({k:getattr(manager,k,None)
                    for k in ('recovery_state','first_failure')}if manager is not None else None),
                stop_result=self._diagnostic_value(result))
            event['first_invalidation_sequence']=(self._first_invalidation or{}).get('sequence')
            message=json.dumps(event,separators=(',',':'),allow_nan=False).encode()
            if len(message)>8192:
                event=dict(event,native_evidence=None,native_cached=None,diagnostic_truncated=True)
            if kind=='invalidation'and lease.get('owner_present')and self._first_invalidation is None:
                event['first_invalidation_sequence']=event['sequence']
                self._first_invalidation=copy.deepcopy(event)
            if len(self._transition_events)==self._transition_events.maxlen:self._transition_dropped+=1
            self._transition_events.append(event)
            message=json.dumps(event,separators=(',',':'),allow_nan=False).encode()
            # Existing journald/syslog socket; bounded nonblocking datagram.
            # Congestion/failure drops logging, never delays or denies STOP.
            with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM|socket.SOCK_NONBLOCK)as log:
                log.sendto(b'<14>mayday-robot-bridge: OWNERSHIP_TRANSITION '+message,'/dev/log')
        except Exception:
            self._journal_dropped+=1

    def transition_diagnostics(self):
        with self.lock:
            return copy.deepcopy(dict(schema=1,diagnostic_only=True,capacity=32,
                first_invalidation=self._first_invalidation,recent=list(self._transition_events),
                overwritten_events=self._transition_dropped,journal_dropped=self._journal_dropped))

    def disabled(self,base_disabled):
        if self.resident:
            with self.lock:return not self._active()
        return bool(base_disabled or self.attempt_id is not None and
                    (not self.valid or self.clock()>=self.deadline))
    def accepts(self,path,token):
        if self.resident:
            with self.lock:
                return bool(path=='/motion'and self._active()and isinstance(token,str)
                    and hmac.compare_digest(token,self.owner['token']))
        return path=='/motion' and isinstance(token,str) and hmac.compare_digest(token,self.token)
    def snapshot(self,base_disabled):
        if self.resident:
            with self.lock:
                o=self.owner
                return dict(attempt_id=o['attempt_id']if o else None,active=self._active(),
                    remaining_seconds=max(0,(o['deadline']-self.clock())/1e9)if o else 0,
                    token_required=True,resident=True,state=o['state']if o else'IDLE',generation=self.generation)
        return {'attempt_id':self.attempt_id,'active':self.attempt_id is not None and not self.disabled(base_disabled),
                'remaining_seconds':max(0,(self.deadline-self.clock())/1e9) if self.valid else 0,
                'token_required':self.attempt_id is not None}

    def _active(self):
        return self._active_at(self.clock())

    def _active_at(self,now):
        o=self.owner
        return bool(o and o['state']=='ACTIVE'and now<o['deadline']and 0<=now-o['seen']<2_000_000_000)

    def _lease_evidence(self,now):
        o=self.owner
        return dict(owner_present=o is not None,lease_revision=self.generation,
            state=o['state']if o else'IDLE',active=self._active_at(now),
            mission_id=o['mission_id']if o else None,attempt_id=o['attempt_id']if o else None,
            owner_request_generation=o['generation']if o else None,
            expected_controller_session=o['controller_session']if o else None,
            expected_bridge_epoch=o['bridge_epoch']if o else None,
            lease_deadline_ns=o['deadline']if o else None,
            lease_expired=now>=o['deadline']if o else None,
            last_owner_seen_ns=o['seen']if o else None,
            heartbeat_age_ns=now-o['seen']if o else None,
            heartbeat_expired=now-o['seen']>=2_000_000_000 if o else None,
            last_renewal_accepted_ns=o.get('last_renewal_accepted_ns')if o else None,
            last_renewal_age_ns=now-o['last_renewal_accepted_ns']if o and o.get('last_renewal_accepted_ns')is not None else None,
            accepted_renewal_sequence=o.get('accepted_renewal_sequence',0)if o else None,
            renewal_ack_scope='Bridge accepted renew; client receipt is not established')

    def admission(self,manager,path,token,request_id=None,method="POST"):
        # This evaluates the original lease -> owner_current -> accepts gates
        # in the same order. Diagnostics never grant native or STOP authority.
        evidence=dict(version=1,gate='reject_uncommissioned_control',
            robot_id='jackie',domain_id=43,source_service='mini_pupper_robot_bridge',
            bridge_epoch=getattr(manager,'epoch',None),bridge_boot_id=self.boot,bridge_instance_id=self.instance,
            request_id=request_id if isinstance(request_id,str)and re.fullmatch('[a-f0-9]{32}',request_id)else None,
            method=method if method in('POST','PUT','DELETE','PATCH')else'unsupported',path=path if path in('/motion','/cooperative/initial-stop')else'unsupported',
            native_dispatch_attempted=False,diagnostic_only=True,
            identity_match=None,token_match=None,native_evidence=None)
        def refuse(predicate,reason):
            evidence.update(refused_at_ns=self.clock(),failed_predicate=predicate,reason_code=reason)
            if evidence['native_evidence']is None:
                # A lease rejection short-circuited the original native read.
                # Supplementary cache evidence cannot change that refusal.
                detail=dict(evaluation_role='supplemental_after_refusal')
                try:
                    if manager is None:
                        detail.update(available=False,classification='unavailable',failed_predicate='native.manager_present')
                    elif getattr(manager,'STATUS_EVIDENCE_VERSION',None)==1:
                        manager._status(diagnostics=detail)
                    else:
                        sample=manager._status()
                        detail.update(available=bool(sample),classification='valid'if sample else'unavailable',
                            failed_predicate=None if sample else'native.status_unavailable_unclassified')
                        if sample:
                            keys=('controller_session','bridge_epoch','generation','sequence','active','gait_zero',
                                'last_operation','last_request_generation','last_request_sequence','last_request_accepted')
                            detail['sample']={k:sample[k]for k in keys if k in sample}
                except Exception as exc:
                    detail.update(available=False,classification='unavailable',
                        failed_predicate='native.diagnostic_read_exception',error_type=type(exc).__name__)
                evidence['native_evidence']=detail
            current=getattr(manager,'current',None)
            evidence.setdefault('bridge_command_active',current is not None)
            evidence.setdefault('bridge_command_state_snapshot','best_effort_pointer_read')
            evidence['last_authority_transition']=self.last_authority_transition
            # Allowlisted snapshots only: no supplied token, key or credential hash.
            print('OWNERSHIP_ADMISSION_REFUSAL '+json.dumps(evidence,separators=(',',':'),allow_nan=False),flush=True)
            return False,evidence
        def lease_reason(row):
            if not row['owner_present']:return'owner_absent'
            if row['state']!='ACTIVE':return'owner_not_active'
            if row['lease_expired']:return'lease_expired'
            if row['heartbeat_expired']:return'heartbeat_expired'
            return'lease_clock_invalid'
        if method!='POST':return refuse('request.motion_method','unsupported_control_method')
        if path not in('/motion','/cooperative/initial-stop'):return refuse('request.motion_path','unsupported_control_path')
        with self.lock:
            lease=self._lease_evidence(self.clock());evidence['lease']=lease
            if not lease['active']:return refuse('owner.lease_active',lease_reason(lease))
            # owner_current has its own current lease check in the existing path.
            lease=self._lease_evidence(self.clock());evidence['lease']=lease
            if not lease['active']:return refuse('owner.current_lease_active',lease_reason(lease))
            session,epoch=lease['expected_controller_session'],lease['expected_bridge_epoch']
        detail=dict(evaluation_role='used_by_admission_gate')
        if manager is None:
            status=None;detail=dict(available=False,classification='unavailable',failed_predicate='native.manager_present')
        elif getattr(manager,'STATUS_EVIDENCE_VERSION',None)==1:
            status=manager._status(diagnostics=detail)
        else:
            status=manager._status()
            detail=dict(available=bool(status),classification='valid'if status else'unavailable',
                failed_predicate=None if status else'native.status_unavailable_unclassified')
        evidence['native_evidence']=detail
        current=getattr(manager,'current',None)
        evidence['bridge_command_active']=current is not None
        evidence['bridge_command_state_snapshot']='best_effort_pointer_read'
        evidence['bridge_command_identity']=({k:current[k]for k in
            ('controller_session','bridge_epoch','generation','sequence','start_ns','deadline_ns')
            if k in current and type(current[k])in(int,str)}if isinstance(current,dict)else None)
        if not status:
            reason='native_evidence_invalid'if detail.get('classification')=='invalid'else'native_evidence_unavailable'
            return refuse('owner.native_evidence_current',reason)
        evidence['identity_match']=bool(status['controller_session']==session and status.get('bridge_epoch')==epoch)
        evidence['controller_session_match']=status['controller_session']==session
        evidence['bridge_epoch_match']=status.get('bridge_epoch')==epoch
        if not evidence['identity_match']:return refuse('owner.controller_identity_match','owner_identity_mismatch')
        with self.lock:
            final=self._lease_evidence(self.clock());evidence['lease_at_token_check']=final
            if not final['active']:return refuse('owner.lease_active_at_token_check',lease_reason(final))
            evidence['token_match']=bool(isinstance(token,str)and hmac.compare_digest(token,self.owner['token']))
            if not evidence['token_match']:return refuse('request.token_match','owner_token_mismatch')
        return True,None

    def authenticated(self,key):
        return bool(self.resident and isinstance(key,str)and hmac.compare_digest(key,self.key))

    def binding(self,manager):
        if not self.resident:return None
        s=manager._status()if manager is not None else None
        with self.lock:
            return dict(protocol_version=1,robot_id='jackie',boot_id=self.boot,instance_id=self.instance,
                generation=self.generation,bridge_epoch=manager.epoch if manager is not None else None,
                controller_session=s.get('controller_session')if s else None,state=self.owner['state']if self.owner else'IDLE')

    def owner_current(self,manager,diagnostics=None):
        if not self.resident:return True
        with self.lock:
            now=self.clock()
            if diagnostics is not None:diagnostics['lease']=self._lease_evidence(now)
            if not self._active_at(now):return False
            session=self.owner['controller_session'];epoch=self.owner['bridge_epoch']
        detail={}
        if manager is not None and diagnostics is not None and getattr(manager,'STATUS_EVIDENCE_VERSION',None)==1:
            s=manager._status(diagnostics=detail)
        else:
            s=manager._status()if manager is not None else None
            detail=dict(available=bool(s),classification='valid'if s else'unavailable',
                failed_predicate=None if s else'native.status_unavailable_unclassified')
        match=bool(s and s['controller_session']==session and s.get('bridge_epoch')==epoch)
        if diagnostics is not None:
            diagnostics.update(native_evidence=detail,identity_match=match if s else None)
        return match

    def invalidate(self,reason="authority_revoked",evidence=None,*,manager=None,origin=None):
        if not self.resident:return None
        with self.lock:
            self.last_authority_transition=dict(reason_code=reason,observed_ns=self.clock(),
                lease=self._lease_evidence(self.clock()),native_evidence=evidence)
            self.generation+=1
            if self.owner:self.owner['state']='REVOKING'
            self._record_transition('invalidation',reason,self.last_authority_transition['lease']['state'],
                self.owner['state']if self.owner else'IDLE',lease=self.last_authority_transition['lease'],manager=manager,origin=origin)
            return self.owner,self.generation

    def stopped(self,ticket,result):
        if not self.resident or ticket is None:return
        with self.lock:
            if self.owner is ticket[0]and self.generation==ticket[1]and result.get('ok')and result.get('controller_gait_zero'):
                lease=self._lease_evidence(self.clock())
                self.owner=None
                self._record_transition('cleared','verified_native_STOP',lease['state'],'IDLE',lease=lease,result=result)
            else:
                self._record_transition('STOP_result','STOP_unverified_or_superseded',
                    self.owner['state']if self.owner else'IDLE',self.owner['state']if self.owner else'IDLE',result=result)

    def _stop_owned(self,manager,ticket):
        # Expiry/scoped cleanup cannot stop a different native controller owner.
        with manager.lock:
            s=manager._status();o=ticket[0]
            if s and o and s['controller_session']==o['controller_session']and s.get('bridge_epoch')==o['bridge_epoch']:
                result=manager.emergency_stop()
            elif s and manager._zero(s)and manager.current is None:
                # No command was admitted. Do not manufacture a STOP ACK.
                result=dict(ok=False,reason='no_owned_command',controller_gait_zero=False)
                with self.lock:
                    if self.owner is o and self.generation==ticket[1]:
                        lease=self._lease_evidence(self.clock());self.owner=None
                        self._record_transition('cleared','no_owned_command_native_zero',lease['state'],'IDLE',lease=lease,result=result)
                return dict(ok=True,admission_disabled=True,stop_result=None)
            else:result=dict(ok=False,reason='native_owner_changed_or_unverified',controller_gait_zero=False)
        self.stopped(ticket,result)
        return dict(ok=result.get('ok')is True,admission_disabled=self.disabled(True),stop_result=result,
            reason=result.get('reason','native_stop_unverified'))

    def expire(self,manager):
        if not self.resident or manager is None:return
        with self.lock:
            o=self.owner
            if o is None or o['state']=='REVOKING':return
            timed=self.clock()>=o['deadline']or self.clock()-o['seen']>=2_000_000_000
            active=o['state']=='ACTIVE'
        currentness={}
        if timed or active and not self.owner_current(manager,diagnostics=currentness):
            reason=('lease_expired'if self.clock()>=o['deadline']else'heartbeat_expired'
                if self.clock()-o['seen']>=2_000_000_000 else'owner_currentness_failed')
            ticket=self.invalidate(reason,currentness,manager=manager,origin='resident_expiry_loop')
            self._stop_owned(manager,ticket)

    def operation(self,payload,key,manager):
        def refuse(reason,code=409):return dict(ok=False,reason=reason),code
        if not self.authenticated(key):return refuse('ownership_authentication_failed',403)
        required={'operation','robot_id','boot_id','instance_id','generation','bridge_epoch','controller_session','mission_id','attempt_id','token'}
        if not isinstance(payload,dict)or set(payload)!=required:return refuse('ownership_request_invalid',400)
        p=payload
        if (p['operation']not in('prepare','renew','release')or type(p['generation'])is not int or p['generation']<0
                or not isinstance(p['mission_id'],str)or not re.fullmatch('mission-[a-f0-9]{8}',p['mission_id'])
                or not isinstance(p['attempt_id'],str)or not re.fullmatch('[a-f0-9]{32}',p['attempt_id'])
                or not isinstance(p['token'],str)or not re.fullmatch('[a-f0-9]{64}',p['token'])):
            return refuse('ownership_request_invalid',400)
        if manager is None:return refuse('guarded_controller_not_ready',503)
        if (p['robot_id']!='jackie'or p['boot_id']!=self.boot or p['instance_id']!=self.instance or p['bridge_epoch']!=manager.epoch):
            return refuse('ownership_identity_mismatch')
        if p['operation']=='release':
            with self.lock:
                o=self.owner
                if o is None:
                    if p['generation']>self.generation:return refuse('ownership_generation_invalid')
                    if p['generation']==self.generation:self.generation+=1
                    return dict(ok=True,admission_disabled=True,stop_result=None,reason='authority_fenced'),200
                if not self._matches(p,o):return refuse('ownership_conflict')
                ticket=self.invalidate(manager=manager,origin='ownership_release')
            out=self._stop_owned(manager,ticket)
            return out,200 if out['ok']else 409
        if p['operation']=='renew':
            with self.lock:
                o=self.owner
                if not o or not self._matches(p,o)or not self._active():return refuse('ownership_expired_cancelled_or_conflicting')
                if not self.owner_current(manager):return refuse('controller_owner_not_current')
                o['seen']=self.clock();o['last_renewal_accepted_ns']=o['seen'];o['accepted_renewal_sequence']=o.get('accepted_renewal_sequence',0)+1
                return dict(ok=True,motion_admission='ENABLED',commissioning_admission=self.snapshot(True)),200
        with self.lock:
            if self.owner is not None:return refuse('owner_busy_or_unresolved')
            if p['generation']!=self.generation:return refuse('ownership_generation_invalid')
            s=manager._status()
            if not s or s['controller_session']!=p['controller_session']:return refuse('controller_identity_or_currentness_unverified')
            self.generation+=1;revision=self.generation;now=self.clock()
            o=dict(p,state='PREPARING',seen=now,deadline=now+720_000_000_000)
            self.owner=o
            self._first_invalidation=None
        try:
            with manager.lock:
                with self.lock:
                    if self.owner is not o or self.generation!=revision or o['state']!='PREPARING':return refuse('ownership_cancelled')
                result=manager.prepare_ownership()
                after=manager._status()
        except Exception as exc:
            result=dict(ok=False,reason='native_ownership_prepare_exception: '+type(exc).__name__+': '+str(exc)[:180])
            after=None
        with self.lock:
            if self.owner is not o or self.generation!=revision or o['state']!='PREPARING':return refuse('ownership_cancelled')
            if result.get('ok')is not True:
                lease=self._lease_evidence(self.clock());self.owner=None;self.generation+=1
                self._record_transition('preparation_refused','native_ownership_prepare_failed','PREPARING','IDLE',lease=lease,manager=manager,result=result)
                return result,409
            if (result.get('controller_session')!=o['controller_session']or result.get('bridge_epoch')!=o['bridge_epoch']
                    or not manager._zero(after)or after['controller_session']!=o['controller_session']or after.get('bridge_epoch')!=o['bridge_epoch']):
                lease=self._lease_evidence(self.clock());self.owner=None;self.generation+=1
                self._record_transition('preparation_refused','ownership_post_sync_identity_or_zero_unverified','PREPARING','IDLE',lease=lease,manager=manager)
                return refuse('ownership_post_sync_identity_or_zero_unverified')
            if self.clock()>=o['deadline']or self.clock()-o['seen']>=2_000_000_000:
                self.invalidate(manager=manager,origin='preparation_expired');return refuse('ownership_expired_during_preparation')
            o['state']='ACTIVE';o['seen']=self.clock()
            return dict(result,motion_admission='ENABLED',commissioning_admission=self.snapshot(True)),200

    @staticmethod
    def _matches(p,o):
        return all(p[k]==o[k]for k in('mission_id','attempt_id','generation','controller_session','bridge_epoch'))and hmac.compare_digest(p['token'],o['token'])
