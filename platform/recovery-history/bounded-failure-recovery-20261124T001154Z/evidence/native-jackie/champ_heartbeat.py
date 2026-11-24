"""One bounded command, fenced publications, and confirmed controller gait-zero.

No ROS/network I/O at import. No durable journal, reservation, or physical-stop
claim. The transport supplies latest real controller status and ROS publication.
"""
import math
import copy
from collections import deque
import threading
import time
import uuid
from local_motion_guard import bounded_command_clearance, MAX_SCAN_AGE_SECONDS

HEARTBEAT_NS = 50_000_000   # Offline timing target, not measured stopping latency.
TIMEOUT_NS = 250_000_000  # Packet/ACK/STOP allowance, not heartbeat coverage.
NATIVE_HEARTBEAT_WATCHDOG_NS = 500_000_000  # Existing native receipt-watchdog contract.
# Read-only status observations; packet admission, ACK and STOP waits stay 250 ms.
STATUS_OBSERVATION_NS = 500_000_000
SAFETY_POLL_NS = 50_000_000  # Existing interlock cadence; not a latency guarantee.
MAX_DURATION_NS = 2_000_000_000
SYNC, START, HEARTBEAT, STOP, EMERGENCY = range(5)


class HeartbeatCommands:
    STATUS_EVIDENCE_VERSION = 1
    def __init__(self, transport, host_boot_id, *, clock=time.monotonic_ns,
                 sleep=time.sleep, epoch=None, lidar_reader=None,
                 lidar_admission_reader=None, startup_inhibited=False):
        self.transport, self.host = transport, host_boot_id
        self.clock, self.sleep = clock, sleep
        self.epoch = epoch or str(uuid.uuid4())
        self.lock = threading.RLock()
        self.current = None
        self.generation = 0
        self.session = None
        self.latched = startup_inhibited is True
        self.recovery_state = "MOTION_INHIBITED" if self.latched else "READY"
        self._recovery_token = None
        self.first_failure = None
        self.failure_history = deque(maxlen=16)
        self.stop_request = None
        self.lidar_reader = lidar_reader
        self.lidar_admission_reader = lidar_admission_reader

    def _lidar_decision(self, axes, remaining, previous=None, *, pre_start=False):
        """Read only local cached telemetry; return bounded current-frame facts."""
        started = self.clock()
        try:
            reader = (self.lidar_admission_reader if pre_start and
                      self.lidar_admission_reader is not None else self.lidar_reader)
            sample = reader() if callable(reader) else None
        except Exception:
            sample = None
        try:
            result = bounded_command_clearance(sample, axes, remaining)
        except Exception:
            result = dict(permitted=False, reason='active_lidar_geometry_invalid')
        if not isinstance(sample, dict) or sample.get('available') is not True:
            return result
        session, seq, stamp, receipt = (sample.get(k) for k in
            ('producer_session', 'acquisition_sequence', 'source_stamp_ns', 'received_monotonic_seconds'))
        if (type(session) is not str or not 1 <= len(session) <= 64
                or type(seq) is not int or not 0 < seq < 2**64
                or type(stamp) is not int or not 0 <= stamp < 2**64
                or type(receipt) not in (int, float) or not math.isfinite(receipt)
                or not 0 <= receipt <= self.clock() / 1e9):
            return dict(permitted=False, reason='active_lidar_identity_invalid')
        # Include evaluation/reader residence. No network or source-clock
        # subtraction; source stamps identify scans, local receipt measures age.
        now = self.clock()
        age = sample.get('age_seconds')
        if type(age) not in (int, float) or not math.isfinite(age):
            return dict(permitted=False, reason='active_lidar_stale')
        age = max(age + (now - started) / 1e9, now / 1e9 - receipt)
        result.update(producer_session=session, acquisition_sequence=seq,
                      source_stamp_ns=stamp, received_monotonic_seconds=receipt,
                      effective_age_seconds=age, evaluated_ns=now)
        if sample.get('currentness_fault') in {'active_lidar_source_regressed',
                'active_lidar_source_stamp_invalid', 'active_lidar_source_stamp_reused'}:
            result['source_fault'] = sample['currentness_fault']
        if age < 0 or age > MAX_SCAN_AGE_SECONDS or now < started:
            result.update(permitted=False, reason='active_lidar_stale')
        if previous:
            if session != previous['producer_session']:
                result.update(permitted=False, reason='active_lidar_session_changed')
            elif (seq < previous['acquisition_sequence'] or stamp < previous['source_stamp_ns']
                    or (seq == previous['acquisition_sequence']) != (stamp == previous['source_stamp_ns'])):
                result.update(permitted=False, reason='active_lidar_source_regressed')
            elif stamp == previous['source_stamp_ns'] and receipt != previous['received_monotonic_seconds']:
                result.update(permitted=False, reason='active_lidar_frozen_rejuvenation')
        return result

    def _check_safety(self, c, *, pre_start=False):
        # Synchronous with the owned execute/ack loop, not an asynchronous STOP
        # worker. An old generation cannot check or revoke a successor.
        with self.lock:
            if self.current is not c or c['retired']:
                return False
            if c['lidar_display_only']:
                return True  # Ownership/cancellation still apply; scans are display only.
            if self.clock() < c['next_safety_check']:
                return True
            gate = self._lidar_decision(c['axes'], max(0., (c['end'] - self.clock()) / 1e9),
                                        c['lidar_safety'], pre_start=pre_start)
            if self.current is not c or c['retired']:
                return False  # Reader/cancellation cannot restore authority.
            c['lidar_safety'] = gate
            if gate['permitted'] is True:
                c['last_verified_lidar'] = dict(gate)
            c['next_safety_check'] = self.clock() + SAFETY_POLL_NS
            if gate['permitted'] is not True:
                c['safety_failure'] = gate['reason']
                return False
            return True

    def _status(self, diagnostics=None):
        s, received = self.transport.snapshot()
        now = self.clock()
        def fail(reason, classification):
            if diagnostics is not None:
                diagnostics.update(available=False,failed_predicate=reason,classification=classification)
            return None
        if diagnostics is not None:
            diagnostics.update(evaluated_at_ns=now,
                received_ns=received if type(received)is int else None,
                receipt_age_ns=now-received if type(received)is int else None)
            if isinstance(s,dict):
                keys=('protocol_version','host_boot_id','controller_session','bridge_epoch',
                    'evaluated_ns','generation','sequence','active','gait_zero','linear_x',
                    'linear_y','angular_z','last_operation','last_request_generation',
                    'last_request_sequence','last_request_issued_ns','last_request_accepted')
                diagnostics['sample']={k:s[k]for k in keys if k in s and
                    (s[k]is None or type(s[k])in(bool,int)or type(s[k])is float and math.isfinite(s[k])or
                     type(s[k])is str and len(s[k])<=96)}
                stamp=s.get('evaluated_ns')
                diagnostics['source_age_ns']=now-stamp if type(stamp)is int else None
        if not isinstance(s, dict):return fail('native.snapshot_available','unavailable')
        if type(received) is not int:return fail('native.receipt_numeric','invalid')
        if not 0 <= now-received < STATUS_OBSERVATION_NS:
            return fail('native.receipt_current','unavailable'if now>=received else'invalid')
        if s.get('protocol_version') != 1:return fail('native.protocol_version','invalid')
        if s.get('host_boot_id') != self.host:return fail('native.host_boot_id','invalid')
        if not isinstance(s.get('controller_session'), str) or not 1 <= len(s['controller_session']) <= 64:
            return fail('native.controller_session','invalid')
        if type(s.get('evaluated_ns')) is not int:return fail('native.evaluated_ns','invalid')
        if not 0 <= now-s['evaluated_ns'] < STATUS_OBSERVATION_NS:
            return fail('native.source_current','unavailable'if now>=s['evaluated_ns']else'invalid')
        if diagnostics is not None:
            diagnostics.update(available=True,failed_predicate=None,classification='valid')
        return s

    def _packet(self, operation, c=None):
        now = self.clock()
        return dict(operation=operation, controller_session=self.session,
                    host_boot_id=self.host, bridge_epoch=self.epoch,
                    generation=c['generation'] if c else 0,
                    sequence=c['sequence'] if c else 0, issued_ns=now,
                    start_ns=c['start'] if c else 0,
                    deadline_ns=c['end'] if c else 0,
                    linear_x=c['axes'][0] if c and operation in (START, HEARTBEAT) else 0.,
                    linear_y=c['axes'][1] if c and operation in (START, HEARTBEAT) else 0.,
                    angular_z=c['axes'][2] if c and operation in (START, HEARTBEAT) else 0.)

    def _publish(self, p):
        # Called only under the generation fence; no deferred writer queue.
        self.transport.publish(p)

    @staticmethod
    def _zero(s):
        return (s and s.get('active') is False and s.get('gait_zero') is True
                and all(type(s.get(k)) in (int, float) and s[k] == 0
                        for k in ('linear_x', 'linear_y', 'angular_z')))

    def _ack(self, p, *, zero=False, stop_request=None):
        limit = self.clock() + TIMEOUT_NS
        if stop_request is not None:
            limit = min(limit, stop_request['expires_ns'])
        for _ in range(50):
            if self.clock() >= limit:
                break
            if stop_request is not None:
                with self.lock:
                    latest = self.stop_request
                    superseded = latest is not stop_request
                    if superseded and (latest['command'] is not stop_request['command']
                                       or latest['result'] is not None):
                        return False, 'stop_request_superseded'
                if superseded:
                    # Await only within this waiter's original bound. An old
                    # packet's ACK cannot resolve a newer pending STOP.
                    self.sleep(.005)
                    continue
            s = self._status()
            if s and s['controller_session'] != p['controller_session']:
                return False, 'controller_restarted'
            accepted = None if zero or not s else self.transport.acknowledgement(p)
            accepted_exact = (accepted and accepted.get('generation') == p['generation']
                              and accepted.get('sequence') == p['sequence']
                              and accepted.get('deadline_ns') == p['deadline_ns'])
            if accepted_exact:
                # A START callback can land between snapshot() and the exact
                # acceptance lookup. Judge ownership from a current observation
                # at/after that acceptance, never the earlier pre-START owner.
                s = self._status()
                if s and s['controller_session'] != p['controller_session']:
                    return False, 'controller_restarted'
                if s and s['evaluated_ns'] < accepted['evaluated_ns']:
                    s = None  # Wait within this ACK's original bound.
            # Record acceptance as a historical fact even when cancellation has
            # won. It cannot restore active authority or completed progress.
            with self.lock:
                if (accepted_exact and self.current
                        and self.current['generation'] == p['generation']
                        and p['bridge_epoch'] == self.epoch
                        and p['controller_session'] == self.session):
                    self.current['acceptance'] = {
                        k: accepted[k] for k in (
                            'controller_session', 'bridge_epoch', 'last_operation',
                            'last_request_generation', 'last_request_sequence',
                            'last_request_issued_ns', 'last_request_accepted', 'evaluated_ns')}
                if p['operation'] in (START, HEARTBEAT) and self.current and self.current['retired']:
                    return False, 'command_cancelled'
                if (not zero and p['operation'] in (START, HEARTBEAT) and self.current
                        and self.current['generation'] == p['generation']
                        and p['bridge_epoch'] == self.epoch
                        and p['controller_session'] == self.session
                        and not self._check_safety(self.current)):
                    return False, self.current.get('safety_failure') or 'command_cancelled'
            if self.clock() >= limit:
                break  # Status/acceptance work cannot extend this ACK window.
            exact = (s and s.get('host_boot_id') == p['host_boot_id']
                     and s.get('last_operation') == p['operation']
                     and s.get('last_request_generation') == p['generation']
                     and s.get('last_request_sequence') == p['sequence']
                     and s.get('last_request_issued_ns') == p['issued_ns'])
            if zero:
                if exact:
                    if s.get('last_request_accepted') is not True:
                        return False, s.get('reason', 'controller_refused')
                    # Global emergency zero does not acquire a Bridge epoch.
                    # Verify its captured controller owner stayed unchanged;
                    # normal START still requires the existing SYNC protocol.
                    owner = stop_request.get('controller_owner') if stop_request else None
                    if owner and (type(owner['bridge_epoch']) is not str
                                  or len(owner['bridge_epoch']) > 64
                                  or any(type(owner[k]) is not int or owner[k] < 0
                                         for k in ('generation', 'sequence', 'deadline_ns'))):
                        return False, 'controller_command_owner_unavailable'
                    expected_epoch = owner['bridge_epoch'] if owner else p['bridge_epoch']
                    if (s.get('bridge_epoch') != expected_epoch
                            or (owner and any(s.get(k) != owner[k] for k in
                                             ('generation', 'sequence', 'deadline_ns')))
                            or (p['generation'] and (
                                s.get('generation') != p['generation']
                                or s.get('sequence') != p['sequence']
                                or s.get('deadline_ns') != p['deadline_ns']))):
                        return False, 'controller_command_owner_changed'
                    if self._zero(s) and s['evaluated_ns'] >= p['issued_ns']:
                        if stop_request is not None:
                            with self.lock:
                                if self.stop_request is stop_request and stop_request['result'] is None:
                                    stop_request['evidence'] = dict(s)
                        if p['operation'] == STOP:
                            with self.lock:
                                c = self.current
                                if c and c.get('stop_packet') == p:
                                    c['stop_certificate'] = {k: s[k] for k in (
                                        'controller_session', 'bridge_epoch', 'generation', 'sequence',
                                        'evaluated_ns', 'last_operation', 'last_request_generation',
                                        'last_request_sequence', 'last_request_issued_ns',
                                        'last_request_accepted', 'active', 'gait_zero',
                                        'linear_x', 'linear_y', 'angular_z')}
                        return True, s.get('reason')
            elif s:
                if accepted_exact:
                    # Acceptance and the latest outcome have separate meaning.
                    if (s.get('bridge_epoch') != p['bridge_epoch']
                            or s.get('generation') != p['generation']):
                        return False, 'controller_command_owner_changed'
                    if s.get('active') is not True:
                        return True, s.get('reason', 'controller_interrupted')
                    return True, 'controller_accepted'
                if exact and s.get('last_request_accepted') is not True:
                    return False, s.get('reason', 'controller_refused')
            self.sleep(.005)
        return False, 'controller_ack_timeout'

    def _synchronize(self, *, current=None):
        s = self._status()
        if not self._zero(s):
            return False, 'controller_not_current_and_zero'
        with self.lock:
            if current is not None and not current():
                return False, 'synchronization_cancelled'
            self.session = s['controller_session']
            p = self._packet(SYNC)
            try:
                self._publish(p)
            except Exception:
                return False, 'synchronization_publication_failed'
        limit = self.clock() + TIMEOUT_NS
        for _ in range(50):
            if self.clock() >= limit:
                break
            with self.lock:
                if current is not None and not current():
                    return False, 'synchronization_cancelled'
            s = self._status()
            if (s and s['controller_session'] == self.session and s.get('bridge_epoch') == self.epoch
                    and s.get('synchronized') is True and self._zero(s) and s.get('last_operation') == SYNC
                    and s.get('last_request_issued_ns') == p['issued_ns']
                    and s.get('last_request_accepted') is True):
                return True, 'synchronized'
            self.sleep(.005)
        return False, 'synchronization_refused_or_timeout'

    def prepare_ownership(self):
        """Acquire the native epoch while zero; never START or clear quarantine."""
        with self.lock:
            if (self.current is not None or self.latched or
                    (self.stop_request is not None and self.stop_request['result'] is None)):
                return dict(ok=False, reason='owner_busy_or_unresolved')
            state = self._status()
            if not self._zero(state):
                return dict(ok=False, reason='controller_not_current_and_zero')
            if (state['controller_session'] == self.session
                    and state.get('bridge_epoch') == self.epoch
                    and state.get('synchronized') is True):
                return dict(ok=True, reason='already_synchronized',
                            controller_gait_zero=True, bridge_epoch=self.epoch,
                            controller_session=self.session)
            ok, reason = self._synchronize()
            return dict(ok=ok, reason=reason, controller_gait_zero=ok,
                        bridge_epoch=self.epoch if ok else None,
                        controller_session=self.session if ok else None)

    @staticmethod
    def initial_stop_scope(payload):
        """A stop-only request; never a bounded movement/completion envelope."""
        import re
        fields = {'robot_id','parent_mission_id','child_mission_id','request_id',
            'controller_session','bridge_epoch','expected_generation','expected_sequence',
            'expected_deadline_ns','expected_last_operation','expected_last_request_issued_ns'}
        if not isinstance(payload,dict) or set(payload)!=fields:
            return False
        if (payload['robot_id'] not in ('mayday','jackie')
                or any(not isinstance(payload[k],str) or not re.fullmatch(r'mission-[a-f0-9]{8}',payload[k])
                       for k in ('parent_mission_id','child_mission_id'))
                or payload['parent_mission_id']==payload['child_mission_id']
                or not isinstance(payload['request_id'],str) or not re.fullmatch(r'[a-f0-9]{32}',payload['request_id'])
                or any(not isinstance(payload[k],str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,64}',payload[k])
                       for k in ('controller_session','bridge_epoch'))):
            return False
        return all(type(payload[k]) is int and 0<=payload[k]<2**63 for k in
            ('expected_deadline_ns','expected_last_request_issued_ns')) and all(
            type(payload[k]) is int and 0<=payload[k]<2**64 for k in
            ('expected_generation','expected_sequence','expected_last_operation'))

    def initial_child_stop(self, payload, *, current):
        """Verify a never-moved child with a real existing operation-3 STOP.

        No START/current movement object or completion credit is fabricated.
        The exact predecessor fences replay; the fresh STOP generation is burned
        by the unchanged controller, so it can never become a delayed START.
        """
        import copy
        def refused(reason, attempted=False):
            return dict(ok=False,certificate_kind='initial_child_stop_v1',reason=reason,
                transport_attempted=attempted,delivery_uncertain=attempted,
                completed_progress_credit=False,motion_executed=False,controller_gait_zero=False)
        if not self.initial_stop_scope(payload):return refused('initial_stop_scope_invalid')
        payload=copy.deepcopy(payload)
        with self.lock:
            if (not callable(current) or not current()):return refused('initial_stop_authority_not_current')
            if (self.current is not None or self.latched or
                    (self.stop_request is not None and self.stop_request['result'] is None)):
                return refused('owner_busy_or_unresolved')
            s=self._status()
            expected={'generation':'expected_generation','sequence':'expected_sequence',
                'deadline_ns':'expected_deadline_ns','last_operation':'expected_last_operation',
                'last_request_issued_ns':'expected_last_request_issued_ns'}
            if (not self._zero(s) or s.get('synchronized') is not True
                    or s['controller_session']!=self.session or s.get('bridge_epoch')!=self.epoch
                    or payload['controller_session']!=self.session or payload['bridge_epoch']!=self.epoch
                    or any(s.get(k)!=payload[v] for k,v in expected.items())):
                return refused('initial_stop_predecessor_identity_or_zero_changed')
            generation=max(self.generation,s['generation'])+1
            if generation>=2**64:return refused('initial_stop_generation_exhausted')
            # STOP does not change the controller's old deadline. Preserve that
            # value for the existing exact native ACK validator; it is not a new
            # command deadline and no active command is introduced.
            if self.clock()<=max(s['evaluated_ns'],s['last_request_issued_ns']):self.sleep(.005)
            if not current():return refused('initial_stop_authority_not_current')
            self.generation=generation
            p=self._packet(STOP)
            p.update(generation=generation,sequence=1,deadline_ns=s['deadline_ns'])
            request=self._begin_stop(p,None)
            request['child_scope']=payload
            try:self._publish(p)
            except Exception:
                self._resolve_stop(request,(False,'initial_stop_publication_uncertain'))
                return refused('initial_stop_publication_uncertain',True)
        ack=self._ack(p,zero=True,stop_request=request)
        with self.lock:
            ok,why=self._resolve_stop(request,ack)
            if not ok:return refused(why,True)
            # A later emergency may stop safely but cannot stand in for THIS
            # operation-3 response or turn an old callback into new authority.
            if self.stop_request is not request:return refused('initial_stop_superseded',True)
            if not current():return refused('initial_stop_authority_expired_after_ack',True)
            after=self._status();certificate=request.get('evidence') or {}
            if (not self._zero(after) or not certificate
                    or any(after.get(k)!=certificate.get(k) for k in
                        ('controller_session','bridge_epoch','generation','sequence','last_operation',
                         'last_request_generation','last_request_sequence','last_request_issued_ns'))
                    or after['evaluated_ns']<certificate['evaluated_ns']):
                return refused('initial_stop_ack_no_longer_current',True)
            return dict(ok=True,certificate_kind='initial_child_stop_v1',scope=payload,
                native_operation=STOP,host_boot_id=self.host,stop_packet=copy.deepcopy(p),
                stop_certificate=copy.deepcopy(certificate),controller_gait_zero=True,
                transport_attempted=True,delivery_uncertain=False,completed_progress_credit=False,
                motion_executed=False,reason='initial_child_scoped_gait_zero')

    def execute(self, x, y, yaw, duration, *, motion_context=None):
        vals = (x, y, yaw, duration)
        if (any(type(v) not in (int, float) or not math.isfinite(v) for v in vals)
                or not 0 < duration <= 2 or abs(x) > .5 or abs(y) > .1 or abs(yaw) > 1
                or sum(v != 0 for v in (x, y, yaw)) != 1):
            return self._result('refused', 'unsupported_bounded_command', False, False)
        # Explicit per-command context from supervised Find Marvin. Never a
        # persistent switch: all unmarked commands retain collision protection.
        search = motion_context == 'find_marvin_apriltag_search_supervised'
        alignment = motion_context == 'find_marvin_apriltag_alignment_supervised'
        follower = motion_context == 'find_marvin_cooperative_follower_supervised'
        demo = follower or search or alignment or motion_context == 'find_marvin_apriltag_supervised'
        if motion_context is not None and (not demo or not 0 < duration <= 1.
                or y != 0 or not (((x == .15 and yaw == 0 and duration == 1.)
                    or (x == 0 and abs(yaw) == .40)
                    or (x == 0 and abs(yaw) == .80 and duration == 1.)) if follower else
                    (x == 0 and abs(yaw) == .40 and duration <= .50) if alignment else
                    (x == 0 and yaw in (.80, .60)) if search else
                    ((x == .15 and yaw == 0) or (x == 0 and abs(yaw) == .25)))):
            return self._result('refused', 'unsupported_demo_command', False, False)
        with self.lock:
            if (self.current or self.latched or
                    (self.stop_request is not None and self.stop_request['result'] is None)):
                return self._result('refused', 'owner_busy_or_unresolved', False, False)
            gate = (dict(permitted=True, mode='display_only', reason='supervised_apriltag_display_only')
                if demo else self._lidar_decision((x, y, yaw), duration, pre_start=True))
            if gate['permitted'] is not True:
                return dict(self._result('refused', gate['reason'], False, False), lidar_safety=gate)
            s = self._status()
            if not (s and s['controller_session'] == self.session and s.get('bridge_epoch') == self.epoch
                    and self._zero(s)):
                ok, why = self._synchronize()
                if not ok:
                    return self._result('refused', why, False, False)
            # A START must be strictly later than the controller's last zero
            # evaluation. Equal-clock timestamps are ambiguous and fail closed.
            s = self._status()
            if not s:
                return self._result('refused', 'controller_status_not_current', False, False)
            if self.clock() <= s['evaluated_ns']:
                self.sleep(.005)
            now = self.clock()
            if now <= s['evaluated_ns']:
                return self._result('refused', 'start_clock_not_after_zero', False, False)
            self.generation += 1
            c = dict(generation=self.generation, sequence=1, start=now,
                     controller_session=self.session, bridge_epoch=self.epoch,
                     end=now+int(duration*1e9), axes=(x,y,yaw), retired=False, cancelled=False, last_send=now,
                     stop_packet=None, stop_result=None, lidar_safety=gate,
                     next_safety_check=0, safety_failure=None, last_verified_lidar=dict(gate),
                     stop_certificate=None, lidar_display_only=demo)
            self.current = c
            if not self._check_safety(c, pre_start=True):
                self.current = None  # START was never published; no scoped STOP.
                return dict(self._result('refused', c['safety_failure'] or 'command_cancelled', False, False),
                            lidar_safety=c['lidar_safety'])
            p = self._packet(START, c)
            attempted = True
            try:
                self._publish(p)
            except Exception:
                return self._finish(c, 'uncertain', 'start_publication_uncertain', attempted)
        ok, why = self._ack(p)
        if not ok:
            return self._finish(c, 'interrupted' if c['retired'] or
                (why == c['safety_failure'] and c.get('acceptance')) else 'uncertain', why, attempted)
        if why != 'controller_accepted':
            return self._finish(c, 'interrupted', why, attempted)
        next_send = p['issued_ns'] + HEARTBEAT_NS
        while self.clock() < c['end']:
            with self.lock:
                if c['retired']:
                    return self._finish(c, 'interrupted', 'command_cancelled', attempted)
                if not self._check_safety(c):
                    return self._finish(c, 'interrupted', c['safety_failure'] or 'command_cancelled', attempted)
                s = self._status()
                if not s or s['controller_session'] != self.session:
                    return self._finish(c, 'uncertain', 'controller_status_lost_or_restarted', attempted)
                if (s.get('active') is not True or s.get('generation') != c['generation']
                        or s.get('bridge_epoch') != self.epoch):
                    return self._finish(c, 'interrupted', s.get('reason', 'controller_interrupted'), attempted)
                now = self.clock()
                if now >= c['end']:
                    break
                # Avoid a needless last-tail heartbeat: the already accepted
                # receipt covers this tail under the unchanged expiry bound.
                # This neither extends nor truncates the immutable command end.
                covered_tail = c['end'] - c['last_send'] < TIMEOUT_NS
                if now >= next_send and not covered_tail:
                    # Status/ack work may have crossed the next sensing check.
                    # Never renew authority using a now-overdue safety result.
                    if not self._check_safety(c):
                        return self._finish(c, 'interrupted', c['safety_failure'] or 'command_cancelled', attempted)
                    p = self._packet(HEARTBEAT, dict(c, sequence=c['sequence'] + 1))
                    # Staging cannot consume a sequence or publish past the
                    # immutable end after a scheduling pause. Completion still
                    # requires the existing native evidence and scoped STOP.
                    if p['issued_ns'] >= c['end'] or self.clock() >= c['end']:
                        break
                    c['sequence'] = p['sequence']
                    try:
                        self._publish(p)
                    except Exception:
                        return self._finish(c, 'uncertain', 'heartbeat_publication_uncertain', attempted)
                    c['last_send'] = p['issued_ns']
                    next_send = p['issued_ns'] + HEARTBEAT_NS
                else:
                    p = None
            if p:
                ok, why = self._ack(p)
                if not ok:
                    return self._finish(c, 'interrupted' if c['retired'] or
                        (why == c['safety_failure'] and c.get('acceptance')) else 'uncertain', why, attempted)
            if p and why != 'controller_accepted':
                return self._finish(c, 'interrupted', why, attempted)
            self.sleep(min(.005, max(0, (c['end']-self.clock())/1e9)))
        return self._finish(c, 'completed', 'bounded_deadline_completed', attempted)

    def _completion_outcome(self, c):
        # Called under the current-command fence. A deadline observed in the
        # loop, ACK wait or final check has one rule; scoped STOP is still due.
        if c['retired'] or c['cancelled']:
            return 'interrupted', 'command_cancelled'
        if c['safety_failure']:
            return 'interrupted', c['safety_failure']
        s = self._status()
        if not s or s['controller_session'] != self.session:
            return 'uncertain', 'completion_status_unverified'
        a = c.get('acceptance') or {}
        issued = a.get('last_request_issued_ns')
        evaluated = a.get('evaluated_ns')
        if (self.clock() < c['end'] or c['controller_session'] != self.session
                or c['bridge_epoch'] != self.epoch
                or any(s.get(k) != v for k, v in (
                    ('bridge_epoch', c['bridge_epoch']), ('generation', c['generation']),
                    ('sequence', c['sequence']), ('deadline_ns', c['end'])))
                or a.get('controller_session') != c['controller_session']
                or a.get('bridge_epoch') != c['bridge_epoch']
                or a.get('last_request_accepted') is not True
                or a.get('last_request_generation') != c['generation']
                or a.get('last_request_sequence') != c['sequence']
                or a.get('last_operation') != (START if c['sequence'] == 1 else HEARTBEAT)
                or type(issued) is not int or not c['start'] <= issued < c['end']
                or type(evaluated) is not int or not issued <= evaluated <= s['evaluated_ns']
                or c['end'] - issued >= NATIVE_HEARTBEAT_WATCHDOG_NS
                or (c['sequence'] > 1 and issued != c['last_send'])
                or c['lidar_safety'].get('permitted') is not True):
            return 'interrupted', 'completion_evidence_unverified'
        if s.get('active') is not True and s.get('reason') != 'command_deadline_expired':
            return 'interrupted', s.get('reason', 'completion_interrupted')
        return 'completed', 'bounded_deadline_completed'

    def _begin_stop(self, p, c, controller_owner=None):
        # Under the publication fence. The record binds the result to this exact
        # packet, not merely its generation or a later zero-velocity snapshot.
        request = dict(packet=p, command=c, result=None, evidence=None,
                       expires_ns=self.clock() + TIMEOUT_NS, controller_owner=controller_owner)
        if self.stop_request is not None and self.stop_request['packet'] == p:
            request['result'] = (False, 'stop_packet_identity_reused')
            self._inhibit('stop_packet_identity_reused')
        self.stop_request = request
        self.recovery_state = 'STOPPING'
        if c is not None:
            c['stop_packet'], c['stop_result'], c['stop_certificate'] = p, request['result'], None
        return request

    def _resolve_stop(self, request, result):
        with self.lock:
            latest = self.stop_request
            c, p = request['command'], request['packet']
            if self.current is not c:
                # Another waiter may have committed this exact STOP and then
                # finished/detached its command. Return that immutable outcome
                # only while no successor or newer STOP owns the fence. This
                # is reply accounting, never publication or renewed authority.
                if (self.current is None and c is not None and c['retired']
                        and latest is request and request['result'] is not None
                        and c['stop_packet'] == p and c['stop_result'] == request['result']
                        and p['controller_session'] == c['controller_session'] == self.session
                        and p['bridge_epoch'] == c['bridge_epoch'] == self.epoch
                        and (not request['result'][0] or request['evidence'] is not None)):
                    return request['result']
                return False, 'retired_command_owner'
            if latest is not request:
                # Only a newer independently verified STOP of this same retired
                # command can replace the old waiter's outcome. No old callback
                # writes the successor's result, certificate, or quarantine.
                if (latest['command'] is c and latest['result'] is not None
                        and latest['packet']['controller_session'] == self.session
                        and latest['packet']['bridge_epoch'] == self.epoch):
                    return latest['result']
                self._inhibit('superseding_stop_unresolved')
                return False, 'superseding_stop_unresolved'
            if request['result'] is not None:
                return request['result']  # A second waiter cannot reverse it.
            if (p['controller_session'] != self.session or p['bridge_epoch'] != self.epoch
                    or (c is not None and (p['controller_session'] != c['controller_session']
                                            or p['bridge_epoch'] != c['bridge_epoch']))):
                result = (False, 'stop_owner_changed')
            if result[0] and request['evidence'] is None:
                result = (False, 'stop_evidence_missing')
            request['result'] = result
            if c is not None:
                c['stop_result'] = result
            if not result[0]:
                self._inhibit(result[1])
            return result

    def _stop(self, c):
        with self.lock:
            if self.current is not c:
                # A retained acknowledgement is historical only. No old STOP
                # publication or current-owner mutation is allowed.
                return c.get('stop_result') or (False, 'retired_command_owner')
            # Retire before any zero publication; old execute loops are fenced.
            c['retired'] = True
            if c['stop_result'] is not None:
                return c['stop_result']
            if c['stop_packet'] is None:
                c['sequence'] += 1
                request = self._begin_stop(self._packet(STOP, c), c)
                try:
                    self._publish(c['stop_packet'])
                except Exception:
                    return self._resolve_stop(request, (False, 'stop_publication_uncertain'))
            else:
                request = self.stop_request
            p = request['packet']
        result = self._ack(p, zero=True, stop_request=request)
        return self._resolve_stop(request, result)

    def _finish(self, c, state, reason, attempted):
        # RLock callers are safe; current remains held through STOP resolution.
        with self.lock:
            if self.current is not c:
                return self._result('refused', 'retired_command_owner', False, False)
            if c['cancelled']:
                state, reason = 'interrupted', 'command_cancelled'
            elif state == 'completed' or (state == 'interrupted' and reason == 'command_deadline_expired'):
                state, reason = self._completion_outcome(c)
        with self.lock:
            if state == 'uncertain':
                self._inhibit(reason)
        self._stop(c)
        with self.lock:
            if self.current is not c:
                return self._result('refused', 'retired_command_owner', False, False)
            # A new STOP can begin between _stop's return and this lock. Its
            # unresolved result must not inherit the preceding zero proof.
            ok, stop_reason = c['stop_result'] or (False, 'superseding_stop_unresolved')
            if (c['controller_session'] != self.session or c['bridge_epoch'] != self.epoch):
                ok, stop_reason = False, 'stop_owner_changed'
            # Cancellation may arrive during the STOP acknowledgment wait.
            if c['cancelled']:
                state, reason = 'interrupted', 'command_cancelled'
            if state == 'uncertain' or not ok:
                self._inhibit(reason if ok else stop_reason)
                state = 'uncertain'
            if self.current is c:
                self.current = None
            if not self.latched and ok:
                self.recovery_state = 'READY'
        r = self._result(state, reason, attempted, ok)
        r.update(generation=c['generation'], start_ns=c['start'], deadline_ns=c['end'],
                 controller_session=c['controller_session'], bridge_epoch=c['bridge_epoch'],
                 stop_reason=stop_reason,
                 controller_acceptance=c.get('acceptance'), lidar_safety=c['lidar_safety'],
                 stop_certificate=c.get('stop_certificate') if ok else None,
                 last_verified_lidar=(None if c['lidar_display_only'] else
                     {k: c['last_verified_lidar'][k] for k in (
                         'producer_session', 'acquisition_sequence', 'source_stamp_ns')}))
        return r

    def _inhibit(self, reason):
        self.latched = True
        self.recovery_state = 'MOTION_INHIBITED'
        c = self.current or {}
        event = dict(reason=reason, recorded_ns=self.clock(),
            controller_session=self.session, bridge_epoch=self.epoch,
            generation=c.get('generation'), sequence=c.get('sequence'),
            start_ns=c.get('start'), deadline_ns=c.get('end'),
            controller_acceptance=copy.deepcopy(c.get('acceptance')))
        if self.first_failure is None:
            self.first_failure = copy.deepcopy(event)
        self.failure_history.append(event)

    @staticmethod
    def _stop_continuity(request, state):
        if not request or not request.get('result') or request['result'][0] is not True:
            return False
        p, proof = request['packet'], request.get('evidence') or {}
        fields = ('controller_session','host_boot_id','bridge_epoch','generation','sequence','deadline_ns',
                  'last_operation','last_request_generation','last_request_sequence','last_request_issued_ns')
        return bool(p['operation'] == STOP and proof and state
            and all(proof.get(k)==p.get(k) for k in
                ('controller_session','host_boot_id','bridge_epoch','generation','sequence','deadline_ns'))
            and proof.get('last_request_generation')==p['generation']
            and proof.get('last_request_sequence')==p['sequence']
            and proof.get('last_request_issued_ns')==p['issued_ns']
            and proof.get('evaluated_ns',-1)>=p['issued_ns']
            and proof.get('last_operation') == STOP and proof.get('last_request_accepted') is True
            and all(state.get(k) == proof.get(k) for k in fields)
            and state.get('last_request_accepted') is True
            and state.get('evaluated_ns', -1) >= proof.get('evaluated_ns', 0))

    def recover_idle(self, *, current, verify_stop=False):
        """Zero-only recovery after Runtime termination; never admission or progress.

        The app supplies a bounded Runtime idle permit plus local stream/lease
        guards. All publications use the existing fence. ACK waits release it,
        so emergency STOP can supersede this attempt without waiting on HTTP.
        """
        def refused(reason):
            with self.lock:
                self.recovery_state = 'MOTION_INHIBITED' if self.latched else 'READY'
                if getattr(self, '_recovery_token', None) is token:
                    self._recovery_token = None
            return dict(ok=False, reason=reason, motion_authority_created=False)
        token = object()
        with self.lock:
            if self.current is not None or self._recovery_token is not None or not current():
                return dict(ok=False, reason='recovery_not_idle', motion_authority_created=False)
            s = self._status()
            if not self._zero(s):
                return dict(ok=False, reason='recovery_stationary_unverified', motion_authority_created=False)
            # A non-quarantined idle robot needs no new STOP merely for polling.
            if not self.latched and not verify_stop:
                return dict(ok=True, recovered=False, recovery_state=self.recovery_state,
                            motion_authority_created=False)
            session = s['controller_session']
            self.latched = True  # No START during zero-only verification.
            self._recovery_token = token
            self.recovery_state = 'VERIFYING'
        def valid():
            return (self._recovery_token is token and self.current is None and current())
        # Controller restart/unsynchronized identity needs a genuine zero-only
        # SYNC. It never substitutes for the operation-3 STOP below.
        with self.lock:
            need_sync = not (s.get('synchronized') is True and s.get('bridge_epoch') == self.epoch
                             and session == self.session)
        if need_sync:
            ok, why = self._synchronize(current=valid)
            if not ok:
                return refused(why)
        with self.lock:
            s = self._status()
            if (not valid() or not self._zero(s) or s['controller_session'] != session
                    or self.session != session or s.get('bridge_epoch') != self.epoch
                    or s.get('synchronized') is not True):
                return refused('recovery_identity_or_currentness_changed')
            request = self.stop_request
            retained = self._stop_continuity(request, s)
            if not retained:
                generation = max(self.generation, s['generation']) + 1
                if generation >= 2**64:
                    return refused('recovery_generation_exhausted')
                self.generation = generation
                p = self._packet(STOP)
                p.update(generation=generation, sequence=1, deadline_ns=s['deadline_ns'])
                request = self._begin_stop(p, None)
                self.recovery_state = 'STOPPING'
                try:
                    self._publish(p)
                except Exception:
                    self._resolve_stop(request, (False, 'recovery_stop_publication_uncertain'))
                    return refused('recovery_stop_publication_uncertain')
        if not retained:
            result = self._ack(request['packet'], zero=True, stop_request=request)
            self._resolve_stop(request, result)
        with self.lock:
            self.recovery_state = 'VERIFYING'
            after = self._status()
            if (not valid() or self.stop_request is not request or not self._zero(after)
                    or after.get('controller_session') != session or after.get('bridge_epoch') != self.epoch
                    or not self._stop_continuity(request, after)):
                return refused('recovery_stop_identity_or_zero_unverified')
            # STOP's generation floor fences every previous publication. No
            # current executor or resident mission may survive the idle guard.
            self.latched = False
            self.recovery_state = 'RECOVERABLE_IDLE'
            self._recovery_token = None
            return dict(ok=True, recovered=True, recovery_state=self.recovery_state,
                motion_authority_created=False, native_operation=STOP,
                retained_stop=retained, stop_certificate=copy.deepcopy(request['evidence']),
                guarded_controller=dict(after, available=True, command_pending=False,
                    admission_quarantined=False,
                    effective_age_seconds=(self.clock()-after['evaluated_ns'])/1e9))

    def recovery_status(self):
        """GET-only bounded controller evidence; contention grants no authority."""
        if not self.lock.acquire(blocking=False):
            return dict(available=False)
        try:
            s = self._status()
            # Retained native command evidence, not a new STOP/motion expiry.
            # Preserve signed-int64 nanoseconds exactly; never invent a value.
            if (not s or type(s.get('deadline_ns')) is not int
                    or not 0 <= s['deadline_ns'] < 2**63):
                return dict(available=False)
            fields = ('protocol_version', 'controller_session', 'bridge_epoch',
                      'generation', 'sequence', 'evaluated_ns', 'deadline_ns', 'active', 'gait_zero',
                      'linear_x', 'linear_y', 'angular_z', 'last_operation',
                      'last_request_generation', 'last_request_sequence',
                      'last_request_issued_ns', 'last_request_accepted')
            return dict({k: s[k] for k in fields}, available=True,
                        effective_age_seconds=(self.clock()-s["evaluated_ns"])/1e9,
                        command_pending=self.current is not None, admission_quarantined=self.latched,
                        recovery_state=self.recovery_state, first_failure=copy.deepcopy(self.first_failure))
        finally:
            self.lock.release()

    def emergency_stop(self):
        with self.lock:
            self._recovery_token = None  # Emergency always wins over idle recovery.
            c = self.current
            if c:
                c['retired'] = c['cancelled'] = True
            s = self._status()
            if not s:
                request = self._begin_stop(self._packet(EMERGENCY, c), c)
                self._resolve_stop(request, (False, 'unverified_emergency_zero'))
                try:
                    self.transport.emergency_zero()  # Legacy zero is stop-only.
                except Exception:
                    pass
                return dict(ok=False, reason='unverified_emergency_zero')
            self.session = s['controller_session']
            p = self._packet(EMERGENCY, c)
            owner = ({k: s.get(k) for k in ('bridge_epoch', 'generation', 'sequence', 'deadline_ns')}
                     if c is None else None)
            request = self._begin_stop(p, c, controller_owner=owner)
            try:
                self._publish(p)
            except Exception:
                ok, why = self._resolve_stop(request, (False, 'emergency_publication_uncertain'))
                try:
                    self.transport.emergency_zero()
                except Exception:
                    pass
                return dict(ok=ok, reason=why, controller_gait_zero=ok)
        result = self._ack(p, zero=True, stop_request=request)
        ok, why = self._resolve_stop(request, result)
        return dict(ok=ok, reason=why, controller_gait_zero=ok)

    @staticmethod
    def _result(state, reason, attempted, zero):
        return dict(ok=state == 'completed' and zero, state=state, reason=reason,
                    transport_attempted=attempted, controller_gait_zero=zero,
                    completed_progress_credit=state == 'completed' and zero,
                    physical_stop_verified=False)

    def guided_update(self, scope, end_ns, limiting_bound):
        """Explicit handoff contract: ACCEPTED/ACTIVE, never completed credit."""
        axes=tuple(scope['velocity'][k] for k in ('linear_x','linear_y','angular_z'))
        with self.lock:
            s=self._status();old=self.current
            if old is None and (getattr(self,'_guided_stop_receipt',None)or{}).get('episode_id')==scope['episode_id']:
                return dict(ok=False,reason='guided_episode_already_stopped')
            if (self.latched or not s or not s.get('guided_handoff_supported')
                    or s['controller_session']!=scope['controller_session']
                    or s.get('bridge_epoch')!=scope['bridge_epoch']
                    or self.session!=s['controller_session'] or self.epoch!=s['bridge_epoch']):
                return dict(ok=False,reason='guided_native_binding_unverified')
            if old and not old.get('guided'):
                return dict(ok=False,reason='guided_conflicting_bounded_owner')
            if (s['generation']!=scope['previous_generation'] or
                    (old is None and (not self._zero(s) or s['last_operation']!=STOP or not s['last_request_accepted']))
                    or old and (old.get('scope_id')!=scope['episode_id'] or old['retired']
                        or not s['active'] or s['generation']!=old['generation'])):
                return dict(ok=False,reason='guided_predecessor_not_current')
            if old is None:
                entry=scope.get('entry_stop')or{};request=self.stop_request or{}
                packet=request.get('packet')or{};resolved=request.get('result')
                if (any(s.get(k)!=entry.get(k)for k in ('generation','sequence','last_request_issued_ns'))
                        or not resolved or resolved[0]is not True
                        or packet.get('operation')!=STOP
                        or any(packet.get(k)!=entry.get(k)for k in ('generation','sequence'))
                        or packet.get('issued_ns')!=entry.get('last_request_issued_ns')):
                    return dict(ok=False,reason='guided_entry_STOP_certificate_superseded')
            now=self.clock()
            if now<=s['evaluated_ns']:
                return dict(ok=False,reason='guided_clock_not_after_status')
            if end_ns<=now:
                # This gate precedes generation allocation and native publish.
                # A caller may retain the exact entry STOP ONLY for this same
                # conclusively undispatched request, never an uncertain ACK.
                return dict(ok=False,reason='guided_evidence_expired',native_dispatch_attempted=False,
                    refusal_proof=dict(version=1,stage='before_native_publication',scope=copy.deepcopy(scope),
                        deadline_ns=end_ns,evaluated_ns=now,limiting_bound=limiting_bound))
            if end_ns>now+1_000_000_000:
                return dict(ok=False,reason='guided_evidence_expired')
            self.generation=max(self.generation,s['generation'])+1
            c=dict(generation=self.generation,sequence=1,start=now,end=end_ns,axes=axes,
                controller_session=self.session,bridge_epoch=self.epoch,retired=False,cancelled=False,
                last_send=now,stop_packet=None,stop_result=None,stop_certificate=None,
                lidar_safety=dict(permitted=True,mode='display_only',reason='existing_supervised_guidance'),
                last_verified_lidar={},lidar_display_only=True,next_safety_check=0,safety_failure=None,
                guided=True,ack_pending=True,limiting_bound=limiting_bound,scope_id=scope['episode_id'],previous_generation=s['generation'],
                source_stamp_ns=int(scope['source_frame_stamp_ns']),guidance_scope=scope['scope_digest'],
                producer_session=scope['producer_digest'],next_heartbeat=now+HEARTBEAT_NS)
            if old:old['retired']=True
            self.current=c
            p=self._packet(START,c);p['operation']=5
            p.update({k:c[k]for k in ('previous_generation','source_stamp_ns','guidance_scope','producer_session')})
            try:self._publish(p)
            except Exception:
                c['safety_failure']='guided_publication_uncertain'
                return dict(ok=False,reason=c['safety_failure'])
        ok,why=self._ack(p)
        with self.lock:
            s=self._status();c['ack_pending']=False
            if (not ok or why!='controller_accepted' or self.current is not c or c['retired']
                    or not s or not s['active'] or s['generation']!=c['generation']):
                c['safety_failure']='guided_ack_unverified:'+str(why)
                return dict(ok=False,reason=c['safety_failure'])
            accepted=self.transport.acknowledgement(p)
            if not accepted or accepted.get('last_operation')!=5:return dict(ok=False,reason='guided_exact_ACK_unavailable')
            return dict(ok=True,state='ACTIVE',completed=False,completed_progress_credit=False,
                controller_session=self.session,bridge_epoch=self.epoch,generation=c['generation'],
                sequence=c['sequence'],deadline_ns=c['end'],ack=copy.deepcopy(accepted),episode_id=c['scope_id'],
                remaining_seconds=max(0.,(c['end']-self.clock())/1e9))

    def guided_tick(self, *, authority_current=lambda:False):
        """Runs in the existing20Hz stream worker; sole guided heartbeat writer."""
        with self.lock:
            c=self.current
            if not c or not c.get('guided'):return None
            if c['retired']or c.get('ack_pending'):return None
            s=self._status();now=self.clock()
            authority_ok=authority_current()
            valid=bool(authority_ok and s and s['active'] and now<c['end']
                and s['controller_session']==c['controller_session'] and s['bridge_epoch']==c['bridge_epoch']
                and s['generation']==c['generation'] and not c['safety_failure'])
            if not valid:
                native_reason=(s or{}).get('reason','guided_native_status_unavailable')
                if (authority_ok and now>=c['end'] and native_reason in
                        ('command_deadline_expired','command_active','guided_segment_active')):
                    if c.get('limiting_bound')=='camera':native_reason='guided_camera_deadline_expired'
                    elif c.get('limiting_bound')in('ownership','live_motion'):native_reason='guided_authority_deadline_expired'
                c['safety_failure']=c['safety_failure'] or native_reason
                if native_reason not in ('guided_camera_deadline_expired','guided_authority_deadline_expired'):self._inhibit(native_reason)
                stop=True;p=None
            elif now>=c['next_heartbeat']:
                stop=False;c['sequence']+=1;p=self._packet(HEARTBEAT,c)
                p.update({k:c[k]for k in ('previous_generation','source_stamp_ns','guidance_scope','producer_session')})
                self._publish(p);c['last_send']=now;c['next_heartbeat']=now+HEARTBEAT_NS
            else:return None
        if stop:return self.guided_stop(c['scope_id'])
        ok,why=self._ack(p)
        with self.lock:
            if self.current is not c or c['retired']:return None
            if not ok or why!='controller_accepted':
                # A positively accepted heartbeat can be observed after this
                # command's immutable end. Preserve the real deadline STOP;
                # only an exact, fresh, zero native expiry can use its existing
                # bounded source/authority recovery classification.
                s=self._status();now=self.clock()
                expiry=bool(ok and why=='command_deadline_expired'
                    and authority_current() and now>=c['end'] and s and self._zero(s)
                    and s.get('reason')=='command_deadline_expired'
                    and s.get('last_request_accepted')is True
                    and all(s.get(k)==p.get(k)for k in ('controller_session','bridge_epoch','generation','sequence','deadline_ns'))
                    and s.get('last_operation')==HEARTBEAT
                    and s.get('last_request_generation')==p['generation']
                    and s.get('last_request_sequence')==p['sequence']
                    and s.get('last_request_issued_ns')==p['issued_ns'])
                if expiry and c.get('limiting_bound')in('camera','ownership','live_motion'):
                    c['safety_failure']=('guided_camera_deadline_expired'if c['limiting_bound']=='camera'
                        else'guided_authority_deadline_expired')
                else:
                    c['safety_failure']='guided_heartbeat_ack_unverified'
                    self._inhibit(c['safety_failure'])
        if c['safety_failure']:return self.guided_stop(c['scope_id'])
        return dict(ok=True)

    def guided_stop(self, episode_id):
        """STOP latest actual owned generation; never recertify an old generation."""
        with self.lock:
            c=self.current
            if c is None:
                r=getattr(self,'_guided_stop_receipt',None);s=self._status()
                cert=(r or{}).get('stop_certificate')or{}
                keys=('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns')
                if r and r['episode_id']==episode_id and self._zero(s) and all(s.get(k)==cert.get(k)for k in keys):
                    return copy.deepcopy(r)
                return dict(ok=False,reason='guided_stop_owner_or_continuity_missing')
            if not c.get('guided') or c['scope_id']!=episode_id:
                return dict(ok=False,reason='guided_stop_episode_mismatch')
            c['retired']=True
            s=self._status()
            if (not s or s['controller_session']!=c['controller_session'] or s['bridge_epoch']!=c['bridge_epoch']
                    or s['generation']not in(c['generation'],c['previous_generation'])):
                self._inhibit('guided_stop_actual_owner_unverified')
                return dict(ok=False,reason='guided_stop_actual_owner_unverified')
            # Preserve a native safety failure BEFORE issuing a later STOP;
            # routine recovery must never erase/forgive the watchdog's first cause.
            if c['stop_packet']is None and not s['active']:
                native_reason=s.get('reason','guided_native_inactive')
                if native_reason=='command_deadline_expired' and c.get('limiting_bound')in('camera','ownership','live_motion'):
                    kind='guided_camera_deadline_expired'if c['limiting_bound']=='camera'else'guided_authority_deadline_expired'
                    c['safety_failure']=c['safety_failure']or kind
                else:
                    c['safety_failure']=c['safety_failure']or native_reason
                    self._inhibit(c['safety_failure'])
            # If a handoff ACK failed, only actual native status selects STOP's
            # generation. No motion or progress is authorized by this read.
            if c['stop_packet']is None:
                c['generation']=s['generation'];c['sequence']=max(c['sequence'],s['sequence'])
                c['end']=s['deadline_ns']
        ok,why=self._stop(c)
        with self.lock:
            result=dict(ok=ok,episode_id=episode_id,native_operation='STOP',host_boot_id=self.host,
                scope_digest=c['guidance_scope'],stop_packet=copy.deepcopy(c.get('stop_packet')),
                controller_gait_zero=ok,completed=False,completed_progress_credit=False,
                reason=why,stop_certificate=copy.deepcopy(c.get('stop_certificate')),
                fault=c.get('safety_failure'))
            if ok and self.current is c:
                self.current=None;self._guided_stop_receipt=copy.deepcopy(result)
            return result
