"""Bounded acoustic turns on the existing relay's SpokenExchange/audio gates.

Only a currently verified Runtime request can trigger sound. Nothing here
accepts mission, admission, ownership, motion, turn or navigation commands.
"""
import math
from collections import deque
from functools import lru_cache
import tempfile
import threading
import time
from pathlib import Path



@lru_cache(maxsize=1)
def _local_boot_id():
    value = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    if not value:
        raise ValueError('nonmotion_local_boot_missing')
    return value


class _PermitLifetime:
    """Same-host audio-only budget; expires irreversibly, never grants motion."""
    def __init__(self, request, clock, *, purpose="cooperative_acoustic_playback", playback_budget_seconds=None):
        self.request, self.clock, self.purpose = request, clock, purpose
        self.lock = threading.Lock()
        self.playback_budget_ns = None if playback_budget_seconds is None else round(playback_budget_seconds*1e9)
        if self.playback_budget_ns not in (None,10000000000,12000000000):raise ValueError('existing_playback_budget_required')
        self.playback_started_ns = self.playback_deadline_ns = None
        self.asset_binding = None
        self.expires = self.issued = None
        self.evidence_expires = None
        self.dead = False
        self.request_durations = deque(maxlen=4)
        self.failure = None
        self.first_issued = None
        self.first_budget = None
        self.request_highwater = 0.
        self.accepted_permits = 0
        self.completed_ns = None
        self.timing = deque(maxlen=64)

    def observe_request(self, duration, *, started=None):
        if type(duration) in (int,float) and math.isfinite(duration) and duration>=0:
            with self.lock:
                self.request_durations.append(duration)
                self.request_highwater=max(self.request_highwater,duration)
                self.timing.append(dict(event='permit_fetch',started_monotonic_ns=int(started*1e9)if started is not None else None,
                    completed_monotonic_ns=int(self.clock()*1e9),duration_seconds=duration))

    def renewal_delay(self):
        with self.lock:
            now=self.clock()
            remaining=0. if self.dead or self.completed_ns is not None or self.expires is None else max(0.,self.expires/1e9-now)
            # First renewal starts immediately. Thereafter reserve one measured
            # high-water fetch plus an equal variability allowance. This only
            # schedules work earlier: it never extends a permit or revives one.
            delay=0. if self.accepted_permits<=1 else min(.2,max(0.,remaining-2*self.request_highwater-.01))
            event=dict(event='renewal_scheduled',decided_monotonic_ns=int(now*1e9),delay_seconds=delay,
                expires_monotonic_ns=self.expires,remaining_seconds=remaining,fetch_highwater_seconds=self.request_highwater)
            self.timing.append(event)
            return delay

    def begin_playback(self, asset):
        """Consume this nonce once, using fresh evidence at actual dispatch.

        Native evidence is never prolonged. Subsequent fresh monitoring updates
        may renew operator scope, never this immutable playback deadline.
        """
        with self.lock:
            now=int(self.clock()*1e9)
            if (self.dead or self.completed_ns is not None or self.playback_started_ns is not None
                    or self.playback_budget_ns is None or self.expires is None or now>=self.expires
                    or self.evidence_expires is None or now>=self.evidence_expires):
                self._failed('playback_admission_expired_or_consumed',now);return False
            valid=(isinstance(asset,dict)and asset.get('ok')is True and asset.get('sound_produced')is False
                and asset.get('robot_id')==self.request.get('leader')
                and asset.get('beacon_format')=='chirp-700-3000-three-v1'
                and asset.get('announcement')==('' if self.request.get('beacon_component')=='chirps_only' else 'I have arrived at Marvin.')
                and type(asset.get('sha256'))is str and len(asset['sha256'])==64
                and all(c in '0123456789abcdef'for c in asset['sha256'])
                and asset.get('sample_rate_hz')==48000 and asset.get('tone_frames')==144000
                and type(asset.get('tone_offset_frames'))is int
                and (asset['tone_offset_frames']==0 if self.request.get('beacon_component')=='chirps_only' else asset['tone_offset_frames']>0)
                and type(asset.get('waveform_duration_seconds'))in(int,float)
                and math.isfinite(asset['waveform_duration_seconds'])
                and asset['waveform_duration_seconds']==(asset['tone_offset_frames']+144000)/48000
                and 0<asset['waveform_duration_seconds']<self.playback_budget_ns/1e9)
            if not valid:self._failed('playback_prepared_asset_invalid',now);return False
            self.playback_started_ns=now;self.playback_deadline_ns=now+self.playback_budget_ns
            self.expires=min(self.expires,self.playback_deadline_ns)
            self.asset_binding=dict(robot_id=asset['robot_id'],sha256=asset['sha256'],
                waveform_duration_seconds=asset['waveform_duration_seconds'],beacon_format=asset['beacon_format'])
            self.timing.append(dict(event='playback_transaction_admitted',monotonic_ns=now,
                deadline_monotonic_ns=self.playback_deadline_ns,asset=dict(self.asset_binding)))
            return True

    def finish_playback(self):
        with self.lock:
            now=int(self.clock()*1e9)
            if (self.dead or self.completed_ns is not None or self.expires is None or now>=self.expires
                    or self.playback_budget_ns is not None and self.playback_started_ns is None):
                self._failed('permit_not_current_at_playback_completion',now)
                return False
            self.completed_ns=now
            self.timing.append(dict(event='playback_completed_authorized',monotonic_ns=now,expires_monotonic_ns=self.expires))
            return True

    def timing_snapshot(self):
        with self.lock:
            return dict(first_budget=self.first_budget,fetch_highwater_seconds=self.request_highwater,
                completed_monotonic_ns=self.completed_ns,playback_started_monotonic_ns=self.playback_started_ns,
                playback_deadline_monotonic_ns=self.playback_deadline_ns,asset_binding=self.asset_binding,events=list(self.timing))

    def _failed(self, predicate, now):
        if self.failure is None:
            self.failure=dict(failed_predicate=predicate,checked_monotonic_ns=now,
                              previous_expires_monotonic_ns=self.expires,
                              previous_evidence_expires_monotonic_ns=self.evidence_expires,
                              maximum_request_seconds=self.request_highwater)
        self.dead=True

    def current(self):
        with self.lock:
            if self.completed_ns is not None:return False
            if self.dead or self.expires is None or int(self.clock()*1e9) >= self.expires:
                self._failed('permit_expired_or_missing',int(self.clock()*1e9))
                return False
            return True

    def remaining(self):
        with self.lock:
            if self.dead or self.completed_ns is not None or self.expires is None:
                return 0.
            return max(0., self.expires/1e9-self.clock())

    def evidence_window(self):
        with self.lock:
            end=self.expires
            if self.completed_ns is not None and end is not None:end=min(end,self.completed_ns)
            if self.failure and end is not None:end=min(end,self.failure['checked_monotonic_ns'])
            return dict(start_monotonic_ns=self.first_issued,end_monotonic_ns=end,
                        time_basis='TONY2 host monotonic; receiver requires ready-exchange bracket',
                        authorization_valid_now=self.completed_ns is None and not self.dead and end is not None and int(self.clock()*1e9)<end,
                        playback_completed_authorized=self.completed_ns is not None,
                        native_evidence_expires_monotonic_ns=self.evidence_expires,
                        native_evidence_current_now=self.evidence_expires is not None and int(self.clock()*1e9)<self.evidence_expires,
                        playback_deadline_monotonic_ns=self.playback_deadline_ns,asset_binding=self.asset_binding)

    def update(self, state):
        try:
            boot = _local_boot_id()  # No I/O under the lifetime lock.
        except (OSError, ValueError):
            with self.lock: self.dead = True
            return False
        with self.lock:
            now = int(self.clock()*1e9)
            if self.completed_ns is not None:return False
            if self.dead or self.expires is not None and now >= self.expires:
                self._failed('permit_expired_before_renewal',now)
                return False
            budget = state.get('nonmotion_permit') or {}
            try:
                issued, expires = budget.get('issued_monotonic_ns'), budget.get('expires_monotonic_ns')
                evidence_expires=budget.get('evidence_expires_monotonic_ns')
                scope_expires=budget.get('scope_expires_monotonic_ns')
                allowance=budget.get('renewal_allowance_ns')
                valid = (state.get('ok') is True and state.get('request') == self.request
                    and type(budget.get('schema')) is int and budget['schema'] == (3 if self.playback_budget_ns is not None else 2) and budget.get('purpose') == self.purpose
                    and budget.get('motion_authority_created') is False
                    and budget.get('host_boot_id') == boot
                    and all(budget.get(k) == self.request.get(k) for k in ('request_id','parent_mission_id'))
                    and type(issued) is int and type(expires) is int
                    and type(evidence_expires) is int and type(scope_expires) is int
                    # Every new admission/monitor response must still carry
                    # genuinely current native evidence within the existing500ms.
                    and 0 <= issued <= now < evidence_expires
                    and 0 < evidence_expires-issued <= 500000000
                    and now < expires <= scope_expires
                    and (self.issued is None or issued > self.issued))
                if self.playback_budget_ns is None:
                    valid=valid and type(allowance)is int and allowance==100000000 and expires<=evidence_expires+allowance and 0<expires-issued<=600000000
                else:
                    valid=(valid and type(budget.get('playback_budget_ns'))is int
                        and budget['playback_budget_ns']==self.playback_budget_ns
                        and type(budget.get('maximum_playbacks'))is int and budget['maximum_playbacks']==1
                        and budget.get('playback_operation_id')==self.request['request_id']
                        and budget.get('playback_robot_id')==self.request['leader']
                        and budget.get('playback_format')=='chirp-700-3000-three-v1'
                        and 0<expires-issued<=self.playback_budget_ns)
            except (ValueError, TypeError, AttributeError, OSError):
                valid = False
            if not valid:
                self._failed('permit_invalid_or_nonadvancing',now)
                if state.get('reason')is not None:self.failure.setdefault('producer_reason',state['reason'])
                if isinstance(state.get('transport'),dict):
                    self.failure.setdefault('transport', {k:str(state['transport'].get(k))[:500] for k in ('status_code','error')})
                return False
            if self.first_issued is None:
                self.first_issued=issued
                self.first_budget=dict(schema=budget['schema'],playback_budget_ns=self.playback_budget_ns,issued_monotonic_ns=issued,expires_monotonic_ns=expires,evidence_expires_monotonic_ns=evidence_expires,scope_expires_monotonic_ns=scope_expires,renewal_allowance_ns=allowance,accepted_monotonic_ns=now)
            self.issued, self.expires = issued, min(expires,self.playback_deadline_ns)if self.playback_deadline_ns is not None else expires
            self.evidence_expires=evidence_expires
            self.accepted_permits+=1
            self.timing.append(dict(event='permit_accepted',issued_monotonic_ns=issued,grant_expires_monotonic_ns=expires,expires_monotonic_ns=self.expires,playback_deadline_monotonic_ns=self.playback_deadline_ns,evidence_expires_monotonic_ns=evidence_expires,renewal_allowance_ns=allowance,accepted_monotonic_ns=now))
            return True


def bearing_candidate(turn):
    """Coarse, uncertain search sector from timed voiced USB reads, not ASR."""
    association = turn.get('direction_association') or {}
    samples = association.get('raw_observations') or []
    capture = turn.get('capture') or {}
    angle = association.get('calibrated_degrees')
    if (turn.get('duplicate_ignored') is True
            or (turn.get('playback') or {}).get('ok') is not True
            or association.get('status') != 'ASSOCIATED'
            or association.get('fresh_at_capture') is not True or len(samples) < 3
            or type(angle) not in (int,float) or not math.isfinite(angle)):
        return None
    # A quiet pre/post interval is required. Contemporaneous unrelated speech
    # or a stable reflection still cannot be authenticated by timing alone.
    lower = capture.get('pcm_running_observed_monotonic_ns')
    upper = capture.get('capture_ended_monotonic_ns')
    all_samples = capture.get('authorized_direction_observations',capture.get('direction_observations'))or[]
    if type(lower) is not int or type(upper) is not int:
        return None
    pre = [s for s in all_samples if lower <= s.get('sample_monotonic_ns',-1) < lower+250000000]
    post = [s for s in all_samples if upper-250000000 < s.get('sample_monotonic_ns',-1) <= upper]
    if not pre or not post or any(s.get('voice_activity') is not False for s in pre+post):
        return None
    values = sorted({s['calibrated_degrees'] for s in samples})
    arc = 0 if len(values)==1 else 360-max((values[(i+1)%len(values)]-values[i])%360 for i in range(len(values)))
    if arc > 60 or association.get('circular_concentration',0) < .9:
        return None
    sector = ('FRONT','RIGHT','REAR','LEFT')[int((angle+45)//90)%4]
    return dict(sector=sector,uncertainty_half_width_degrees=45,
        robot_relative_clockwise_degrees=angle,observed_spread_degrees=arc,
        observations=len(samples),fresh_at_capture=True,current=False,
        source_boot_id=samples[-1]['source_boot_id'],
        last_host_sample_monotonic_ns=samples[-1]['sample_monotonic_ns'],
        source_association='coordinated_speaker_window_and_speech_activity_only',
        speaker_identity_authenticated=False,dsp_source_age_known=False,
        direct_path_verified=False,motion_eligible=False)


from contextlib import contextmanager


@contextmanager
def beacon_evidence_directory(exchange,request):
    root=exchange.records_root/'cooperative-beacon';root.mkdir(parents=True,exist_ok=True,mode=0o700)
    # Only our fixed hash-named directories; never touch other hearing records.
    import hashlib,shutil
    key=hashlib.sha256((request['parent_mission_id']+request['request_id']).encode()).hexdigest()[:32]
    directory=root/key
    if directory.exists():raise FileExistsError('beacon_evidence_identity_already_recorded')
    directories=sorted((x for x in root.iterdir()if x.is_dir()and not x.is_symlink()),key=lambda x:x.stat().st_mtime,reverse=True)
    total=0
    for index,d in enumerate(directories):
        total+=sum(f.stat().st_size for f in d.rglob('*')if f.is_file())
        if index>=15 or total>60*1024*1024:shutil.rmtree(d)
    directory.mkdir(mode=0o700)
    yield str(directory)


def prepare_beacon_audio(exchange,*,request_id=None,stationary=False,beacon=False):
    """Existing workers synthesize PCM and warm SSH, with no ALSA/capture."""
    from concurrent.futures import ThreadPoolExecutor
    from voice_relay.audio_targets import warm_audio_transport
    from robot_spoken_exchange import QUESTION
    from onboard_speech import BEACON_TEXT
    started=time.monotonic_ns()
    if stationary:
        tasks={'mayday':lambda:exchange.speakers['mayday'].prepare(BEACON_TEXT,beacon=True)if beacon else exchange.speakers['mayday'].prepare(QUESTION),
               'jackie':lambda:warm_audio_transport('jackie')}
    else:
        if not isinstance(request_id,str)or len(request_id)!=32 or any(c not in '0123456789abcdef'for c in request_id):raise ValueError('preparation_request_id')
        tasks={r:(lambda r=r:exchange.speakers[r].prepare(BEACON_TEXT,beacon=True))for r in ('mayday','jackie')}
    with ThreadPoolExecutor(2)as pool:
        futures={r:pool.submit(task)for r,task in tasks.items()};results={r:f.result()for r,f in futures.items()}
    return dict(ok=True,request_id=request_id,prepared=True,sound_produced=False,motion_authority_created=False,
                preparation_started_monotonic_ns=started,preparation_completed_monotonic_ns=time.monotonic_ns(),robots=results)


def _prepare_playback(exchange, leader, follower, *, chirps_only=False):
    from concurrent.futures import ThreadPoolExecutor
    from onboard_speech import BEACON_TEXT
    from voice_relay.audio_targets import warm_audio_transport
    started=time.monotonic_ns()
    with ThreadPoolExecutor(2)as pool:
        pcm=pool.submit(exchange.speakers[leader].prepare,BEACON_TEXT,beacon=True,**({'chirps_only':True}if chirps_only else{}))
        transport=pool.submit(warm_audio_transport,follower)
        asset=pcm.result();receiver=transport.result()
    if asset.get('ok')is not True or asset.get('sound_produced')is not False:
        raise ValueError('soundless_beacon_preparation_required')
    return dict(started_monotonic_ns=started,completed_monotonic_ns=time.monotonic_ns(),
        leader=leader,follower=follower,prepared=asset,receiver_transport=receiver,sound_produced=False)


def beacon_response_summary(result):
    """Keep the existing bounded RPC for decisions, full beam evidence on disk.

    Selection has ALREADY used the full PCM/USB evidence. Only repeated raw
    diagnostic arrays are omitted here; identity, time bounds, verdicts,
    cancellation and playback proof are preserved byte-for-value.
    """
    import copy, hashlib, json
    from robot_spoken_exchange import retain_audio_evidence
    reply = copy.deepcopy(result)
    try:
        path = Path(result['evidence_path']) / 'relay-response.json'
        retain_audio_evidence(path, result)  # Existing 1MiB metadata/atomic-write bound.
        raw = path.read_bytes()
        reply['response_evidence'] = dict(path=str(path), bytes=len(raw),
            sha256=hashlib.sha256(raw).hexdigest(), retained=True)
    except Exception as exc:
        # Diagnostic persistence never changes an executed/authorized result.
        # _turn already retained the original audio and per-register evidence.
        reply['response_evidence'] = dict(retained=False, error_type=type(exc).__name__)
    def bearing_summary(value):
        if not isinstance(value, dict):return value
        value = dict(value)
        if isinstance(value.get('per_chirp'), list):
            value['per_chirp'] = [{k:v for k,v in row.items() if k != 'support'}
                if isinstance(row, dict) else row for row in value['per_chirp']]
        return value
    for key in ('bearing', 'sector_selection'):
        if key in reply:reply[key] = bearing_summary(reply[key])
    for turn in reply.get('turns', []):
        if isinstance(turn, dict) and 'bearing' in turn:
            turn['bearing'] = bearing_summary(turn['bearing'])
    association = reply.get('tone_direction')
    if isinstance(association, dict):
        association.pop('direct_beam_windows', None)
        for pulse in association.get('pulses', []):
            if isinstance(pulse, dict):pulse.pop('raw_USB_observations', None)
    return reply


def run_beacons(exchange, payload, permit, *, clock=time.monotonic, wait=None):
    """One fixed announcement + exactly three rising 700-3000Hz chirps, no caller audio.

    permit() polls the Runtime's read-only native identity/zero/authority check.
    Existing nonce/USB/capture association is reused; raw microphone clocks are
    never compared with Runtime or the speaker's host clock.
    """
    if set(payload) != {'request_id', 'parent_mission_id'}:
        raise ValueError('acoustic_request_identity_only')
    initial_started=clock()
    state = permit()
    initial_duration=clock()-initial_started
    request = state.get('request') or {}
    if (not state.get('ok') or any(request.get(k) != payload[k] for k in payload)
            or request.get('active') is not True
            or {request.get('leader'), request.get('follower')} != {'mayday', 'jackie'}):
        raise ValueError('current_verified_runtime_beacon_request_required')
    signal = state.get('marvin_found') or {}
    expected_state='STATIONARY_AUDIO_TEST'if request.get('orientation_test')is True else'MARVIN_FOUND'
    if (signal.get('state') != expected_state
            or signal.get('leader_robot_id') != request['leader']
            or signal.get('mission_id') != request.get('leader_mission_id')
            or signal.get('parent_mission_id') != request['parent_mission_id']):
        raise ValueError('verified_marvin_found_identity_mismatch')
    chirps_only=request.get('beacon_component')=='chirps_only'
    preparation=_prepare_playback(exchange,request['leader'],request['follower'],chirps_only=chirps_only)
    prepared_request=dict(request)
    started=clock();state=permit();prepared_duration=clock()-started
    if state.get('request')!=prepared_request or state.get('marvin_found')!=signal or state.get('ok')is not True:
        raise ValueError('beacon_authorization_changed_during_preparation')
    lifetime = _PermitLifetime(request, clock, playback_budget_seconds=10)
    lifetime.observe_request(initial_duration)
    lifetime.observe_request(prepared_duration,started=started)
    if not lifetime.update(state):
        raise ValueError('current_nonmotion_permit_lifetime_required')
    control = getattr(permit, 'control', None)
    if callable(control) and (state.get('nonmotion_permit') or {}).get('control_monitor') != 'v1':
        raise ValueError('acoustic_control_monitor_version_required')
    if not exchange._operation.acquire(blocking=False):
        return dict(ok=False, reason='existing_audio_exchange_busy', **payload,
                    leader=request['leader'], follower=request['follower'])
    consumed = getattr(exchange, '_cooperative_beacons_consumed', None)
    if consumed is None:
        consumed = exchange._cooperative_beacons_consumed = deque(maxlen=32)
    identity = (request['parent_mission_id'], request['request_id'])
    if identity in consumed:
        exchange._operation.release()
        raise ValueError('cooperative_beacon_request_already_consumed')
    consumed.append(identity)
    stop = threading.Event()
    renew_stop=threading.Event();playback_complete=threading.Event()
    wait = wait or stop.wait
    deadline = clock() + 60
    result = dict(ok=False, **payload, leader=request['leader'], follower=request['follower'],
        turns=[],bearing=None,motion_eligible=False,preparation=preparation,timings=dict(relay_initial_permit_started_monotonic_ns=int(initial_started*1e9),relay_initial_permit_completed_monotonic_ns=time.monotonic_ns(),verified_arrival_monotonic_ns=request.get('verified_arrival_monotonic_ns')),
        limitation='Timing/VAD gives an uncertain sector, not source authentication, range or direct-path proof')

    beacon=dict(status='PENDING',request_id=request['request_id'],
        parent_mission_id=request['parent_mission_id'],leader=request['leader'],
        follower=request['follower'],playback_confirmed=False,audibility_verified=False)
    def progress(status, **detail):
        beacon.update(status=status,**detail)
        beacon['observed_monotonic_seconds']=clock()
        update=getattr(exchange,'_update',None)
        if callable(update):
            try:update(cooperative_beacon=dict(beacon))
            except Exception:pass  # Presentation cannot change permit/speech behavior.
    progress('PENDING')

    def current():
        valid = (not stop.is_set() and clock() < deadline and lifetime.current()
                 and exchange._operation.locked())
        if not valid and lifetime.completed_ns is None: stop.set()
        return valid

    def completion_current():
        return bool(not stop.is_set()and clock()<deadline and exchange._operation.locked()
            and(playback_complete.is_set()or lifetime.current()))
    permit_lock=threading.Lock()
    def refresh():
        with permit_lock:
            started=clock();latest=permit();lifetime.observe_request(clock()-started,started=started)
            return playback_complete.is_set()or lifetime.update(latest)
    def before_playback():
        if not refresh()or not current()or not lifetime.begin_playback(preparation['prepared']):
            raise ValueError('beacon_transaction_admission_failed')
        return preparation['prepared']
    def playback_finished():
        if not current()or not lifetime.finish_playback():raise ValueError('beacon_permit_lost_at_playback_completion')
        playback_complete.set();renew_stop.set()

    def watch():
        # Same read-only permit path and timeout. Renew before a short residual
        # evidence budget, never after its expiry. Bound the poll rate/duration.
        while True:
            if renew_stop.is_set():break
            remaining = lifetime.remaining()
            if remaining <= 0:
                if lifetime.completed_ns is not None:break
                lifetime.current()  # Pin expiry before the stop event short-circuits current().
                stop.set(); break
            if renew_stop.wait(lifetime.renewal_delay()):
                break
            try:
                if callable(control):
                    # The admitted transaction remains bounded by its existing
                    # lease/deadline while one native read completes. Veto-only
                    # control checks keep STOP/revocation responsive; they NEVER
                    # renew the permit or supply fresh native evidence.
                    done = threading.Event();box = {}
                    def read_native():
                        try:box['accepted'] = refresh()
                        except Exception as exc:box['error'] = exc
                        finally:done.set()
                    threading.Thread(target=read_native, name='existing-relay-native-permit', daemon=True).start()
                    while not done.wait(.2):
                        if renew_stop.is_set():return
                        if not current():return
                        status = control()
                        if (status.get('ok') is not True or status.get('control_only') is not True
                                or status.get('motion_authority_created') is not False
                                or status.get('host_boot_id') != _local_boot_id()
                                or status.get('request') != request):
                            with lifetime.lock:
                                lifetime._failed('acoustic_control_rejected', int(clock()*1e9))
                                lifetime.failure.setdefault('producer_reason', status.get('reason'))
                            stop.set();return
                    if 'error' in box:raise box['error']
                    accepted = box.get('accepted') is True
                else:
                    accepted=refresh()
                if playback_complete.is_set():break
                if not accepted:
                    if lifetime.completed_ns is not None:break
                    stop.set()
            except Exception as exc:
                if lifetime.completed_ns is not None:break
                with lifetime.lock:
                    lifetime._failed('permit_fetch_failed',int(clock()*1e9))
                    lifetime.failure.setdefault('error_type',type(exc).__name__)
                stop.set()

    watcher = threading.Thread(target=watch, name='existing-relay-beacon-currentness', daemon=True)
    try:
        # Do not read the dashboard's retained LAST DETECTED direction cache.
        if any(exchange.displays[r].calibration is None for r in ('mayday', 'jackie')):
            raise ValueError('robot_audio_mount_calibration_unavailable')
        watcher.start()
        with beacon_evidence_directory(exchange,request)as directory:
            result['evidence_path']=directory
            for index in range(1):
                # The watcher is the single continuing permit reader. Parallel
                # synchronous reads can race its newer response and consume the
                # very lifetime they are meant to renew.
                if not current():
                    break
                target = Path(directory)/str(index);target.mkdir()
                from onboard_speech import BEACON_TEXT
                turn = exchange._turn(request['follower'], request['leader'], BEACON_TEXT,
                    target, 'COOPERATIVE_BEACON', [], current=current, speech_budget=10,transcribe=False,progress=progress,authorized_window=lifetime.evidence_window,origin_monotonic_ns=request.get("verified_arrival_monotonic_ns"),beacon=True,playback_finished=playback_finished,completion_current=completion_current,before_playback=before_playback,chirps_only=chirps_only)
                from beacon_signal import select_chirp_sector
                association=turn.get('direction_association')or{}
                capture=turn.get('capture')or{}
                expected_serial={'mayday':'100005504262500419','jackie':'100005504262500326'}[request['follower']]
                selected=select_chirp_sector(association,capture,exchange.displays[request['follower']].calibration,
                    robot_id=request['follower'],device_serial=expected_serial)
                candidate=(dict(selected,request_id=request['request_id'],parent_mission_id=request['parent_mission_id'],
                    leader=request['leader'],follower=request['follower'],authorization_host_boot_id=_local_boot_id())if selected['status']in('COARSE_SECTOR_HINT','COARSE_SEARCH_REGION')else None)
                result['tone_direction']=association
                result['sector_selection']=selected
                result['bearing']=candidate
                reception=turn.get('beacon_reception')or{}
                if candidate is None and reception.get('status')!='VERIFIED_BEACON':
                    result['failure_stage']='beacon_verification'
                if turn.get('ok')is True and reception.get('status')=='VERIFIED_BEACON':
                    result['beacon_reception']=dict(reception,request_id=request['request_id'],
                        parent_mission_id=request['parent_mission_id'],leader=request['leader'],follower=request['follower'],
                        authorization_host_boot_id=_local_boot_id())
                # Received pattern and acoustic direction are distinct proofs.
                # A verified pattern may start an UNKNOWN-direction camera sweep.
                result['ok']=bool(turn.get('ok')is True and(candidate is not None
                    or result.get('beacon_reception',{}).get('status')=='VERIFIED_BEACON'))
                # Keep metadata, not image/audio bytes or arbitrary ASR text.
                result['turns'].append(dict(ok=turn.get('ok') is True,evidence_path=str(target),
                    playback=turn.get('playback'),
                    capture_id=turn.get('capture_id'), bearing=candidate,
                    reason=(turn.get('direction_association') or {}).get('association_quality')))
        # Require the continuing unexpired permit through completion. Runtime
        # independently rechecks the actual native permit after this response.
        if not completion_current():
            result.update(ok=False, bearing=None, reason='beacon_cancelled_or_permit_lost')
    except Exception as exc:
        result.update(ok=False, bearing=None, reason=str(exc),
            acoustic_failure=getattr(exc,'acoustic_failure',None))
        if str(exc).startswith('Capture readiness failed:'):result['failure_stage']='capture_readiness'
        elif str(exc).startswith('Capture failed:'):result['failure_stage']='capture_delivery'
    finally:
        if result.get('reason') or not beacon.get('playback_confirmed'):
            progress('FAILED',reason=result.get('reason') or 'playback_not_confirmed')
        result['beacon']=dict(beacon)
        result['permit_failure']=dict(lifetime.failure) if lifetime.failure else None
        result['permit_timing']=lifetime.timing_snapshot()
        stop.set();renew_stop.set()
        if watcher.ident is not None:
            watcher.join(timeout=1)
        capture=getattr(exchange,'_cooperative_capture_done',None)
        result['operation_settled']=bool(getattr(exchange,'_cooperative_audio_settled',False)
            and (capture is None or capture.is_set())
            and all(not s.playback_snapshot()['active'] for s in exchange.speakers.values()))
        exchange._operation.release()
    return result


def run_stationary_test(exchange, controls, *, beacon=False):
    """One explicitly requested hearing check, no cooperative mission fiction.

    Existing audio owner/speaker/capture/ASR/DoA paths, one Mayday transmission.
    Operator POST authorizes this audio-only test; no motion or mission permit is
    created. Its independent current-stationary evidence expires within 500ms.
    """
    import json,uuid
    from concurrent.futures import ThreadPoolExecutor
    from voice_relay.dual_robot_controls import native_zero
    from robot_spoken_exchange import QUESTION
    clock=time.monotonic
    request=dict(request_id=uuid.uuid4().hex,parent_mission_id=None,
        leader='mayday',follower='jackie',active=True)
    lifetime=_PermitLifetime(request,clock,purpose='operator_stationary_audio_test',playback_budget_seconds=12 if beacon else None)
    origin=dict(controls._cancel_generation);expected={};previous={};checks=deque(maxlen=8)
    stop=threading.Event();renew_stop=threading.Event();playback_complete=threading.Event();deadline=clock()+40
    def cancelled():return origin!=controls._cancel_generation
    def fetch():
        def read(key,url):
            start=clock();reply=controls._request('GET',url,timeout=.5);end=clock()
            if reply.get('ok')is not True:raise ValueError('stationary_audio_http_'+key)
            return key,(reply.get('data')or{},start,end)
        urls={r:controls.sources[r]['bridge_url']+'/status'for r in ('mayday','jackie')}
        urls['runtime']=controls.runtime_url+'/status'
        with ThreadPoolExecutor(3)as pool:values=dict(pool.map(lambda item:read(*item),urls.items()))
        runtime=values['runtime'][0]
        if (cancelled()or runtime.get('running')is not True or runtime.get('runtime_state')!='IDLE'
                or runtime.get('active_mission')is not None or runtime.get('queue_count')!=0):
            raise ValueError('stationary_audio_runtime_not_idle_or_STOP')
        now=clock();expires=now+.5;summary={}
        for robot in ('mayday','jackie'):
            bridge,start,end=values[robot];g=bridge.get('guarded_controller')or{}
            if (controls.sources[robot]['domain_id']!=(42 if robot=='mayday'else 43)
                    or bridge.get('service')!='mini_pupper_robot_bridge'
                    or bridge.get('status')!='READY'or bridge.get('ros_ready')is not True
                    or bridge.get('controller')!='/quadruped_controller_node'
                    or bridge.get('robot_id',robot if robot=='mayday'else None)!=robot
                    or not native_zero(bridge)or g.get('admission_quarantined')is not False
                    or g.get('last_request_accepted')is not True
                    or type(g.get('protocol_version'))is not int or g['protocol_version']!=1
                    or (bridge.get('motion')or{}).get('streaming')is not False
                    or any((bridge.get('motion')or{}).get(k)!=0 for k in ('linear_x','linear_y','angular_z'))
                    or (bridge.get('commissioning_admission')or{}).get('active')is True
                    or (bridge.get('ownership_admission')or{}).get('state')in('ACTIVE','PREPARING','CLOSING','REVOKING')):
                raise ValueError('stationary_audio_native_safety_'+robot)
            keys=('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns')
            identity=tuple(g.get(k)for k in keys)
            if not all(type(x)is str and x for x in identity[:2]):raise ValueError('stationary_audio_identity_'+robot)
            if robot in expected and identity!=expected[robot]:raise ValueError('stationary_audio_identity_or_command_changed_'+robot)
            if any(type(x)is not int or x<0 for x in identity[2:]):raise ValueError('stationary_audio_native_tuple_'+robot)
            owner=bridge.get('ownership_admission')
            if owner is not None and any(owner.get(k)!=g.get(k)for k in ('controller_session','bridge_epoch')):raise ValueError('stationary_audio_owner_identity_'+robot)
            if robot=='jackie'and bridge.get('motion_admission')!='DISABLED':raise ValueError('stationary_audio_admission_'+robot)
            peer=expected.get('jackie'if robot=='mayday'else'mayday')
            if peer and any(a==b for a,b in zip(identity[:2],peer[:2])):raise ValueError('stationary_audio_cross_robot_identity')
            source=g.get('evaluated_ns')
            if type(source)is not int or source<=previous.get(robot,-1):raise ValueError('stationary_audio_nonadvancing_'+robot)
            expected[robot]=identity;previous[robot]=source
            age=g['effective_age_seconds'];bound=age+end-start+now-end
            if not 0<=bound<=.5:raise ValueError('stationary_audio_evidence_over_500ms_'+robot)
            expires=min(expires,now+.5-bound)
            summary[robot]=dict(source_age_seconds=age,request_seconds=end-start,request_started_monotonic_ns=int(start*1e9),response_received_monotonic_ns=int(end*1e9),decision_bound_seconds=bound,identity=dict(zip(keys,identity)))
        checks.append(dict(monotonic_seconds=now,robots=summary,runtime_status=dict(request_started_monotonic_ns=int(values['runtime'][1]*1e9),response_received_monotonic_ns=int(values['runtime'][2]*1e9),request_seconds=values['runtime'][2]-values['runtime'][1])))
        evidence_expires_ns=math.floor(expires*1e9)
        issued_ns=time.monotonic_ns();scope_expires_ns=math.floor(deadline*1e9)
        audio_expires_ns=min(scope_expires_ns,issued_ns+12000000000 if beacon else evidence_expires_ns+100000000)
        if issued_ns>=evidence_expires_ns or issued_ns>=audio_expires_ns:
            raise ValueError('stationary_audio_evidence_expired_before_delivery')
        return dict(ok=True,request=request,nonmotion_permit=dict(schema=3 if beacon else 2,purpose='operator_stationary_audio_test',
            host_boot_id=_local_boot_id(),request_id=request['request_id'],parent_mission_id=None,
            issued_monotonic_ns=issued_ns,expires_monotonic_ns=audio_expires_ns,
            evidence_expires_monotonic_ns=evidence_expires_ns,scope_expires_monotonic_ns=scope_expires_ns,
            **(dict(playback_budget_ns=12000000000,maximum_playbacks=1,playback_robot_id='mayday',
                playback_operation_id=request['request_id'],playback_format='chirp-700-3000-three-v1')if beacon else dict(renewal_allowance_ns=100000000)),motion_authority_created=False))
    if not exchange._operation.acquire(blocking=False):raise ValueError('existing_audio_exchange_busy')
    directory=exchange.records_root/('stationary-'+request['request_id'])
    if beacon:
        try:
            with beacon_evidence_directory(exchange,dict(parent_mission_id='stationary-chirp',request_id=request['request_id']))as retained:
                directory=Path(retained)
        except Exception:
            exchange._operation.release()
            raise
    result=dict(ok=False,request_id=request['request_id'],authorization_session=request['request_id'],
        purpose='operator_stationary_audio_test',transmitter='mayday',receiver='jackie',mission_submitted=False,
        motion_authority_created=False,events=[],native_checks=[],turn=None)
    def progress(status,**detail):
        event=dict(status=status,monotonic_ns=time.monotonic_ns(),utc_ns=time.time_ns(),**detail)
        result['events'].append(event)
        exchange._update(state='STATIONARY_AUDIO_TEST',request_id=request['request_id'],stationary_audio_event=event)
    def current():return not stop.is_set()and not cancelled()and clock()<deadline and exchange._operation.locked()and lifetime.current()
    def completion_current():
        return bool(not stop.is_set()and not cancelled()and clock()<deadline and exchange._operation.locked()
            and(playback_complete.is_set()or lifetime.current()))
    permit_lock=threading.Lock()
    def refresh():
        with permit_lock:
            started=clock();state=fetch();lifetime.observe_request(clock()-started,started=started)
            return playback_complete.is_set()or lifetime.update(state)
    def before_playback():
        if not refresh()or not current()or not lifetime.begin_playback(result['preparation']['prepared']):
            raise ValueError('stationary_beacon_transaction_admission_failed')
        return result['preparation']['prepared']
    def playback_finished():
        if not current()or not lifetime.finish_playback():raise ValueError('stationary_audio_permit_lost_at_playback_completion')
        playback_complete.set();renew_stop.set()
    def watcher():
        while not renew_stop.wait(lifetime.renewal_delay()):
            if not current():
                if lifetime.completed_ns is not None:break
                stop.set();break
            try:
                accepted=refresh()
                if playback_complete.is_set():break
                if not accepted:
                    if lifetime.completed_ns is not None:break
                    stop.set()
            except Exception as exc:
                if lifetime.completed_ns is not None:break
                with lifetime.lock:
                    lifetime._failed(str(exc),int(clock()*1e9))
                stop.set()
    thread=threading.Thread(target=watcher,name='existing-stationary-audio-currentness',daemon=True)
    try:
        if not beacon:directory.mkdir(parents=True,mode=0o700)
        if beacon:result['preparation']=_prepare_playback(exchange,'mayday','jackie')
        fetch() # Establish source floor; never authorize from one cached sample.
        started=clock();state=fetch();lifetime.observe_request(clock()-started,started=started)
        if not lifetime.update(state):raise ValueError('stationary_audio_initial_permit_expired')
        thread.start();progress('ACCEPTED',permit_purpose=lifetime.purpose)
        from onboard_speech import BEACON_TEXT
        turn=exchange._turn('jackie','mayday',BEACON_TEXT if beacon else QUESTION,directory,'CHECK_HEARING',[],
            current=current,speech_budget=12,transcribe=not beacon,progress=progress,authorized_window=lifetime.evidence_window,beacon=beacon,**(dict(playback_finished=playback_finished,completion_current=completion_current,before_playback=before_playback)if beacon else {}))
        result.update(ok=turn.get('ok')is True,turn=turn)
    except Exception as exc:
        result.update(error=str(exc),error_type=type(exc).__name__);progress('FAILED',reason=str(exc))
    finally:
        stop.set();renew_stop.set();request['active']=False
        exchange.speakers['mayday'].stop()
        if thread.ident is not None:thread.join(1)
        result.update(permit_failure=lifetime.failure,permit_timing=lifetime.timing_snapshot(),native_checks=list(checks),evidence_path=str(directory))
        evidence_file=directory/'jackie-evidence.json'
        if evidence_file.is_file():
            try:
                if evidence_file.stat().st_size<=1024*1024:result['retained_evidence']=json.loads(evidence_file.read_text())
            except(OSError,ValueError):pass
        try:
            exchange._update(state='IDLE',stationary_audio_test=result)
            (directory/'result.json').write_text(json.dumps(result,indent=2))
        except OSError as exc:
            result['evidence_write_error']=type(exc).__name__
        finally:
            exchange._operation.release()
    return result
