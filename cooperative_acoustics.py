"""Audio-only extension of the existing cooperative Runtime lifecycle.

The relay reuses its owned speakers/capture/ASR. No motion client, lease creation,
ROS publisher, distance estimate or navigation primitive exists in this module.
"""
import copy
import json
import os
import time
import threading
import uuid
import urllib.request
from urllib.parse import urlparse


def request_turn(payload, *, timeout=65):
    url = os.environ.get('VOICE_RELAY_URL', 'http://127.0.0.1:8765')
    parsed = urlparse(url)
    if (parsed.scheme != 'http' or parsed.hostname not in ('localhost', '127.0.0.1')
            or parsed.username or parsed.password or parsed.query or parsed.fragment
            or parsed.path not in ('', '/', '/status') or parsed.port != 8765
            or any(char.isspace() or ord(char)<32 for char in url)):
        raise ValueError('acoustic_relay_must_be_existing_loopback_service')
    # The supported production value names the relay STATUS resource. Build
    # the audio resource from its verified origin; do not mutate configuration.
    origin = parsed.scheme + '://' + parsed.netloc
    request = urllib.request.Request(origin + '/dashboard/find-marvin/cooperative/acoustic',
        data=json.dumps(payload).encode(), headers={'Content-Type': 'application/json'}, method='POST')
    # No proxy/redirect may route a cooperative acoustic request elsewhere.
    class NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, *args, **kwargs):
            raise ValueError('acoustic_redirect_forbidden')
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect())
    request_started = time.monotonic_ns()
    with opener.open(request, timeout=timeout) as response:
        headers_received = time.monotonic_ns()
        raw = response.read(131073)
        body_received = time.monotonic_ns()
        declared = response.headers.get('Content-Length')
        length_matches = (declared is None or
            declared.strip().isascii() and declared.strip().isdigit() and int(declared) == len(raw))
        if (response.status != 200 or len(raw)>131072
                or response.headers.get('Content-Type','').split(';')[0]!='application/json' or not length_matches):
            error = ValueError('acoustic_response_status_or_size_invalid')
            error.acoustic_response = dict(status=response.status, bytes_read=len(raw),
                content_length=str(declared)[:80], content_type=response.headers.get('Content-Type','')[:160],
                length_matches=length_matches, maximum_bytes=131072,
                request_started_monotonic_ns=request_started, headers_received_monotonic_ns=headers_received,
                body_received_monotonic_ns=body_received)
            raise error
        reply=json.loads(raw)
        if (not isinstance(reply,dict) or type(reply.get('ok')) is not bool
                or any(reply.get(key)!=payload.get(key) or not payload.get(key)
                       for key in ('request_id','parent_mission_id'))):
            raise ValueError('acoustic_response_identity_invalid')
        return reply


def prepare_rendezvous(fleet,run,*,transport=request_turn):
    """Soundless asset/connection preparation, never playback authorization."""
    if run.parent.robot_id!='both':return
    run.beacon_nonce=uuid.uuid4().hex
    run.audio_preparation=dict(request_id=run.beacon_nonce,started_monotonic_ns=time.monotonic_ns(),sound_produced=False)
    def prepare():
        try:
            reply=transport(dict(action='prepare',request_id=run.beacon_nonce,parent_mission_id=run.parent.mission_id),timeout=20)
            run.audio_preparation.update(completed_monotonic_ns=time.monotonic_ns(),result=reply)
        except Exception as exc:
            run.audio_preparation.update(completed_monotonic_ns=time.monotonic_ns(),error_type=type(exc).__name__)
    threading.Thread(target=prepare,name='existing-beacon-soundless-preparation',daemon=True).start()


def _rendezvous_once(fleet, run, *, transport=request_turn, clock=time.monotonic):
    if run.parent.robot_id != 'both' or run.phase not in ('MARVIN_FOUND','FOLLOWER_HOMING','AUDIO_ORIENTATION_TEST') or not run.signal:
        return dict(ok=False, reason='verified_marvin_found_required')
    # Identity is retained in mission/request metadata; audio has a fixed waveform.
    nonce = getattr(run,'beacon_nonce',None)or uuid.uuid4().hex
    started=clock()
    prior=copy.deepcopy((run.acoustic_result or{}).get('previous_acquisitions',[]))[-1:]
    previous=run.acoustic_result or{}
    if previous.get('request_id'):
        prior.append({k:copy.deepcopy(previous[k])for k in
            ('request_id','status','reason','beacon_playback_verified','sector_selection','evidence_path')if k in previous})
    keys=('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns')
    try:commands={r:{k:run.nonmotion_stops[r].certificate[k]for k in keys}for r in ('mayday','jackie')}
    except (KeyError,TypeError,AttributeError):return dict(ok=False,reason='current_scoped_STOP_records_required')
    request = dict(request_id=nonce, parent_mission_id=run.parent.mission_id,
        leader_mission_id=run.signal['mission_id'], leader=run.leader, follower=run.follower,
        phrase='I have arrived at Marvin.',beacon_format='chirp-700-3000-three-v1',
        active=True, expires_monotonic=min(started + 60, run.acoustic_deadline),
        beacon_component=('chirps_only' if run.acoustic_attempts_used > 1 else 'announcement_and_chirps'),
        orientation_test=run.parent.target=='audio_turn_test',stationary_commands=commands,
        native_bindings=copy.deepcopy(run.native_bindings),
        verified_arrival_monotonic_ns=getattr(run,'verified_arrival_monotonic_ns',None))
    with run.lock:
        run.acoustic_request = request
        run.acoustic_result = dict(status='LISTENING', motion_eligible=False, turns=[],
            request_id=nonce,parent_mission_id=run.parent.mission_id,
            beacon=dict(status='PENDING',leader=run.leader,follower=run.follower,
                        playback_confirmed=False,audibility_verified=False))
    fleet.publish(run)
    timings=dict(verified_arrival_monotonic_ns=getattr(run,'verified_arrival_monotonic_ns',None),
        relay_request_started_monotonic_ns=time.monotonic_ns(),preparation=copy.deepcopy(getattr(run,'audio_preparation',None)))
    reply = None
    authorization = None
    try:
        # The relay's initial read is the actual native/acoustic authorization.
        # Do not precede it with a discarded duplicate read in this same Runtime.
        reply = transport(dict(request_id=nonce, parent_mission_id=run.parent.mission_id))
        timings['relay_response_received_monotonic_ns']=time.monotonic_ns()
        if (reply.get('request_id') != nonce
                or reply.get('parent_mission_id') != run.parent.mission_id
                or reply.get('leader') != run.leader or reply.get('follower') != run.follower):
            reply = None  # Never attribute another transaction's playback.
            raise ValueError('acoustic_reply_identity_mismatch')
        authorization = fleet.acoustic_status()
        # A completed received beacon is not replayed merely to refresh native
        # readiness. Keep its original nonce/deadline while existing recovery
        # obtains the current STOP/authority proof required for continuation.
        if (authorization.get('ok') is not True
                and authorization.get('reason') in {'nonmotion.evidence_over_500ms',
                    'nonmotion.evidence_expired_before_delivery', 'nonmotion.native_reacquisition_failed'}
                and reply.get('operation_settled') is True
                and (reply.get('beacon_reception')or{}).get('status')=='VERIFIED_BEACON'
                and clock()<request['expires_monotonic']
                and run.current(run.leader) and run.current(run.follower,'join')
                and fleet.cooperative_authorization_current(run.parent)):
            refreshed=run.recover(run.follower,'acoustic_completed_beacon_status',deadline=request['expires_monotonic'])
            timings['completed_beacon_status_recheck']=dict(original_reason=authorization.get('reason'),
                recovered=refreshed is not None)
            if refreshed is not None:authorization=fleet.acoustic_status()
        if authorization.get('ok') is not True:
            raise ValueError(authorization.get('reason') or 'acoustic_request_no_longer_current')
        # Current interfaces cannot prove direct-path speaker attribution or DSP
        # sample age. No relay response can convert a bearing into motion authority.
        # Relay turn.ok includes completed physical playback while its permit
        # remained valid. A direction-ambiguous burst permits only bounded
        # visual searching, never forward motion or an invented bearing.
        audible=(reply.get('reason') in (None,'') and any(
            t.get('ok')is True for t in reply.get('turns',[]) if isinstance(t,dict)))
        bearing=reply.get('bearing')or{}
        from stationary_nonmotion import local_boot_id
        now=clock();earliest=bearing.get('observed_earliest_monotonic_ns');latest=bearing.get('observed_latest_monotonic_ns')
        from cooperative_leader_vision import chirp_direction_usable, verified_beacon_search_hint
        valid_hint=(audible and reply.get('ok')is True and bearing.get('source')=='three_chirp_ON_USB'
            and chirp_direction_usable(bearing)and bearing.get('fresh_at_capture')is True
            and bearing.get('receiver_robot_id')==run.follower
            and bearing.get('receiver_boot_id')==run.nonmotion_stops[run.follower].host_boot_id
            and bearing.get('authorization_host_boot_id')==local_boot_id()
            and all(bearing.get(k)==request[k]for k in ('request_id','parent_mission_id','leader','follower'))
            and all(type(v)is int for v in (earliest,latest))
            and int(started*1e9)<=earliest<=latest<=int(now*1e9)
            and now<request['expires_monotonic'])
        # No usable bearing is invented from conflicting/missing USB evidence.
        # Independently verified receiver PCM can initiate ONLY the finite visual
        # sweep, explicitly UNKNOWN, under the same transaction/STOP/session scope.
        reception=reply.get('beacon_reception')or{}
        first=reception.get('observed_earliest_monotonic_ns');last=reception.get('observed_latest_monotonic_ns')
        valid_reception=(audible and reply.get('ok')is True and verified_beacon_search_hint(reception)
            and reception.get('fresh_at_capture')is True
            and reception.get('receiver_robot_id')==run.follower
            and reception.get('receiver_boot_id')==run.nonmotion_stops[run.follower].host_boot_id
            and reception.get('authorization_host_boot_id')==local_boot_id()
            and all(reception.get(k)==request[k]for k in('request_id','parent_mission_id','leader','follower'))
            and all(type(v)is int for v in(first,last))
            and int(started*1e9)<=first<=last<=int(now*1e9)and now<request['expires_monotonic'])
        if not valid_hint and valid_reception and run.parent.target=='marvin':
            bearing=reception
            valid_hint=True
        if valid_hint:
            bearing=dict(bearing,consumed_for_orientation=False,scope=dict(request_id=nonce,
                parent_mission_id=run.parent.mission_id,leader=run.leader,follower=run.follower,
                expires_monotonic=request['expires_monotonic'],request_started_monotonic=started,control_generation=run.generation,
                follower_child_mission_id=run.children[run.follower,'join'].mission_id,
                stationary_commands=commands,native_bindings=copy.deepcopy(run.native_bindings)))
        else:bearing=None
        run.acoustic_result = dict(reply, motion_eligible=False,bearing=bearing,
            beacon_playback_verified=audible,
            status=('BEACON_VERIFIED_DIRECTION_UNKNOWN'if verified_beacon_search_hint(bearing)
                else'SEARCH_REGION_HINT'if bearing.get('status')=='COARSE_SEARCH_REGION'else'SECTOR_HINT') if valid_hint else 'DIRECTION_UNAVAILABLE',timings=timings,
            received_monotonic_seconds=clock(),
            travel_blocker='sound_alone_grants_no_identity_range_or_native_motion_authority')
    except Exception as exc:
        # A post-capture revocation invalidates steering, not an earlier
        # completed physical playback. Retain scoped raw evidence separately.
        retained = copy.deepcopy(reply) if isinstance(reply, dict) else {}
        run.acoustic_result = dict(retained, ok=False, status='DIRECTION_UNAVAILABLE',
            request_id=nonce, parent_mission_id=run.parent.mission_id,
            leader=run.leader, follower=run.follower,
            reason=str(exc), motion_eligible=False, bearing=None,
            retained_bearing=retained.get('bearing'), authorization_current=False,
            beacon_playback_verified=any(t.get('ok') is True
                for t in retained.get('turns', []) if isinstance(t, dict)),
            timings=timings)
        if isinstance(getattr(exc, 'acoustic_response', None), dict):
            run.acoustic_result['response_validation'] = copy.deepcopy(exc.acoustic_response)
    finally:
        # At most two existing acquisition attempts; do not let a later
        # refusal erase the original capture/detection result or its path.
        run.acoustic_result['previous_acquisitions']=prior[-2:]
        with run.lock:
            run.acoustic_request['active'] = False
            run.beacon_nonce=None # Every reacquisition needs a NEW, non-replayable beacon.
        fleet.publish(run)
    return copy.deepcopy(run.acoustic_result)


def _transient_beacon_failure(result):
    """Only known audio/evidence failures; uncertain delivery never admits output."""
    if result.get('operation_settled') is not True:
        return False
    reason=(result.get('permit_failure')or{}).get('producer_reason')
    if reason is not None:
        return reason in {'nonmotion.evidence_over_500ms',
            'nonmotion.evidence_expired_before_delivery', 'nonmotion.native_reacquisition_failed',
            'nonmotion.native_status_unavailable_after_refresh', 'acoustic_monitor_transport_failed'}
    permit=result.get('permit_failure')or{}
    if (permit.get('failed_predicate') in {'permit_expired_or_missing','permit_expired_before_renewal'}
            and type(permit.get('previous_expires_monotonic_ns'))is int):return True
    if (permit.get('failed_predicate')=='permit_fetch_failed'
            and permit.get('error_type')in {'TimeoutError','URLError','ConnectionError','ConnectionResetError'}):return True
    failure=result.get('acoustic_failure')or{}
    return (failure.get('reason')=='speech_budget_expired'
        or result.get('failure_stage') in {'capture_readiness','capture_delivery','beacon_verification'}
        or result.get('beacon_reception',{}).get('reason')=='three_rising_chirp_pattern_not_found')


def rendezvous(fleet, run, *, transport=request_turn, clock=time.monotonic):
    """Existing acoustic acquisition: one shared retry, no roles/leases recreated."""
    started=clock()
    admitted=getattr(run.parent,'_marvin_apriltag_admitted_monotonic_seconds',started)
    deadline=min(started+60.,admitted+660.,getattr(run,'acoustic_navigation_deadline',float('inf')))
    # A briefly held state lock is not evidence of another audio operation.
    if not run.lock.acquire(timeout=max(0.,deadline-clock())):
        return dict(ok=False,reason='acoustic_operation_lock_deadline',operation_settled=False)
    try:
        if getattr(run,'acoustic_inflight',False):
            return dict(ok=False,reason='acoustic_operation_pending',operation_settled=False)
        run.acoustic_inflight=True
        run.acoustic_deadline=deadline
    finally:run.lock.release()
    try:
        for index in range(2):
            if (not run.current(run.leader) or not run.current(run.follower,'join')
                    or not fleet.cooperative_authorization_current(run.parent)
                    or not run.ownership_confirmed() or clock()>=run.acoustic_deadline):
                return dict(ok=False,reason='acoustic_authority_or_deadline_lost')
            if getattr(run,'acoustic_attempts_used',0)>=3:
                return dict(ok=False,reason='acoustic_attempt_budget_exhausted')
            run.acoustic_attempts_used=getattr(run,'acoustic_attempts_used',0)+1
            reply=_rendezvous_once(fleet,run,transport=transport,clock=clock)
            history=getattr(run,'acoustic_attempt_history',[])
            history.append({k:copy.deepcopy(reply.get(k))for k in
                ('request_id','reason','status','permit_failure','acoustic_failure',
                 'operation_settled','beacon_playback_verified','evidence_path')})
            run.acoustic_attempt_history=history[-3:]
            reply['acquisition_attempts']=copy.deepcopy(run.acoustic_attempt_history)
            run.acoustic_result=reply
            if acquisition_verified(reply):return reply
            if (index or getattr(run,'acoustic_retries_used',0)>=1
                    or not _transient_beacon_failure(reply)):return reply
            if (not run.current(run.leader)or not run.current(run.follower,'join')
                    or not fleet.cooperative_authorization_current(run.parent)
                    or not run.ownership_confirmed()):return reply
            run.acoustic_retries_used=getattr(run,'acoustic_retries_used',0)+1
            # Prior RPC has proved speaker/capture shutdown. Reuse existing
            # bounded readiness recovery; successful refresh alone is NOT a beacon.
            fresh=run.recover(run.follower,'acoustic_beacon_unverified',deadline=run.acoustic_deadline)
            if fresh is None or clock()>=run.acoustic_deadline:
                return dict(reply,ok=False,reason='acoustic_recovery_evidence_unavailable')
            run.beacon_nonce=None  # A consumed operation is never replayed.
        return reply
    finally:
        with run.lock:run.acoustic_inflight=False


def acquisition_verified(result):
    """Playback completion alone is not received/qualified beacon evidence."""
    from cooperative_leader_vision import chirp_direction_usable, verified_beacon_search_hint
    bearing=result.get('bearing')or{}
    return bool(result.get('ok')is True and result.get('beacon_playback_verified')is True
        and result.get('reason')in(None,'') and result.get('authorization_current')is not False
        and (chirp_direction_usable(bearing)or verified_beacon_search_hint(bearing)))
