"""Two bounded acoustic turns using existing audio/ASR; no robot command clients."""
import copy
import functools
import hashlib
import json
import math
from pathlib import Path
import re
import threading
import time
import uuid

from microphone import Microphone
from respeaker_input import capture_wav, mono_wav
from respeaker_direction import relative_direction, MAX_AGE
from robot_addressing import normalize_speech_text

QUESTION = 'Jackie, can you hear me?'
ANSWER = 'Yes, Mayday. I can hear you.'
SERIALS = {'mayday': '100005504262500419', 'jackie': '100005504262500326'}


def route_addressed_phrase(text, receiver):
    """Explicit name required, including the reply's 'Yes, NAME' vocative."""
    value = normalize_speech_text(text)
    question = re.fullmatch(r'(mayday|jackie) can you hear me', value)
    answer = re.fullmatch(r'yes (mayday|jackie) i can hear you', value)
    match = question or answer
    recipient = match[1] if match else None
    intent = 'CHECK_HEARING' if question else 'ACK_HEARING' if answer else 'UNRECOGNIZED'
    return dict(intended_recipient=recipient, recognized_intent=intent,
                explicitly_addressed=match is not None, accepted=recipient == receiver,
                executable_command=False, mission_submitted=False)


def associate_direction(robot, capture, observations, calibration):
    """Join by device, boot and host monotonic capture interval, never display cache."""
    valid = []
    seen = set()
    lower = capture.get('pcm_running_observed_monotonic_ns') or capture['capture_started_monotonic_ns']
    upper = capture['capture_ended_monotonic_ns']
    for sample in observations:
        try:
            stamp = sample['sample_monotonic_ns']
            duration = sample['control_duration_ms']
            start, end = sample['query_started_monotonic'], sample['query_completed_monotonic']
            identity = (sample['source_boot_id'], stamp)
            energy = sample['speech_energy_auto']
            if (sample['robot_id'] != robot or sample['serial'] != SERIALS[robot]
                    or sample['usb_id'] != '2886:001e' or sample['firmware'] != [1, 0, 1]
                    or sample['source_boot_id'] != capture['source_boot_id']
                    or capture.get('device_serial') != SERIALS[robot]
                    or identity in seen or type(stamp) is not int
                    or not math.isfinite(duration) or not 0 <= duration <= 250
                    or not lower <= stamp - duration * 1e6 <= stamp <= upper
                    or not 0 <= end - start < MAX_AGE
                    or sample['native_voice_activity'] is not True or sample['voice_activity'] is not True
                    or type(energy) not in (int, float) or not math.isfinite(energy) or energy <= 0
                    or sample.get('playback_active') is True):
                continue
            angle, sector = relative_direction(sample['raw_degrees'], calibration)
            seen.add(identity)
            valid.append(dict(sample, calibrated_degrees=angle, direction=sector))
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
    result = dict(status='DIRECTION_UNKNOWN', raw_observations=valid, valid_observation_count=len(valid),
                  calibrated_degrees=None, direction=None, fresh_at_capture=False,
                  association_quality='no_valid_voice_DoA_in_capture_interval',
                  timestamp_basis='same receiving host/boot monotonic clock; host USB observations, not ADC/DSP timestamps',
                  calibration=dict(front_raw_degrees=calibration.front_raw_degrees,
                                   clockwise_sign=calibration.clockwise_sign))
    if valid:
        x = sum(math.cos(math.radians(s['calibrated_degrees'])) for s in valid)
        y = sum(math.sin(math.radians(s['calibrated_degrees'])) for s in valid)
        concentration = math.hypot(x, y) / len(valid)
        result.update(circular_concentration=concentration, fresh_at_capture=True)
        if concentration >= .75:
            angle = round(math.degrees(math.atan2(y, x))) % 360
            result.update(status='ASSOCIATED', calibrated_degrees=angle,
                          direction=('FRONT', 'RIGHT', 'BEHIND', 'LEFT')[((angle + 45) // 90) % 4],
                          association_quality='voice_associated_USB_reads_within_actual_capture_bounds')
        else:
            result['association_quality'] = 'ambiguous_multiple_bearings_in_capture'
    return result


def playback_invocation_latency(playback, origin_monotonic_ns):
    """Same-host durations credit measured remote processing, not clock epochs."""
    worker=playback.get('worker_timing')or{};client=playback.get('client_timing')or{}
    process=playback.get('playback_timing')or(playback.get('stage_timings')or{}).get('playback')or{}
    values=(origin_monotonic_ns,client.get('started_monotonic_ns'),client.get('completed_monotonic_ns'),
            worker.get('request_received_monotonic_ns'),worker.get('response_ready_monotonic_ns'),process.get('invoked_monotonic_ns'))
    if not all(type(x)is int for x in values):return dict(verified=False,reason='playback_clock_evidence_missing')
    origin,start,end,remote_start,remote_end,invoked=values
    if (not 0<=origin<=start<=end or not 0<=remote_start<=invoked<=remote_end
            or process.get('source_boot_id')!=worker.get('source_boot_id')
            or end-start<remote_end-remote_start):return dict(verified=False,reason='playback_clock_evidence_inconsistent')
    return dict(verified=True,lower_seconds=(start-origin+invoked-remote_start)/1e9,
        upper_seconds=(end-origin-(remote_end-invoked))/1e9,
        timestamp_basis='TONY2 client interval minus independently measured same-boot speaker-worker durations; DAC onset unmeasured')


def authorized_direction_samples(capture, ready_event, client_started_ns, client_ready_ns, window):
    """Map receiver durations into a conservative TONY2 receipt bracket.

    These are clock OFFSET bounds from the request/ready exchange, never a
    subtraction of absolute monotonic epochs on different hosts.
    """
    samples=capture.get('direction_observations')or[];annotated=[];usable=[]
    remote=ready_event.get('pcm_running_observed_monotonic_ns')
    start,end=(window or{}).get('start_monotonic_ns'),(window or{}).get('end_monotonic_ns')
    mapping=(all(type(x)is int for x in (remote,client_started_ns,client_ready_ns,start,end))
        and 0<=client_started_ns<=client_ready_ns and start<end
        and ready_event.get('source_boot_id')==capture.get('source_boot_id'))
    for raw in samples[:256]:
        sample=dict(raw);stamp=sample.get('sample_monotonic_ns');duration=sample.get('control_duration_ms')
        valid=False
        if mapping and type(stamp)is int and type(duration)in(int,float)and math.isfinite(duration)and duration>=0:
            delta=stamp-remote
            lower=client_started_ns+delta-math.ceil(duration*1000000)
            upper=client_ready_ns+delta
            valid=start<=lower<=upper<=end
            sample.update(authorization_earliest_monotonic_ns=lower,authorization_latest_monotonic_ns=upper)
        sample['authorization_window_verified']=valid
        annotated.append(sample)
        if valid:usable.append(sample)
    return annotated,usable


def retain_audio_evidence(path,value):
    """Bounded receiver metadata, independent of subsequent authorization."""
    value=copy.deepcopy(value)
    capture=value.get('capture')
    if isinstance(capture,dict):
        observations=capture.get('direction_observations')or[]
        capture['direction_observations']=observations[:256]
        capture['direction_observations_dropped']=max(0,len(observations)-256)
        capture['direction_read_errors']=(capture.get('direction_read_errors')or[])[:64]
    raw=json.dumps(value,indent=2)
    if len(raw.encode())>1024*1024:raise ValueError('audio_metadata_retention_bound')
    temporary=path.with_suffix('.tmp');temporary.write_text(raw);temporary.replace(path)


class SpokenExchange:
    def __init__(self, provider, speakers, displays, records_root, *, capture=capture_wav,
                 microphone_factory=Microphone):
        self.provider, self.speakers, self.displays = provider, speakers, displays
        self.capture, self.microphone_factory = capture, microphone_factory
        self.records_root = Path(records_root)
        self._operation = threading.Lock()
        self._state_lock = threading.Lock()
        self._state = dict(state='IDLE', robots={}, mission_submitted=False,
                           scope='explicitly addressed hearing checks only; no movement or mission interface')
        self._consumed = set()
        self._correction_used = False

    def snapshot(self):
        with self._state_lock:
            return copy.deepcopy(self._state)

    def _update(self, **values):
        with self._state_lock:
            self._state.update(values)

    def capture_guard(self, robot):
        speaker = self.speakers[robot]
        current = speaker.playback_snapshot()
        return dict(robot_id=robot, suppressed=current['active'],
                    reason='SELF_PLAYBACK_SUPPRESSED' if current['active'] else 'not_speaking',
                    capture_started=False, asr_called=False, executable_command=False,
                    mission_submitted=False, playback_generation=current['generation'])

    def _speak(self, robot, text, probes, *, current=lambda: True, speech_budget=45, progress=None, on_result=None, beacon=False, chirps_only=False):
        if not current():
            raise ValueError("Acoustic request no longer current")
        box, done = {}, threading.Event()
        def speak():
            try:
                box['result'] = self.speakers[robot].say(text, event='ADDRESSED_ACOUSTIC_EXCHANGE',**({'beacon':True,**({'chirps_only':True}if chirps_only else{})}if beacon else {}))
                if on_result is not None:
                    try:on_result(box['result'])
                    except Exception:pass
            except Exception as exc:
                box['error'] = str(exc)
            finally:
                done.set()
        if progress is not None:
            try:progress('REQUESTED',speaker_robot=robot)
            except Exception:pass
        thread = threading.Thread(target=speak, daemon=True)
        thread.start()
        deadline = time.monotonic() + speech_budget
        interrupted = False
        cancellation = None
        probed = False
        while not done.wait(.05):
            if not probed and self.speakers[robot].playback_snapshot()['active']:
                probes.append(self.capture_guard(robot))
                probed = True
            operation_current=current()
            budget_expired=time.monotonic()>=deadline
            if not operation_current or budget_expired:
                interrupted = True
                if cancellation is None:
                    cancellation=dict(reason=('acoustic_permit_cancelled' if not operation_current else 'speech_budget_expired'),
                        observed_monotonic_ns=time.monotonic_ns(),deadline_monotonic_ns=round(deadline*1e9),owner='SpokenExchange._speak')
                # Repeat until owned say() exits, including cancellation racing
                # SSH process registration. Never leave a late speaker running.
                self.speakers[robot].stop()
                if time.monotonic() >= deadline + 5:
                    raise TimeoutError('Bounded speech cancellation incomplete')
        if interrupted or not current():
            failure=ValueError('Acoustic request cancelled or speech budget expired')
            failure.acoustic_failure=cancellation or dict(reason='acoustic_permit_cancelled',owner='SpokenExchange._speak')
            raise failure
        if 'error' in box or box.get('result', {}).get('ok') is not True:
            raise RuntimeError('Onboard speech failed: ' + str(box))
        if progress is not None:
            try:
                confirmed=('playback'in box['result'].get('stages',[])
                    and box['result'].get('device')=='plughw:CARD=Headphones,DEV=0')
                progress('COMPLETED'if confirmed else 'REQUESTED',speaker_robot=robot,
                         playback_confirmed=confirmed,audibility_verified=False)
            except Exception:pass
        return dict(box['result'], transmitter=robot, spoken_text=text)

    def _turn(self, receiver, transmitter, spoken_text, directory, expected_intent, probes,
              *, current=lambda: True, route=None, speech_budget=45, transcribe=True, progress=None, authorized_window=None, origin_monotonic_ns=None, beacon=False, playback_finished=None, completion_current=None, before_playback=None, chirps_only=False):
        if not current():
            raise ValueError("Acoustic request no longer current")
        speaker = self.speakers[receiver]
        guard = self.capture_guard(receiver)
        if guard['suppressed']:
            return dict(ok=False, **guard)
        if not speaker.audio_gate.acquire(blocking=False):
            return dict(ok=False, reason='receiver_audio_busy', mission_submitted=False)
        pending=getattr(self,'_cooperative_capture_done',None)
        if pending is not None and not pending.is_set():
            speaker.audio_gate.release()
            return dict(ok=False,reason='previous_capture_pending')
        capture_done, ready = threading.Event(), threading.Event()
        self._cooperative_capture_done=capture_done
        self._cooperative_audio_settled=False
        box, observations, sample_errors = {}, [], []
        evidence_errors=[]
        def retain(name,value):
            try:retain_audio_evidence(directory/(receiver+'-'+name+'.json'),value)
            except Exception as exc:evidence_errors.append(type(exc).__name__)
        def ready_capture(event):
            box.update(ready_event=event,capture_client_ready_ns=time.monotonic_ns());ready.set()
        def playback_result(value):
            box['playback']=copy.deepcopy(value);retain('playback',dict(playback=value,observed_monotonic_ns=time.monotonic_ns(),observed_utc_ns=time.time_ns()))
        path = directory / (receiver + '-receive.wav')
        before = speaker.playback_snapshot()
        try:
            if progress is not None:
                try:progress('PENDING',stage='microphone_readiness')
                except Exception:pass
            def capture_audio():
                try:
                    box['capture_client_started_ns']=time.monotonic_ns()
                    box['capture'] = self.capture(path,12 if beacon else 8,ssh_host=receiver,direction_robot=receiver,on_started=ready_capture,
                        **({'beam_evidence':True}if beacon else{}))
                    box['capture_client_completed_ns']=time.monotonic_ns()
                    retain('capture',dict(capture=box['capture'],ready_event=box.get('ready_event'),client_started_ns=box['capture_client_started_ns'],client_ready_ns=box.get('capture_client_ready_ns'),client_completed_ns=box['capture_client_completed_ns']))
                except Exception as exc:
                    box['error'] = str(exc)
                    ready.set()
                finally:
                    capture_done.set()
            capture_thread = threading.Thread(target=capture_audio, daemon=True)
            capture_thread.start()
            if not ready.wait(12) or 'error' in box:
                raise RuntimeError('Capture readiness failed: ' + str(box.get('error')))
            time.sleep(.25) # Existing direction logic needs a 250ms quiet baseline.
            if not current():
                raise ValueError('Acoustic request cancelled before playback')
            asset = None
            if beacon:
                if before_playback is None:raise ValueError('bounded_beacon_transaction_required')
                asset = before_playback()  # Fresh admission after capture is armed; no sound yet.
            box['playback_requested']=True
            playback = self._speak(transmitter, spoken_text, probes, current=current,
                                   speech_budget=speech_budget,progress=progress,on_result=playback_result,beacon=beacon,chirps_only=chirps_only)
            if beacon and (playback.get('PCM_sha256')!=asset['sha256']
                    or playback.get('waveform_duration_seconds')!=asset['waveform_duration_seconds']):
                raise ValueError('bounded_beacon_asset_mismatch')
            box['playback_authorized_at_completion']=True
            if playback_finished is not None:
                if 'playback'not in playback.get('stages',[])or playback.get('device')!='plughw:CARD=Headphones,DEV=0':
                    raise ValueError('beacon_playback_completion_unverified')
                playback_finished()
            flow_current=completion_current or current
            box['invocation_latency']=playback_invocation_latency(playback,origin_monotonic_ns)
            retain('playback',dict(playback=box.get('playback'),authorized_at_completion=True,observed_monotonic_ns=time.monotonic_ns(),observed_utc_ns=time.time_ns()))
            if not capture_done.wait(20) or 'error' in box:
                raise RuntimeError('Capture failed: ' + str(box.get('error')))
            if not flow_current():
                raise ValueError('Acoustic request cancelled after capture')
            capture = box['capture']
            observations = capture.get('direction_observations', [])
            if authorized_window is not None:
                observations,usable=authorized_direction_samples(capture,box.get('ready_event')or{},box.get('capture_client_started_ns'),box.get('capture_client_ready_ns'),authorized_window())
                capture=dict(capture,direction_observations=observations,authorized_direction_observations=usable,authorization_window=authorized_window())
            else:usable=observations
            sample_errors = capture.get('direction_read_errors', [])
            if capture.get('device_serial') != SERIALS[receiver]:
                raise ValueError('Unexpected capture microphone identity')
            after = speaker.playback_snapshot()
            if after['active'] or after['generation'] != before['generation']:
                return dict(ok=False, receiving_robot=receiver, reason='SELF_PLAYBACK_OVERLAP',
                            capture=capture, asr_called=False, mission_submitted=False)
            if beacon:
                from beacon_signal import associate_pulse_direction, received_chirp_beacon
                association=associate_pulse_direction(path,dict(capture,direction_observations=list(usable)),self.displays[receiver].calibration)
                reception=received_chirp_beacon(association,capture,robot_id=receiver,device_serial=SERIALS[receiver],
                    ready_event=box.get('ready_event')or{},client_started_ns=box.get('capture_client_started_ns'),
                    client_ready_ns=box.get('capture_client_ready_ns'),window=authorized_window()if authorized_window else{})
                box['beacon_analysis']=association;retain('beacon-analysis',association)
            else:association = associate_direction(receiver, capture, list(usable), self.displays[receiver].calibration)
            attempts, text, routing, channel = [], '', {}, 1
            if transcribe:
                microphone = self.microphone_factory(transcription_provider=functools.partial(
                    self.provider.transcribe_audio, proper_names=('Mayday', 'Jackie'), command_words=()))
                microphone.last_capture = capture
                attempts, text, routing, channel = [], '', {}, 1
                for channel in (1, 2):
                    try:
                        text = microphone.transcribe_wav(path, channel=channel)
                        routing = route(text, receiver) if route is not None else route_addressed_phrase(text, receiver)
                        attempts.append(dict(channel=channel, transcript=text, routing=routing,
                                             transcription=copy.deepcopy(microphone.last_transcription)))
                    except Exception as exc:
                        attempts.append(dict(channel=channel, error=str(exc)))
                    if routing.get('accepted') and routing.get('recognized_intent') == expected_intent:
                        break
                    if channel == 1 and not self._correction_used:
                        self._correction_used = True
                        self._update(focused_correction='Retry ASR on native ASR channel2 of the SAME actual recording; no target transcript supplied')
                    else:
                        break
                accepted = bool(flow_current() and routing.get('accepted') and routing.get('recognized_intent') == expected_intent)
            else:
                microphone = None
                accepted = bool(flow_current() and playback.get('ok') is True)
            capture_id = receiver + ':' + capture['WAV_sha256']
            duplicate = capture_id in self._consumed
            if accepted and not duplicate:
                self._consumed.add(capture_id)
            selected, _ = mono_wav(path.read_bytes(), channel)
            mono_path = directory / (receiver + '-asr.wav')
            mono_path.write_bytes(selected)
            result = dict(ok=accepted and not duplicate, receiving_robot=receiver.upper(), transcript=text,
                          capture=capture, capture_file=str(path), asr_file=str(mono_path),
                          asr_WAV_sha256=hashlib.sha256(selected).hexdigest(), asr_attempts=attempts,
                          selected_channel=channel, asr_provider=type(self.provider).__name__ if transcribe else None,
                          asr_model=getattr(self.provider, 'model', None),
                          direction_association=association, routing=routing,
                          capture_id=capture_id, duplicate_ignored=duplicate, playback=playback,invocation_latency=box.get("invocation_latency"),evidence_errors=evidence_errors,
                          **({'beacon_reception':reception}if beacon else{}),
                          microphone_observations=list(observations), direction_read_errors=sample_errors,
                          speaker_identity='not inferred from DoA; transmitter is coordinated test metadata only',
                          mission_submitted=False, executable_command=False)
            with self._state_lock:
                self._state['robots'][receiver] = copy.deepcopy(result)
            (directory / (receiver + '-utterance.json')).write_text(json.dumps(result, indent=2))
            return result
        finally:
            # No next capture/output on this robot until its bounded recorder has exited.
            capture_done.wait(22)
            try:
                saved=box.get('capture');window=authorized_window()if authorized_window is not None else None
                if isinstance(saved,dict)and authorized_window is not None:
                    annotated,usable=authorized_direction_samples(saved,box.get('ready_event')or{},box.get('capture_client_started_ns'),box.get('capture_client_ready_ns'),window)
                    saved=dict(saved,direction_observations=annotated,authorized_direction_observations=usable)
                if beacon and isinstance(saved,dict)and path.is_file():
                    # Retain PCM-derived pulse/USB evidence BEFORE any later
                    # authorization failure can discard this transaction.
                    try:
                        from beacon_signal import associate_pulse_direction
                        box['beacon_analysis']=associate_pulse_direction(path,saved,self.displays[receiver].calibration)
                        retain('beacon-analysis',box['beacon_analysis'])
                    except Exception as exc:evidence_errors.append('beacon_analysis_'+type(exc).__name__)
                player=box.get('playback')or{}
                exited=(player.get('playback_timing')or{}).get('process_exited_monotonic_ns')
                self._cooperative_audio_settled=bool(capture_done.is_set()and(not box.get('playback_requested')or(type(exited)is int and exited>0)))
                retain('evidence',dict(beacon_analysis=box.get('beacon_analysis'),capture=saved,playback=box.get('playback'),playback_authorized_at_completion=box.get('playback_authorized_at_completion',False),invocation_latency=box.get('invocation_latency'),ready_event=box.get('ready_event'),client_started_ns=box.get('capture_client_started_ns'),client_ready_ns=box.get('capture_client_ready_ns'),client_completed_ns=box.get('capture_client_completed_ns'),authorization_window=window,evidence_errors=evidence_errors))
            finally:
                speaker.audio_gate.release()

    def run(self):
        if not self._operation.acquire(blocking=False):
            return dict(ok=False, busy=True, mission_submitted=False)
        directory = None
        probes = []
        self._correction_used = False
        try:
            exchange_id = uuid.uuid4().hex
            directory = self.records_root / exchange_id
            directory.mkdir(parents=True, mode=0o700)
            with self._state_lock:
                self._state = dict(state='PREPARING', exchange_id=exchange_id, evidence_path=str(directory),
                                   robots={}, self_playback_probes=probes, mission_submitted=False,
                                   max_acoustic_turns=2, automatic_loop=False)
            for robot, display in self.displays.items():
                sample = display.reader()  # Prewarm and verify the actual USB identity; not utterance evidence.
                if sample['serial'] != SERIALS[robot] or display.calibration is None:
                    raise ValueError('Robot audio identity/calibration unavailable')
            self._update(state='MAYDAY_TO_JACKIE')
            first = self._turn('jackie', 'mayday', QUESTION, directory, 'CHECK_HEARING', probes)
            if not first.get('ok'):
                self._update(state='INCOMPLETE', ok=False, failure='Jackie did not recognize an addressed acoustic question')
                return self.snapshot()
            self._update(state='JACKIE_TO_MAYDAY')
            second = self._turn('mayday', 'jackie', ANSWER, directory, 'ACK_HEARING', probes)
            good = bool(second.get('ok'))
            direction_good = all(r.get('direction_association', {}).get('status') == 'ASSOCIATED'
                                 for r in (first, second))
            suppression_good = {p['robot_id'] for p in probes if p['suppressed']} == {'mayday', 'jackie'}
            self._update(state='COMPLETE' if good and direction_good and suppression_good else 'INCOMPLETE',
                         ok=good and direction_good and suppression_good, acoustic_cycle_completed=good,
                         utterance_DoA_pass=direction_good, self_playback_suppression_pass=suppression_good,
                         accepted_utterances=len([r for r in (first, second) if r.get('ok')]),
                         audible_response_count=1, command_executions=0, mission_submitted=False)
            return self.snapshot()
        except Exception as exc:
            self._update(state='ERROR', ok=False, error_type=type(exc).__name__, error=str(exc), mission_submitted=False)
            return self.snapshot()
        finally:
            state = self.snapshot()
            if directory is not None:
                (directory / 'result.json').write_text(json.dumps(state, indent=2))
            self._operation.release()
