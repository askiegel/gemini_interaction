"""Informational DoA: bounded USB control session owned by the existing relay."""
import base64
import datetime
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shlex
import signal
import struct
import subprocess
import sys
import threading
import time
import uuid

MAX_AGE = 1.5
STARTUP_TIMEOUT = 6.0
SESSION_LIFETIME = 30.0
SESSION_IDLE = 2.0
TOOL_ROOT = Path('/home/ubuntu/mayday_acceptance_runs/audio-timing-volume-20261023T234647Z')
TOOL_SHA256 = 'd0a46c3972cba9e0e9bc82d04340b0ae10f6f807c53bd7f47ac8065bcc2cdba7'
SERIAL = '100005504262500419'
JACKIE_SERIAL = '100005504262500326'
JACKIE_TOOL_ROOT = Path('/home/ubuntu/jackie_audio/host-control')

class StaleDirection(ValueError):
    pass

@dataclass(frozen=True)
class Calibration:
    front_raw_degrees: int
    clockwise_sign: int = 1

    def __post_init__(self):
        if (type(self.front_raw_degrees) is not int or not 0 <= self.front_raw_degrees < 360
                or type(self.clockwise_sign) is not int or self.clockwise_sign not in (-1, 1)):
            raise ValueError('Invalid robot calibration')

MAYDAY_CALIBRATION = Calibration(272, 1)

def relative_direction(raw, calibration=MAYDAY_CALIBRATION):
    if type(raw) is not int or not 0 <= raw < 360:
        raise ValueError('Invalid DoA angle')
    angle = (calibration.clockwise_sign * (raw - calibration.front_raw_degrees)) % 360
    return angle, ('FRONT', 'RIGHT', 'BEHIND', 'LEFT')[((angle + 45) // 90) % 4]

def read_control(dev, parameters, name):
    """Use the official map/protocol, with bounded read-only BUSY handling."""
    if name not in ('VERSION', 'DOA_VALUE', 'AEC_SPENERGY_VALUES'):
        raise ValueError('Not a direction/status read')
    resource, command, count, access, kind, *_ = parameters[name]
    if access != 'ro':
        raise ValueError('Read-only command required')
    fmt = {'uint8': 'B', 'uint16': 'H', 'float': 'f'}[kind]
    length = 1 + count * struct.calcsize(fmt)
    for _ in range(3):
        data = bytes(dev.ctrl_transfer(0xC0, 0, 0x80 | command, resource,
                                      length, timeout=50))
        if len(data) != length:
            raise ValueError('Short control response')
        if data[0] == 0:
            return struct.unpack('<' + fmt * count, data[1:])
        if data[0] != 64:
            raise ValueError('Device rejected control read')
        time.sleep(.01)
    raise ValueError('Control read remained busy')


class ControlDevice:
    def __init__(self, robot_id='mayday'):
        if robot_id not in ('mayday', 'jackie'):
            raise ValueError('Unknown robot')
        self.robot_id = robot_id
        self.serial = SERIAL if robot_id == 'mayday' else JACKIE_SERIAL
        tool_root = TOOL_ROOT if robot_id == 'mayday' else JACKIE_TOOL_ROOT
        if hashlib.sha256((tool_root / 'xvf_host.py').read_bytes()).hexdigest() != TOOL_SHA256:
            raise ValueError('Official host tool identity changed')
        sys.path[:0] = [str(tool_root / 'read-only-control-tool/root/usr/lib/python3/dist-packages'), str(tool_root)]
        import usb.core
        import usb.util
        import xvf_host
        devices = list(usb.core.find(find_all=True, idVendor=0x2886, idProduct=0x001e) or [])
        if len(devices) != 1:
            raise ValueError('Expected exactly one verified reSpeaker')
        self.dev, self.util, self.parameters = devices[0], usb.util, xvf_host.PARAMETERS
        try:
            if self.util.get_string(self.dev, self.dev.iSerialNumber) != self.serial:
                raise ValueError('Unexpected microphone serial')
            self.version = read_control(self.dev, self.parameters, 'VERSION')
            if self.version != (1, 0, 1):
                raise ValueError('Unsupported firmware')
            if self.robot_id == 'jackie':
                stream = Path('/proc/asound/C16K6Ch/stream0').read_text().split('Capture:', 1)[1]
                if 'Channels: 6' not in stream or 'Rates: 16000\n' not in stream or 'Format: S16_LE' not in stream:
                    raise ValueError('Unsupported Jackie capture profile')
            self.boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        except Exception:
            self.close()
            raise

    def _beam_read(self, name):
        # Same reviewed firmware interface, IN transactions only. Sequential
        # register reads are explicitly NOT an atomic DSP snapshot.
        allowed={'DOA_VALUE','AEC_AZIMUTH_VALUES','AEC_SPENERGY_VALUES','AUDIO_MGR_SELECTED_AZIMUTHS'}
        if name not in allowed:raise ValueError('Unsupported beam evidence read')
        start=time.monotonic_ns()
        out=dict(command=name,host_start_ns=start,valid_transport=False,attempts=[])
        try:
            resource,command,count,access,kind,*_=self.parameters[name]
            if access!='ro':raise ValueError('Read-only field required')
            fmt={'uint16':'H','radians':'f','float':'f'}[kind]
            length=1+count*struct.calcsize(fmt)
            out.update(resource_id=resource,command_id=command,declared_type=kind)
            out['field_names']=(['doa_angle','speech_detected']if name=='DOA_VALUE'else
                ['processed_doa','auto_select_doa']if name=='AUDIO_MGR_SELECTED_AZIMUTHS'else
                ['fixed_beam_1','fixed_beam_2','free_running_beam','auto_select_beam'])
            out['units']=('degrees/flag'if name=='DOA_VALUE'else
                'radians'if kind=='radians'else'firmware_speech_energy_units')
            for _ in range(3):
                data=bytes(self.dev.ctrl_transfer(0xC0,0,0x80|command,resource,length,timeout=50))
                out['attempts'].append(dict(raw_hex=data.hex(),host_monotonic_ns=time.monotonic_ns()))
                if not data or data[0]!=64:break
                time.sleep(.01)
            out['raw_hex']=data.hex()
            if len(data)!=length or data[0]!=0:raise ValueError('Incomplete or rejected beam read')
            values=struct.unpack('<'+fmt*count,data[1:])
            out.update(values=[v if math.isfinite(v)else None for v in values],valid_transport=True)
        except Exception as exc:out['error']=type(exc).__name__+': '+str(exc)
        out['host_end_ns']=time.monotonic_ns()
        return out

    def _beam_sample(self, request_id):
        start=time.monotonic_ns()
        reads={name:self._beam_read(name)for name in
            ('DOA_VALUE','AEC_AZIMUTH_VALUES','AEC_SPENERGY_VALUES','AUDIO_MGR_SELECTED_AZIMUTHS')}
        end=time.monotonic_ns()
        doa=reads['DOA_VALUE'].get('values')or[None,None]
        energy=(reads['AEC_SPENERGY_VALUES'].get('values')or[None]*4)[3]
        return dict(request_id=request_id,robot_id=self.robot_id,usb_id='2886:001e',serial=self.serial,
            playback_active=any('RUNNING'in path.read_text()for path in Path('/proc/asound').glob('card0/pcm*p/sub*/status')),
            firmware=list(self.version),raw_degrees=doa[0],native_voice_activity=doa[1]==1,
            voice_activity=doa[1]==1 and energy is not None and energy>0,speech_energy_auto=energy,
            source_boot_id=self.boot,sample_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
            sample_monotonic_ns=end,control_duration_ms=(end-start)/1e6,beam_reads=reads,
            DSP_measurement_timestamp_available=False,register_reads_are_not_atomic=True)

    def sample(self, request_id, *, beam_evidence=False):
        if beam_evidence:return self._beam_sample(request_id)
        start = time.monotonic_ns()
        raw, vad = read_control(self.dev, self.parameters, 'DOA_VALUE')
        energy = read_control(self.dev, self.parameters, 'AEC_SPENERGY_VALUES')[3]
        if not math.isfinite(energy) or energy < 0:
            raise ValueError('Invalid speech energy')
        end = time.monotonic_ns()
        relative_direction(raw)
        if vad not in (0, 1):
            raise ValueError('Invalid speech flag')
        playback_active = (any('RUNNING' in path.read_text()
                               for path in Path('/proc/asound').glob('card0/pcm*p/sub*/status'))
                           if self.robot_id == 'jackie' else False)
        return dict(request_id=request_id, robot_id=self.robot_id, usb_id='2886:001e', serial=self.serial,
                    playback_active=playback_active,
                    firmware=list(self.version), raw_degrees=raw,
                    voice_activity=bool(vad) and energy > 0,
                    native_voice_activity=bool(vad), speech_energy_auto=energy,
                    source_boot_id=self.boot, sample_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    sample_monotonic_ns=end, control_duration_ms=(end - start) / 1e6)

    def close(self):
        self.util.dispose_resources(self.dev)


def worker(request_id):
    """Finite one-read diagnostic; no stream/capture/configuration operation."""
    if uuid.UUID(request_id).hex != request_id:
        raise ValueError('Invalid request identity')
    device = ControlDevice()
    try:
        return device.sample(request_id)
    finally:
        device.close()


def read_line(fd, deadline, clock=time.monotonic):
    """Bound each protocol line without buffered read-ahead or partial-line hangs."""
    data = bytearray()
    while len(data) < 4096:
        remaining = deadline - clock()
        if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
            raise TimeoutError('Direction protocol deadline')
        part = os.read(fd, 1)
        if not part:
            raise EOFError('Direction session closed')
        if part == b'\n':
            return json.loads(data)
        data.extend(part)
    raise ValueError('Direction protocol line too long')


def session_worker(session_id, robot_id='mayday'):
    if uuid.UUID(session_id).hex != session_id:
        raise ValueError('Invalid session identity')
    device = ControlDevice() if robot_id == 'mayday' else ControlDevice(robot_id)
    try:
        deadline = time.monotonic() + SESSION_LIFETIME
        print(json.dumps(dict(type='ready', session_id=session_id)), flush=True)
        previous = None
        while time.monotonic() < deadline:
            command = read_line(sys.stdin.fileno(), min(deadline, time.monotonic() + SESSION_IDLE))
            if set(command) != {'request_id'}:
                raise ValueError('Read-only request required')
            request_id = command['request_id']
            if uuid.UUID(request_id).hex != request_id or request_id == previous:
                raise ValueError('Invalid/replayed direction request')
            previous = request_id
            # Sampling starts only AFTER receiving a fresh brain-issued challenge.
            result = device.sample(request_id)
            print(json.dumps(dict(result, type='sample', session_id=session_id), allow_nan=False), flush=True)
    except (TimeoutError, EOFError):
        pass  # ordinary finite lifetime, idle or caller disconnect
    finally:
        device.close()


class DirectionSession:
    """One bounded, reusable SSH control session; never a separate audio service."""
    def __init__(self, *, popen=None, clock=time.monotonic, robot_id='mayday'):
        if robot_id not in ('mayday', 'jackie'):
            raise ValueError('Unknown robot')
        self.robot_id = robot_id
        self.popen = popen or subprocess.Popen
        self.clock = clock
        self.process = None
        self._operation = threading.RLock()
        self.session_id = None
        self.opened = None
        self._pending = None
        self._warm_attempted = False

    def close(self):
        with self._operation:
            self._close()

    def _close(self):
        self._discard_pending()
        process, self.process = self.process, None
        self._dispose(process)

    @staticmethod
    def _dispose(process):
        if process is None:
            return
        try:
            if process.stdin and not process.stdin.closed:
                try:
                    process.stdin.close()  # EOF makes the finite remote reader dispose USB.
                except (OSError, ValueError):
                    pass
            if process.poll() is None:
                try:
                    process.wait(timeout=.25)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    try:
                        process.wait(timeout=.25)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=.5)
        finally:
            for stream in (process.stdout, process.stderr):
                if stream:
                    stream.close()

    def _discard_pending(self):
        pending, self._pending = self._pending, None
        if pending is not None:
            with pending['lock']:
                pending['cancelled'] = True
                process = pending['process']
            self._dispose(process)

    def _prepare(self, pending):
        try:
            connection = self._open_connection(pending)
            with pending['lock']:
                cancelled = pending['cancelled']
                if not cancelled:
                    pending['ready'] = connection
            if cancelled:
                self._dispose(connection[0])
        except Exception:
            pass  # A failed replacement must not invalidate a healthy active read.
        finally:
            with pending['lock']:
                pending['finished'] = True

    def _prepare_replacement(self):
        pending = dict(lock=threading.Lock(), cancelled=False, process=None, ready=None, finished=False)
        self._pending = pending
        self._warm_attempted = True
        try:
            threading.Thread(target=self._prepare, args=(pending,),
                             name='voice-relay-doa-prepare', daemon=True).start()
        except Exception:
            self._discard_pending()

    def _reap(self, process):
        try:
            try:
                process.wait(timeout=STARTUP_TIMEOUT + SESSION_LIFETIME + 2)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=.25)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=.5)
        finally:
            with self._operation:
                for stream in (process.stdin, process.stdout, process.stderr):
                    if stream:
                        try:
                            stream.close()
                        except (OSError, ValueError):
                            pass

    def _connect(self):
        if self._pending is not None:
            with self._pending['lock']:
                ready, finished = self._pending['ready'], self._pending['finished']
            if ready is not None:
                process, identity, opened, prepared = ready
                if (process.poll() is None and self.clock() - opened < SESSION_LIFETIME
                        and self.clock() - prepared < SESSION_IDLE):
                    # The standby has performed startup/provenance reads only.
                    # Close the old reader before challenging the new one.
                    self._pending = None
                    self._close()
                    self.process, self.session_id, self.opened = process, identity, opened
                    self._warm_attempted = False
                    return
                self._discard_pending()
            elif finished:
                self._discard_pending()
        if (self.process is not None and self.process.poll() is None
                and self.clock() - self.opened < SESSION_LIFETIME):
            if (not self._warm_attempted
                    and self.clock() - self.opened >= SESSION_LIFETIME - STARTUP_TIMEOUT - MAX_AGE):
                self._prepare_replacement()
            return
        self.close()
        process, identity, opened, _ = self._open_connection()
        self.process, self.session_id, self.opened = process, identity, opened
        self._warm_attempted = False

    def _open_connection(self, pending=None):
        identity = uuid.uuid4().hex
        encoded = base64.b64encode(Path(__file__).read_bytes()).decode('ascii')
        python = "import base64;exec(compile(base64.b64decode(" + repr(encoded) + "),'<read-only-doa>','exec'))"
        remote = 'sudo -n python3 -B -u -c ' + shlex.quote(python) + ' --session ' + identity
        if self.robot_id == 'jackie':
            remote += ' jackie'
        from voice_relay.audio_targets import ssh_audio_target
        target = ssh_audio_target(self.robot_id)
        opened = self.clock()
        process = self.popen(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=1', *target, remote],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
        try:
            if pending is not None:
                with pending['lock']:
                    if pending['cancelled']:
                        raise RuntimeError('Direction preparation cancelled')
                    pending['process'] = process
            threading.Thread(target=self._reap, args=(process,), name='voice-relay-doa-cleanup', daemon=True).start()
            ready = read_line(process.stdout.fileno(), opened + STARTUP_TIMEOUT, self.clock)
            if ready != dict(type='ready', session_id=identity):
                raise ValueError('Direction startup identity mismatch')
            return process, identity, opened, self.clock()
        except Exception:
            self._dispose(process)
            raise

    def query(self):
        with self._operation:
            return self._query()

    def _query(self):
        try:
            self._connect()
            request_id = uuid.uuid4().hex
            # Challenge round trip brackets the actual read, independent of SSH setup.
            started = self.clock()
            self.process.stdin.write((json.dumps(dict(request_id=request_id)) + '\n').encode())
            self.process.stdin.flush()
            sample = read_line(self.process.stdout.fileno(), started + MAX_AGE, self.clock)
            ended = self.clock()
            if (sample.get('type') != 'sample' or sample.get('session_id') != self.session_id
                    or sample.get('request_id') != request_id or not 0 <= ended - started < MAX_AGE):
                raise ValueError('Stale or mismatched direction response')
            return dict(sample, query_started_monotonic=started, query_completed_monotonic=ended)
        except Exception:
            self.close()
            raise


class DirectionDisplay:
    """Nonblocking dashboard cache in the existing relay; one query in flight."""
    def __init__(self, playback, *, reader=None, clock=time.monotonic, start_task=None,
                 robot_id='mayday', calibration=MAYDAY_CALIBRATION, device_serial=SERIAL):
        if robot_id != 'mayday' and reader is None:
            raise ValueError('No transport configured for this robot')
        self.robot_id, self.calibration, self.device_serial = robot_id, calibration, device_serial
        self.playback, self.clock = playback, clock
        self._session = DirectionSession(clock=clock) if reader is None else None
        self.reader = self._session.query if reader is None else reader
        self.start_task = start_task or self._launch
        self._lock = threading.Lock()
        self._playback_generation = 0
        self._await_silence = False
        self._sample = None
        self._started = None
        self._last_attempt = -math.inf
        self._reason = 'connecting'
        self._voice_activity = None
        self._source_identity = None
        self._inflight = False

    @staticmethod
    def _launch(function):
        thread = threading.Thread(target=function, name='voice-relay-doa-read', daemon=True)
        thread.start()

    @staticmethod
    def empty(reason, voice_activity=None, *, robot_id='mayday', calibration=MAYDAY_CALIBRATION):
        return dict(robot_id=robot_id, calibration=asdict(calibration) if calibration else None,
                    valid=False, fresh=False, reason=reason, voice_activity=voice_activity,
                    native_voice_activity=None, speech_energy_auto=None, direction=None,
                    relative_degrees=None, raw_degrees=None, sample_utc=None, source_boot_id=None,
                    age_seconds=None, expires_in_ms=0, max_age_ms=1500, informational_only=True,
                    timestamp_basis='nonce round trip / host USB read; DSP source age unavailable')

    def _clear(self, reason, voice_activity=None):
        self._sample, self._reason, self._voice_activity = None, reason, voice_activity

    def _observe_playback(self, current):
        if current['generation'] != self._playback_generation:
            self._playback_generation = current['generation']
            self._await_silence = True
            self._clear('waiting_for_silence')
        if current['active']:
            self._await_silence = True
            self._clear('playback')

    def _payload(self):
        if self._sample is None:
            return self.empty(self._reason, self._voice_activity,
                              robot_id=self.robot_id, calibration=self.calibration)
        age = self.clock() - self._started
        if not 0 <= age < MAX_AGE:
            self._clear('stale')
            return self.empty('stale', robot_id=self.robot_id, calibration=self.calibration)
        voiced = self._sample['voice_activity']
        valid = voiced and self._reason == 'voice_detected' and self.calibration is not None
        packet = self.empty(self._reason, voiced, robot_id=self.robot_id, calibration=self.calibration)
        packet.update(fresh=True, native_voice_activity=self._sample['native_voice_activity'],
                      usb_id=self._sample['usb_id'], serial=self._sample['serial'],
                      firmware=list(self._sample['firmware']),
                      speech_energy_auto=self._sample['speech_energy_auto'],
                      sample_utc=self._sample['sample_utc'],
                      source_boot_id=self._sample['source_boot_id'], age_seconds=age,
                      expires_in_ms=(MAX_AGE - age) * 1000)
        if self.calibration is None:
            packet.update(reason='uncalibrated', device_raw_degrees=self._sample['raw_degrees'])
        if valid:
            angle, sector = relative_direction(self._sample['raw_degrees'], self.calibration)
            packet.update(valid=True, direction=sector, relative_degrees=angle,
                          raw_degrees=self._sample['raw_degrees'])
        return packet

    def _validate(self, sample):
        relative_direction(sample['raw_degrees'], self.calibration or MAYDAY_CALIBRATION)
        if self.robot_id == 'jackie' and type(sample.get('playback_active')) is not bool:
            raise ValueError('Missing playback evidence')
        energy = sample['speech_energy_auto']
        if (type(sample.get('native_voice_activity')) is not bool
                or type(energy) not in (int, float) or not math.isfinite(energy) or energy < 0
                or sample.get('voice_activity') is not (sample['native_voice_activity'] and energy > 0)):
            raise ValueError('Uncorroborated voice activity')
        if (sample.get('robot_id') != self.robot_id or sample.get('usb_id') != '2886:001e'
                or sample.get('serial') != self.device_serial or sample.get('firmware') != [1, 0, 1]
                or type(sample.get('voice_activity')) is not bool
                or type(sample.get('sample_monotonic_ns')) is not int or sample['sample_monotonic_ns'] <= 0):
            raise ValueError('Invalid direction source evidence')
        uuid.UUID(sample['source_boot_id'])
        stamp = datetime.datetime.fromisoformat(sample['sample_utc'].replace('Z', '+00:00'))
        duration = sample['control_duration_ms']
        start, end = sample['query_started_monotonic'], sample['query_completed_monotonic']
        if (stamp.tzinfo is None or type(duration) not in (int, float) or not math.isfinite(duration)
                or not 0 <= duration <= 250):
            raise ValueError('Invalid direction timing metadata')
        if (any(type(x) not in (int, float) or not math.isfinite(x) for x in (start, end))
                or not 0 <= end - start < MAX_AGE or not 0 <= self.clock() - end
                or not 0 <= self.clock() - start < MAX_AGE):
            raise StaleDirection('Stale direction timing')
        identity = (sample['source_boot_id'], sample['sample_monotonic_ns'])
        if (self._source_identity is not None and identity[0] == self._source_identity[0]
                and identity[1] <= self._source_identity[1]):
            raise StaleDirection('Repeated/backwards direction read identity')
        self._source_identity = identity

    def _refresh(self, generation):
        try:
            sample = self.reader()  # NO state/audio lock held across SSH/USB.
            after = self.playback()
            with self._lock:
                self._observe_playback(after)
                if after['active'] or generation != after['generation']:
                    self._await_silence = True
                    self._clear('playback')
                    return
                self._validate(sample)
                if self.robot_id == 'jackie' and sample['playback_active']:
                    self._await_silence = True
                    self._clear('playback')
                    return
                self._sample = dict(sample)
                self._started = sample['query_started_monotonic']
                if not sample['voice_activity']:
                    self._await_silence = False
                    self._reason = 'silence'
                elif self._await_silence:
                    self._reason = 'waiting_for_silence'
                else:
                    self._reason = 'voice_detected'

        except StaleDirection:
            with self._lock:
                self._clear('stale')
        except Exception:
            with self._lock:
                self._clear('unavailable')
        finally:
            with self._lock:
                self._inflight = False

    def snapshot(self):
        current = self.playback()
        launch = False
        with self._lock:
            self._observe_playback(current)
            now = self.clock()
            if not current['active'] and not self._inflight and now - self._last_attempt >= .25:
                self._inflight = True
                self._last_attempt = now
                launch = True
            result = self._payload()
        if launch:
            try:
                self.start_task(lambda: self._refresh(current['generation']))
            except Exception:
                with self._lock:
                    self._inflight = False
                    self._clear('unavailable')
        return result


def offline_robot(robot_id):
    return DirectionDisplay.empty('offline', robot_id=robot_id, calibration=None)


if __name__ == '__main__':
    if (len(sys.argv) not in (3, 4) or sys.argv[1] not in ('--worker', '--session')
            or (len(sys.argv) == 4 and (sys.argv[1] != '--session' or sys.argv[3] != 'jackie'))):
        raise SystemExit('Expected finite read-only direction worker/session')
    signal.alarm(35 if sys.argv[1] == '--session' else 2)
    try:
        if sys.argv[1] == '--session':
            session_worker(sys.argv[2], sys.argv[3] if len(sys.argv) == 4 else 'mayday')
        else:
            print(json.dumps(worker(sys.argv[2]), allow_nan=False))
    except Exception as exc:
        print(json.dumps(dict(type='error', error_type=type(exc).__name__)), flush=True)
        raise SystemExit(1)
    finally:
        signal.alarm(0)
