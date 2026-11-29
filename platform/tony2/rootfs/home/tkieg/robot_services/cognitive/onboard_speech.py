"""Mayday speaker backend for the existing CommunicationManager interface.

The one-shot worker reuses deployed SpeechService's eSpeak/aplay implementation.
It never imports Bridge app, Runtime, ROS, a mission submitter or an intent API.
"""
import audioop
import argparse
import hashlib
import shutil
import tempfile
import array
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import select
import shlex
import signal
import subprocess
import sys
import threading
import time
import wave


DEVICE = "plughw:CARD=Headphones,DEV=0"


class SpeechInterrupted(RuntimeError):
    pass


def run_interruptible(command, *, cancel, timeout, env=None, popen=subprocess.Popen):
    if cancel():
        raise SpeechInterrupted("Speech cancelled before starting audio process.")
    invoked=time.monotonic_ns();invoked_utc=time.time_ns()
    process = popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE, env=env, start_new_session=True)
    spawned=time.monotonic_ns()
    timing=dict(invoked_monotonic_ns=invoked,invoked_utc_ns=invoked_utc,spawned_monotonic_ns=spawned,pid=process.pid,source_boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip())
    deadline = time.monotonic() + timeout
    try:
        while process.poll() is None:
            if cancel():
                raise SpeechInterrupted("Speech interrupted.")
            if time.monotonic() >= deadline:
                raise subprocess.TimeoutExpired(command, timeout)
            time.sleep(.02)
        stdout, stderr = process.communicate()
        if process.returncode:
            raise subprocess.CalledProcessError(process.returncode, command, stdout, stderr)
        result=subprocess.CompletedProcess(command, 0, stdout, stderr)
        timing.update(completed_monotonic_ns=time.monotonic_ns(),completed_utc_ns=time.time_ns());result.timing=timing
        return result
    except Exception as exc:
        timing.update(failure_observed_monotonic_ns=time.monotonic_ns(),error_type=type(exc).__name__);exc.audio_timing=timing
        raise
    finally:
        try:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    process.wait(timeout=1)
        finally:
            timing.update(process_exited_monotonic_ns=time.monotonic_ns(),returncode=process.poll())
            for stream in (process.stdout, process.stderr):
                if stream is not None:
                    try:
                        stream.close()
                    except (OSError, ValueError):
                        pass



def prepare_playback(path):
    """Explicit stereo and bounded file level, leaving persistent routing intact."""
    with wave.open(str(path), "rb") as source:
        params = source.getparams()
        samples = array.array("h", source.readframes(params.nframes))
    if params.sampwidth != 2 or params.nchannels not in (1, 2) or not 0 < params.nframes / params.framerate <= 30:
        raise ValueError("Unsupported or unbounded synthesized WAV.")
    peak = max((abs(x) for x in samples), default=0)
    if peak == 0:
        raise ValueError("Speech synthesis returned silence.")
    scale = min(1., 32768 * 10 ** (-3 / 20) / peak)
    scaled = [round(x * scale) for x in samples]
    if params.nchannels == 1:
        scaled = [x for value in scaled for x in (value, value)]
    with wave.open(str(path), "wb") as target:
        target.setnchannels(2)
        target.setsampwidth(2)
        target.setframerate(params.framerate)
        target.writeframes(array.array("h", scaled).tobytes())


def _service_source():
    pid = subprocess.check_output(["systemctl", "show", "mayday-robot-bridge.service",
                                   "--property=MainPID", "--value"],text=True,timeout=3).strip()
    source = Path("/proc") / pid / "cwd" / "speech_service.py"
    return source


def _service_class():
    source=_service_source()
    spec = importlib.util.spec_from_file_location("existing_speech_service", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.SpeechService


def _mixer_value():
    raw = subprocess.check_output(["amixer", "-c", "Headphones", "cget", "numid=1"], text=True)
    return int(re.search(r": values=(-?\d+)", raw).group(1))


def _set_mixer(value):
    subprocess.run(["amixer", "-c", "Headphones", "--", "cset", "numid=1", str(value)],
                   capture_output=True, check=True, timeout=3)


BEACON_TEXT = "I have arrived at Marvin."
BEACON_FORMAT = "chirp-700-3000-three-v1"

def beacon_pcm(rate=48000):
    """Exactly 3*(0.5s linear 700-3000Hz chirp + 0.5s zero), guarded -3dBFS peak."""
    import math, struct
    if rate != 48000: raise ValueError("fixed_beacon_sample_rate")
    peak = int(32767 * 10 ** (-3 / 20))
    on = b"".join(struct.pack("<hh", *([round(peak * math.sin(2*math.pi*(700*(i/rate)+2300*(i/rate)**2)))]*2)) for i in range(rate//2))
    return (on + bytes(rate//2*4))*3

def _cache_entry(text, engine_root, *, beacon=False, chirps_only=False):
    if not isinstance(text,str)or not 0<len(' '.join(text.split()))<=300:raise ValueError('bounded_speech_text_required')
    root=Path(engine_root)
    parts=[text,str(root),BEACON_FORMAT if beacon else "speech",
        "chirps_only" if chirps_only else "announcement_and_chirps",hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        hashlib.sha256((root/'usr/bin/espeak').read_bytes()).hexdigest(),
        hashlib.sha256(_service_source().read_bytes()).hexdigest()]
    key=hashlib.sha256(json.dumps(parts).encode()).hexdigest()
    directory=root.parent/'prepared-beacon-cache'
    return directory,key


def _read_prepared(text,engine_root,*,beacon=False, chirps_only=False):
    directory,key=_cache_entry(text,engine_root,beacon=beacon,chirps_only=chirps_only);path=directory/(key+'.wav');meta=directory/(key+'.json')
    try:
        info=json.loads(meta.read_text());data=path.read_bytes()
        if len(data)>6*1024*1024 or info['sha256']!=hashlib.sha256(data).hexdigest():return None
        with wave.open(str(path),'rb')as source:
            if source.getnchannels()!=2 or source.getsampwidth()!=2 or not 0<source.getnframes()/source.getframerate()<=30:return None
        return path,info
    except(OSError,ValueError,KeyError,wave.Error):return None


def prepare_local(text,engine_root,*,service_class=None,beacon=False, chirps_only=False):
    """Generate the EXACT existing speech PCM; ALSA is never invoked here."""
    if beacon and text != BEACON_TEXT: raise ValueError("fixed_beacon_announcement_required")
    if chirps_only and not beacon:raise ValueError('chirps_only_requires_fixed_beacon')
    started=time.monotonic_ns();existing=_read_prepared(text,engine_root,beacon=beacon,chirps_only=chirps_only)
    if existing:return dict(existing[1],ok=True,cache_hit=True,prepared=True,sound_produced=False,preparation_ns=time.monotonic_ns()-started)
    directory,key=_cache_entry(text,engine_root,beacon=beacon,chirps_only=chirps_only);directory.mkdir(mode=0o700,exist_ok=True)
    engine=Path(engine_root)/'usr/bin/espeak';library=Path(engine_root)/'usr/lib/aarch64-linux-gnu'
    env=os.environ.copy();env['LD_LIBRARY_PATH']=str(library)+':'+env.get('LD_LIBRARY_PATH','')
    timings={};stages=[]
    with tempfile.TemporaryDirectory(prefix='prepare-',dir=directory)as temporary:
        target=Path(temporary)/'ready.wav'
        def runner(command,**kw):
            command=list(command)
            if command[0]==str(engine):
                command=command[:1]+['--path='+str(library)]+command[1:-1]+['--',command[-1]]
                result=run_interruptible(command,cancel=lambda:False,timeout=kw['timeout'],env=env)
                timings['synthesis']=result.timing;stages.append('synthesis');return result
            if command[0]!='/usr/bin/aplay'or command[1:3]!=['-D',DEVICE]:raise ValueError('unexpected_preparation_command')
            begin=time.monotonic_ns();prepare_playback(command[-1]);shutil.copyfile(command[-1],target)
            timings['pcm_preparation_ns']=time.monotonic_ns()-begin;stages.append('pcm_preparation')
            return subprocess.CompletedProcess(command,0,b'',b'') # No playback in preparation mode.
        if chirps_only:
            # Same fixed tone bytes; retry never replays or synthesizes speech.
            with wave.open(str(target),'wb')as out:
                out.setnchannels(2);out.setsampwidth(2);out.setframerate(48000);out.writeframes(b'')
            stages.append('fixed_chirp_preparation')
        else:
            service=(service_class or _service_class())(run_command=runner);service.ESPEAK_COMMAND=str(engine);service.ALSA_DEVICE=DEVICE;service.AMPLITUDE=100
            service.speak(text,str(time.time_ns()))
        if not target.is_file():raise ValueError('prepared_PCM_missing')
        beacon_info={}
        if beacon:
            with wave.open(str(target),'rb')as source:
                rate=source.getframerate();speech=source.readframes(source.getnframes())
                if source.getnchannels()!=2 or source.getsampwidth()!=2:raise ValueError('beacon_speech_format')
            # Existing PCM only; no player/device access during preparation.
            speech=audioop.ratecv(speech,2,2,rate,48000,None)[0] if rate!=48000 else speech
            speech_frames=len(speech)//4;tone=beacon_pcm()
            with wave.open(str(target),'wb')as output:
                output.setnchannels(2);output.setsampwidth(2);output.setframerate(48000);output.writeframes(speech+tone)
            beacon_info=dict(beacon_format=BEACON_FORMAT,announcement='' if chirps_only else BEACON_TEXT,
                tone_offset_frames=speech_frames,tone_frames=len(tone)//4,sample_rate_hz=48000,
                tone_PCM_sha256=hashlib.sha256(tone).hexdigest(),tone_duration_seconds=3.0)
        with wave.open(str(target),'rb')as audio:duration=audio.getnframes()/audio.getframerate()
        info=dict(sha256=hashlib.sha256(target.read_bytes()).hexdigest(),waveform_duration_seconds=duration,stages=stages,timing=timings,cache_key=key,**beacon_info)
        os.replace(target,directory/(key+'.wav'));info.update(PCM_ready_monotonic_ns=time.monotonic_ns(),PCM_ready_utc_ns=time.time_ns(),source_boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip());metadata=Path(temporary)/'ready.json';metadata.write_text(json.dumps(info));os.replace(metadata,directory/(key+'.json'))
    # Only this worker's cache, four bounded PCM files; no unrelated evidence.
    entries=sorted(directory.glob('*.wav'),key=lambda f:f.stat().st_mtime,reverse=True)
    for old in entries[4:]:old.unlink(missing_ok=True);old.with_suffix('.json').unlink(missing_ok=True)
    return dict(info,ok=True,cache_hit=False,prepared=True,sound_produced=False,preparation_ns=time.monotonic_ns()-started)


def _play_prepared(entry,*,cancel,mixer_value):
    path,info=entry;old=_mixer_value()
    result=dict(ok=False,cancelled=False,device=DEVICE,original_mixer_value=old,temporary_mixer_value=mixer_value,stages=['prepared_PCM','playback'],cache_hit=True,waveform_duration_seconds=info['waveform_duration_seconds'],PCM_sha256=info['sha256'],beacon={k:info[k]for k in ('beacon_format','announcement','tone_offset_frames','tone_frames','sample_rate_hz','tone_PCM_sha256','tone_duration_seconds')if k in info})
    try:
        if cancel():raise SpeechInterrupted('Prepared speech cancelled before playback.')
        _set_mixer(mixer_value)
        process=run_interruptible(['/usr/bin/aplay','-D',DEVICE,str(path)],cancel=cancel,timeout=30.)
        result.update(ok=True,playback_timing=process.timing)
    except SpeechInterrupted as exc:result.update(cancelled=True,error=str(exc),playback_timing=getattr(exc,'audio_timing',None))
    except Exception as exc:result.update(error=str(exc),playback_timing=getattr(exc,'audio_timing',None))
    finally:
        try:
            _set_mixer(old);result['restored_mixer_value']=_mixer_value();result['mixer_restored']=result['restored_mixer_value']==old
        except Exception as exc:result.update(mixer_restored=False,restore_error=str(exc))
        result['ok']=result['ok']and result['mixer_restored']
    return result


def speak_local(text, engine_root, *, cancel, mixer_value=0, service_class=None, beacon=False, chirps_only=False):
    if type(mixer_value) is not int or not -2000 <= mixer_value <= 0:
        raise ValueError("Temporary speaker gain must be between -20 and 0 dB.")
    if beacon:
        if text!=BEACON_TEXT:raise ValueError('fixed_beacon_announcement_required')
        # Never synthesize after permission expires; caller prepares soundlessly.
        if cancel():raise SpeechInterrupted('Beacon cancelled before preparation')
        prepare_local(text,engine_root,service_class=service_class,beacon=True,chirps_only=chirps_only)
        if cancel():raise SpeechInterrupted('Beacon cancelled before playback')
    cached=_read_prepared(text,engine_root,beacon=beacon,chirps_only=chirps_only)
    if cached:return _play_prepared(cached,cancel=cancel,mixer_value=mixer_value)
    if beacon:raise ValueError('verified_beacon_PCM_unavailable')
    root = Path(engine_root)
    engine = root / "usr/bin/espeak"
    library = root / "usr/lib/aarch64-linux-gnu"
    if not engine.is_file() or not (library / "espeak-data").is_dir():
        raise ValueError("Reviewed eSpeak runtime/data are unavailable.")
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = str(library) + ":" + env.get("LD_LIBRARY_PATH", "")
    stages = [];timings={}
    def runner(command, **kwargs):
        command = list(command)
        if command[0] == str(engine):
            command = command[:1] + ["--path=" + str(library)] + command[1:-1] + ["--", command[-1]]
            stages.append("synthesis")
        elif command[0] == "/usr/bin/aplay":
            if command[1:3] != ["-D", DEVICE]:
                raise ValueError("Unexpected speaker output device.")
            if cancel():
                raise SpeechInterrupted("Speech cancelled before playback.")
            prepare_playback(command[-1])
            timings["PCM_ready_monotonic_ns"]=time.monotonic_ns()
            stages.append("playback")
        else:
            raise ValueError("Unexpected speech executable.")
        process=run_interruptible(command,cancel=cancel,timeout=kwargs["timeout"],env=env)
        timings[stages[-1]]=process.timing
        return process
    service = (service_class or _service_class())(run_command=runner)
    service.ESPEAK_COMMAND = str(engine)
    service.ALSA_DEVICE = DEVICE
    service.AMPLITUDE = 100
    old = _mixer_value()
    result = dict(ok=False, cancelled=False, device=DEVICE, original_mixer_value=old,
                  temporary_mixer_value=mixer_value,stages=stages,stage_timings=timings,cache_hit=False)
    try:
        _set_mixer(mixer_value)
        result["speech"] = service.speak(text, str(time.time_ns()))
        result["ok"] = True
    except SpeechInterrupted as exc:
        result.update(cancelled=True, error=str(exc))
    except Exception as exc:
        result["error"] = str(exc)
    finally:
        try:
            _set_mixer(old)
            result["restored_mixer_value"] = _mixer_value()
            result["mixer_restored"] = result["restored_mixer_value"] == old
        except Exception as exc:
            result.update(mixer_restored=False, restore_error=str(exc))
        result["ok"] = result["ok"] and result["mixer_restored"]
    return result


class OnboardSpeechChannel:
    """Inject into CommunicationManager; STOP closes only owned speech processes."""
    def __init__(self, worker_path, engine_root, *, audio_gate=None, ssh_host='mayday'):
        if ssh_host not in ('mayday', 'jackie'):
            raise ValueError('Unknown speech robot')
        self.ssh_host = ssh_host
        self.worker_path = str(worker_path)
        self.engine_root = str(engine_root)
        self.audio_gate = audio_gate or threading.Lock()
        self._state = threading.Lock()
        self._process = None
        self._playback_generation = 0
        self._playback_active = False

    def playback_snapshot(self):
        """Informational meter suppression, including synthesis and cleanup."""
        with self._state:
            return dict(generation=self._playback_generation, active=self._playback_active)

    def prepare(self,text,*,beacon=False,chirps_only=False):
        if not isinstance(text,str)or not 0<len(' '.join(text.split()))<=300:raise ValueError('bounded_speech_text_required')
        from voice_relay.audio_targets import ssh_audio_target
        started=time.monotonic_ns()
        result=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=5',*ssh_audio_target(self.ssh_host),
            'python3 '+shlex.quote(self.worker_path)+' --prepare-worker'],
            input=json.dumps(dict(text=text,engine_root=self.engine_root,**({"beacon":BEACON_FORMAT,**({"chirps_only":True}if chirps_only else{})}if beacon else {})))+'\n',capture_output=True,text=True,timeout=15)
        if result.returncode:raise RuntimeError('soundless_speech_preparation_failed')
        value=json.loads(result.stdout)
        if value.get('ok')is not True or value.get('sound_produced')is not False:raise ValueError('soundless_preparation_contract')
        return dict(value,client_preparation_ns=time.monotonic_ns()-started,client_preparation_started_ns=started,client_preparation_completed_ns=time.monotonic_ns(),robot_id=self.ssh_host)

    def say(self, text, event=None, priority=50, *, beacon=False,chirps_only=False):
        if not isinstance(text, str) or not 0 < len(" ".join(text.split())) <= 300:
            raise ValueError("Speech text must contain 1–300 characters.")
        if priority >= 100:
            self.stop()
            acquired = self.audio_gate.acquire(timeout=3)
        else:
            acquired = self.audio_gate.acquire(blocking=False)
        if not acquired:
            raise RuntimeError("Audio input/output is busy; capture and playback cannot overlap.")
        process = None
        try:
            with self._state:
                self._playback_generation += 1
                self._playback_active = True
            from voice_relay.audio_targets import ssh_audio_target
            target = ssh_audio_target(self.ssh_host)
            client_started=time.monotonic_ns()
            process = subprocess.Popen(
                ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", *target,
                 "python3 " + shlex.quote(self.worker_path) + " --worker"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            with self._state:
                self._process = process
                process.stdin.write(json.dumps(dict(text=text, engine_root=self.engine_root,**({"beacon":BEACON_FORMAT,**({"chirps_only":True}if chirps_only else{})}if beacon else {}))) + "\n")
                process.stdin.flush()
            process.wait(timeout=40)
            stdout, stderr = process.stdout.read(), process.stderr.read()
            if process.returncode:
                raise RuntimeError("Onboard speech failed: " + stderr.strip())
            result = json.loads(stdout)
            return dict(result,event=event,priority=priority,client_timing=dict(started_monotonic_ns=client_started,completed_monotonic_ns=time.monotonic_ns(),host_boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip()))
        finally:
            try:
                if process is not None:
                    with self._state:
                        if process.poll() is None:
                            try:
                                process.stdin.write("cancel\n");process.stdin.flush()
                            except (OSError, ValueError):
                                pass
                        self._process = None
                    if process.poll() is None:
                        try:
                            process.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            process.kill();process.wait(timeout=1)
                    for stream in (process.stdin, process.stdout, process.stderr):
                        if stream is not None:
                            try:
                                stream.close()
                            except (OSError, ValueError):
                                pass
            finally:
                with self._state:
                    self._playback_generation += 1
                    self._playback_active = False
                self.audio_gate.release()

    def stop(self):
        with self._state:
            process = self._process
            requested = process is not None and process.poll() is None
            if requested:
                try:
                    process.stdin.write("cancel\n");process.stdin.flush()
                except (OSError, ValueError):
                    pass
        return dict(ok=True, audio_stop_requested=requested, motion_command_sent=False)

    def is_busy(self):
        with self._state:
            return self._process is not None


def read_request(fd):
    data = bytearray()
    while len(data) < 2048:
        byte = os.read(fd, 1)
        if byte in (b"", b"\n"):
            break
        data.extend(byte)
    else:
        raise ValueError("Speech request too long.")
    return json.loads(data)


def cancellation_reader(fd):
    stopped = False
    def cancel():
        nonlocal stopped
        if not stopped and select.select([fd], [], [], 0)[0]:
            os.read(fd, 1024)  # Any control input or EOF cancels this owned operation.
            stopped = True
        return stopped
    return cancel


def main():
    parser = argparse.ArgumentParser(description="Owned audio playback only; no robot control.")
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--worker",action="store_true")
    group.add_argument("--prepare-worker",action="store_true")
    args=parser.parse_args()
    request_received=time.monotonic_ns()
    request = read_request(sys.stdin.fileno())
    beacon=request.get("beacon")==BEACON_FORMAT
    chirps_only=request.get("chirps_only",False)
    if (set(request) not in ({"text", "engine_root"},{"text","engine_root","beacon"},{"text","engine_root","beacon","chirps_only"})
            or type(chirps_only)is not bool or chirps_only and not beacon or ("beacon"in request and not beacon)):
        raise ValueError("Invalid speech-only request.")
    cancel = cancellation_reader(sys.stdin.fileno())
    result=prepare_local(request["text"],request["engine_root"],beacon=beacon,chirps_only=chirps_only)if args.prepare_worker else speak_local(request["text"],request["engine_root"],cancel=cancel,beacon=beacon,chirps_only=chirps_only)
    result["worker_timing"]=dict(request_received_monotonic_ns=request_received,response_ready_monotonic_ns=time.monotonic_ns(),response_ready_utc_ns=time.time_ns(),source_boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip())
    print(json.dumps(result))


if __name__ == "__main__":
    main()
