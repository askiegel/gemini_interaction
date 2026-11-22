import array
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import wave

import pytest

from communication import CommunicationManager
import onboard_speech as output
import respeaker_input as input_audio
from stationary_voice import StationaryVoiceTest


def test_audio_clock_mismatch_replays_observed_post_reboot_failure():
    with pytest.raises(input_audio.AudioInputError, match="6.000s.*0.779s"):
        input_audio.validate_capture_timing(dict(frames=96000, sample_rate_hz=16000,
            capture_started_monotonic_ns=5904703119721, capture_ended_monotonic_ns=5905481869377))


@pytest.mark.parametrize("elapsed", [5.0, 6.02, 8.])
def test_clock_check_allows_normal_capture_with_startup_tolerance(elapsed):
    input_audio.validate_capture_timing(dict(frames=96000, sample_rate_hz=16000,
        capture_started_monotonic_ns=1, capture_ended_monotonic_ns=1+int(elapsed*1e9)))


def write_wav(path, *, silent=False):
    with wave.open(str(path), "wb") as target:
        target.setparams((1, 2, 22050, 2205, "NONE", "not compressed"))
        target.writeframes(array.array("h", [0 if silent else 22000] * 2205).tobytes())


def test_speaker_file_is_explicit_stereo_and_level_bounded(tmp_path):
    path = tmp_path / "speech.wav";write_wav(path);output.prepare_playback(path)
    with wave.open(str(path)) as source:
        assert source.getnchannels() == 2 and source.getframerate() == 22050
        data = array.array("h", source.readframes(source.getnframes()))
    assert data[::2] == data[1::2] and max(abs(x) for x in data) <= 23200


def test_silent_synthesis_is_not_reported_as_working_speech(tmp_path):
    path = tmp_path / "silent.wav";write_wav(path, silent=True)
    with pytest.raises(ValueError, match="silence"):output.prepare_playback(path)


@pytest.mark.parametrize("fault", [None, "synthesis", "playback", "cancel"])
def test_existing_speech_mechanism_restores_mixer_and_temp_files_on_all_outcomes(tmp_path, monkeypatch, fault):
    root = tmp_path / "tts";(root / "usr/bin").mkdir(parents=True)
    (root / "usr/bin/espeak").touch();(root / "usr/lib/aarch64-linux-gnu/espeak-data").mkdir(parents=True)
    mixer = [-2000];paths = [];commands = []
    monkeypatch.setattr(output, "_mixer_value", lambda:mixer[0])
    monkeypatch.setattr(output, "_set_mixer", lambda value:mixer.__setitem__(0,value))
    class ExistingService:
        def __init__(self, run_command):self.runner=run_command
        def speak(self, text, timestamp):
            path=tmp_path/'generated.wav';paths.append(path)
            try:
                self.runner([self.ESPEAK_COMMAND,'-a','70','-s','145','-w',str(path),text],timeout=10)
                self.runner(['/usr/bin/aplay','-D',self.ALSA_DEVICE,str(path)],timeout=30)
                return dict(ok=True)
            finally:path.unlink(missing_ok=True)
    def child(command, **kwargs):
        commands.append(command)
        is_synthesis=command[0].endswith('/espeak')
        if fault=='cancel':raise output.SpeechInterrupted('cancelled')
        if fault==('synthesis' if is_synthesis else 'playback'):raise RuntimeError('device error')
        if is_synthesis:write_wav(Path(command[command.index('-w')+1]))
        else:assert command[1:3]==['-D',output.DEVICE]
    monkeypatch.setattr(output, 'run_interruptible', child)
    result=output.speak_local('Hello.',root,cancel=lambda:False,service_class=ExistingService)
    assert result['ok']==(fault is None) and result['mixer_restored'] and mixer[0]==-2000
    assert result['cancelled']==(fault=='cancel') and all(not path.exists() for path in paths)
    assert commands[0][-2:]==['--','Hello.']


def test_stop_preempts_owned_audio_child_and_reaps_resources():
    event=threading.Event();processes=[];start=time.monotonic()
    def spawn(*args, **kwargs):
        p=subprocess.Popen(*args,**kwargs);processes.append(p);return p
    timer=threading.Timer(.15,event.set);timer.start()
    try:
        with pytest.raises(output.SpeechInterrupted):
            output.run_interruptible([sys.executable,'-c','import time; time.sleep(10)'],
                                     cancel=event.is_set,timeout=12,popen=spawn)
    finally:timer.cancel();timer.join()
    assert time.monotonic()-start<2 and processes[0].poll() is not None
    assert processes[0].stdout.closed and processes[0].stderr.closed


def test_already_cancelled_audio_never_launches_a_process():
    with pytest.raises(output.SpeechInterrupted):
        output.run_interruptible(['unused'],cancel=lambda:True,timeout=1,
                                 popen=lambda *a,**k:pytest.fail('must not launch'))


@pytest.mark.parametrize('control', [b'cancel\n',b''])
def test_immediate_stop_or_EOF_cannot_be_hidden_by_request_buffering(control):
    read,write=os.pipe()
    try:
        os.write(write,b'{"text":"Hello","engine_root":"/staged"}\n'+control)
        os.close(write);write=None
        assert output.read_request(read)['text']=='Hello'
        cancel=output.cancellation_reader(read)
        assert cancel() and cancel()
    finally:
        os.close(read)
        if write is not None:os.close(write)


def test_audio_timeout_reaps_owned_child():
    start=time.monotonic()
    with pytest.raises(subprocess.TimeoutExpired):
        output.run_interruptible([sys.executable,'-c','import time; time.sleep(10)'],
                                 cancel=lambda:False,timeout=.1)
    assert time.monotonic()-start<2


def test_capture_and_playback_cannot_overlap(monkeypatch):
    gate=threading.Lock();gate.acquire()
    channel=output.OnboardSpeechChannel('/test/worker','/test/tts',audio_gate=gate)
    monkeypatch.setattr(output.subprocess,'Popen',lambda *a,**k:pytest.fail('must not play during capture'))
    with pytest.raises(RuntimeError,match='overlap'):channel.say('Hello')
    gate.release()


def test_communication_manager_stop_cancels_remote_owned_speech(monkeypatch):
    cancelled=threading.Event();started=threading.Event()
    class Sink(io.StringIO):
        def write(self,text):
            if text=='cancel\n':cancelled.set()
            return super().write(text)
    class Process:
        def __init__(self):
            self.stdin=Sink();self.stdout=io.StringIO(json.dumps(dict(ok=False,cancelled=True,mixer_restored=True)));self.stderr=io.StringIO();self.returncode=None
        def poll(self):return self.returncode
        def wait(self,timeout):
            started.set();assert cancelled.wait(2);self.returncode=0;return 0
    p=Process();monkeypatch.setattr(output.subprocess,'Popen',lambda *a,**k:p)
    channel=output.OnboardSpeechChannel('/test/worker','/test/tts');manager=CommunicationManager(channel);result=[]
    thread=threading.Thread(target=lambda:result.append(manager.say('Long speech')));thread.start()
    assert started.wait(1);assert manager.is_busy();assert manager.stop()['audio_stop_requested'];thread.join(2)
    assert not thread.is_alive() and result[0]['cancelled'] and not manager.is_busy()
    assert channel.audio_gate.acquire(blocking=False);channel.audio_gate.release()


@pytest.mark.parametrize('phrase,mission', [('Mayday, hello.',None),('Mayday, what is your name?',None),
    ('Mayday, can you hear me?',None),('Mayday, find Marvin.','FIND_OBJECT'),('Mayday, stop.','STOP')])
def test_existing_interpretation_and_audible_reply_never_submit_missions(phrase,mission):
    class Provider:
        def get_conversation_decision(self,text,history):
            return dict(reply='My existing generated reply.',decision_type='MISSION' if mission else 'CONVERSATION',
                        mission_type=mission,target='marvin' if mission=='FIND_OBJECT' else None,requires_confirmation=False)
    class Speaker:
        def __init__(self):self.audio_gate=threading.Lock();self.spoken=[];self.stopped=0
        def say(self,text,**kwargs):self.spoken.append((text,kwargs));return dict(ok=True)
        def stop(self):self.stopped+=1;return dict(ok=True)
        def is_busy(self):return False
    speaker=Speaker();session=StationaryVoiceTest(Provider(),speaker)
    result=session.respond_to_text(phrase)
    assert result['ok'] and result['mission_submitted'] is False and result['decision']['mission_type']==mission
    assert speaker.spoken and speaker.stopped==(mission=='STOP')
    if mission:assert 'No mission was started' in result['spoken_reply']
    else:assert result['spoken_reply']==result['decision']['reply']


def test_capture_error_prevents_recognition_interpretation_and_playback(tmp_path,monkeypatch):
    class Speaker:
        audio_gate=threading.Lock()
        def say(self,*a,**k):pytest.fail('must not speak')
    class Provider:
        def get_conversation_decision(self,*a):pytest.fail('must not interpret corrupt audio')
    import stationary_voice
    def fail(*a,**k):raise input_audio.AudioInputError('capture timing mismatch')
    monkeypatch.setattr(stationary_voice,'capture_wav',fail)
    session=StationaryVoiceTest(Provider(),Speaker())
    session.microphone.last_transcription=dict(text='old recognized command')
    result=session.capture_turn(tmp_path/'capture.wav')
    assert not result['ok'] and not result['mission_submitted'] and 'timing mismatch' in result['error']
    assert result['transcription'] is None
