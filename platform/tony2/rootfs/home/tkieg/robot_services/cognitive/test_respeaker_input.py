"""Offline audio correctness, error containment and absence of command dispatch."""
import array
import hashlib
import io
import json
import subprocess
from types import SimpleNamespace
import wave

import pytest

import microphone as mic
import respeaker_input as capture
import speech_transcription as cli


def wav(channels=6, rate=16000, width=2, frames=16):
    data = array.array("h", [100 * (i % 100) + c for i in range(frames) for c in range(channels)])
    output = io.BytesIO()
    with wave.open(output, "wb") as w:
        w.setparams((channels, width, rate, frames, "NONE", "not compressed"))
        w.writeframes(data.tobytes() if width == 2 else b"\x01" * frames * channels * width)
    return output.getvalue()


def metadata(data):
    return dict(WAV_sha256=hashlib.sha256(data).hexdigest(), USB_ID="2886:001e",
                source_host="minipupperv2", sample_rate_hz=16000, frames=16000,
                source_boot_id="1ccc4ed1-273d-44c1-8b1f-24fa3913161e",
                capture_started_monotonic_ns=100, capture_ended_monotonic_ns=1000000100,
                capture_started_wall_ns=200, capture_ended_wall_ns=1000000200)


@pytest.mark.parametrize("channel", range(1, 7))
def test_channel_selection_is_bit_exact_without_mix_or_resampling(channel):
    source = wav()
    selected, metrics = capture.mono_wav(source, channel)
    with wave.open(io.BytesIO(selected)) as w:
        assert (w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()) == (1, 2, 16000, 16)
        assert list(array.array("h", w.readframes(16))) == [100 * i + channel - 1 for i in range(16)]
    assert metrics["source_channels"] == 6 and metrics["gain_dB"] == 0 and not metrics["resampled"]


@pytest.mark.parametrize("channel", [0, 7, True, 1.5, "1", None])
def test_invalid_channel_refused(channel):
    with pytest.raises(capture.AudioInputError):
        capture.mono_wav(wav(), channel)


@pytest.mark.parametrize("data", [b"bad", wav(rate=48000), wav(channels=2), wav(width=4), wav()[:-2]])
def test_invalid_or_truncated_native_format_refused(data):
    with pytest.raises(capture.AudioInputError):
        capture.mono_wav(data)


@pytest.mark.parametrize("seconds", [0, 31, True, 1.5, float("nan")])
def test_invalid_duration_never_starts_capture(tmp_path, monkeypatch, seconds):
    monkeypatch.setattr(capture.subprocess, "run", lambda *a, **k: pytest.fail("must not start capture"))
    with pytest.raises(capture.AudioInputError):
        capture.capture_wav(tmp_path / "audio.wav", seconds)


def test_missing_verified_device_never_falls_back_to_default_microphone(monkeypatch):
    monkeypatch.setattr(capture.Path, "glob", lambda *a, **k: [])
    monkeypatch.setattr(capture.subprocess, "run", lambda *a, **k: pytest.fail("wrong device capture"))
    with pytest.raises(capture.AudioInputError, match="no fallback"):
        capture._local_capture(1)


def test_remote_transport_retains_native_timestamps_and_exact_samples(tmp_path, monkeypatch):
    data = wav(frames=16000);source_meta = metadata(data);calls = []
    def run(command, **kwargs):
        calls.append((command, kwargs))
        return SimpleNamespace(stdout=data, stderr=json.dumps(source_meta).encode())
    monkeypatch.setattr(capture.subprocess, "run", run)
    out = tmp_path / "audio.wav"
    result = capture.capture_wav(out, 1, ssh_host="mayday")
    assert out.read_bytes() == data
    assert all(result[k] == v for k, v in source_meta.items())
    assert result["transport"] == "existing_ssh" and result["received_monotonic_ns"] > 0
    assert calls[0][0][-3:] == ["--stdout", "--seconds", "1"]
    assert calls[0][1]["timeout"] == 13 and calls[0][1]["check"]


@pytest.mark.parametrize("fault", ["hash", "USB_ID", "source_host", "frames", "timestamp", "boot_id", "short", "ssh_timeout"])
def test_remote_fault_never_produces_usable_audio(tmp_path, monkeypatch, fault):
    data = wav(frames=16000);meta = metadata(data)
    if fault == "hash": meta["WAV_sha256"] = "wrong"
    if fault == "USB_ID": meta["USB_ID"] = "other mic"
    if fault == "source_host": meta["source_host"] = "other host"
    if fault == "frames": meta["frames"] = 10
    if fault == "timestamp": meta["capture_ended_monotonic_ns"] = 0
    if fault == "boot_id": meta["source_boot_id"] = None
    if fault == "short": data = data[:-20];meta["WAV_sha256"] = hashlib.sha256(data).hexdigest()
    def run(*args, **kwargs):
        if fault == "ssh_timeout": raise subprocess.TimeoutExpired("ssh", 13)
        return SimpleNamespace(stdout=data, stderr=json.dumps(meta).encode())
    monkeypatch.setattr(capture.subprocess, "run", run)
    output = tmp_path / "audio.wav"
    with pytest.raises(capture.AudioInputError): capture.capture_wav(output, 1, ssh_host="mayday")
    assert not output.exists()


def test_capture_does_not_overwrite_existing_recording(tmp_path):
    output = tmp_path / "existing.wav";output.write_bytes(b"preserve")
    with pytest.raises(capture.AudioInputError, match="overwrite"):
        capture.capture_wav(output, 1)
    assert output.read_bytes() == b"preserve"


def test_missing_output_directory_does_not_record(tmp_path, monkeypatch):
    monkeypatch.setattr(capture.subprocess, "run", lambda *a, **k:pytest.fail("must not record"))
    with pytest.raises(capture.AudioInputError, match="directory"):
        capture.capture_wav(tmp_path / "missing" / "audio.wav", 1, ssh_host="mayday")


@pytest.mark.parametrize("text", ["Mayday, find Marvin.", "Mayday, stop.", "Mayday, where is Marvin?"])
def test_existing_recognizer_receives_mono_native_pcm_and_only_returns_text(tmp_path, monkeypatch, text):
    source = tmp_path / "audio.wav";source.write_bytes(wav())
    microphone = mic.Microphone()
    def recognize(audio, **kwargs):
        assert audio.sample_rate == 16000 and audio.sample_width == 2
        assert len(audio.frame_data) == 16 * 2
        assert kwargs == dict(language="en-US")
        return text
    monkeypatch.setattr(microphone.recognizer, "recognize_google", recognize)
    assert microphone.transcribe_wav(source) == text
    assert microphone.last_transcription["text"] == text
    assert microphone.last_transcription["transcription_latency_seconds"] >= 0
    assert microphone.last_transcription["capture"] is None


@pytest.mark.parametrize("error", [mic.sr.UnknownValueError(), mic.sr.RequestError("network fault")])
def test_recognition_failure_returns_no_old_text(tmp_path, monkeypatch, error):
    source = tmp_path / "audio.wav";source.write_bytes(wav())
    microphone = mic.Microphone();microphone.last_transcription = dict(text="previous success")
    def recognize(*a, **k):raise error
    monkeypatch.setattr(microphone.recognizer, "recognize_google", recognize)
    with pytest.raises(mic.MicrophoneError):microphone.transcribe_wav(source)
    assert microphone.last_transcription["text"] is None and "error" in microphone.last_transcription


def test_opt_in_alsa_listen_bypasses_PortAudio_and_preserves_source_metadata(monkeypatch):
    microphone = mic.Microphone(alsa_device=capture.DEVICE, capture_host="mayday", phrase_time_limit=1.)
    data = wav(frames=16000);meta = metadata(data)
    def record(path, seconds, **kwargs):
        assert seconds == 1 and kwargs == dict(ssh_host="mayday")
        path.write_bytes(data);return meta.copy()
    monkeypatch.setattr(capture, "capture_wav", record)
    monkeypatch.setattr(mic.sr, "Microphone", lambda **k:pytest.fail("must not use unrelated PortAudio input"))
    monkeypatch.setattr(microphone.recognizer, "recognize_google", lambda *a, **k:"Mayday, stop.")
    assert microphone.listen() == "Mayday, stop."
    assert microphone.last_transcription["capture"] == meta
    def fail(*a, **k):raise capture.AudioInputError("USB disconnected")
    monkeypatch.setattr(capture, "capture_wav", fail)
    with pytest.raises(mic.MicrophoneError, match="disconnected"):microphone.listen()
    assert microphone.last_capture is None and microphone.last_transcription is None


def test_environment_default_preserves_legacy_path_and_alsa_requires_explicit_opt_in(monkeypatch):
    for name in ("MICROPHONE_ALSA_DEVICE", "MICROPHONE_CAPTURE_HOST", "MICROPHONE_CHANNEL", "MICROPHONE_DEVICE_INDEX"):
        monkeypatch.delenv(name, raising=False)
    assert mic.Microphone.from_environment().alsa_device is None
    monkeypatch.setenv("MICROPHONE_ALSA_DEVICE", capture.DEVICE)
    monkeypatch.setenv("MICROPHONE_CAPTURE_HOST", "mayday")
    microphone = mic.Microphone.from_environment()
    assert microphone.alsa_device == capture.DEVICE and microphone.capture_host == "mayday" and microphone.channel == 1


def test_legacy_PortAudio_listen_keeps_existing_calibration_and_recognizer(monkeypatch):
    microphone = mic.Microphone(device_index=7, timeout=4, phrase_time_limit=3)
    events = [];audio = object();source = object()
    class Context:
        def __enter__(self):return source
        def __exit__(self, *args):return False
    def open_source(**kwargs):
        assert kwargs == dict(device_index=7);return Context()
    def listen(actual, **kwargs):
        assert actual is source and kwargs == dict(timeout=4, phrase_time_limit=3)
        events.append("listen");return audio
    def recognize(actual, **kwargs):
        assert actual is audio and kwargs == dict(language="en-US")
        events.append("recognize");return " Mayday, stop. "
    monkeypatch.setattr(mic.sr, "Microphone", open_source)
    monkeypatch.setattr(microphone.recognizer, "adjust_for_ambient_noise", lambda actual, **kw: events.append((actual is source, kw)))
    monkeypatch.setattr(microphone.recognizer, "listen", listen)
    monkeypatch.setattr(microphone.recognizer, "recognize_google", recognize)
    assert microphone.listen() == "Mayday, stop."
    assert events == [(True, dict(duration=.75)), "listen", "recognize"]


@pytest.mark.parametrize("flag", ["--execute", "--runtime", "--submit"])
def test_transcription_cli_has_no_execution_switch(tmp_path, monkeypatch, flag):
    monkeypatch.setattr("sys.argv", ["speech_transcription.py", "--wav", "record.wav", "--result", str(tmp_path / "r.json"), flag])
    with pytest.raises(SystemExit) as result:cli.main()
    assert result.value.code == 2


def test_cli_preserves_unrecognized_result_without_dispatch(tmp_path, monkeypatch):
    source = tmp_path / "audio.wav";source.write_bytes(wav());result = tmp_path / "result.json"
    def recognize(*a, **k):raise mic.sr.UnknownValueError()
    monkeypatch.setattr(mic.sr.Recognizer, "recognize_google", recognize)
    monkeypatch.setattr("sys.argv", ["speech_transcription.py", "--wav", str(source), "--result", str(result)])
    assert cli.main() == 1
    payload = json.loads(result.read_text())
    assert not payload["ok"] and payload["text"] is None and payload["mission_submitted"] is False
