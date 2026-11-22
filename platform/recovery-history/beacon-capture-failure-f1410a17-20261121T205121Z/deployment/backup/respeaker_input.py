"""Bounded reSpeaker capture and channel extraction; no command/robot clients."""

import argparse
import array
import base64
import hashlib
import io
import json
import math
import select
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import wave


DEVICE = "hw:CARD=C16K6Ch,DEV=0"
RATE = 16000
CHANNELS = 6


class AudioInputError(RuntimeError):
    pass


def validate_capture_timing(metadata):
    """Reject samples delivered implausibly faster than their declared duration.

    This compares only one host's process clock, with generous startup tolerance.
    It is not hardware ADC timestamp validation or cross-host clock alignment.
    """
    nominal = metadata["frames"] / metadata["sample_rate_hz"]
    elapsed = (metadata["capture_ended_monotonic_ns"] - metadata["capture_started_monotonic_ns"]) / 1e9
    if elapsed < .8 * nominal:
        raise AudioInputError(f"Capture timing mismatch: {nominal:.3f}s of declared audio delivered in {elapsed:.3f}s.")


def mono_wav(data, channel=1):
    """Select one 1-based channel without mixing, gain or resampling."""
    if type(channel) is not int or not 1 <= channel <= CHANNELS:
        raise AudioInputError("Audio channel must be an integer from 1 through 6.")
    try:
        with wave.open(io.BytesIO(data), "rb") as source:
            channels, width, rate, frames, compression, _ = source.getparams()
            raw = source.readframes(frames)
        if (channels not in (1, CHANNELS) or width != 2 or rate != RATE
                or compression != "NONE" or not 0 < frames <= 30 * RATE
                or channel > channels or len(raw) != frames * channels * width):
            raise AudioInputError("Expected complete 16 kHz S16_LE mono or six-channel WAV, at most 30 seconds.")
    except (wave.Error, EOFError, ValueError) as exc:
        raise AudioInputError("Invalid WAV input.") from exc
    samples = array.array("h", raw)
    if sys.byteorder != "little":
        samples.byteswap()
    chosen = samples[channel - 1::channels]
    rms = math.sqrt(sum(float(x) * x for x in chosen) / frames)
    peak = max(abs(x) for x in chosen)
    metrics = dict(sample_rate_hz=RATE, source_channels=channels, selected_channel=channel,
                   frames=frames, duration_seconds=frames / RATE, rms_counts=rms,
                   rms_dBFS=20 * math.log10(max(rms / 32768, 1e-15)), peak_counts=peak,
                   peak_dBFS=20 * math.log10(max(peak / 32768, 1e-15)),
                   clipped_samples=sum(x in (-32768, 32767) for x in chosen),
                   gain_dB=0, resampled=False)
    if sys.byteorder != "little":
        chosen.byteswap()
    result = io.BytesIO()
    with wave.open(result, "wb") as target:
        target.setparams((1, 2, RATE, frames, "NONE", "not compressed"))
        target.writeframes(chosen.tobytes())
    return result.getvalue(), metrics


def _local_capture(seconds, on_started=None, direction_robot=None, *, beam_evidence=False):
    cards = list(Path("/proc/asound").glob("card[0-9]*"))
    try:
        matched = [card for card in cards if (card / "id").is_file()
                   and (card / "id").read_text().strip() == "C16K6Ch"
                   and (card / "usbid").is_file()
                   and (card / "usbid").read_text().strip() == "2886:001e"]
    except OSError as exc:
        raise AudioInputError("reSpeaker device identity is unavailable.") from exc
    if len(matched) != 1:
        raise AudioInputError("Expected one reSpeaker C16K6Ch USB 2886:001e; no fallback input permitted.")
    device_path = (Path('/sys/class/sound') / matched[0].name / 'device').resolve()
    serial = next((p.read_text().strip() for p in (device_path / 'serial', device_path.parent / 'serial')
                   if p.is_file()), None)
    ready_ns = None
    direction_device, direction_thread = None, None
    direction_stop = threading.Event()
    direction_observations, direction_errors = [], []
    finished_clock = None
    with tempfile.TemporaryDirectory(prefix="respeaker-input-") as directory:
        path = Path(directory) / "capture.wav"
        command = ["arecord", "-D", DEVICE, "-t", "wav", "-f", "S16_LE",
                   "-r", str(RATE), "-c", str(CHANNELS), "-d", str(seconds), str(path)]
        wall_start, start = time.time_ns(), time.monotonic_ns()
        try:
            if on_started is None:
                result = subprocess.run(command, capture_output=True, timeout=seconds + 5, check=True)
            else:
                if direction_robot is not None:
                    import capture_direction
                    direction_device = capture_direction.ControlDevice(direction_robot)
                def sample_direction():
                    while not direction_stop.is_set():
                        try:
                            query_start = time.monotonic()
                            sample = direction_device.sample(uuid.uuid4().hex, **({'beam_evidence':True}if beam_evidence else{}))
                            direction_observations.append(dict(sample,
                                query_started_monotonic=query_start,
                                query_completed_monotonic=time.monotonic(),
                                observation_transport='receiver_local_USB_during_ALSA_capture'))
                        except Exception as exc:
                            direction_errors.append(type(exc).__name__)
                        direction_stop.wait(.08)
                process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                try:
                    status = matched[0] / 'pcm0c/sub0/status'
                    deadline = time.monotonic() + 5
                    while process.poll() is None and time.monotonic() < deadline:
                        if status.exists() and 'RUNNING' in status.read_text():
                            ready_ns = time.monotonic_ns()
                            if direction_device is not None:
                                direction_thread = threading.Thread(target=sample_direction, daemon=True)
                                direction_thread.start()
                            on_started(dict(event='capture_started', source_host=socket.gethostname(),
                                            source_boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                                            pcm_running_observed_monotonic_ns=ready_ns))
                            break
                        time.sleep(.02)
                    if ready_ns is None:
                        raise AudioInputError('ALSA capture did not become RUNNING.')
                    stdout, stderr = process.communicate(timeout=seconds + 5)
                    finished_clock = (time.monotonic_ns(), time.time_ns())
                    result = subprocess.CompletedProcess(command, process.returncode, stdout, stderr)
                    result.check_returncode()
                finally:
                    direction_stop.set()
                    if direction_thread is not None:
                        direction_thread.join(timeout=2)
                    if direction_device is not None:
                        direction_device.close()
                    if process.poll() is None:
                        process.terminate()
                        process.wait(timeout=2)
        except (OSError, subprocess.SubprocessError) as exc:
            raise AudioInputError("Bounded reSpeaker capture failed: " + str(exc)) from exc
        end, wall_end = finished_clock or (time.monotonic_ns(), time.time_ns())
        try:
            data = path.read_bytes()
        except OSError as exc:
            raise AudioInputError("Capture returned no readable WAV.") from exc
    _, info = mono_wav(data)
    if info["source_channels"] != CHANNELS or info["frames"] != seconds * RATE:
        raise AudioInputError("Incomplete native reSpeaker capture.")
    metadata = dict(device=DEVICE, USB_ID="2886:001e", source_host=socket.gethostname(),
                      device_serial=serial, pcm_running_observed_monotonic_ns=ready_ns,
                      source_boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                      capture_started_monotonic_ns=start, capture_ended_monotonic_ns=end,
                      capture_started_wall_ns=wall_start, capture_ended_wall_ns=wall_end,
                      timestamp_basis="capture process bounds, not hardware ADC timestamps",
                      sample_rate_hz=RATE, frames=info["frames"], channels=CHANNELS,
                      WAV_sha256=hashlib.sha256(data).hexdigest(),
                      capture_log=result.stderr.decode(errors="replace"))
    validate_capture_timing(metadata)
    if direction_robot is not None:
        metadata.update(direction_observations=direction_observations, direction_read_errors=direction_errors,
                        direction_source='same-process receiver-local USB control sampled while ALSA recording RUNNING')
    return data, metadata


def capture_wav(output, seconds=10, *, ssh_host=None, on_started=None, direction_robot=None, beam_evidence=False):
    """Local ALSA, or the same capture through existing SSH from the WSL brain."""
    if type(seconds) is not int or not 1 <= seconds <= 30:
        raise AudioInputError("Capture duration must be an integer from 1 through 30 seconds.")
    if ssh_host not in (None, 'mayday', 'jackie'):
        raise AudioInputError("Unknown robot capture host.")
    if direction_robot is not None and (direction_robot != ssh_host or on_started is None):
        raise AudioInputError('Local DoA association requires the same named receiving host and readiness callback.')
    if type(beam_evidence)is not bool or beam_evidence and direction_robot is None:
        raise AudioInputError('Beam evidence requires the existing directional capture.')
    output = Path(output)
    if not output.parent.is_dir():
        raise AudioInputError("Capture output directory does not exist.")
    if output.exists():
        raise AudioInputError("Capture output already exists; refusing to overwrite it.")
    if ssh_host:
        # The stdlib-only driver runs once on the USB host. No service or SDK is installed.
        source = Path(__file__).read_bytes()
        if direction_robot is not None:
            control_source = base64.b64encode(Path(__file__).with_name('respeaker_direction.py').read_bytes()).decode('ascii')
            prelude = ("import base64,sys,types\n"
                       "control=types.ModuleType('capture_direction');sys.modules['capture_direction']=control\n"
                       "exec(compile(base64.b64decode(" + repr(control_source) + "),'<capture-control>','exec'),control.__dict__)\n")
            source = prelude.encode() + source
        from voice_relay.audio_targets import ssh_audio_target
        target = ssh_audio_target(ssh_host)
        command = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', *target,
                   'python3', '-', '--stdout', '--seconds', str(seconds)]
        if direction_robot is not None:
            command = command[:-5] + ['sudo', '-n'] + command[-5:] + ['--doa-robot', direction_robot]
        if beam_evidence:command += ['--beam-evidence']
        try:
            if on_started is None:
                result = subprocess.run(command, input=source, capture_output=True, timeout=seconds + 12, check=True)
            else:
                process = subprocess.Popen(command + ['--notify-start'], stdin=subprocess.PIPE,
                                           stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
                try:
                    process.stdin.write(source)
                    process.stdin.close()
                    process.stdin = None
                    if not select.select([process.stderr], [], [], 10)[0]:
                        raise AudioInputError('Remote capture readiness deadline.')
                    event = json.loads(process.stderr.readline(4096))
                    if event.get('event') != 'capture_started':
                        raise AudioInputError('Unexpected capture readiness event.')
                    on_started(event)
                    stdout, stderr = process.communicate(timeout=seconds + 12)
                    result = subprocess.CompletedProcess(command, process.returncode, stdout, stderr)
                    result.check_returncode()
                finally:
                    if process.poll() is None:
                        process.terminate()
                        process.wait(timeout=2)
            metadata = json.loads(result.stderr)
            data = result.stdout
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            raise AudioInputError("Remote reSpeaker capture failed: " + str(exc)) from exc
        if metadata.get("WAV_sha256") != hashlib.sha256(data).hexdigest():
            raise AudioInputError("Captured WAV transport hash mismatch.")
        _, info = mono_wav(data)
        if (info["source_channels"] != CHANNELS or info["frames"] != seconds * RATE
                or metadata.get("USB_ID") != "2886:001e"
                or metadata.get("source_host") != ('jackie' if ssh_host == 'jackie' else 'minipupperv2')
                or (ssh_host == 'jackie' and metadata.get('device_serial') != '100005504262500326')
                or not isinstance(metadata.get("source_boot_id"), str) or not metadata["source_boot_id"]
                or metadata.get("sample_rate_hz") != RATE
                or metadata.get("frames") != info["frames"]
                or any(type(metadata.get(k)) is not int or metadata[k] <= 0 for k in (
                    "capture_started_monotonic_ns", "capture_ended_monotonic_ns",
                    "capture_started_wall_ns", "capture_ended_wall_ns"))
                or metadata["capture_ended_monotonic_ns"] <= metadata["capture_started_monotonic_ns"]):
            raise AudioInputError("Unexpected remote capture format or provenance.")
        validate_capture_timing(metadata)
    else:
        data, metadata = _local_capture(seconds, on_started)
    metadata["received_monotonic_ns"] = time.monotonic_ns()
    metadata["receiver_host"] = socket.gethostname()
    metadata["transport"] = "existing_ssh" if ssh_host else "local_ALSA"
    try:
        with output.open("xb") as target:
            target.write(data)
    except OSError as exc:
        raise AudioInputError("Could not save captured audio: " + str(exc)) from exc
    return metadata


def main():
    parser = argparse.ArgumentParser(description="Bounded native audio capture only.")
    parser.add_argument("--stdout", action="store_true", required=True)
    parser.add_argument("--seconds", type=int, default=10)
    parser.add_argument('--notify-start', action='store_true')
    parser.add_argument('--doa-robot', choices=['mayday', 'jackie'])
    parser.add_argument('--beam-evidence', action='store_true')
    args = parser.parse_args()
    if not 1 <= args.seconds <= 30:
        parser.error("seconds must be between 1 and 30")
    try:
        notify = (lambda event: print(json.dumps(event), file=sys.stderr, flush=True)) if args.notify_start else None
        if args.doa_robot and not args.notify_start:
            parser.error('DoA capture requires --notify-start')
        if args.beam_evidence and not args.doa_robot:parser.error('Beam evidence requires --doa-robot')
        data, metadata = _local_capture(args.seconds, notify, args.doa_robot,beam_evidence=args.beam_evidence)
    except AudioInputError as exc:
        parser.exit(1, str(exc) + "\n")
    sys.stderr.write(json.dumps(metadata))
    sys.stdout.buffer.write(data)


if __name__ == "__main__":
    main()
