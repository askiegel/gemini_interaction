"""One bounded input test through Microphone. Never submit recognized text."""

import argparse
import json
from pathlib import Path

from microphone import Microphone, MicrophoneError
from respeaker_input import AudioInputError, capture_wav


def main():
    parser = argparse.ArgumentParser(description="Transcription only; no intent or mission submission.")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--wav", type=Path, help="Existing 16 kHz PCM WAV.")
    source.add_argument("--capture-output", type=Path, help="New WAV for one bounded reSpeaker capture.")
    parser.add_argument("--capture-host", choices=["mayday"])
    parser.add_argument("--seconds", type=int, default=10)
    parser.add_argument("--channel", type=int, default=1)
    parser.add_argument("--result", type=Path, required=True)
    args = parser.parse_args()
    if args.wav and args.capture_host:
        parser.error("capture-host applies only to capture-output")
    if args.result.exists():
        parser.error("result already exists; refusing overwrite")
    microphone = Microphone(timeout=10)
    microphone.recognizer.operation_timeout = 10
    result = dict(ok=False, mode="transcription_only", mission_submitted=False, text=None)
    try:
        path = args.wav or args.capture_output
        if args.capture_output:
            microphone.last_capture = capture_wav(path, args.seconds, ssh_host=args.capture_host)
        result["text"] = microphone.transcribe_wav(path, channel=args.channel)
        result["ok"] = True
    except (AudioInputError, MicrophoneError) as exc:
        result["error"] = str(exc)
    result["capture"] = microphone.last_capture
    result["transcription"] = microphone.last_transcription
    with args.result.open("x") as target:
        json.dump(result, target, indent=2)
        target.write("\n")
    print(json.dumps(result, indent=2))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
