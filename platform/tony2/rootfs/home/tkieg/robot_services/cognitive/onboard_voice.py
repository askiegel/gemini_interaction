"""One stationary onboard audio turn through the existing voice relay.

No service installation, browser audio, mission client or movement execution flag.
"""
import argparse
import functools
import json
from pathlib import Path

from config import load_config
from microphone import Microphone
from onboard_speech import OnboardSpeechChannel
from provider_factory import create_provider
from stationary_voice import StationaryVoiceTest, VoiceRelayDecisionClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture-output", type=Path, required=True)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--worker", required=True)
    parser.add_argument("--engine-root", required=True)
    parser.add_argument("--seconds", type=int, default=6)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 30 or args.result.exists() or args.capture_output.exists():
        parser.error("Use a fresh result/capture path and a duration of 1–30 seconds.")
    provider = create_provider(load_config())
    microphone = Microphone(transcription_provider=functools.partial(
        provider.transcribe_audio, proper_names=("Mayday", "Marvin"),
        command_words=("find", "stop", "follow", "move", "turn", "return", "describe")))
    speaker = OnboardSpeechChannel(args.worker, args.engine_root)
    session = StationaryVoiceTest(None, speaker, microphone=microphone,
                                  relay=VoiceRelayDecisionClient())
    try:
        print("CAPTURE_STARTED", flush=True)
        result = session.capture_turn(args.capture_output, args.seconds,
            on_capture_complete=lambda: print("CAPTURE_FINISHED", flush=True))
    except Exception as exc:
        result = dict(ok=False, error_type=type(exc).__name__, error=str(exc),
                      mission_submitted=False)
    result.update(capture=microphone.last_capture,
                  transcription=microphone.last_transcription,
                  proper_name_context=["Mayday", "Marvin"],
                  command_word_context=["find", "stop", "follow", "move", "turn", "return", "describe"])
    with args.result.open("x") as target:
        target.write(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
