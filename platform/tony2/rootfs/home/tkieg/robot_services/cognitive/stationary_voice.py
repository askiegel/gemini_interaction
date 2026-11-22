"""Stationary audio test glue for existing voice components. No mission API."""
from pathlib import Path
import json
import urllib.request

from communication import CommunicationManager
from conversation_manager import ConversationManager, ConversationResult
from microphone import Microphone, MicrophoneError
from respeaker_input import AudioInputError, capture_wav
from robot_addressing import RobotAddressParser
from robot_identity import get_robot_identity


class VoiceRelayDecisionClient:
    """Use the existing relay's explicit non-executing conversation request."""
    URL = "http://127.0.0.1:8765/conversation"

    def __init__(self, transport=None):
        self.transport = transport or self._request

    @staticmethod
    def _request(payload):
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self, *args, **kwargs):
                return None
        request = urllib.request.Request(VoiceRelayDecisionClient.URL,
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.build_opener(NoRedirect).open(request, timeout=45) as response:
            return json.load(response)

    def process_text(self, text):
        result = self.transport({"text": text, "execute": False})
        if (not isinstance(result, dict) or result.get("ok") is not True
                or result.get("executed") is not False
                or result.get("mode") != "dry-run"
                or result.get("mission_submitted") is not False
                or result.get("mission_submission") is not None):
            raise RuntimeError("Voice relay did not confirm a non-executing result.")
        return result


class StationaryVoiceTest:
    def __init__(self, provider, speech_channel, *, microphone=None, relay=None):
        self.manager = None if relay is not None else ConversationManager(provider)
        self.relay = relay
        self.addressing = RobotAddressParser(local_identity=get_robot_identity())
        self.microphone = microphone or Microphone(timeout=10)
        self.microphone.recognizer.operation_timeout = 10
        self.communication = CommunicationManager(speech_channel=speech_channel)
        self.audio_gate = speech_channel.audio_gate

    def capture_turn(self, output, seconds=6, *, on_capture_complete=None):
        """Explicit bounded operator turn; no continuous listening or auto-retry."""
        if not self.audio_gate.acquire(blocking=False):
            return dict(ok=False, error="Speaker/capture busy", mission_submitted=False)
        try:
            self.microphone.last_capture = None
            self.microphone.last_transcription = None
            self.microphone.last_capture = capture_wav(Path(output), seconds, ssh_host="mayday")
            if on_capture_complete is not None:
                on_capture_complete()
            text = self.microphone.transcribe_wav(output, channel=1)
        except (AudioInputError, MicrophoneError) as exc:
            return dict(ok=False, error=str(exc), capture=self.microphone.last_capture,
                        transcription=self.microphone.last_transcription, mission_submitted=False)
        finally:
            self.audio_gate.release()
        return self.respond_to_text(text)

    def respond_to_text(self, text):
        """Same addressing/Gemini decision manager; deliberately no MissionManager."""
        addressed = self.addressing.parse(text)
        if not addressed.is_for(get_robot_identity().id):
            return dict(ok=False, ignored=True, text=text, mission_submitted=False)
        relay_result = None
        if self.relay is not None:
            relay_result = self.relay.process_text(text)
            if relay_result.get("ignored") or relay_result.get("accepted") is not True:
                return dict(ok=False, ignored=True, text=text, mission_submitted=False,
                            relay=relay_result)
            decision = ConversationResult(**{name: relay_result.get(name) for name in (
                "reply", "decision_type", "mission_type", "query_type", "target",
                "requires_confirmation")})
        else:
            decision = self.manager.process(addressed.command_text)
        if decision.has_mission:
            if decision.mission_type == "STOP":
                self.communication.stop()  # Audio only; never Runtime or Bridge STOP.
            reply = "Audio-only test. I heard: " + text + ". No mission was started."
        else:
            reply = decision.reply
        # The relay already attempts its normal speech delivery. Replace only its
        # existing browser-fallback role with the onboard speech channel.
        primary = (relay_result or {}).get("speech_output") or {}
        if primary.get("ok") is True and not decision.has_mission:
            output = dict(primary, already_delivered_by_voice_relay=True)
        else:
            output = self.communication.say(reply, event="VOICE_AUDIO_TEST",
                                            priority=100 if decision.mission_type == "STOP" else 50)
        return dict(ok=output.get("ok") is True, text=text, decision=decision.to_dict(),
                    generated_reply=decision.reply, spoken_reply=reply,
                    speech_output=output, mission_submitted=False,
                    relay=relay_result,
                    mode="stationary_audio_test")
