"""Bounded onboard input for the existing dashboard; no mission executor."""
import functools
import re
import tempfile
import threading
import time
import uuid
from pathlib import Path

from microphone import Microphone
from onboard_speech import OnboardSpeechChannel
from respeaker_input import capture_wav
from robot_addressing import RobotAddressParser
from robot_identity import get_robot_identity


class OnboardVoiceControl:
    def __init__(self, conversation, *, microphone=None, speaker=None,
                 capture=capture_wav, clock=time.monotonic, identity=None,
                 known_identities=None, require_explicit_address=False):
        self.conversation = conversation
        self.microphone = microphone or Microphone(transcription_provider=functools.partial(
            conversation.conversation_manager.provider.transcribe_audio,
            proper_names=("Mayday", "Jackie", "Marvin"),
            command_words=("find", "stop", "follow", "move", "turn", "return", "describe")))
        self.speaker = speaker or OnboardSpeechChannel(
            "/home/ubuntu/mayday_voice_releases/onboard-voice-20261024T014901Z/onboard_speech.py",
            "/home/ubuntu/mayday_voice_releases/onboard-voice-20261024T014901Z/tts-root")
        self.capture = capture
        self.clock = clock
        self.identity = identity or get_robot_identity()
        self.require_explicit_address = require_explicit_address
        self.addressing = RobotAddressParser(local_identity=self.identity,
                                            known_identities=known_identities)
        self._listen_lock = threading.Lock()
        self._state = threading.Lock()
        self._generation = 0
        self._pending_find = None

    def cancel(self):
        # Never wait for capture, cloud recognition, synthesis or playback.
        with self._state:
            self._generation += 1
            self._pending_find = None
        return self.speaker.stop()

    @property
    def generation(self):
        with self._state:
            return self._generation

    def consume_find(self, capture_id):
        """Bind one explicit utterance to at most one dashboard submission.

        This is automatic request accounting, not another operator approval.
        Failed/lost submissions are never retried with an old recording.
        """
        with self._state:
            pending = self._pending_find
            if (not isinstance(capture_id, str) or pending is None
                    or pending[0] != capture_id or not 0 <= self.clock() - pending[1] <= 10):
                return False
            self._pending_find = None
            return True

    def say(self, text, *, priority=50):
        try:
            return self.speaker.say(text, priority=priority, event="ONBOARD_VOICE")
        except Exception as exc:
            # Audio failure cannot undo an accepted mission or cause a retry.
            return dict(ok=False, error_type=type(exc).__name__)

    def listen(self, stop, *, expected_generation=None):
        if not self._listen_lock.acquire(blocking=False):
            return dict(ok=False, error="Onboard microphone is busy.", mission_submitted=False)
        try:
            started = self.clock()
            with self._state:
                generation = self._generation
                if expected_generation is not None and expected_generation != generation:
                    return dict(ok=False, cancelled=True, mission_submitted=False)
                self._pending_find = None
            if not self.speaker.audio_gate.acquire(blocking=False):
                return dict(ok=False, error=f"{self.identity.display_name} is speaking. Try after playback finishes.",
                            mission_submitted=False)
            try:
                with tempfile.TemporaryDirectory(prefix="mayday-onboard-voice-") as directory:
                    path = Path(directory) / "capture.wav"
                    capture = self.capture(path, 6, ssh_host=self.identity.id)
                    text = self.microphone.transcribe_wav(path, channel=1)
            finally:
                self.speaker.audio_gate.release()
            with self._state:
                if generation != self._generation:
                    return dict(ok=False, cancelled=True, mission_submitted=False)
            addressed = self.addressing.parse(text)
            base = dict(text=text, capture=capture, receiving_robot=self.identity.id,
                        addressing=addressed.to_dict(),
                        transcription=self.microphone.last_transcription,
                        mission_submitted=False)
            if (not addressed.is_for(self.identity.id) or
                    (self.require_explicit_address and (not addressed.explicitly_addressed
                     or addressed.broadcast or addressed.addressed_robot_id != self.identity.id))):
                return dict(base, ok=True, ignored=True, action="none")
            # STOP is deterministic after ASR, ahead of any conversational model.
            # Repetition or a compound request containing STOP can only stop.
            if re.search(r"\bstop\b", addressed.command_text, re.IGNORECASE):
                outcome = stop()
                reply = "Stopping." if outcome.get("ok") is True else "Stop unverified."
                return dict(base, ok=outcome.get("ok") is True, action="stop", reply=reply,
                            stop=outcome, speech_output=self.say(reply, priority=100))
            if self.clock() - started > 30:
                return dict(base, ok=False, error="Voice command expired.")
            decision = self.conversation.process_text(text, submit_missions=False).to_dict()
            if decision.get("mission_submitted") is not False:
                raise RuntimeError("Non-executing interpretation was not confirmed.")
            with self._state:
                if generation != self._generation or self.clock() - started > 30:
                    return dict(base, ok=False, cancelled=True)
                explicit_find = bool(addressed.explicitly_addressed and not addressed.broadcast
                    and addressed.addressed_robot_id == self.identity.id
                    and re.fullmatch(rf"(?:(?:{re.escape(self.identity.id)} )?(?:please )?find (?:the )?marvin ?)+",
                                     addressed.command_text))
                if (explicit_find and decision.get("decision_type") == "MISSION"
                        and decision.get("mission_type") == "FIND_OBJECT"
                        and str(decision.get("target", "")).lower() == "marvin"):
                    capture_id = uuid.uuid4().hex
                    self._pending_find = (capture_id, self.clock())
                    return dict(base, ok=True, action="find_marvin", decision=decision,
                                capture_id=capture_id)
            reply = decision["reply"] if decision.get("mission_type") is None else "That voice action is not enabled."
            return dict(base, ok=True, action="none", decision=decision, reply=reply,
                        speech_output=self.say(reply))
        except Exception as exc:
            return dict(ok=False, error_type=type(exc).__name__,
                        error="Onboard capture or interpretation failed. No mission was submitted.",
                        mission_submitted=False)
        finally:
            self._listen_lock.release()
