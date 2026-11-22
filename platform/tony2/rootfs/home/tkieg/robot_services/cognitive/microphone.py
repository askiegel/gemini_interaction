import os
import math
from typing import Optional

try:
    import speech_recognition as sr
except ImportError:
    sr = None


class MicrophoneError(RuntimeError):
    """Raised when microphone capture or speech recognition fails."""


class Microphone:
    """
    Provider-independent microphone input adapter.

    This class only converts microphone audio into text. It does not interpret
    commands and never communicates directly with the robot.
    """

    def __init__(
        self,
        device_index: Optional[int] = None,
        timeout: float = 5.0,
        phrase_time_limit: float = 6.0,
        language: str = "en-US",
        *,
        alsa_device: Optional[str] = None,
        capture_host: Optional[str] = None,
        channel: int = 1,
        transcription_provider=None,
    ):
        if sr is None:
            raise MicrophoneError(
                "SpeechRecognition is required for microphone input. "
                "Install dependencies with: pip install -r requirements.txt"
            )

        self.device_index = device_index
        self.timeout = timeout
        self.phrase_time_limit = phrase_time_limit
        self.language = language
        if alsa_device not in (None, "hw:CARD=C16K6Ch,DEV=0"):
            raise MicrophoneError("Unsupported ALSA input; expected the verified reSpeaker.")
        if capture_host and not alsa_device:
            raise MicrophoneError("A capture host requires the explicit reSpeaker ALSA input.")
        if alsa_device:
            if (type(phrase_time_limit) not in (int, float) or not math.isfinite(phrase_time_limit)
                    or not 1 <= phrase_time_limit <= 30 or int(phrase_time_limit) != phrase_time_limit
                    or type(channel) is not int or not 1 <= channel <= 6
                    or not math.isfinite(timeout) or timeout <= 0):
                raise MicrophoneError("Invalid bounded reSpeaker duration, channel or timeout.")
            self.phrase_time_limit = int(phrase_time_limit)
        self.alsa_device = alsa_device
        self.capture_host = capture_host
        self.channel = channel
        if transcription_provider is not None and not callable(transcription_provider):
            raise MicrophoneError("Transcription provider must be callable.")
        self.transcription_provider = transcription_provider
        self.last_capture = None
        self.last_transcription = None
        self.recognizer = sr.Recognizer()
        if alsa_device:
            self.recognizer.operation_timeout = timeout

        self.recognizer.dynamic_energy_threshold = True
        self.recognizer.pause_threshold = 0.8
        self.recognizer.non_speaking_duration = 0.5

    @classmethod
    def from_environment(cls):
        raw_device_index = os.getenv("MICROPHONE_DEVICE_INDEX", "").strip()

        device_index = None
        if raw_device_index:
            try:
                device_index = int(raw_device_index)
            except ValueError as exc:
                raise MicrophoneError(
                    "MICROPHONE_DEVICE_INDEX must be an integer."
                ) from exc

        return cls(
            device_index=device_index,
            timeout=float(os.getenv("MICROPHONE_TIMEOUT", "5.0")),
            phrase_time_limit=float(
                os.getenv("MICROPHONE_PHRASE_TIME_LIMIT", "6.0")
            ),
            language=os.getenv("MICROPHONE_LANGUAGE", "en-US"),
            alsa_device=os.getenv("MICROPHONE_ALSA_DEVICE") or None,
            capture_host=os.getenv("MICROPHONE_CAPTURE_HOST") or None,
            channel=int(os.getenv("MICROPHONE_CHANNEL", "1")),
        )

    @staticmethod
    def list_devices():
        if sr is None:
            raise MicrophoneError(
                "SpeechRecognition is required for microphone input. "
                "Install dependencies with: pip install -r requirements.txt"
            )
        return sr.Microphone.list_microphone_names()

    def listen(self):
        """
        Capture one spoken phrase and return recognized text.

        Returns:
            Recognized text as a stripped string.

        Raises:
            MicrophoneError if audio capture or recognition fails.
        """
        if self.alsa_device:
            import tempfile
            from pathlib import Path
            from respeaker_input import capture_wav, AudioInputError
            self.last_capture = None
            self.last_transcription = None
            try:
                with tempfile.TemporaryDirectory(prefix="microphone-input-") as directory:
                    path = Path(directory) / "phrase.wav"
                    self.last_capture = capture_wav(path, self.phrase_time_limit,
                                                   ssh_host=self.capture_host)
                    return self.transcribe_wav(path, channel=self.channel)
            except AudioInputError as exc:
                raise MicrophoneError(str(exc)) from exc

        try:
            with sr.Microphone(device_index=self.device_index) as source:
                print("Voice > Calibrating for room noise...")
                self.recognizer.adjust_for_ambient_noise(
                    source,
                    duration=0.75,
                )

                print("Voice > Listening...")

                audio = self.recognizer.listen(
                    source,
                    timeout=self.timeout,
                    phrase_time_limit=self.phrase_time_limit,
                )

        except sr.WaitTimeoutError as exc:
            raise MicrophoneError(
                "No speech was detected before the listening timeout."
            ) from exc

        except (OSError, AttributeError) as exc:
            raise MicrophoneError(
                f"Microphone capture failed: {exc}"
            ) from exc

        return self.transcribe_audio(audio)

    def transcribe_wav(self, path, *, channel=1):
        """Feed saved native audio into this existing recognition path, without VAD."""
        import io
        import hashlib
        import time
        from pathlib import Path
        from respeaker_input import mono_wav, AudioInputError
        self.last_transcription = dict(provider="SpeechRecognition.google", text=None)
        try:
            original = Path(path).read_bytes()
            data, metrics = mono_wav(original, channel)
        except (OSError, AudioInputError) as exc:
            self.last_transcription["error"] = str(exc)
            raise MicrophoneError(str(exc)) from exc
        capture = self.last_capture
        if not isinstance(capture, dict) or capture.get("WAV_sha256") != hashlib.sha256(original).hexdigest():
            capture = None
        self.last_transcription = dict(metrics, provider="SpeechRecognition.google",
                                       capture=capture, text=None)
        start = time.monotonic()
        try:
            with sr.AudioFile(io.BytesIO(data)) as source:
                audio = self.recognizer.record(source)
            text = self.transcribe_audio(audio)
            self.last_transcription["text"] = text
            return text
        except MicrophoneError as exc:
            self.last_transcription["error"] = str(exc)
            raise
        finally:
            self.last_transcription["transcription_latency_seconds"] = time.monotonic() - start

    def transcribe_audio(self, audio):
        """Recognition only; no intent interpretation, mission or robot transport."""
        if self.transcription_provider is not None:
            if self.last_transcription is not None:
                self.last_transcription["provider"] = "configured Gemini audio"
            try:
                text = self.transcription_provider(audio)
            except Exception as provider_error:
                raise MicrophoneError("Configured transcription failed: "
                                      + type(provider_error).__name__) from provider_error
            if not isinstance(text, str) or not text.strip():
                raise MicrophoneError("Configured transcription returned no valid text.")
            return text.strip()
        try:
            text = self.recognizer.recognize_google(
                audio,
                language=self.language,
            ).strip()

        except sr.UnknownValueError as exc:
            raise MicrophoneError(
                "Speech was captured, but it could not be understood."
            ) from exc

        except sr.RequestError as exc:
            raise MicrophoneError(
                f"Speech recognition service failed: {exc}"
            ) from exc

        if not text:
            raise MicrophoneError("Speech recognition returned empty text.")

        return text
