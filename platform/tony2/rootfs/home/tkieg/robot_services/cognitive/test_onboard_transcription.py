import array
from types import SimpleNamespace

import pytest
import speech_recognition as sr

from arithmetic_service import answer_arithmetic_question
from conversation_manager import ConversationManager
from microphone import Microphone, MicrophoneError
from providers.gemini import GeminiProvider


def audio(rate=16000, width=2):
    return sr.AudioData(array.array("h", [100, -200] * 800).tobytes(), rate, width)


def test_explicit_configured_provider_receives_original_pcm_without_google_call(monkeypatch):
    calls = []
    source = audio()
    m = Microphone(transcription_provider=lambda value: calls.append(value) or "Mayday, hello.")
    m.last_transcription = dict(text=None)
    def unknown(*args, **kwargs):
        pytest.fail("Google must not run when another provider is explicitly selected")
    monkeypatch.setattr(m.recognizer, "recognize_google", unknown)
    assert m.transcribe_audio(source) == "Mayday, hello."
    assert calls == [source]
    assert m.last_transcription["provider"] == "configured Gemini audio"


@pytest.mark.parametrize("value", ["", "   ", None, {"text": "old"}])
def test_empty_or_invalid_provider_never_returns_a_previous_command(monkeypatch, value):
    m = Microphone(transcription_provider=lambda source: value)
    with pytest.raises(MicrophoneError):
        m.transcribe_audio(audio())


def test_legacy_google_success_keeps_existing_path(monkeypatch):
    m = Microphone()
    monkeypatch.setattr(m.recognizer, "recognize_google", lambda *a, **k: "Mayday, stop.")
    assert m.transcribe_audio(audio()) == "Mayday, stop."


def test_configured_gemini_transcribes_without_tools_hints_or_retries():
    calls = []
    def generate(**kwargs):
        calls.append(kwargs)
        return SimpleNamespace(text="Mayday, hello.")
    provider = GeminiProvider.__new__(GeminiProvider)
    provider.model = "configured-test-model"
    provider.client = SimpleNamespace(models=SimpleNamespace(generate_content=generate))
    assert provider.transcribe_audio(audio()) == "Mayday, hello."
    assert len(calls) == 1
    request = calls[0]
    assert request["model"] == provider.model
    assert "Mayday" not in request["contents"][0]
    assert request["contents"][1].inline_data.data.startswith(b"RIFF")
    assert request["config"].automatic_function_calling.disable
    assert request["config"].http_options.retry_options.attempts == 1
    assert request["config"].http_options.timeout == 10000


@pytest.mark.parametrize("rate,width", [(48000, 2), (16000, 1)])
def test_non_native_pcm_is_rejected_without_provider_call(rate, width):
    provider = GeminiProvider.__new__(GeminiProvider)
    with pytest.raises(ValueError, match="16 kHz"):
        provider.transcribe_audio(audio(rate, width))


@pytest.mark.parametrize("text", ["what is your name", "What's your name?", "what is the capital of France"])
def test_word_only_questions_reach_existing_conversation_provider(text):
    calls = []
    class Provider:
        def get_conversation_decision(self, value, history):
            calls.append(value)
            return dict(reply="My name is Mayday.", decision_type="CONVERSATION")
    result = ConversationManager(Provider()).process(text)
    assert calls == [text] and result.reply == "My name is Mayday." and not result.has_mission


def test_calculator_numeric_and_code_rejection_are_preserved():
    assert answer_arithmetic_question("What is 12 plus 8?") == "The answer is 20."
    assert answer_arithmetic_question("What is __import__('os').system('echo unsafe')?").startswith("I can calculate")
    assert answer_arithmetic_question("Calculate bananas").startswith("I can calculate")


def test_digital_silence_cannot_become_a_command_or_contact_provider():
    provider = GeminiProvider.__new__(GeminiProvider)
    assert provider.transcribe_audio(sr.AudioData(bytes(3200), 16000, 2),
                                     proper_names=("Mayday", "Marvin")) == ""


def test_invalid_vocabulary_is_rejected_before_network():
    provider = GeminiProvider.__new__(GeminiProvider)
    with pytest.raises(ValueError, match="vocabulary"):
        provider.transcribe_audio(audio(), proper_names=("x" * 41,))


def test_domain_vocabulary_is_shared_context_without_a_scripted_command():
    calls = []
    provider = GeminiProvider.__new__(GeminiProvider)
    provider.model = "test"
    provider.client = SimpleNamespace(models=SimpleNamespace(generate_content=lambda **kw:
        calls.append(kw) or SimpleNamespace(text="Mayday, hello.")))
    provider.transcribe_audio(audio(), proper_names=("Mayday", "Marvin"),
                              command_words=("find", "stop", "follow", "turn"))
    prompt = calls[0]["contents"][0]
    assert '"Mayday"' in prompt and '"find"' in prompt
    assert "find Marvin" not in prompt and "can you hear me" not in prompt
    assert "Do not insert absent names or commands" in prompt


@pytest.mark.parametrize("flag", ["--execute", "--submit", "--runtime"])
def test_onboard_cli_exposes_no_movement_execution_switch(monkeypatch, flag):
    import onboard_voice
    monkeypatch.setattr("sys.argv", ["onboard_voice.py", "--capture-output", "x.wav",
        "--result", "r.json", "--worker", "/staged/worker", "--engine-root", "/staged", flag])
    with pytest.raises(SystemExit) as exc:
        onboard_voice.main()
    assert exc.value.code == 2
