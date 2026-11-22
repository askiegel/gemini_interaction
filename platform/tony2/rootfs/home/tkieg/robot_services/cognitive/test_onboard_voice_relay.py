import threading

import pytest

from stationary_voice import StationaryVoiceTest, VoiceRelayDecisionClient


def result(mission=None, primary=False):
    return dict(ok=True, executed=False, mode="dry-run", accepted=True,
                ignored=False, mission_submitted=False, mission_submission=None,
                reply="Yes, I can hear you.", decision_type="MISSION" if mission else "CONVERSATION",
                mission_type=mission, query_type=None, target="marvin" if mission == "FIND_OBJECT" else None,
                requires_confirmation=False, speech_output=dict(ok=primary, fallback_required=not primary))


class Speaker:
    def __init__(self):
        self.audio_gate = threading.Lock()
        self.spoken = []
        self.stopped = 0

    def say(self, text, **kwargs):
        self.spoken.append((text, kwargs))
        return dict(ok=True)

    def stop(self):
        self.stopped += 1
        return dict(ok=True)


@pytest.mark.parametrize("mission", [None, "FIND_OBJECT", "STOP"])
def test_native_text_uses_existing_relay_with_execution_disabled(mission):
    sent = []
    def transport(payload):
        sent.append(payload)
        return result(mission)
    speaker = Speaker()
    session = StationaryVoiceTest(None, speaker, relay=VoiceRelayDecisionClient(transport))
    text = "Mayday, " + ({None: "can you hear me?", "FIND_OBJECT": "find Marvin.", "STOP": "stop."}[mission])
    response = session.respond_to_text(text)
    assert sent == [dict(text=text, execute=False)]
    assert response["ok"] and not response["mission_submitted"]
    assert response["decision"]["mission_type"] == mission
    assert len(speaker.spoken) == 1
    assert speaker.stopped == (mission == "STOP")
    if mission:
        assert "No mission was started" in speaker.spoken[0][0]


@pytest.mark.parametrize("fault", ["executed", "mission_submitted", "mission_submission", "mode", "ok"])
def test_uncertain_relay_execution_result_is_rejected_without_audio(fault):
    response = result()
    response[fault] = {"executed": True, "mission_submitted": True,
                       "mission_submission": {}, "mode": "live", "ok": False}[fault]
    speaker = Speaker()
    session = StationaryVoiceTest(None, speaker,
        relay=VoiceRelayDecisionClient(lambda payload: response))
    with pytest.raises(RuntimeError, match="non-executing"):
        session.respond_to_text("Mayday, hello.")
    assert not speaker.spoken


def test_successful_relay_speech_is_not_duplicated_by_onboard_fallback():
    speaker = Speaker()
    session = StationaryVoiceTest(None, speaker,
        relay=VoiceRelayDecisionClient(lambda payload: result(primary=True)))
    response = session.respond_to_text("Mayday, hello.")
    assert response["ok"] and response["speech_output"]["already_delivered_by_voice_relay"]
    assert not speaker.spoken


def test_ignored_relay_result_does_not_play_a_reply():
    response = result(); response.update(ignored=True, accepted=False)
    speaker = Speaker()
    session = StationaryVoiceTest(None, speaker,
        relay=VoiceRelayDecisionClient(lambda payload: response))
    assert session.respond_to_text("Mayday, hello.")["ignored"]
    assert not speaker.spoken
