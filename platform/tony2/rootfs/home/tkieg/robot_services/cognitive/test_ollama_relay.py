"""Offline HTTP-handler tests for explicit provider/robot text selection."""
import socket
from unittest.mock import Mock

import pytest

from conversation_manager import ConversationManager
from conversation_service import ConversationService
from providers.ollama import OllamaProvider
from robot_addressing import RobotAddressParser
from robot_identity import RobotIdentity
from voice_relay import server


def robot(name):
    return RobotIdentity(name, name.title(), (name,), "Mini Pupper 2", "primary",
                         name + ".local", "1.1.0")


@pytest.fixture(autouse=True)
def isolated(monkeypatch):
    def forbidden(*a, **k):
        raise AssertionError("No real transport, speech or mission is allowed")
    monkeypatch.setattr(socket.socket, "connect", forbidden)
    monkeypatch.setattr(server, "request_json", forbidden)
    monkeypatch.setattr(server, "submit_robot_speech", Mock(side_effect=forbidden))
    monkeypatch.setattr(server, "get_jackie_speaker", Mock(side_effect=forbidden))
    monkeypatch.setattr(server, "dashboard_robot_identities", lambda: (robot("mayday"), robot("jackie")))
    monkeypatch.setattr(server, "_CONVERSATION_VIEWS", {})
    monkeypatch.setattr(OllamaProvider, "_chat", lambda *a: {"reply": "Hello", "decision_type": "CONVERSATION"})
    def factory(**kwargs):
        assert kwargs["provider_name"] in ("ollama", "gemini")
        provider = OllamaProvider(identity=robot("mayday"))
        return ConversationService(ConversationManager(provider), local_identity=robot("mayday"),
            address_parser=RobotAddressParser(robot("mayday"), (robot("mayday"), robot("jackie"), robot("pypper"))),
            mission_submitter=Mock(side_effect=forbidden))
    monkeypatch.setattr(server, "create_conversation_service", Mock(side_effect=factory))


def post(payload):
    handler = object.__new__(server.VoiceRelayHandler)
    handler.path = "/conversation"
    handler.read_json_body = lambda: payload
    handler.send_json = Mock()
    handler.do_POST()
    return handler.send_json.call_args.args


def test_selected_text_requests_cache_identity_histories_and_skip_all_speech():
    for name in ("mayday", "jackie", "mayday", "jackie"):
        status, data = post(dict(text="Hello", provider="ollama", robot_id=name, speak=False, execute=False))
        assert status == 200 and data["robot_id"] == name
        assert not data["mission_submitted"] and data["speech_output"]["skipped"]
    assert server.create_conversation_service.call_count == 1
    mayday = server._CONVERSATION_VIEWS["ollama", "mayday"]
    jackie = server._CONVERSATION_VIEWS["ollama", "jackie"]
    assert len(mayday.get_history()) == len(jackie.get_history()) == 4
    assert mayday.conversation_manager is not jackie.conversation_manager
    assert jackie.world_query_service is None
    server.submit_robot_speech.assert_not_called()
    server.get_jackie_speaker.assert_not_called()


def test_legacy_default_service_and_speech_are_preserved(monkeypatch):
    default = server.select_conversation_service({"provider": "gemini"})
    getter = Mock(return_value=default)
    monkeypatch.setattr(server, "get_conversation_service", getter)
    server.submit_robot_speech.side_effect = None
    server.submit_robot_speech.return_value = {"ok": True}
    status, data = post(dict(text="Hello", execute=False))
    assert status == 200 and not data["mission_submitted"]
    getter.assert_called_once_with()
    server.submit_robot_speech.assert_called_once_with("Hello")


@pytest.mark.parametrize("extra", [{"speak": 0}, {"provider": "shell"},
    {"provider": []}, {"robot_id": "both"}, {"robot_id": []}])
def test_invalid_selection_rejected_without_provider_or_speech(extra):
    status, data = post(dict(text="Hello", **extra))
    assert status == 400 and data["ok"] is False
    server.create_conversation_service.assert_not_called()
    server.submit_robot_speech.assert_not_called()


@pytest.mark.parametrize("decision", [[], {"reply": "Done", "decision_type": "MISSION", "mission_type": "FLY"},
                                      {"reply": "Done", "decision_type": "MISSION", "mission_type": "FIND_OBJECT"}])
def test_malformed_provider_decisions_fail_at_live_handler_boundary(monkeypatch, decision):
    monkeypatch.setattr(OllamaProvider, "_chat", lambda *a: decision)
    status, data = post(dict(text="Hello", provider="ollama", speak=False, execute=False))
    assert status == 400 and data["error_type"] == "conversation_error"
    selected = server._CONVERSATION_VIEWS["ollama", "mayday"]
    assert selected.get_history() == []
    selected.mission_submitter.assert_not_called()


def test_outage_does_not_dispatch_or_contaminate_history(monkeypatch):
    def outage(*args):
        raise RuntimeError("Ollama unavailable")
    monkeypatch.setattr(OllamaProvider, "_chat", outage)
    status, data = post(dict(text="Hello", provider="ollama", speak=False, execute=False))
    assert status == 400 and data["error_type"] == "conversation_error"
    assert server._CONVERSATION_VIEWS["ollama", "mayday"].get_history() == []


def test_explicit_selection_does_not_change_default_or_other_provider(monkeypatch):
    default = object()
    monkeypatch.setattr(server, "get_conversation_service", lambda: default)
    local = server.select_conversation_service({"provider": "ollama"})
    remote = server.select_conversation_service({"provider": "gemini"})
    assert local is not remote and server.select_conversation_service({}) is default


def test_explicit_provider_preserves_existing_fleet_recipients():
    status, data = post(dict(text="Pypper, find Marvin", provider="ollama", speak=False, execute=False))
    assert status == 200 and data["ignored"] is True
    server._CONVERSATION_VIEWS["ollama", "mayday"].mission_submitter.assert_not_called()
