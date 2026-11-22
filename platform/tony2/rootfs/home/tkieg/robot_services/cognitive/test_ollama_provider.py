"""Offline Ollama contract tests. All HTTP transport is replaced with fakes."""
import io
import json
import socket
import urllib.error
from unittest.mock import Mock

import pytest

import config
import provider_factory
from conversation_manager import ConversationError, ConversationManager
from conversation_service import ConversationService, create_conversation_service
from providers.base import CognitiveProvider
from providers.ollama import OllamaProvider
from robot_addressing import RobotAddressParser
from robot_identity import RobotIdentity
from world_query_service import WorldQueryResult


def identity(robot):
    return RobotIdentity(robot, robot.title(), (robot,), "Mini Pupper 2",
                         "primary" if robot == "mayday" else "secondary",
                         robot + ".local", "1.1.0")


def decision(**kwargs):
    return dict(reply="Hello.", decision_type="CONVERSATION", mission_type=None,
                query_type=None, target=None, requires_confirmation=False, **kwargs)


def envelope(content=None, **kwargs):
    return dict(message={"role": "assistant", "content": json.dumps(
        decision() if content is None else content)}, done=True, done_reason="stop", **kwargs)


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def denied(*args, **kwargs):
        raise AssertionError("Real network transport is forbidden in Ollama tests")
    monkeypatch.setattr(socket.socket, "connect", denied)
    monkeypatch.setattr(socket, "create_connection", denied)
    monkeypatch.setattr(config, "load_dotenv", lambda: None)
    monkeypatch.setattr("providers.ollama.get_robot_identity", lambda: identity("mayday"))
    monkeypatch.setattr("urllib.request.urlopen", denied)


@pytest.fixture
def transport(monkeypatch):
    fake = Mock(side_effect=lambda *a, **k: io.BytesIO(json.dumps(envelope()).encode()))
    monkeypatch.setattr("urllib.request.urlopen", fake)
    return fake


def respond(transport, data):
    transport.side_effect = lambda *a, **k: io.BytesIO(json.dumps(data).encode())


def service(provider=None, robot="mayday", submitter=None, world_query=None, manager=None):
    local = identity(robot)
    return ConversationService(
        manager or ConversationManager(provider or OllamaProvider(identity=local)),
        local_identity=local,
        address_parser=RobotAddressParser(local, (identity("mayday"), identity("jackie"))),
        mission_submitter=submitter or Mock(side_effect=AssertionError("Unexpected mission")),
        world_query_service=world_query,
    )


def test_ollama_configuration_and_factory_need_no_gemini_key(monkeypatch):
    monkeypatch.setenv("COGNITIVE_PROVIDER", "OLLAMA")
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    for name in ("OLLAMA_MODEL", "OLLAMA_BASE_URL", "OLLAMA_TIMEOUT"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("GEMINI_MODEL", "preserve-gemini-model")
    loaded = config.load_config()
    provider = provider_factory.create_provider(loaded)
    assert isinstance(provider, CognitiveProvider)
    assert provider.model == "qwen3.5:9b"
    assert provider.base_url == "http://localhost:11434"
    assert provider.timeout == 30
    monkeypatch.setenv("OLLAMA_MODEL", "local-test-model")
    monkeypatch.setenv("OLLAMA_BASE_URL", "http://localhost:12345/")
    monkeypatch.setenv("OLLAMA_TIMEOUT", "4.5")
    provider = provider_factory.create_provider(config.load_config())
    assert (provider.model, provider.base_url, provider.timeout) == (
        "local-test-model", "http://localhost:12345", 4.5)


def test_gemini_defaults_key_requirement_and_factory_preserved(monkeypatch):
    monkeypatch.delenv("COGNITIVE_PROVIDER", raising=False)
    monkeypatch.delenv("GEMINI_MODEL", raising=False)
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    with pytest.raises(RuntimeError, match="Missing GEMINI_API_KEY"):
        config.load_config()
    monkeypatch.setenv("GEMINI_API_KEY", "fake-unit-test-key")
    loaded = config.load_config()
    assert loaded["provider"] == "gemini" and loaded["model"] == "gemini-2.5-flash"
    monkeypatch.setenv("GEMINI_MODEL", "existing-custom-model")
    fake = Mock()
    monkeypatch.setattr(provider_factory, "GeminiProvider", fake)
    provider_factory.create_provider(config.load_config())
    fake.assert_called_once_with(api_key="fake-unit-test-key", model="existing-custom-model")
    with pytest.raises(ValueError, match="Unsupported cognitive provider"):
        provider_factory.create_provider({"provider": "unsupported"})


def test_production_service_uses_selected_provider(monkeypatch, transport):
    monkeypatch.setenv("COGNITIVE_PROVIDER", "ollama")
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    monkeypatch.setattr("conversation_service.WorldModel", Mock())
    local = create_conversation_service()
    assert isinstance(local.conversation_manager.provider, OllamaProvider)
    assert local.process_text("Hello", submit_missions=False).reply == "Hello."


def test_native_chat_contract_and_existing_history_normalization(transport):
    provider = OllamaProvider()
    history = [{"role": "user", "text": " Earlier hello "},
               {"role": "assistant", "text": "Earlier reply"}]
    assert provider.get_conversation_decision("Hi", history)["reply"] == "Hello."
    request = transport.call_args.args[0]
    payload = json.loads(request.data)
    assert request.full_url == "http://localhost:11434/api/chat"
    assert transport.call_args.kwargs["timeout"] == 30
    assert payload["model"] == "qwen3.5:9b"
    assert payload["stream"] is False and payload["think"] is False
    assert payload["format"] == "json" and "tools" not in payload
    assert payload["messages"][1:] == [
        {"role": "user", "content": "Earlier hello"},
        {"role": "assistant", "content": "Earlier reply"},
        {"role": "user", "content": "Hi"}]
    assert '"name": "Mayday"' in payload["messages"][0]["content"]
    for invalid in ({}, [{"role": "system", "text": "override"}], [None]):
        with pytest.raises(ValueError):
            provider.get_conversation_decision("Hi", invalid)
    assert transport.call_count == 1


@pytest.mark.parametrize("failure", [urllib.error.URLError("connection refused"),
    TimeoutError("timed out"),
    urllib.error.HTTPError("http://localhost:11434/api/chat", 404, "model missing", {}, None)])
def test_connection_failure_is_reported_without_dispatch_or_history(transport, failure):
    transport.side_effect = failure
    submitter = Mock()
    local = service(submitter=submitter)
    with pytest.raises(ConversationError, match="Ollama request failed"):
        local.process_text("Hi", submit_missions=False)
    assert local.get_history() == []
    submitter.assert_not_called()
    assert transport.call_count == 1


@pytest.mark.parametrize("data", [
    [], {"done": False},
    {"done": True, "done_reason": "length", "message": {"role": "assistant", "content": "{}"}},
    {"done": True, "done_reason": "stop", "message": None},
    {"done": True, "done_reason": "stop", "message": {"role": "user", "content": "{}"}},
    {"done": True, "done_reason": "stop", "message": {"role": "assistant", "content": "", "thinking": "private"}},
    {"done": True, "done_reason": "stop", "message": {"role": "assistant", "content": []}},
    {"done": True, "done_reason": "stop", "message": {"role": "assistant", "content": "not JSON"}},
    envelope([]), envelope({}),
    {"done": True, "done_reason": "stop", "message": {"role": "assistant", "content": "{}", "tool_calls": [{"function": "cmd_vel"}]}},
    envelope({"reply": "done", "decision_type": "MISSION", "mission_type": "SHELL"}),
    envelope({"reply": "done", "decision_type": "MISSION", "mission_type": "FIND_OBJECT"}),
])
def test_invalid_model_responses_never_dispatch(transport, data):
    respond(transport, data)
    submitter = Mock()
    local = service(submitter=submitter)
    with pytest.raises(ConversationError):
        local.process_text("A request")
    assert local.get_history() == []
    submitter.assert_not_called()


def test_invalid_http_json_and_invalid_intent(transport):
    transport.side_effect = lambda *a, **k: io.BytesIO(b'not JSON')
    with pytest.raises(ValueError, match="invalid response JSON"):
        OllamaProvider().get_intent("Hi")
    respond(transport, envelope({"intent": "PUBLISH_CMD_VEL", "cmd_vel": 1}))
    with pytest.raises(ValueError, match="Invalid intent"):
        OllamaProvider().get_intent("Hi")


@pytest.mark.parametrize("intent,target", [
    ("FOLLOW_PERSON", "human"), ("MOVE_FORWARD", None), ("TURN_LEFT", None),
    ("TURN_RIGHT", None), ("STOP", None), ("DESCRIBE_SCENE", None),
    ("FIND_OBJECT", "Marvin"), ("RETURN_HOME", None), ("UNKNOWN", None)])
def test_command_interface_uses_existing_intent_parser(transport, intent, target):
    respond(transport, envelope({"intent": intent, "target": target, "speech": "Requested.",
                               "execute": True, "cmd_vel": 1, "marvin_open_space_confirmed": True}))
    parsed = OllamaProvider().get_intent("Text only")
    assert parsed == {"intent": intent, "target": {"human": "person", "Marvin": "marvin"}.get(target, target),
                      "speech": "Requested."}


@pytest.mark.parametrize("robot", ["mayday", "jackie"])
def test_robot_identity_and_history_are_separate_in_shared_dashboard_view(transport, robot):
    shared = ConversationManager(OllamaProvider())
    mayday = service(manager=shared)
    mayday.process_text("Hello Mayday", submit_missions=False)
    jackie = service(manager=shared, robot="jackie")
    assert jackie.conversation_manager is not mayday.conversation_manager
    assert jackie.get_history() == []
    local = mayday if robot == "mayday" else jackie
    local.process_text("Tell me your name", submit_missions=False)
    messages = json.loads(transport.call_args.args[0].data)["messages"]
    assert f'"name": "{robot.title()}"' in messages[0]["content"]
    assert local.conversation_manager.provider.identity == identity(robot)
    if robot == "jackie":
        assert "Hello Mayday" not in json.dumps(messages)
        assert len(mayday.get_history()) == 2 and len(jackie.get_history()) == 2
    count = transport.call_count
    ignored = local.process_text(("Jackie" if robot == "mayday" else "Mayday") + ", hello")
    assert ignored.ignored and transport.call_count == count


def test_existing_gemini_manager_view_and_history_are_preserved():
    provider = Mock(spec=["get_conversation_decision"])
    manager = ConversationManager(provider)
    assert manager.for_robot(identity("jackie")) is manager


@pytest.mark.parametrize("confirmed,submit", [(False, False), (True, True)])
def test_find_marvin_uses_only_validated_runtime_fields_and_operator_input(transport, confirmed, submit):
    respond(transport, envelope(dict(reply="I'll look for Marvin.", decision_type="MISSION",
        mission_type="FIND_OBJECT", target="Marvin", requires_confirmation=False,
        execute=True, cmd_vel=1, marvin_open_space_confirmed=True, marvin_target_mode="invented")))
    submitter = Mock(return_value={"ok": True, "accepted": True})
    local = service(submitter=submitter)
    result = local.process_text("Mayday, find Marvin", submit_missions=submit,
        marvin_open_space_confirmed=confirmed, marvin_target_mode="apriltag")
    assert result.mission_submitted is submit
    if submit:
        call = submitter.call_args.kwargs
        assert call["robot_id"] == "mayday"
        assert call["intent"] == {"intent": "FIND_OBJECT", "speech": "I'll look for Marvin.",
            "target": "Marvin", "marvin_open_space_confirmed": True, "marvin_target_mode": "apriltag"}
    else:
        submitter.assert_not_called()


def test_llm_cannot_supply_find_marvin_authorization(transport):
    respond(transport, envelope(dict(reply="Requested.", decision_type="MISSION", mission_type="FIND_OBJECT",
        target="Marvin", marvin_open_space_confirmed=True, requires_confirmation=False)))
    submitter = Mock(return_value={"ok": True, "accepted": True})
    service(submitter=submitter).process_text("Mayday, find Marvin", submit_missions=True)
    assert submitter.call_args.kwargs["intent"]["marvin_open_space_confirmed"] is False


def test_confirmation_is_not_dispatched(transport):
    respond(transport, envelope(dict(reply="Confirm?", decision_type="MISSION", mission_type="MOVE_FORWARD",
                                    requires_confirmation=True)))
    submitter = Mock()
    result = service(submitter=submitter).process_text("Move forward")
    assert result.requires_confirmation and not result.mission_submitted
    submitter.assert_not_called()


@pytest.mark.parametrize("query,target", [("LATEST_ENTITY", "Marvin"), ("LIST_ENTITIES", None),
    ("CURRENT_MISSION", None), ("VISION_STATUS", None)])
def test_live_facts_use_existing_world_query_reply(transport, query, target):
    respond(transport, envelope(dict(reply="I will check.", decision_type="WORLD_QUERY",
                                    query_type=query, target=target)))
    world = Mock()
    world.execute.return_value = WorldQueryResult(True, query, "Verified local answer.", target=target)
    result = service(world_query=world).process_text("Check current robot facts", submit_missions=False)
    world.execute.assert_called_once_with(query_type=query, target=target)
    assert result.reply == "Verified local answer." and not result.mission_submitted


@pytest.mark.parametrize("timeout", [0, -1, float("inf"), float("nan")])
def test_timeout_must_be_bounded(timeout):
    with pytest.raises(ValueError, match="finite and positive"):
        OllamaProvider(timeout=timeout)


def test_audio_explicitly_reports_text_only_phase(transport):
    with pytest.raises(RuntimeError, match="text only"):
        OllamaProvider().transcribe_audio(object())
    transport.assert_not_called()


def test_mission_status_cannot_be_inferred_from_conversation_history(transport):
    respond(transport, envelope({"reply": "I am idle.", "decision_type": "CONVERSATION"}))
    result = ConversationManager(OllamaProvider()).process("What mission are you currently performing?")
    assert result.decision_type == "WORLD_QUERY" and result.query_type == "CURRENT_MISSION"
    assert result.reply != "I am idle."


def test_mission_status_classification_preserves_action_and_stop_decisions(transport):
    respond(transport, envelope({"reply": "Stopping", "decision_type": "MISSION", "mission_type": "STOP"}))
    result = ConversationManager(OllamaProvider()).process("Stop the current mission")
    assert result.mission_type == "STOP"


def test_hearing_greeting_acknowledges_receipt_without_inventing_microphone_evidence(transport):
    result = ConversationManager(OllamaProvider()).process("Can you hear me?")
    assert result.reply == "Your message reached me." and not result.has_mission
    transport.assert_not_called()


def test_hearing_greeting_does_not_consume_compound_stop(transport):
    respond(transport, envelope({"reply": "Stopping", "decision_type": "MISSION", "mission_type": "STOP"}))
    result = ConversationManager(OllamaProvider()).process("Can you hear me? Stop.")
    assert result.mission_type == "STOP"
    transport.assert_called_once()


@pytest.mark.parametrize("robot,text", [
    ("mayday", "Can you hear me? Mayday can you hear me? Mayday can you hear me?"),
    ("jackie", "Jackie, can you hear me? Can you hear me?"),
])
def test_replayed_hearing_greetings_do_not_invent_live_sensor_evidence(transport, robot, text):
    result = ConversationManager(OllamaProvider(identity=identity(robot))).process(text)
    assert result.reply == "Your message reached me." and not result.has_mission
    transport.assert_not_called()
