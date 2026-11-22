"""Offline request propagation through real relay/conversation/mission schemas."""
from unittest.mock import Mock, patch
from types import SimpleNamespace

import pytest

from conversation_manager import ConversationResult
from conversation_service import ConversationService
from mission_manager import MissionManager
from runtime_api import RuntimeAPIHandler
from test_conversation_service import FakeConversationManager
from test_find_marvin_dashboard import safe_admission_snapshot
from voice_relay.server import VoiceRelayHandler


def accept_through_runtime_api(manager, payload):
    """Run the production API handler with an in-memory mission manager."""
    handler = object.__new__(RuntimeAPIHandler)
    handler.path = "/missions"
    handler.require_json_request = lambda: payload
    handler.send_json = Mock()
    handler.server = SimpleNamespace(
        runtime=SimpleNamespace(submit_intent=manager.handle_intent, get_status_summary=lambda: {}),
        config_manager=SimpleNamespace(get_config=lambda: {"robot": {"id": "mayday"}}))
    handler.do_POST()
    status, response = handler.send_json.call_args.args
    assert status == 202, response
    return response


def service_for(target="marvin", mission_type="FIND_OBJECT"):
    manager = MissionManager()
    calls = []

    def submitter(user_text, intent, runtime_url, **kwargs):
        calls.append(dict(intent))
        return accept_through_runtime_api(manager, {"source_text": user_text, "intent": intent})

    conversation = FakeConversationManager([
        ConversationResult("Looking.", "MISSION", mission_type=mission_type, target=target)
        for _ in range(3)
    ])
    return ConversationService(conversation, mission_submitter=submitter), calls


def handler_for(path, body):
    handler = object.__new__(VoiceRelayHandler)
    handler.path = path
    handler.read_json_body = lambda: body
    handler.send_json = Mock()
    return handler


@pytest.mark.parametrize("confirmed", [False, True])
def test_live_find_button_authorizes_mode_independent_of_legacy_checkbox(confirmed):
    handler = handler_for("/dashboard/find-marvin", {
        "execute": True, "marvin_open_space_confirmed": confirmed})
    missions = MissionManager()
    sent = []

    def request(method, url, **kwargs):
        if method == "GET":
            return {"ok": True, "status_code": 200, "data": safe_admission_snapshot()}
        sent.append(kwargs["payload"])
        return {"ok": True, "status_code": 202, "data": {
            **accept_through_runtime_api(missions, sent[-1])}}

    with patch("voice_relay.server.request_json", side_effect=request):
        handler.do_POST()
    assert len(sent) == 1
    assert sent[0]["intent"]["marvin_open_space_confirmed"] is True
    assert handler.send_json.call_args.args[1]["mission"]["marvin_open_space_confirmed"] is True


@pytest.mark.parametrize("confirmed", [False, True])
def test_live_explicit_voice_text_command_authorizes_each_marvin_mission(confirmed):
    service, calls = service_for()
    with patch("voice_relay.server.get_conversation_service", return_value=service), \
         patch("voice_relay.server.submit_robot_speech", return_value={"ok": True}):
        handler = handler_for("/conversation", {"command": "Mayday find Marvin",
            "execute": True, "marvin_open_space_confirmed": confirmed})
        handler.do_POST()
        response = handler.send_json.call_args.args[1]
        assert response["mission_submission"]["mission"]["marvin_open_space_confirmed"] is True
        second = handler_for("/conversation", {"command": "Mayday find Marvin", "execute": True})
        second.do_POST()
    assert [c["marvin_open_space_confirmed"] for c in calls] == [True, True]


@pytest.mark.parametrize("path", ["/conversation", "/dashboard/find-marvin"])
@pytest.mark.parametrize("value", ["true", 1, None, [], {}])
def test_authorization_requires_boolean_before_any_submission(path, value):
    handler = handler_for(path, {"command": "Mayday find Marvin", "execute": True,
        "marvin_open_space_confirmed": value} if path == "/conversation" else {
        "execute": True, "marvin_open_space_confirmed": value})
    service = Mock()
    with patch("voice_relay.server.get_conversation_service", return_value=service), \
         patch("voice_relay.server.request_json") as transport:
        handler.do_POST()
    assert handler.send_json.call_args.args[0] == 400
    service.process_text.assert_not_called()
    transport.assert_not_called()


@pytest.mark.parametrize("target,kind", [("backpack", "FIND_OBJECT"), (None, "STOP"), (None, "FOLLOW_PERSON")])
def test_confirmation_cannot_authorize_other_mission_types(target, kind):
    service, calls = service_for(target, kind)
    service.process_text("Mayday do this", marvin_open_space_confirmed=True)
    assert "marvin_open_space_confirmed" not in calls[0]


def test_spoken_authorization_text_and_dry_run_do_not_supply_authorization():
    service, calls = service_for()
    service.process_text("Mayday find Marvin on an open floor; I authorize it")
    service.process_text("Mayday find Marvin", submit_missions=False, marvin_open_space_confirmed=True)
    service.process_text("Mayday find Marvin")
    assert [c["marvin_open_space_confirmed"] for c in calls] == [False, False]


def test_marvin_target_case_does_not_drop_explicit_authorization():
    service, calls = service_for("Marvin")
    service.process_text("Mayday find Marvin", marvin_open_space_confirmed=True)
    assert calls[0]["marvin_open_space_confirmed"] is True


@pytest.mark.parametrize("command", ["Tell me about Marvin", "Is Marvin here?", "Do not find Marvin", "find backpack"])
def test_unrelated_user_text_cannot_authorize_model_suggested_marvin(command):
    service, calls = service_for()
    service.process_text(command, marvin_operator_workflow=True)
    assert calls[0]["marvin_open_space_confirmed"] is False


def test_web_workflow_opt_in_and_explicit_command_are_both_required():
    service, calls = service_for()
    service.process_text("Mayday find Marvin", marvin_operator_workflow=False)
    service.process_text("Mayday find Marvin", submit_missions=False, marvin_operator_workflow=True)
    service.process_text("Mayday please find Marvin.", marvin_operator_workflow=True)
    assert [c["marvin_open_space_confirmed"] for c in calls] == [False, True]
