"""Ordinary pursuit selection, with real Runtime and fake sensing/transport."""
import socket

import pytest

from test_find_marvin_closed_loop import make_runtime, motions, run


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("No network or service access in pursuit tests")
    monkeypatch.setattr(socket.socket, "connect", forbidden)
    monkeypatch.setattr("subprocess.Popen", forbidden)


def loss_bundle(tmp_path, monkeypatch, error, *, remaining=None):
    bundle = make_runtime(tmp_path, monkeypatch,
        [(error, .8), "lost", "absent", *(remaining or [(error, .7), (0, .5)])])
    behavior = bundle[1]

    def reacquire(**kwargs):
        behavior._clear_marvin_v2_tracker_episode()
        return behavior.observe_find_marvin_v2()

    behavior.reacquire_find_marvin_v2 = reacquire
    return bundle


@pytest.mark.parametrize("error", [-250, -120, 0, 120, 250])
def test_visible_band_prefers_forward_and_edges_recenter(tmp_path, monkeypatch, error):
    bundle = make_runtime(tmp_path, monkeypatch, [(error, .8), (0, .5)])
    result = run(bundle[0])
    assert result["state"] == "ARRIVED"  # Existing synthetic calibrated oracle.
    expected = (("turn", "LEFT" if error < 0 else "RIGHT", .25, .5)
        if abs(error) > .30 * 640 else ("forward", .1, .5))
    assert motions(bundle[3]) == [expected]
    assert result["actions_executed"] == 1
    assert result["completed_forward_actions"] == (expected[0] == "forward")
    assert result["history"][0]["observation"]["arrival"]["authority"] == "visual_tracking"


@pytest.mark.parametrize("error,direction", [(-180, "LEFT"), (180, "RIGHT")])
def test_loss_searches_last_verified_side_then_reacquires_and_advances(
        tmp_path, monkeypatch, error, direction):
    bundle = loss_bundle(tmp_path, monkeypatch, error)
    result = run(bundle[0])
    assert result["state"] == "ARRIVED", result["reason"]
    assert motions(bundle[3]) == [("forward", .1, .5), ("turn", direction, .25, 1.), ("forward", .1, .5)]
    assert result["search_turns"] == 1
    assert result["completed_forward_actions"] == 2 and result["actions_executed"] == 3
    first, search, resumed = result["history"]
    memory = search["observation"]["last_verified_bearing"]
    assert memory["direction"] == direction
    assert memory["source_frame_stamp_ns"] == first["source_frame_stamp_ns"]
    assert memory["identity_source_frame_stamp_ns"] == first["observation"]["identity_source_frame_stamp_ns"]
    assert search["source_frame_stamp_ns"] > memory["source_frame_stamp_ns"]
    assert resumed["observation"]["identity_source_frame_stamp_ns"] > search["source_frame_stamp_ns"]
    assert resumed["source_frame_stamp_ns"] > resumed["observation"]["identity_source_frame_stamp_ns"]
    assert len(bundle[0]._marvin_alignment_consumed_source_frame_stamps) == 3


def test_unknown_direction_uses_bounded_stationary_reacquisition(tmp_path, monkeypatch):
    bundle = loss_bundle(tmp_path, monkeypatch, 0, remaining=["absent"] * 3)
    result = run(bundle[0])
    assert result["reason"] == "find_marvin_semantic_reacquisition_exhausted"
    assert result["mission_outcome"] == "safe_incomplete"
    assert motions(bundle[3]) == [("forward", .1, .5)]


def test_lost_target_search_is_cumulative_and_bounded(tmp_path, monkeypatch):
    bundle = loss_bundle(tmp_path, monkeypatch, 180, remaining=["absent"] * 30)
    result = run(bundle[0])
    assert result["state"] == "SEARCH_EXHAUSTED"
    assert result["search_turns"] == 26
    assert motions(bundle[3])[1:] == [("turn", "RIGHT", .25, 1.)] * 26
    assert result["completed_forward_actions"] == 1


@pytest.mark.parametrize("fault", ["stale_camera", "invalid_lidar", "unsafe_forward"])
def test_visibility_cannot_override_camera_or_lidar(tmp_path, monkeypatch, fault):
    bundle = make_runtime(tmp_path, monkeypatch, [(180, .8)] * 30)
    setattr(bundle[1], fault, True)
    result = run(bundle[0])
    assert result["state"] in {"BLOCKED", "REVERIFY_REQUIRED"}
    assert result["mission_outcome"] == "safe_incomplete"
    assert motions(bundle[3]) == [] and result["actions_executed"] == 0


def test_search_turn_veto_has_no_completion_credit(tmp_path, monkeypatch):
    bundle = loss_bundle(tmp_path, monkeypatch, 180)
    bundle[1].unsafe_turn = True
    result = run(bundle[0])
    assert result["state"] == "BLOCKED"
    assert motions(bundle[3]) == [("forward", .1, .5)]
    assert result["search_turns"] == 0 and result["actions_executed"] == 1


def test_operator_stop_after_search_prevents_resumed_forward(tmp_path, monkeypatch):
    bundle = loss_bundle(tmp_path, monkeypatch, -180)
    runtime, _, robot, events, _ = bundle

    def stop_after_turn():
        if motions(events)[-1][0] == "turn":
            runtime.submit_intent({"intent": "STOP", "speech": "Offline STOP"})

    robot.on_motion = stop_after_turn
    run(runtime)
    assert [m[0] for m in motions(events)] == ["forward", "turn"]
    assert runtime.last_result["behavior"] == "STOP"
    assert runtime.mission_manager.get_active_mission() is None


@pytest.mark.parametrize("fault", ["cached", "frozen", "unavailable", "geometry", "coverage",
    "native_session", "native_regression", "native_partial", "missing_native", "worker_session",
    "owner", "cancel", "stop", "obstacle", "identity", "unmatched", "quality", "duplicate_camera",
    "post_camera_owner", "post_camera_cancel", "post_camera_native_session"])
def test_new_off_center_forward_recovery_cannot_bypass_safety(tmp_path, monkeypatch, fault):
    from test_marvin_forward_currentness_recovery import mission_bundle
    bundle, state = mission_bundle(tmp_path, monkeypatch, fault)
    result = run(bundle[0])
    if result is None:
        result = state["mission_result"]
    assert result["state"] != "ARRIVED" and not result.get("safe_approach_complete")
    assert not motions(bundle[3]) and result["actions_executed"] == 0
    assert len(state["refusals"]) == 1


def test_new_forward_preference_recovers_from_stale_primitive_without_turns(tmp_path, monkeypatch):
    from test_marvin_forward_currentness_recovery import mission_bundle
    bundle, state = mission_bundle(tmp_path, monkeypatch)
    result = run(bundle[0])
    assert result["state"] == "ARRIVED"
    assert all(m[0] == "forward" for m in motions(bundle[3]))
    assert result["actions_executed"] == result["completed_forward_actions"] == len(motions(bundle[3]))
    assert not result["history"][0]["motion_executed"]
    assert len(state["refusals"]) == 1


def test_repeated_successful_searches_reset_consecutive_reacquisition_failures(tmp_path, monkeypatch):
    bundle = loss_bundle(tmp_path, monkeypatch, -180, remaining=[
        (-180, .7), "lost", "absent", (-180, .6), "lost", "absent", (0, .55), (0, .5)])
    result = run(bundle[0])
    assert result["state"] == "ARRIVED", result["reason"]
    assert result["search_turns"] == 3 and result["consecutive_reacquisition_failures"] == 0
    assert len([h for h in result["reacquisition_history"] if h["state"] == "REACQUIRED_AFTER_SEARCH"]) == 3


@pytest.mark.parametrize("fault", ["identity", "quality", "unmatched", "bbox"])
def test_invalid_initial_identity_or_tracker_never_advances(tmp_path, monkeypatch, fault):
    bundle = make_runtime(tmp_path, monkeypatch, [(180, .8)] * 4)
    observe = bundle[1].observe_find_marvin_v2

    def corrupted():
        value = observe()
        preview = value["preview_result"]
        if fault == "identity": preview["identity_confirmed"] = False
        if fault == "quality": preview["opencv_tracker"]["quality"] = .79
        if fault == "unmatched": preview["opencv_tracker"]["matched"] = False
        if fault == "bbox": preview["opencv_tracker"]["bbox"]["x1"] = -1
        return value

    bundle[1].observe_find_marvin_v2 = corrupted
    result = run(bundle[0])
    assert result["state"] != "ARRIVED" and not motions(bundle[3])


def test_last_seen_direction_never_carries_to_a_later_mission(tmp_path, monkeypatch):
    bundle = loss_bundle(tmp_path, monkeypatch, 180)
    assert run(bundle[0])["state"] == "ARRIVED"
    before = len(motions(bundle[3]))
    bundle[1].specs = iter(["absent", (0, .5)])
    result = run(bundle[0])
    assert result["state"] == "ARRIVED"
    assert motions(bundle[3])[before:] == [("turn", "LEFT", .25, 1.)]
    assert result["history"][0]["observation"]["last_verified_bearing"] is None
