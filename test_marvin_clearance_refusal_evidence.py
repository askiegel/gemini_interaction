"""Original fake-clock decision evidence; no robot, HTTP, services or ROS."""
import ast
import copy
import inspect
import json
import os
from pathlib import Path
from types import MethodType

import pytest
import runtime as runtime_module
from lidar_perception import read_lidar_state
from local_motion_safety_envelope import evaluate_local_motion_safety
from marvin_progress_diagnostics import MarvinProgressDiagnostics
from test_find_marvin_closed_loop import make_runtime, motions, run
from test_marvin_late_clearance_recovery import episode


def test_evidence_uses_exact_original_decision_without_changing_result():
    sample = {"available": True, "valid": True, "reason": "fresh",
        "producer_session": "original", "acquisition_sequence": 8854,
        "received_monotonic_seconds": 10., "age_at_receipt_seconds": .125,
        "effective_age_seconds": .125, "source": {"stamp_seconds": 123.456},
        "bridge_scan_identity": {"producer_session": "native", "acquisition_sequence": 42,
                               "source_stamp_ns": 123456000000}}
    before = copy.deepcopy(sample)
    evidence = {}
    plain = evaluate_local_motion_safety(sample, expected_session="original", linear_x=.1, duration=.5, now=10.2)
    captured = evaluate_local_motion_safety(sample, expected_session="original", linear_x=.1, duration=.5,
                                           now=10.2, decision_evidence=evidence)
    assert captured == plain and captured["reason"] == "stale"
    assert evidence["effective_age_seconds"] == .125 + (10.2 - 10.)
    assert evidence["evaluated_monotonic_seconds"] == 10.2
    assert evidence["acquisition_sequence"] == 8854
    assert evidence["source_timestamp_ns"] == 123456000000
    assert sample == before
    edge = dict(sample, received_monotonic_seconds=0., age_at_receipt_seconds=0.)
    assert read_lidar_state(edge, expected_session="original", now=.30)["valid"]
    assert not read_lidar_state(edge, expected_session="original", now=.300001)["valid"]


@pytest.mark.parametrize("gate", ["inner_forward_probe", "outer_forward_probe"])
@pytest.mark.parametrize("prefix", [False, True])
def test_exact_refusal_survives_stop_and_preserves_original_movement_prefix(tmp_path, monkeypatch, gate, prefix):
    specs = [(0, .8)]
    if prefix:
        # Replay the exact retained sequence of 36 turns / 51 forwards using
        # fake perception/transport; never reissue the recorded native commands.
        retained = json.loads((Path(__file__).parent / "test_fixtures" /
            "marvin_26911dff_completed_prefix.json").read_text())
        specs = [(h["horizontal_error"], .8) for h in retained["actions"]]
    bundle = make_runtime(tmp_path, monkeypatch, specs + [(0, .8), (0, .5)])
    rt, behavior, robot, events, clock = bundle
    read = rt.world_model.get_lidar_obstacles
    def stamped_scan(**kwargs):
        value = read(**kwargs)
        value["source"] = {"stamp_seconds": clock[0] / 1e9, "received_at": "offline-original-receipt"}
        value["bridge_scan_identity"] = {"producer_session": "offline-native-session",
            "acquisition_sequence": value["acquisition_sequence"], "source_stamp_ns": clock[0]}
        return value
    rt.world_model.get_lidar_obstacles = stamped_scan
    original_evaluate = runtime_module.evaluate_local_motion_safety
    captured = {}
    planning_calls = 0

    def evaluate(scan, **kwargs):
        nonlocal planning_calls
        if kwargs.get("decision_evidence") is not None and len(motions(events)) == len(specs):
            planning_calls += 1
            if planning_calls == (1 if gate == "inner_forward_probe" else 2):
                # Expire only at the selected actual read_lidar_state call.
                clock[0] += 301000000
        value = original_evaluate(scan, **kwargs)
        if value["reason"] == "stale" and kwargs.get("decision_evidence") is not None:
            captured.update(copy.deepcopy(kwargs["decision_evidence"]))
        return value

    monkeypatch.setattr(runtime_module, "evaluate_local_motion_safety", evaluate)
    stop = robot.stop
    frozen_before_stop = []

    def later_stop():
        snapshot = rt.marvin_progress_diagnostics.snapshot()
        if snapshot and snapshot.get("clearance_refusals"):
            frozen_before_stop.append(copy.deepcopy(snapshot["clearance_refusals"][-1]))
            # Later time and valid sensing must never replace refusal evidence.
            clock[0] += 1000000000
            rt.marvin_progress_diagnostics.record_lidar(behavior.lidar())
        return stop()

    robot.stop = later_stop
    result = run(rt)
    recovering = gate == "outer_forward_probe"
    # The outer gate now attempts existing recovery. This older fixture has
    # no complete Bridge zero certificate, so recovery must still fail closed.
    assert result["state"] == "BLOCKED"
    assert result["reason"] == ("find_marvin_lidar_recovery_bridge_not_stopped" if recovering else "stale")
    assert len(motions(events)) == len(specs) == result["actions_executed"]
    assert len(result["stationary_lidar_recovery_history"]) == int(recovering)
    record = result["progress_diagnostics"]["clearance_refusals"][-1]
    assert record == frozen_before_stop[0]
    assert record["gate"] == "marvin_clearance." + gate
    assert record["effective_age_seconds"] == captured["effective_age_seconds"]
    assert record["evaluated_monotonic_seconds"] == captured["evaluated_monotonic_seconds"]
    assert record["acquisition_sequence"] == captured["acquisition_sequence"]
    assert record["source_timestamp_ns"] == captured["source_timestamp_ns"]
    assert record["source_timestamp_ns"] is not None
    assert record["received_at"] == "offline-original-receipt"
    assert record["bounded_recovery_entered"] is recovering
    assert record["movement_transport_attempted"] is False
    assert record["completed_movement_count"] == len(specs)
    assert record["mission_id"] == result["mission_id"]
    assert record["proposed_primitive"] == "FORWARD"
    # Production run_once persists its result through the real temporary World Model.
    saved = json.loads((tmp_path / "world.json").read_text())
    assert saved["robot_state"]["last_behavior_result"]["progress_diagnostics"]["clearance_refusals"][-1] == record
    if os.environ.get("MAYDAY_OFFLINE_OUTPUT"):
        Path(os.environ["MAYDAY_OFFLINE_OUTPUT"], f"refusal-{gate}-{len(specs)}.json").write_text(json.dumps(record, indent=2))


def test_existing_recovery_route_is_identified_without_adding_recovery(tmp_path, monkeypatch):
    bundle, state = episode(tmp_path, monkeypatch)
    result = run(bundle[0])
    rows = result["progress_diagnostics"]["clearance_refusals"]
    record = next(r for r in rows if r["gate"] == "marvin_clearance.planning_currentness")
    assert record["bounded_recovery_entered"] is True
    assert state["waits"][0]["entry_point"] == "late_pre_dispatch_clearance"
    assert record["movement_transport_attempted"] is False
    assert record["effective_age_seconds"] > .30
    if os.environ.get("MAYDAY_OFFLINE_OUTPUT"):
        Path(os.environ["MAYDAY_OFFLINE_OUTPUT"], "refusal-existing-recovery.json").write_text(json.dumps(record, indent=2))


def test_refusal_storage_is_bounded_and_cannot_be_mutated_by_callers():
    d = MarvinProgressDiagnostics()
    d.begin("offline")
    for i in range(25):
        value = {"gate": "offline", "acquisition_sequence": i}
        d.clearance_refusal(value)
        value["acquisition_sequence"] = -1
    report = d.snapshot()
    assert len(report["clearance_refusals"]) == 16
    assert report["clearance_refusals_dropped"] == 9
    assert report["clearance_refusals"][0]["acquisition_sequence"] == 9
    report["clearance_refusals"][0]["gate"] = "tampered"
    assert d.snapshot()["clearance_refusals"][0]["gate"] == "offline"
    d.terminal("BLOCKED", "stale")
    d.clearance_refusal({"gate": "too_late"})
    assert d.snapshot()["clearance_refusals"][-1]["gate"] == "offline"


@pytest.mark.parametrize("gate", ["inner", "outer"])
def test_paired_original_runtime_has_identical_control_events_and_fake_clock(tmp_path, monkeypatch, gate):
    path = os.environ.get("MAYDAY_BASELINE_RUNTIME")
    if not path:
        pytest.skip("Set MAYDAY_BASELINE_RUNTIME to protected dbc794e runtime.py for paired replay")
    original_class = next(n for n in ast.parse(Path(path).read_text()).body
                          if isinstance(n, ast.ClassDef) and n.name == "CognitiveRuntime")
    namespace = dict(vars(runtime_module))
    original_methods = {}
    for name in ("_marvin_v2_motion_clearance", "_execute_normal_marvin_find_mission_locked"):
        node = next(n for n in original_class.body if isinstance(n, ast.FunctionDef) and n.name == name)
        exec(compile(ast.Module(body=[node], type_ignores=[]), path, "exec"), namespace)
        original_methods[name] = namespace[name]
    evaluated = runtime_module.evaluate_local_motion_safety
    outcomes = []
    for baseline in (True, False):
        with monkeypatch.context() as patch:
            directory = tmp_path / str(baseline)
            directory.mkdir()
            rt, behavior, robot, events, clock = make_runtime(directory, patch, [(0, .8), (0, .8)])
            if baseline:
                for name, method in original_methods.items():
                    setattr(rt, name, MethodType(method, rt))
            planning = {"active": False}
            clearance = rt._marvin_v2_motion_clearance
            def helper(tracker, lidar=None, **kwargs):
                planning["active"] = lidar is not None
                try:
                    return clearance(tracker, lidar, **kwargs)
                finally:
                    planning["active"] = False
            rt._marvin_v2_motion_clearance = helper
            injected = []
            def evaluate(scan, **kwargs):
                caller = inspect.currentframe().f_back.f_code.co_name
                selected = planning["active"] if gate == "inner" else caller == "_execute_normal_marvin_find_mission_locked"
                if not injected and len(motions(events)) == 1 and selected:
                    clock[0] += 301000000
                    injected.append(True)
                return evaluated(scan, **kwargs)
            patch.setattr(runtime_module, "evaluate_local_motion_safety", evaluate)
            namespace["evaluate_local_motion_safety"] = evaluate
            result = run(rt)
            assert injected and result["reason"] == "stale"
            outcomes.append(({k: result[k] for k in ["state", "reason", "actions_executed", "mission_outcome",
                "completed_forward_actions", "interrupted_forward_attempts", "stationary_lidar_recovery_history"]},
                list(events), clock[0] - behavior.stamps[0]))
    assert outcomes[0] == outcomes[1]
