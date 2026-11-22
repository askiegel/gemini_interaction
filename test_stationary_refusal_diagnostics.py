"""Offline diagnostic parity against the unchanged c1befbf guard. No robot I/O."""
import copy
import json
import math
import random
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from runtime import CognitiveRuntime
from test_apriltag_display_only_mission import demo_bundle
from test_find_marvin_closed_loop import motions

# Frozen verbatim pre-change implementation; never imported from the candidate.
def legacy_stationary(self, bridge, interruption, *, interlock_status=None):
        controller = bridge.get("guarded_controller") or {}
        try:
            interlock = interlock_status if interlock_status is not None else (
                self.forward_interlock.status() if self.forward_interlock is not None else {})
        except Exception:
            return False
        if not isinstance(controller, dict) or not isinstance(interlock, dict):
            return False
        age, rtt = controller.get("effective_age_seconds"), bridge.get("controller_status_round_trip_seconds")
        if (type(age) not in (int, float) or type(rtt) not in (int, float)
                or not math.isfinite(age) or not math.isfinite(rtt) or age < 0 or rtt < 0
                or age+rtt >= .25 or type(controller.get("protocol_version")) is not int
                or type(controller.get("generation")) is not int or controller["generation"] < 0
                or any(not isinstance(controller.get(k), str) or not controller[k]
                    or controller[k] != interruption.get(k) for k in ("controller_session", "bridge_epoch"))
                or any(type(controller.get(k)) is not int or controller[k] < 0 for k in (
                    "sequence", "last_operation", "last_request_generation", "last_request_sequence", "last_request_issued_ns"))
                or controller.get("last_request_accepted") is not True):
            return False
        return (bridge.get("ok") is True and bridge.get("status") == "READY"
            and bridge.get("ros_ready") is True
            and all(type((bridge.get("motion") or {}).get(k)) in (int, float)
                    and bridge["motion"][k] == 0 for k in ("linear_x", "linear_y", "angular_z"))
            and bridge["motion"].get("streaming") is False
            and controller.get("available") is True and controller.get("protocol_version") == 1
            and all(controller.get(k) == interruption.get(k) for k in (
                "controller_session", "bridge_epoch", "generation"))
            and controller.get("active") is False and controller.get("gait_zero") is True
            and controller.get("command_pending") is False
            and controller.get("admission_quarantined") is False
            and all(type(controller.get(k)) in (int, float) and controller[k] == 0
                    for k in ("linear_x", "linear_y", "angular_z"))
            and interlock.get("active_forward") is False and interlock.get("pending_forward") is False
            and interlock.get("stop_pending") is False and interlock.get("last_stop_error") is None)

def inputs():
    native = dict(protocol_version=1, generation=24, controller_session="controller",
        bridge_epoch="epoch", sequence=17, last_operation=4, last_request_generation=0,
        last_request_sequence=0, last_request_issued_ns=100, last_request_accepted=True,
        effective_age_seconds=.02, available=True, active=False, gait_zero=True,
        command_pending=False, admission_quarantined=False,
        linear_x=0., linear_y=0., angular_z=0.)
    bridge = dict(ok=True, status="READY", ros_ready=True,
        controller_status_round_trip_seconds=.03, guarded_controller=native,
        motion=dict(linear_x=0., linear_y=0., angular_z=0., streaming=False))
    interlock = dict(active_forward=False, pending_forward=False, stop_pending=False,
                     last_stop_error=None)
    return bridge, copy.deepcopy(native), interlock

def runtime_with(interlock):
    rt = object.__new__(CognitiveRuntime)
    rt.forward_interlock = SimpleNamespace(status=Mock(return_value=interlock))
    return rt

MISSING = object()
VALUES = [MISSING, None, False, True, -1, 0, 1, 2, .0, -.01, .249, .25,
          .251, float("nan"), float("inf"), "", "other", [], {}]
FIELDS = (
    [("bridge", k) for k in ("ok", "status", "ros_ready", "controller_status_round_trip_seconds")]
    + [("controller", k) for k in inputs()[0]["guarded_controller"]]
    + [("motion", k) for k in inputs()[0]["motion"]]
    + [("interlock", k) for k in inputs()[2]]
    + [("owner", k) for k in ("controller_session", "bridge_epoch", "generation")]
)
def mutate(values, field, value):
    b,o,i = values
    group,key=field
    target={"bridge":b,"owner":o,"controller":b["guarded_controller"],
            "motion":b["motion"],"interlock":i}[group]
    if value is MISSING:target.pop(key,None)
    else:target[key]=copy.deepcopy(value)

def outcome(callback):
    try:return ("return", callback())
    except Exception as exc:return ("exception",type(exc))

@pytest.mark.parametrize("field",FIELDS,ids=lambda x:".".join(x))
@pytest.mark.parametrize("value",VALUES,ids=lambda x:"missing" if x is MISSING else repr(x))
def test_single_predicate_accept_refuse_parity(field,value,monkeypatch):
    b,o,i=inputs();mutate((b,o,i),field,value)
    old=runtime_with(copy.deepcopy(i));new=runtime_with(copy.deepcopy(i));evidence={}
    logger=Mock();monkeypatch.setattr("runtime.logging",SimpleNamespace(getLogger=lambda _:logger))
    expected=outcome(lambda:legacy_stationary(old,copy.deepcopy(b),copy.deepcopy(o)))
    actual=outcome(lambda:new._marvin_interruption_stationary(b,o,diagnostics=evidence))
    assert actual==expected
    assert old.forward_interlock.status.call_count==new.forward_interlock.status.call_count==1
    if actual==("return",False):
        assert evidence["diagnostic_only"] is True
        assert evidence["failed_predicate"]
        assert evidence["bridge_status"] is not b
        assert "rejected_bridge_status" in evidence and "interlock_snapshot" in evidence
        json.dumps(evidence, allow_nan=False)
        logger.warning.assert_called_once()
    elif actual==("return",True):
        assert not evidence
        logger.warning.assert_not_called()

def test_multiple_faults_preserve_original_order_and_decision(monkeypatch):
    monkeypatch.setattr("runtime.logging",SimpleNamespace(getLogger=lambda _:Mock()))
    rng=random.Random(1355)
    for _ in range(1000):
        b,o,i=inputs()
        for _ in range(rng.randrange(1,6)):
            mutate((b,o,i),rng.choice(FIELDS),rng.choice(VALUES))
        rt=runtime_with(i);e={}
        assert outcome(lambda:rt._marvin_interruption_stationary(b,o,diagnostics=e)) == outcome(
            lambda:legacy_stationary(runtime_with(i),b,o))
        if e:assert e["failed_predicate"]

@pytest.mark.parametrize("age,rtt,accepted",[(0.,.249999,True),(0.,.25,False),
    (.249,.001,False),(.02,.229999,True),(.02,.23,False),(0.,0.,True)])
def test_exact_250ms_boundary_unchanged(age,rtt,accepted):
    b,o,i=inputs();b["guarded_controller"]["effective_age_seconds"]=age
    b["controller_status_round_trip_seconds"]=rtt;e={}
    assert runtime_with(i)._marvin_interruption_stationary(b,o,diagnostics=e) is accepted
    if not accepted:assert e["failed_predicate"]=="controller.status_age_plus_rtt_under_250ms"

def test_refusal_snapshot_is_detached_and_contains_actual_identity_stop_and_ack(caplog):
    b,o,i=inputs();b["guarded_controller"]["bridge_epoch"]="unexpected"
    e=dict(stage="post_stop",stop_result={"ok":True},
           native_stop_certificate={"last_request_accepted":True})
    assert not runtime_with(i)._marvin_interruption_stationary(b,o,diagnostics=e)
    assert e["failed_predicate"]=="controller.bridge_epoch_matches_owner"
    assert e["bridge_epoch"]=="unexpected" and e["expected_command_identity"]["bridge_epoch"]=="epoch"
    assert e["native_request_acknowledgment"]["last_operation"]==4
    assert e["ownership_state"]["command_pending"] is False
    b["guarded_controller"]["bridge_epoch"]="mutated";i["stop_pending"]=True
    assert e["rejected_bridge_status"]["guarded_controller"]["bridge_epoch"]=="unexpected"
    assert e["interlock_snapshot"]["stop_pending"] is False
    assert e["stop_result"]=={"ok":True}
    assert json.loads(json.dumps(e))==e
    assert "marvin_stationary_refusal" in caplog.text

def test_interlock_exception_and_logging_failure_do_not_change_refusal(monkeypatch):
    b,o,i=inputs();rt=runtime_with(i);rt.forward_interlock.status.side_effect=RuntimeError("status unavailable")
    logger=Mock();logger.warning.side_effect=OSError("journal unavailable")
    monkeypatch.setattr("runtime.logging",SimpleNamespace(getLogger=lambda _:logger))
    e={}
    assert not rt._marvin_interruption_stationary(b,o,diagnostics=e)
    assert e["failed_predicate"]=="interlock.status_exception"
    assert e["interlock_snapshot"] is None and "interlock_snapshot" in e["unavailable_fields"]
    assert e["interlock_status_error"]=="status unavailable"

@pytest.mark.parametrize("controller,interlock,reason",[
    (["malformed"],{},"controller.status_is_dict"),
    ({},["malformed"],"interlock.status_is_dict"),
    (None,{},"controller.status_age_numeric")])
def test_malformed_native_or_interlock_still_refuses(controller,interlock,reason):
    b,o,_=inputs();b["guarded_controller"]=controller;e={}
    assert not runtime_with(interlock)._marvin_interruption_stationary(b,o,diagnostics=e)
    assert e["failed_predicate"]==reason

@pytest.mark.parametrize("fault",["error","malformed","no_motion","not_ready","missing_reader","valid"])
def test_status_reader_preserves_rejected_response_without_another_probe(monkeypatch,fault):
    b,o,i=inputs();rt=runtime_with(i)
    source=copy.deepcopy(b)
    if fault=="malformed":source=["unexpected","response"]
    elif fault=="no_motion":source.pop("motion")
    elif fault=="not_ready":source["status"]="STARTING";source["ros_ready"]=False
    read=Mock(return_value=source)
    if fault=="error":read.side_effect=TimeoutError("retained timeout")
    rt.robot_client=SimpleNamespace(status=read) if fault!="missing_reader" else SimpleNamespace()
    clock=iter([10.,10.259]);monkeypatch.setattr("runtime.time.monotonic",lambda:next(clock))
    status=rt._marvin_bridge_ready_and_stopped()
    assert read.call_count==int(fault!="missing_reader")
    if fault=="valid":
        assert status["ok"] and status["controller_status_round_trip_seconds"]==pytest.approx(.259)
    else:
        assert not status["ok"]
        expected=None if fault in {"error","missing_reader"} else source
        assert status["rejected_bridge_status"]==expected
    e={};assert not rt._marvin_interruption_stationary(status,status.get("guarded_controller") or {},diagnostics=e)
    assert e["failed_predicate"]
    if fault!="missing_reader":assert e["request_round_trip_seconds"]==pytest.approx(.259)

@pytest.mark.parametrize("stage",["pre_dispatch","post_stop","stop_ack"])
def test_mission_history_retains_refusal_and_no_extra_transport_or_credit(tmp_path,monkeypatch,stage):
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    execute=rt._execute_apriltag_motion;attempts=[0];status=robot.status
    def fail_status():
        value=status();value["guarded_controller"]["effective_age_seconds"]=.25
        return value
    def action(**kw):
        attempts[0]+=1
        if stage=="pre_dispatch" and attempts[0]==25:robot.status=fail_status
        return execute(**kw)
    rt._execute_apriltag_motion=action
    request=rt.robot_client._request
    def transport(method,path,payload=None,**kw):
        value=request(method,path,payload,**kw)
        if path=="/motion":
            if stage=="post_stop":robot.status=fail_status
            if stage=="stop_ack":
                rt.robot_client.stop=lambda:dict(ok=False,delivery_uncertain=True)
        return value
    rt.robot_client._request=transport
    rt.submit_intent(dict(intent="FIND_OBJECT",target="marvin",marvin_target_mode="apriltag"))
    out=rt.run_once()
    assert out["reason"]==("find_marvin_stop_or_bridge_failed" if stage=="stop_ack"
                           else "find_marvin_interruption_stationary_unverified")
    row=out["history"][-1]["result"];e=row["stationary_refusal"]
    assert e["stage"]==("pre_dispatch" if stage=="pre_dispatch" else "post_stop")
    assert e["failed_predicate"]==("stop.ok" if stage=="stop_ack" else "controller.status_age_plus_rtt_under_250ms")
    expected=24 if stage=="pre_dispatch" else 1
    assert len(motions(events))==expected
    assert out["actions_executed"]==(24 if stage=="pre_dispatch" else 0)
    if stage=="pre_dispatch":
        assert not row["execution_authorized"] and not row["source_stamp_consumed"]
        assert e["stop_result"] is None and "stop_result" in e["unavailable_fields"]
    else:assert "ok" in e["stop_result"]
    # Exact history payload survives ordinary mission-report JSON serialization.
    encoded=json.loads(json.dumps(out))
    (tmp_path/"mission-report.json").write_text(json.dumps(out,indent=2))
    assert encoded["history"][-1]["result"]["stationary_refusal"]==e
    assert rt.get_status()["active_mission"] is None


@pytest.mark.parametrize("snapshot",[{},[],False,dict(active_forward=False,pending_forward=False,
    stop_pending=False,last_stop_error=None)])
def test_explicit_interlock_snapshot_does_not_read_again(snapshot):
    b,o,i=inputs();new=runtime_with(i);old=runtime_with(i);e={}
    assert outcome(lambda:new._marvin_interruption_stationary(b,o,interlock_status=snapshot,diagnostics=e)) == outcome(
        lambda:legacy_stationary(old,b,o,interlock_status=snapshot))
    assert new.forward_interlock.status.call_count==old.forward_interlock.status.call_count==0

@pytest.mark.parametrize("reply,predicate",[
    (dict(ok=False),"stop.ok"),
    (dict(ok=True,delivery_uncertain=True),"stop.delivery_certain"),
    (dict(ok=True,stop_result=dict(ok=False)),"stop.native_ok"),
    (dict(ok=True,stop_result=dict(ok=True,delivery_uncertain=True)),"stop.native_delivery_certain")])
def test_each_STOP_failure_preserves_existing_short_circuit(tmp_path,monkeypatch,reply,predicate):
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    request=rt.robot_client._request
    def transport(method,path,payload=None,**kw):
        value=request(method,path,payload,**kw)
        if path=="/motion":rt.robot_client.stop=lambda:copy.deepcopy(reply)
        return value
    rt.robot_client._request=transport
    rt.submit_intent(dict(intent="FIND_OBJECT",target="marvin",marvin_target_mode="apriltag"))
    out=rt.run_once();row=out["history"][-1]["result"];e=row["stationary_refusal"]
    assert e["failed_predicate"]==predicate
    assert e["stop_result"]==reply
    assert e["interlock_snapshot"] is None  # Original short circuit never reads it.
    assert e["diagnostic_only"] and "interlock_snapshot" in e["unavailable_fields"]
    assert not row["bridge_stop_confirmed"] and row["actions_executed"]==0
    assert len(motions(events))==1

def test_diagnostic_copy_failure_does_not_change_refusal():
    class Uncopyable:
        def __deepcopy__(self,memo):raise RuntimeError("cannot copy diagnostic-only value")
    b,o,i=inputs();b["guarded_controller"]["effective_age_seconds"]=.25
    b["extra"]=Uncopyable();e={}
    assert not runtime_with(i)._marvin_interruption_stationary(b,o,diagnostics=e)
    assert e["failed_predicate"]=="controller.status_age_plus_rtt_under_250ms"
    assert e["unavailable_fields"]==["rejected_inputs"]
    assert "cannot copy" in e["evidence_error"]


def test_current_failure_name_overwrites_reused_diagnostic_context():
    b,o,i=inputs();rt=runtime_with(i);e={}
    b["guarded_controller"]["gait_zero"]=False
    assert not rt._marvin_interruption_stationary(b,o,diagnostics=e)
    assert e["failed_predicate"]=="controller.gait_zero_true"
    b["guarded_controller"]["gait_zero"]=True
    b["guarded_controller"]["admission_quarantined"]=True
    assert not rt._marvin_interruption_stationary(b,o,diagnostics=e)
    assert e["failed_predicate"]=="controller.admission_quarantined_false"
