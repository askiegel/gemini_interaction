"""Offline bounded GET-only reacquisition. Retained failure, synthetic next replies."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from runtime import CognitiveRuntime
from robot_bridge.client import RobotBridgeClient
from test_apriltag_display_only_mission import demo_bundle
from test_find_marvin_closed_loop import motions
from test_marvin_apriltag import frame,image

CASE=json.loads((Path(__file__).parent/"test_fixtures/apriltag/post-stop-freshness-fea9ee1a.json").read_text())

def rig(monkeypatch, *, candidate=None, latency=.050):
    case=copy.deepcopy(CASE);b=case["bridge"];native=case["native"]
    rt=object.__new__(CognitiveRuntime)
    rt.forward_interlock=SimpleNamespace(status=Mock(return_value=case["interlock"]))
    rt.robot_client=RobotBridgeClient(base_url="http://offline.invalid",timeout=15.)
    evidence=dict(stage="post_stop",action_type="SEARCH_LEFT",stop_result=case["stop"],
                  native_stop_certificate=native["stop_certificate"])
    assert not rt._marvin_interruption_stationary(b,native,diagnostics=evidence)
    assert evidence["failed_predicate"]==case["expected_predicate"]
    fresh=copy.deepcopy(b);fresh.pop("controller_status_round_trip_seconds")
    fresh["guarded_controller"]["evaluated_ns"]+=100_000_000
    fresh["guarded_controller"]["effective_age_seconds"]=.010
    if candidate is not None:fresh=candidate
    clock=[10.];requests=[]
    monkeypatch.setattr("runtime.time.monotonic",lambda:clock[0])
    def request(method,path,payload=None,**kw):
        assert method=="GET" and path=="/status" and payload is None
        assert len(requests)==0,"Second status refresh forbidden"
        requests.append(kw);clock[0]+=latency
        return copy.deepcopy(fresh)
    rt.robot_client._request=request
    return rt,b,native,evidence,requests

def test_retained_failure_then_new_valid_reply_passes_unchanged_full_guard(monkeypatch):
    rt,b,n,e,requests=rig(monkeypatch)
    assert rt._marvin_post_stop_refresh_eligible(b,n,e)
    after,zero,proof=rt._refresh_marvin_post_stop_status(b,n,e)
    assert zero and proof["accepted"] and proof["sample_strictly_newer"]
    assert proof["status_requests"]==1 and requests==[{"timeout":.25}]
    assert proof["initial_refusal"]==e and proof["initial_refusal"]["status_sample_age_seconds"]==.096657794
    assert after["controller_status_round_trip_seconds"]==pytest.approx(.05)
    assert rt._marvin_interruption_stationary(after,n)
    assert proof["movement_retried"] is False
    json.dumps(proof,allow_nan=False)

@pytest.mark.parametrize("fault",["stale","slow","same_sample","backward_sample","epoch","session",
 "generation","active","gait","pending","quarantine","nonzero","ack","bad_protocol","missing","malformed"])
def test_new_status_must_be_new_fresh_same_owner_and_zero(monkeypatch,fault):
    candidate=copy.deepcopy(CASE["bridge"]);candidate.pop("controller_status_round_trip_seconds")
    c=candidate["guarded_controller"];c["effective_age_seconds"]=.01;c["evaluated_ns"]+=100_000_000
    latency=.05
    if fault=="stale":c["effective_age_seconds"]=.25
    elif fault=="slow":latency=.25
    elif fault=="same_sample":c["evaluated_ns"]=CASE["bridge"]["guarded_controller"]["evaluated_ns"]
    elif fault=="backward_sample":c["evaluated_ns"]=0
    elif fault=="epoch":c["bridge_epoch"]="foreign"
    elif fault=="session":c["controller_session"]="foreign"
    elif fault=="generation":c["generation"]+=1
    elif fault=="active":c["active"]=True
    elif fault=="gait":c["gait_zero"]=False
    elif fault=="pending":c["command_pending"]=True
    elif fault=="quarantine":c["admission_quarantined"]=True
    elif fault=="nonzero":c["angular_z"]=.4
    elif fault=="ack":c["last_request_accepted"]=False
    elif fault=="bad_protocol":c["protocol_version"]=2
    elif fault=="missing":candidate.pop("guarded_controller")
    elif fault=="malformed":candidate["guarded_controller"]=["bad"]
    rt,b,n,e,requests=rig(monkeypatch,candidate=candidate,latency=latency)
    after,zero,proof=rt._refresh_marvin_post_stop_status(b,n,e)
    assert not zero and not proof["accepted"] and len(requests)==1
    assert after is b and proof["initial_refusal"]==e
    assert proof["validation"]["failed_predicate"]

@pytest.mark.parametrize("fault",["unacknowledged","uncertain","no_certificate","certificate_owner",
 "incomplete","pending","active","quarantine","epoch","interlock","stop_error","malformed_revision"])
def test_only_timing_only_completed_acknowledged_zero_can_refresh(monkeypatch,fault):
    rt,b,n,e,requests=rig(monkeypatch)
    if fault=="unacknowledged":e["stop_result"]["ok"]=False
    elif fault=="uncertain":e["stop_result"]["delivery_uncertain"]=True
    elif fault=="no_certificate":n.pop("stop_certificate")
    elif fault=="certificate_owner":n["stop_certificate"]["generation"]+=1
    elif fault=="incomplete":n["state"]="interrupted"
    elif fault=="pending":b["guarded_controller"]["command_pending"]=True
    elif fault=="active":b["guarded_controller"]["active"]=True
    elif fault=="quarantine":b["guarded_controller"]["admission_quarantined"]=True
    elif fault=="epoch":b["guarded_controller"]["bridge_epoch"]="foreign"
    elif fault=="interlock":e["interlock_snapshot"]["pending_forward"]=True
    elif fault=="stop_error":e["interlock_snapshot"]["last_stop_error"]="unknown"
    else:b["guarded_controller"]["sequence"]=False
    assert not rt._marvin_post_stop_refresh_eligible(b,n,e)
    assert not requests

def test_per_request_timeout_does_not_extend_shorter_client_timeout(monkeypatch):
    rt,b,n,e,requests=rig(monkeypatch);rt.robot_client.timeout=.1
    after,zero,proof=rt._refresh_marvin_post_stop_status(b,n,e)
    assert zero and requests==[{"timeout":.1}] and rt.robot_client.timeout==.1

def test_failed_GET_is_not_retried(monkeypatch):
    rt,b,n,e,requests=rig(monkeypatch)
    def timeout(*a,**kw):
        requests.append(kw);raise TimeoutError("synthetic status timeout")
    rt.robot_client._request=timeout
    after,zero,proof=rt._refresh_marvin_post_stop_status(b,n,e)
    assert not zero and len(requests)==1 and after is b
    assert proof["refreshed_status"]["reason"]=="bridge_status_error"
    assert proof["initial_refusal"]["failed_predicate"]==CASE["expected_predicate"]

def test_default_status_call_is_unchanged():
    c=RobotBridgeClient(base_url="http://offline.invalid");c._request=Mock(return_value={})
    c.status();c._request.assert_called_once_with("GET","/status")
    c._request.reset_mock();c.status(timeout=.25)
    c._request.assert_called_once_with("GET","/status",timeout=.25)

def mission_case(tmp_path,monkeypatch,*,fault=True,stop_during_refresh=False,refresh_fault=False,near_deadline=False):
    rt,b,robot,events,clock=demo_bundle(tmp_path,monkeypatch,absent=True)
    request=rt.robot_client._request
    phase=["idle"];count=[0];refreshes=[];payloads=[]
    def status_fields(out):
        out=copy.deepcopy(out);c=out["guarded_controller"]
        c.update(generation=4+count[0],evaluated_ns=clock[0]-10_000_000,
                 last_operation=4,last_request_accepted=True)
        return out
    def transport(method,path,payload=None,**kw):
        if path=="/status" and kw:
            assert phase[0]=="refresh" and len(refreshes)==0
            assert kw=={"timeout":.25};refreshes.append(kw)
            if stop_during_refresh:rt.submit_intent(dict(intent="STOP"))
            clock[0]+=50_000_000;phase[0]="idle"
            reply=status_fields(request(method,path,payload))
            if refresh_fault:reply["guarded_controller"]["effective_age_seconds"]=.25
            return reply
        out=request(method,path,payload)
        if path=="/motion":
            count[0]+=1;payloads.append(copy.deepcopy(payload))
            clock[0]+=50_000_000
            payloads[-1]["completed_source_ns"]=clock[0]
            out=copy.deepcopy(out);out["generation"]=4+count[0]
            out["stop_certificate"]=dict(controller_session=out["controller_session"],
                bridge_epoch=out["bridge_epoch"],generation=out["generation"],
                evaluated_ns=clock[0]-20_000_000,last_request_accepted=True,
                active=False,gait_zero=True,linear_x=0.,linear_y=0.,angular_z=0.)
            phase[0]="after_motion"
        elif path=="/stop":
            out=copy.deepcopy(out);out["stop_result"]=dict(ok=True,controller_gait_zero=True)
            if phase[0]=="after_motion":
                phase[0]="bad_post" if fault and count[0]==1 else "idle"
                if near_deadline and count[0]==1:
                    clock[0]=max(clock[0],admitted+359_850_000_000)
        elif path=="/status":
            out=status_fields(out)
            if phase[0]=="bad_post":
                clock[0]+=183_225_605
                out["guarded_controller"].update(effective_age_seconds=.096657794,
                    evaluated_ns=clock[0]-96_657_794)
                phase[0]="refresh"
        return out
    rt.robot_client._request=transport
    original=b.set_marvin_target_mode
    def select(mode):
        original(mode)
        if mode=="apriltag":
            def fetch():
                clock[0]+=50_000_000
                found=bool(payloads)
                forwarded=any(x["linear_x"] for x in payloads)
                return frame(image(size=160 if forwarded else 60) if found else image(None),stamp=clock[0])
            b._marvin_apriltag_observer.fetch_frame=fetch
    b.set_marvin_target_mode=select
    admitted=clock[0]
    rt.submit_intent(dict(intent="FIND_OBJECT",target="marvin",marvin_target_mode="apriltag"))
    result=rt.run_once()
    return result,payloads,events,refreshes,rt

def test_one_search_then_fresh_ID0_pursuit_and_arrival_without_duplicate_motion(tmp_path,monkeypatch):
    out,payloads,events,refreshes,rt=mission_case(tmp_path,monkeypatch)
    assert out["state"]=="SAFE_APPROACH_COMPLETE",out["reason"]
    assert len(refreshes)==1
    assert [(p["linear_x"],p["angular_z"],p["duration"]) for p in payloads]==[(0.,.8,1.),(.15,0.,1.)]
    first=out["history"][0]["result"]
    assert first["post_stop_status_refresh"]["accepted"] and first["full_step_completed"]
    assert out["search_turns"]==1 and out["completed_forward_actions"]==1 and out["actions_executed"]==2
    assert len(out["safe_approach_evidence"]["visual_frames"])==3
    assert all(int(t["source_frame_stamp_ns"])>payloads[0]["completed_source_ns"]
        for t in out["history"][1]["observation"]["apriltag_support"])
    (tmp_path/"synthetic-continuation.json").write_text(json.dumps(out,indent=2))

def test_STOP_during_read_only_refresh_preempts_without_more_motion(tmp_path,monkeypatch):
    out,payloads,events,refreshes,rt=mission_case(tmp_path,monkeypatch,stop_during_refresh=True)
    assert len(refreshes)==1 and len(payloads)==1
    assert rt.get_status()["active_mission"] is None
    assert rt.get_status()["last_result"]["state"]=="STOPPED"
    assert not rt.get_status()["queue"]


def test_persistent_bad_status_stops_after_one_GET_and_one_motion(tmp_path,monkeypatch):
    out,payloads,events,refreshes,rt=mission_case(tmp_path,monkeypatch,refresh_fault=True)
    assert len(refreshes)==1 and len(payloads)==1
    assert out["state"]=="BLOCKED" and out["actions_executed"]==0
    proof=out["history"][0]["result"]["post_stop_status_refresh"]
    assert not proof["accepted"]
    assert proof["validation"]["failed_predicate"]=="controller.status_age_plus_rtt_under_250ms"

def test_existing_mission_deadline_cannot_authorize_an_action_after_refresh(tmp_path,monkeypatch):
    out,payloads,events,refreshes,rt=mission_case(tmp_path,monkeypatch,near_deadline=True)
    assert len(refreshes)==1 and len(payloads)==1
    assert out["state"]=="SEARCH_TIMEOUT",out["reason"]
    assert out["actions_executed"]==1 and not out["completed_forward_actions"]
    assert payloads[0]["duration"]==1.

def test_unfaulted_path_has_no_added_GET_or_STOP(tmp_path,monkeypatch):
    out,payloads,events,refreshes,rt=mission_case(tmp_path,monkeypatch,fault=False)
    assert out["state"]=="SAFE_APPROACH_COMPLETE" and len(payloads)==2 and not refreshes
    assert out["actions_executed"]==2
    assert all("post_stop_status_refresh" not in h["result"] for h in out["history"])
