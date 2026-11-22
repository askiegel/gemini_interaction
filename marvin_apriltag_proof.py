"""Restricted profile for the existing one-action proof boundary, not a mission.

All motion remains in Runtime's existing AprilTag dispatcher. This module owns
neither a controller nor a transport and cannot issue a second action.
"""
import copy
from dataclasses import dataclass
import math
import time

PROFILE = "apriltag_left_search"
DURATIONS = (.25, .50, 1.00)


def valid_duration(value):
    return type(value) in (int, float) and math.isfinite(value) and value in DURATIONS


@dataclass(frozen=True)
class AprilTagSearchProofCompletion:
    generation: int
    camera_floor_stamp: int
    result: dict


def valid_completion(runtime, checkpoint):
    """Historical sealed completion only; rearm must obtain NEW admission."""
    try:
        result = checkpoint.result
        action = result["history"][0]["result"]
        native = action["approach_result"]["forward_result"]
        return bool(checkpoint.generation == runtime._control_generation
            and checkpoint.camera_floor_stamp in runtime._marvin_alignment_consumed_source_frame_stamps
            and result["profile"] == PROFILE and result["state"] == "PROOF_COMPLETE"
            and result["actions_executed"] == result["proof"]["dispatch_opportunities"] == 1
            and len(result["history"]) == 1
            and action["ok"] is True and action["full_step_completed"] is True
            and action["bridge_stop_confirmed"] is True
            and action["action_type"] == "SEARCH_LEFT" and valid_duration(action["duration"])
            and action["linear_speed"] == action["lateral_speed"] == 0.
            and action["angular_speed"] == runtime.behavior_manager.MARVIN_APRILTAG_SEARCH_TURN_SPEED
            and native["evidence_valid"] is True and native["state"] == "completed"
            and native["completed_progress_credit"] is True and native["delivery_uncertain"] is False
            and native["controller_gait_zero"] is True and action["stop_result"]["ok"] is True)
    except (KeyError, IndexError, TypeError, AttributeError):
        return False


def run_search_proof(runtime, owner, *, duration, camera_floor, seal_checkpoint):
    """One camera-authorized SEARCH using the existing lease and action code."""
    behavior = runtime.behavior_manager
    previous_mode = getattr(behavior, "_marvin_target_mode", "gemini")
    result = dict(ok=False, profile=PROFILE, state="PROOF_INTERRUPTED",
                  reason="apriltag_search_proof_not_completed", actions_executed=0, history=[])
    runtime._retain_marvin_diagnostic("begin", owner.mission_id,
                                    camera_model=runtime.marvin_camera_model)
    try:
        behavior.set_marvin_target_mode("apriltag")
        runtime._reset_marvin_alignment_consensus()
        # The same post-STOP source-advancement barrier used by the mission
        # discards cached/pre-baseline images. Its existing bounded window and
        # strict decoder/freshness logic are unchanged.
        behavior._marvin_apriltag_stopped_at = time.monotonic()
        observation = runtime._observe_find_marvin_v2(
            reacquisition_source_floor=max(camera_floor or 0,
                max(runtime._marvin_alignment_consumed_source_frame_stamps, default=0)),
            camera_deadline=time.monotonic()+behavior.MARVIN_POST_TURN_FRAME_TIMEOUT_SECONDS)
        result["observation"] = copy.deepcopy(observation)
        runtime._retain_marvin_diagnostic("observe", observation)
        if not runtime._marvin_live_proof_owner_is_current(owner):
            result["reason"] = "marvin_live_proof_preempted"
            return result
        if (observation.get("target_mode") != "apriltag"
                or observation.get("target_absence_confirmed") is not True
                or observation.get("identity_confirmed") is not False):
            result["reason"] = "apriltag_search_proof_requires_fresh_absence"
            return result
        stamp = observation.get("source_frame_stamp_ns")
        action = runtime._dispatch_marvin_observation_action(
            runtime._execute_apriltag_motion, kind="SEARCH_LEFT", duration=duration,
            source_frame_stamp_ns=stamp, search_observation=observation,
            search_received_monotonic_seconds=observation.get("received_monotonic_seconds"))
        result["history"] = [dict(state="SEARCHING", observation=copy.deepcopy(observation),
                                  source_frame_stamp_ns=stamp, result=action)]
        runtime._retain_marvin_diagnostic("action_result", action, time.monotonic())
        result["actions_executed"] = action.get("actions_executed", 0)
        result["reason"] = action.get("reason")
        complete = (action.get("ok") is True and action.get("full_step_completed") is True
                    and owner.dispatch_opportunities == 1
                    and runtime._marvin_live_proof_owner_is_current(owner))
        if complete:
            result.update(ok=True, state="PROOF_COMPLETE", reason="apriltag_search_proof_complete")
        return result
    finally:
        result["proof"] = dict(max_physical_actions=1,
            dispatch_opportunities=owner.dispatch_opportunities,
            physical_dispatches_or_uncertain=int(any(
                row["result"].get("source_stamp_consumed") is True for row in result["history"])))
        # Only this typed, sealed history can be rearmed as an AprilTag trial.
        # A refused/uncertain action stays locked; never manufacture identity.
        if result.get("ok") is True and runtime._marvin_live_proof_owner_is_current(owner):
            checkpoint = AprilTagSearchProofCompletion(owner.generation,
                result["observation"]["source_frame_stamp_ns"], copy.deepcopy(result))
            runtime._marvin_live_proof_continuation = checkpoint
            runtime._marvin_live_proof_checkpoint_digest = seal_checkpoint(checkpoint)
        behavior.set_marvin_target_mode(previous_mode)
        runtime._reset_marvin_alignment_consensus()
        runtime._retain_marvin_diagnostic("terminal", result["state"], result["reason"])
