"""Read-only OpenCV display metadata. Never supplies movement authority."""

import math
import time


# Display expiry only; independent of all motion/sensor safety thresholds.
DISPLAY_MAX_AGE_MS = 500
DISPLAY_STATES = {"ALIGNING", "ADVANCING", "AVOIDING"}


def tracker_snapshot(result):
    """Retain only the tracker published by an active Marvin pursuit step.

    Do not inherit a previous box across loss, reacquisition or terminal states.
    This consumes existing telemetry, and never runs a detector or tracker.
    """
    if (result.get("behavior") != "FIND_OBJECT"
            or result.get("target") != "marvin"
            or result.get("state") not in DISPLAY_STATES
            or any(result.get(key) is True for key in (
                "identity_mismatch", "identity_ambiguous", "identity_reacquisition_pending"))):
        return None
    tracker = result.get("opencv_tracker")
    if not isinstance(tracker, dict):
        return None
    quality, threshold = tracker.get("quality"), tracker.get("threshold")
    stamp = tracker.get("source_frame_stamp_ns")
    receipt = tracker.get("received_monotonic_seconds")
    width, height = tracker.get("image_width"), tracker.get("image_height")
    box = tracker.get("bbox")
    number = lambda x: type(x) in (int, float) and math.isfinite(x)
    if (tracker.get("active") is not True or tracker.get("matched") is not True
            or not number(quality) or not number(threshold)
            or not 0.8 <= threshold <= quality <= 1
            or type(stamp) is not int or stamp < 0
            or stamp != result.get("source_frame_stamp_ns")
            or not number(receipt) or receipt < 0
            or type(width) is not int or type(height) is not int
            or width <= 0 or height <= 0 or not isinstance(box, dict)
            or not all(number(box.get(k)) for k in ("x1", "y1", "x2", "y2"))
            or not 0 <= box["x1"] < box["x2"] <= width
            or not 0 <= box["y1"] < box["y2"] <= height):
        return None
    tag = tracker.get("apriltag") or {}
    tag_display = (tag.get("valid") is True and tag.get("family") == "36h11"
        and type(tag.get("marker_id")) is int and tag["marker_id"] == 0
        and len(tag.get("corners") or []) == 4)
    if tag and not tag_display:
        return None
    return {"source": "runtime_apriltag_marvin" if tag_display else "runtime_opencv_marvin", "diagnostic_only": True,
            **({"marker_id": 0, "family": "36h11", "corners": tag["corners"],
                "center_x": tag["center_x"], "center_y": tag["center_y"],
                "estimated_distance_m": tag.get("pose", {}).get("base_horizontal_range_m")
                    if tag.get("pose", {}).get("valid") is True else None} if tag_display else {}),
            "source_frame_stamp_ns": str(stamp), "received_monotonic_seconds": receipt,
            "image_width": width, "image_height": height, "quality": quality,
            "bbox": {k: box[k] for k in ("x1", "y1", "x2", "y2")}}


def display_snapshot(tracking, *, now=None):
    """Age evidence using its original local monotonic receipt, not poll time."""
    value = tracking.get("marvin_tracker")
    if (tracking.get("active") is not True or tracking.get("state") not in DISPLAY_STATES
            or not isinstance(value, dict)):
        return None
    receipt = value.get("received_monotonic_seconds")
    if type(receipt) not in (int, float) or not math.isfinite(receipt):
        return None
    age = ((time.monotonic() if now is None else now) - receipt) * 1000
    if not 0 <= age < DISPLAY_MAX_AGE_MS:
        return None
    return {**{k: v for k, v in value.items() if k != "received_monotonic_seconds"},
            "age_ms": age, "max_age_ms": DISPLAY_MAX_AGE_MS}


def get_marvin_tracking(runtime, robot_id, *, diagnostics=False):
    """Read the selected robot's existing display evidence without acquiring any.

    Mayday keeps the parent tracking projection used by /status. Jackie keeps
    its execution-context lease, source/JPEG binding and diagnostic projection.
    This selector creates no context, observation, camera or mission authority.
    """
    if robot_id == "jackie":
        return jackie_display_snapshot(runtime, diagnostics=diagnostics)
    if robot_id != "mayday":
        raise ValueError("unknown_robot")
    import copy
    with runtime._state_lock:
        mission = runtime.mission_manager.get_active_mission()
        active = (runtime.running is True and mission is not None
            and mission.mission_type == "FIND_OBJECT" and mission.target == "marvin"
            and mission.status == "ACTIVE"
            and (getattr(mission, "robot_id", None) or "mayday") == "mayday")
        result = {"robot_id": "mayday", "tracker": (
            copy.deepcopy(display_snapshot(runtime.tracking_state)) if active else None)}
        if active:
            result["mission_id"] = mission.mission_id
        return result


def jackie_display_snapshot(runtime, *, diagnostics=False):
    """Project existing Jackie telemetry only; never create a context or sensor read."""
    import copy
    empty = {"robot_id": "jackie", "tracker": None}
    detail = {"age_limit_ms": DISPLAY_MAX_AGE_MS}
    def report(reason, value=None):
        result = dict(empty if value is None else value)
        if diagnostics:
            result["overlay_diagnostics"] = dict(detail, reason=reason)
        return result
    with runtime._state_lock:
        mission = runtime.mission_manager.get_active_mission()
        if (not runtime.running or mission is None
                or getattr(mission, "robot_id", None) != "jackie"
                or mission.mission_type != "FIND_OBJECT" or mission.target != "marvin"
                or mission.status != "ACTIVE"):
            return report("no_active_jackie_mission")
        detail["mission_id"] = mission.mission_id
        generation = runtime._control_generation
        fleet = getattr(runtime, "_find_marvin_fleet", None)
        context = getattr(fleet, "contexts", {}).get("jackie")
        mission_id = mission.mission_id
    if context is None:
        return report("context_missing")
    with context._state_lock:
        if (context.robot_id != "jackie" or context._lease_mission_id != mission_id
                or context._behavior_execution_generation is None
                or context._behavior_execution_generation != context._control_generation):
            return report("execution_not_current")
        detail["tracking_state"] = context.tracking_state.get("state")
        raw = context.tracking_state.get("marvin_tracker")
        receipt = raw.get("received_monotonic_seconds") if isinstance(raw, dict) else None
        if type(receipt) in (int, float) and math.isfinite(receipt):
            detail["tracking_age_ms"] = (time.monotonic() - receipt) * 1000
        tracker = copy.deepcopy(display_snapshot(context.tracking_state))
        negative = copy.deepcopy(context.tracking_state.get("apriltag_absence"))
        if (not tracker and context.tracking_state.get("active") is True
                and context.tracking_state.get("state") == "SEARCHING" and isinstance(negative, dict)):
            receipt = negative.get("received_monotonic_seconds")
            if type(receipt) not in (int, float) or not math.isfinite(receipt):
                return report("negative_receipt_invalid")
            age_ms = (time.monotonic() - receipt) * 1000
            if not 0 <= age_ms < DISPLAY_MAX_AGE_MS:
                return report("negative_expired")
            evidence = {k: v for k, v in negative.items() if k != "received_monotonic_seconds"}
            evidence.update(age_ms=age_ms, max_age_ms=DISPLAY_MAX_AGE_MS)
        else:
            negative = None
            evidence = tracker
        reader = getattr(getattr(context.behavior_manager, "marvin_camera_frame_fetch", None), "__self__", None)
        detail["tracker_present"] = isinstance(tracker, dict)
        detail["negative_present"] = isinstance(negative, dict)
        detail["reader_present"] = reader is not None
        if not evidence or (not negative and evidence.get("source") != "runtime_apriltag_marvin") or reader is None:
            return report("tracking_expired" if detail.get("tracking_age_ms", 0) >= DISPLAY_MAX_AGE_MS else
                          "tracking_state_or_evidence_unavailable" if not evidence else "reader_or_tracker_source_unavailable")
        stamp = evidence.get("source_frame_stamp_ns")
        if not isinstance(stamp, str) or not stamp.isdecimal():
            return report("frame_stamp_invalid")
        detail["source_frame_stamp_ns"] = stamp
        record = getattr(reader, "frames", {}).get(int(stamp))
        detail["frame_record_present"] = record is not None
        detail["jpeg_saved"] = isinstance((record or {}).get("_display_jpeg"), bytes)
        identity, graph = getattr(reader, "identity", None) or {}, getattr(reader, "graph", None) or {}
        detail.update(reader_robot_matches=identity.get("robot_id") == "jackie",
            reader_domain_matches=identity.get("domain_id") == 43 and graph.get("domain_id") == 43,
            record_stamp_matches=(record or {}).get("source_frame_stamp_ns") == stamp,
            camera_session_matches=bool((record or {}).get("source_session")) and (record or {}).get("source_session") == identity.get("session"),
            publisher_matches=bool((record or {}).get("publisher_gid")) and graph.get("camera_publishers") == [(record or {}).get("publisher_gid")])
        if (not record or record.get("source_frame_stamp_ns") != stamp
                or identity.get("robot_id") != "jackie" or identity.get("hostname") != "jackie"
                or identity.get("domain_id") != 43 or graph.get("domain_id") != 43
                or not record.get("source_session") or not record.get("publisher_gid")
                or record["source_session"] != identity.get("session")
                or graph.get("camera_publishers") != [record["publisher_gid"]]):
            return report("frame_provenance_unverified")
        receipt, age = record.get("received_monotonic_seconds"), record.get("source_age_at_receipt_bound_seconds")
        now = time.monotonic()
        if (type(receipt) not in (int, float) or type(age) not in (int, float)
                or not math.isfinite(receipt) or not math.isfinite(age) or age < 0 or now < receipt):
            return report("source_age_invalid")
        age_ms = max(evidence["age_ms"], (age + now - receipt) * 1000)
        detail["source_age_ms"] = (age + now - receipt) * 1000
        detail["effective_age_ms"] = age_ms
        if not 0 <= age_ms < DISPLAY_MAX_AGE_MS:
            return report("source_expired")
        evidence.update(robot_id="jackie", domain_id=43, camera_session=record["source_session"],
                        publisher_gid=record["publisher_gid"], age_ms=age_ms)
        if not negative:
            evidence["quality_kind"] = "dictionary_decode_acceptance_not_probability"
        # Copy only bytes already acquired by this exact reader record. No camera
        # request, detector, regenerated stamp, cross-robot fallback or refreshed age.
        jpeg = record.get("_display_jpeg")
        frame = None
        detail["jpeg_bytes"] = len(jpeg) if isinstance(jpeg, bytes) else 0
        detail["jpeg_geometry_matches"] = (record.get("_display_width") == evidence["image_width"]
            and record.get("_display_height") == evidence["image_height"])
        if (isinstance(jpeg, bytes) and 0 < len(jpeg) <= 2 * 1024 * 1024
                and record.get("_display_width") == evidence["image_width"]
                and record.get("_display_height") == evidence["image_height"]):
            import base64
            frame = {k: evidence[k] for k in ("robot_id", "domain_id", "camera_session",
                "publisher_gid", "source_frame_stamp_ns", "image_width", "image_height", "age_ms")}
            frame.update(content_type="image/jpeg", jpeg_base64=base64.b64encode(jpeg).decode("ascii"))
    # Parent ownership can end while reading the context; discard that response.
    with runtime._state_lock:
        if (not runtime.running or runtime._control_generation != generation
                or runtime.mission_manager.get_active_mission() is not mission or mission.status != "ACTIVE"):
            return report("mission_ended_during_read")
    result = {"robot_id": "jackie", "mission_id": mission_id, "tracker": None if negative else evidence}
    if negative:
        result["detection"] = evidence
    if frame is not None:
        result["frame"] = frame
    return report("negative_pair_ready" if negative and frame is not None else
                  "positive_pair_ready" if frame is not None else "paired_jpeg_unavailable", result)


def negative_apriltag_snapshot(result):
    """Retain an explicit completed negative decode for display only."""
    tracker = result.get("opencv_tracker") or {}
    if not isinstance(tracker, dict):
        return None
    tag = tracker.get("apriltag") or {}
    if not isinstance(tag, dict):
        return None
    stamp, receipt = tracker.get("source_frame_stamp_ns"), tracker.get("received_monotonic_seconds")
    width, height = tag.get("image_width"), tag.get("image_height")
    if (result.get("behavior") != "FIND_OBJECT" or result.get("state") != "SEARCHING"
            or tracker.get("active") is not False or tracker.get("matched") is not False
            or tag.get("family") != "36h11" or tag.get("valid") is not False
            or tag.get("decode_completed") is not True or tag.get("reason") != "apriltag_id0_absent"
            or not isinstance(tag.get("detected_ids"), list) or 0 in tag["detected_ids"]
            or type(stamp) is not int or stamp < 0 or stamp != result.get("source_frame_stamp_ns")
            or stamp != tag.get("source_frame_stamp_ns")
            or type(receipt) not in (int, float) or not math.isfinite(receipt) or receipt < 0
            or receipt != tag.get("received_monotonic_seconds")
            or type(width) is not int or type(height) is not int or width <= 0 or height <= 0):
        return None
    return dict(status="not_detected", family="36h11", marker_id=0,
                source_frame_stamp_ns=str(stamp), received_monotonic_seconds=receipt,
                image_width=width, image_height=height)
