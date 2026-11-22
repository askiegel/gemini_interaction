"""Small, read-only API projections; never traverse retained action evidence."""

from marvin_tracking_display import display_snapshot


def scalar_fields(value):
    if not isinstance(value, dict):
        return {}
    return {
        key: item[:2048] if isinstance(item, str) else item
        for key, item in value.items()
        if item is None or type(item) in (str, bool, int, float)
    }


def result_summary(value):
    if not isinstance(value, dict):
        return None
    result = scalar_fields(value)
    # Some legacy results wrap the behavior's result. Keep its small summary.
    if isinstance(value.get("result"), dict):
        result["result"] = scalar_fields(value["result"])
    result["diagnostics_available"] = isinstance(value.get("progress_diagnostics"), dict)
    return result


def terminal_mission_summary(world_model):
    """Project one retained terminal event, including after an operator STOP.

    Inspect only the bounded event headers and scalar result fields. Never
    copy action history, diagnostics, or infer a timestamp from a later STOP.
    """
    for event in reversed(getattr(world_model, "recent_events", ())[-100:]):
        updates = (event.get("data") or {}).get("updates") or {}
        mission = updates.get("last_completed_mission") or updates.get("last_cancelled_mission") or {}
        result = updates.get("last_behavior_result") or {}
        if (not mission.get("mission_id") or mission.get("mission_type") == "STOP"
                or mission.get("status") not in ("COMPLETED", "CANCELLED")
                or not result.get("state")
                or result.get("mission_id", mission["mission_id"]) != mission["mission_id"]):
            continue
        return dict(scalar_fields(result), mission_id=mission["mission_id"],
                    completed_at=event.get("timestamp"), mission_status=mission.get("status"))
    return None


def status_summary(value):
    """Compatibility projection for injected runtimes without a summary getter."""
    result = scalar_fields(value)
    result["active_mission"] = scalar_fields(value.get("active_mission")) or None
    queue = value.get("queue") or []
    result["queue"] = [scalar_fields(mission) for mission in queue[:20]]
    result["queue_count"] = value.get("queue_count", len(queue))
    result["last_result"] = result_summary(value.get("last_result"))
    result["last_mission_result"] = result_summary(value.get("last_mission_result"))
    tracking = value.get("tracking") or {}
    result["tracking"] = scalar_fields(tracking)
    if isinstance(tracking.get("bbox"), dict):
        result["tracking"]["bbox"] = scalar_fields(tracking["bbox"])
    result["tracking"]["marvin_tracker"] = display_snapshot(tracking)
    for key in ("lidar_perception", "forward_interlock"):
        result[key] = scalar_fields(value.get(key))
    if isinstance(value.get("navigation_shadow"), dict):
        # Small diagnostics only; no certificate/action authority is exposed.
        result["navigation_shadow"] = scalar_fields(value["navigation_shadow"])
    return result
