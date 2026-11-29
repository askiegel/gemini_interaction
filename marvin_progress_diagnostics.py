"""Bounded, read-only evidence retention. Nothing here admits physical motion.

No I/O on construction. Odometry is an existing ROS observation, never an
estimator or substitute for the camera/LiDAR authorization gates. Its deployed
publisher's independence from commanded gait velocity must be verified.

MARVIN_ODOM_DIAGNOSTICS_ENABLED=1 enables the existing /odom subscriber on
runtime startup. It does not start navigation/localization. Export the runtime
status's marvin_progress_diagnostics after completion to include late samples;
the immediate mission-result snapshot may precede the first post-STOP odometry
callback. Missing samples and unverified provenance remain explicit.
"""

import copy
import json
import math
import os
import re
from pathlib import Path
import subprocess
import threading
import time
from collections import deque


def cooperative_exception_detail(exc):
    """Retain the actual traceback frames without source/locals or I/O."""
    frames=deque(maxlen=16)
    count=0
    tb=exc.__traceback__
    while tb is not None:
        frame=tb.tb_frame
        count+=1
        frames.append(dict(file=os.path.basename(frame.f_code.co_filename),
            module=frame.f_globals.get('__name__'),function=frame.f_code.co_name,line=tb.tb_lineno))
        tb=tb.tb_next
    try:text=str(exc)
    except Exception:text=''
    # Only existing cooperative reason-code forms; transport exception text
    # can contain credentials. The stack itself never reads frame locals.
    safe=bool(len(text)<=256 and re.fullmatch(r'cooperative_(?:recovery|ownership_verification)_[A-Za-z_]+(?::(?:mayday|jackie))?',text))
    return dict(exception_type=type(exc).__name__,exception_module=type(exc).__module__,
        exception_message=text if safe else None,exception_message_redacted=not safe,
        traceback=list(frames),traceback_frame_count=count,traceback_complete=count<=16)


def camera_metadata(observation):
    observation = observation or {}
    tracker = observation.get("opencv_tracker") or {}
    box = tracker.get("bbox") or observation.get("bbox")
    center = None
    if isinstance(box, dict) and all(type(box.get(k)) in (int, float) for k in ("x1", "x2", "y1", "y2")):
        center = {"x": (box["x1"] + box["x2"]) / 2, "y": (box["y1"] + box["y2"]) / 2}
    return copy.deepcopy({
        "source_frame_stamp_ns": observation.get("source_frame_stamp_ns"),
        "received_monotonic_seconds": observation.get("received_monotonic_seconds"),
        "bbox": box, "center": center, "tracker_quality": tracker.get("quality"),
        "identity_source": observation.get("identity_source"),
        "image_width": tracker.get("image_width") or observation.get("image_width"),
        "image_height": tracker.get("image_height") or observation.get("image_height"),
    })


class MarvinProgressDiagnostics:
    MAX_ACTIONS = 256
    MAX_ODOM_SAMPLES = 2048
    MAX_LIDAR_SAMPLES = 32
    MAX_EVIDENCE_EVENTS = 256
    MAX_EVIDENCE_BYTES = 256 * 1024
    MAX_EVIDENCE_EVENT_BYTES = 8192

    def __init__(self):
        self.lock = threading.RLock()
        self.odom = deque(maxlen=self.MAX_ODOM_SAMPLES)
        self.lidar = deque(maxlen=self.MAX_LIDAR_SAMPLES)
        self.report = None
        self.source_status = {"topic": "/odom", "available": False,
                              "independent_translation_verified": False,
                              "reason": "no_odometry_received",
                              "provenance_note": "Local Stanford odom/raw uses commanded gait velocities; deployed publisher must be checked."}
        self._process = None
        self._thread = None
        self._stop = threading.Event()

    def start(self):
        """Start only a read-only subscriber, off the control thread."""
        if os.getenv("MARVIN_ODOM_DIAGNOSTICS_ENABLED") != "1":
            with self.lock:
                self.source_status["reason"] = "odometry_subscriber_not_enabled"
            return
        if self._thread is None:
            self._thread = threading.Thread(target=self._read_ros, name="marvin-odom-diagnostics", daemon=True)
            self._thread.start()

    def _read_ros(self):
        helper = Path(__file__).parent / "voice_relay" / "marvin_odom_diagnostics.py"
        env = os.environ.copy()
        for key in ("ZENOH_CONFIG_OVERRIDE", "CYCLONEDDS_URI", "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT",
                    "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS"):
            env.pop(key, None)
        env.update(ROS_DOMAIN_ID="42", ROS_LOCALHOST_ONLY="0", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
        try:
            # Fixed ROS setup; the path is passed as an argument, never shell code.
            self._process = subprocess.Popen(
                ["/bin/bash", "-c", 'source /opt/ros/humble/setup.bash; exec /usr/bin/python3 -u "$1"',
                 "marvin-odom", str(helper)], env=env, stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL, text=True,
            )
            if self._stop.is_set():
                self._process.terminate()
            for line in self._process.stdout:
                try:
                    self.record_odom(json.loads(line))
                except (ValueError, TypeError):
                    continue
            self._process.wait()
            with self.lock:
                self.source_status.update(available=False, reason="odometry_subscriber_exited")
        except Exception as exc:
            with self.lock:
                self.source_status.update(available=False, reason="odometry_subscriber_unavailable", error=str(exc))

    def stop(self):
        self._stop.set()
        if self._process is not None:
            try:
                self._process.terminate()
            except OSError:
                pass

    def begin(self, mission_id, *, expected_session=None, camera_model=None):
        with self.lock:
            self.owner_thread = threading.get_ident()
            self.lidar.clear()
            self.expected_session = expected_session
            self.camera_model = copy.deepcopy(camera_model)
            self.report = {"diagnostic_only": True, "mission_id": mission_id,
                           "actions": [], "actions_dropped": 0, "terminal": None,
                           "last_observation": None, "last_target_association": None,
                           "last_camera": None, "last_lidar": None,
                           "jpeg_retention": "metadata_only_no_existing_async_jpeg_writer"}
            self.report.update(evidence_events=deque(), evidence_bytes=0,
                evidence_dropped=0, first_camera_timeout=None,
                first_cooperative_stop_failure=None, first_cooperative_cancellation=None,
                first_acoustic_permit_failure=None)
            self._evidence_sizes = deque()

    def record_evidence(self, kind, metadata):
        """Small, mission-bound metadata only; no I/O or control return value."""
        def bounded(value, depth=0):
            if depth > 6:
                return None
            if type(value) in (bool, int) or value is None:
                return value
            if type(value) is float:
                return value if math.isfinite(value) else None
            if type(value) is str:
                return value[:256]
            if isinstance(value, dict):
                return {str(k)[:80]: bounded(v, depth+1) for k,v in list(value.items())[:48]
                    if not any(s in str(k).lower() for s in
                        ('authorization', 'password', 'secret', 'token', 'cookie', 'jpeg', 'image_data'))}
            if isinstance(value, (list, tuple)):
                return [bounded(v, depth+1) for v in value[:16]]
            return None  # Missing/unsupported evidence is unknown, never success.
        event = dict(kind=kind, metadata=bounded(metadata))
        size = len(json.dumps(event, separators=(',', ':'), allow_nan=False).encode())
        if size > self.MAX_EVIDENCE_EVENT_BYTES:
            event = dict(kind=kind, metadata=dict(mission_id=metadata.get('mission_id'),
                evidence_unknown='event_size_limit_exceeded', original_bytes=size))
            size = len(json.dumps(event).encode())
        with self.lock:
            if self.report is None or metadata.get('mission_id') != self.report['mission_id']:
                return
            rows = self.report['evidence_events']
            while rows and (len(rows) >= self.MAX_EVIDENCE_EVENTS
                    or self.report['evidence_bytes'] + size > self.MAX_EVIDENCE_BYTES):
                rows.popleft()
                self.report['evidence_bytes'] -= self._evidence_sizes.popleft()
                self.report['evidence_dropped'] += 1
            rows.append(event)
            self._evidence_sizes.append(size)
            self.report['evidence_bytes'] += size
            pin = ('first_cooperative_cancellation' if kind == 'cooperative_cancel_requested'
                and metadata.get('initiating') is True else
                'first_acoustic_permit_failure' if kind == 'cooperative_acoustic_permit'
                and metadata.get('active_parent_present') is True
                and (metadata.get('detail') or {}).get('request_id') is not None
                and (metadata.get('detail') or {}).get('accepted') is False else
                'first_camera_timeout' if kind == 'camera_timeout' else
                'first_cooperative_stop_failure' if kind == 'cooperative_stop_verification'
                and (metadata.get('accepted') is False or
                    (metadata.get('detail') or {}).get('accepted') is False) else None)
            if pin and self.report[pin] is None:
                self.report[pin] = event

    def record_odom(self, sample):
        """Cache typed ROS samples, including their actual callback receipt time."""
        keys = ("x", "y", "yaw", "linear_x", "linear_y", "angular_z", "received_monotonic_seconds")
        if (not isinstance(sample, dict) or type(sample.get("stamp_ns")) is not int
                or sample["stamp_ns"] < 0 or not sample.get("frame_id") or not sample.get("child_frame_id")
                or not all(type(sample.get(k)) in (int, float) and math.isfinite(sample[k]) for k in keys)):
            return
        sample = copy.deepcopy(sample)
        sample["stamp_ns_decimal"] = str(sample["stamp_ns"])
        with self.lock:
            if self.odom and sample["received_monotonic_seconds"] < self.odom[-1]["received_monotonic_seconds"]:
                return
            self.odom.append(sample)
            self.source_status.update(available=True, reason="received_existing_ros_odometry",
                                      publishers=sample.get("publishers"), frame_id=sample["frame_id"])
            self._resolve_odom()
            if (self.report and self.report["terminal"] is not None
                    and sample["received_monotonic_seconds"] - self.report["terminal"]["ended_monotonic_seconds"] <= 1.0):
                self.report["terminal"]["last_odom"] = copy.deepcopy(sample)

    def prepare_action(self, kind, observation):
        with self.lock:
            rows = self.report["actions"]
            if len(rows) >= self.MAX_ACTIONS:
                rows.pop(0)
                self.report["actions_dropped"] += 1
            rows.append({"action_number": len(rows) + self.report["actions_dropped"] + 1,
                         "action_type": observation.get("local_avoidance_action"),
                         "pre_action_avoidance": copy.deepcopy(observation.get("local_avoidance_selection")),
                         "type": {"ADVANCING": "forward", "ALIGNING": "alignment", "SEARCHING": "search_turn", "AVOIDING": ("detour_strafe" if (observation.get("local_avoidance_action") or "").startswith("STRAFE") else "bypass_forward" if observation.get("local_avoidance_action") == "BYPASS_FORWARD" else "detour_turn")}.get(kind, kind),
                         "state": kind, "authorizing_camera": camera_metadata(observation),
                         "pre_action_target_association": copy.deepcopy(observation.get("arrival")),
                         "authorizing_semantic_frame": copy.deepcopy(self.report.get("last_semantic_frame")),
                         "command": None, "pre_odom": None, "post_odom": None,
                         "first_post_action_lidar": None, "next_target_association": None,
                         "tracker_refreshes": [], "semantic_reacquisitions": [],
                         "reacquisition_used": False, "motion_executed": False})

    def command_event(self, phase, metadata):
        with self.lock:
            if (self.report is None or self.report["terminal"] is not None or not self.report["actions"]
                    or threading.get_ident() != self.owner_thread):
                return
            row = self.report["actions"][-1]
            if phase == "start":
                now = metadata["start_monotonic_seconds"]
                if len(self.report["actions"]) > 1:
                    self.report["actions"][-2]["next_command_start_monotonic_seconds"] = now
                row["command"] = copy.deepcopy(metadata)
                row["pre_odom"] = next((copy.deepcopy(s) for s in reversed(self.odom)
                    if 0 <= now - s["received_monotonic_seconds"] <= 1.0
                    and isinstance(s.get("publishers"), list) and len(s["publishers"]) == 1
                    and type(s.get("source_age_seconds")) in (int, float)
                    and 0 <= s["source_age_seconds"] + now - s["received_monotonic_seconds"] <= 1.0), None)
            elif phase == "complete" and row["command"] is not None:
                row["command"].update(copy.deepcopy(metadata))

    def action_result(self, result, stopped_at=None):
        with self.lock:
            row = self.report["actions"][-1]
            if result.get("search_yaw_measurement") is not None:
                row["search_yaw_measurement"] = copy.deepcopy(result["search_yaw_measurement"])
            row["motion_executed"] = result.get("motion_executed") is True
            row.update(interrupted=result.get("interrupted") is True,
                       interruption_reason=result.get("interruption_reason"),
                       source_stamp_consumed=result.get("source_stamp_consumed"),
                       full_step_completed=result.get("full_step_completed", row["motion_executed"]),
                       actual_confirmed_run_duration_seconds=result.get("actual_confirmed_run_duration_seconds"))
            approach = result.get("approach_result") or {}
            turn = result.get("turn_result") or result
            lateral = result.get("lateral_step") or {}
            row["local_avoidance_selection"] = copy.deepcopy(result.get("local_detour"))
            selection = row["local_avoidance_selection"] or {}
            prediction = (selection.get("options") or {}).get(row.get("action_type"), {})
            row.update(predicted_route_occupancy=prediction.get("predicted_route_occupancy"),
                       predicted_max_overlap_m=prediction.get("predicted_max_overlap_m"),
                       predicted_blocker_centerline_clearance_m=prediction.get("predicted_blocker_centerline_clearance_m"))
            row["jit_target_association"] = copy.deepcopy(approach.get("target_standoff") or
                (lateral.get("local_detour") or {}).get("target_association"))
            if (row["jit_target_association"] or {}).get("ok") is True:
                self.report["last_target_association"] = copy.deepcopy(row["jit_target_association"])
            row["jit_lidar_evidence"] = copy.deepcopy(
                approach.get("action_lidar_evidence") or lateral.get("action_lidar_evidence") or turn.get("action_lidar_evidence"))
            command = row.get("command") or {}
            if command:
                command["requested_duration"] = result.get("requested_duration", result.get("duration", command.get("duration")))
            row["stop_events"] = copy.deepcopy(turn.get("stop_events") or [])
            forward = approach.get("forward_result") or lateral.get("lateral_result") or {}
            if (forward.get("bounded_forward_invalidated") is True
                    or forward.get("bounded_lateral_invalidated") is True):
                outcome = forward.get("interlock_dispatch_outcome") or {}
                row["interlock_dispatch_outcome"] = copy.deepcopy(outcome)
                row["stop_events"] += copy.deepcopy(outcome.get("stop_events") or [])
            # Bridge bounded completion includes automatic STOP. Retain the
            # later explicit READY/zero verification separately, never invent it.
            ack = command.get("bridge_acknowledgement") or {}
            automatic_stop = (ack.get("automatic_stop") is True and ack.get("returned_immediately") is False
                              and ack.get("ok") is True)
            stops = [event["completed_monotonic_seconds"] for event in row["stop_events"]
                     if type(event.get("completed_monotonic_seconds")) in (int, float)
                     and isinstance(event.get("result"), dict) and event["result"].get("ok") is True]
            if automatic_stop and command.get("completion_monotonic_seconds") is not None:
                stops.append(command["completion_monotonic_seconds"])
            if stopped_at is not None:
                row["bridge_zero_verified_monotonic_seconds"] = stopped_at
                row["stopped_monotonic_seconds"] = min(stops) if stops else stopped_at
            elif stops:
                row["stopped_monotonic_seconds"] = min(stops)
            self._resolve_odom()
            for scan in self.lidar:
                self._attach_lidar(scan)

    def search_yaw_evidence(self, source_stamp, evidence):
        """Late sensor evidence only; never change action/completion credit."""
        with self.lock:
            if self.report is None:
                return
            for row in reversed(self.report['actions']):
                if row['authorizing_camera'].get('source_frame_stamp_ns') == source_stamp:
                    row['search_yaw_measurement'] = copy.deepcopy(evidence)
                    return

    def record_lidar(self, scan):
        with self.lock:
            if self.report is None:
                return
            terminal = self.report["terminal"]
            if terminal is not None and time.monotonic() - terminal["ended_monotonic_seconds"] > .60:
                return
            self.lidar.append(copy.deepcopy(scan))
            if scan.get("available") is True and scan.get("valid") is True:
                self.report["last_lidar"] = copy.deepcopy({key: scan.get(key) for key in (
                    "producer_session", "acquisition_sequence", "source", "received_monotonic_seconds", "effective_age_seconds")})
                if terminal is not None:
                    terminal["last_lidar"] = copy.deepcopy(self.report["last_lidar"])
            self._attach_lidar(scan)

    def _attach_lidar(self, scan):
        if not self.report or not self.report["actions"]:
            return
        row = self.report["actions"][-1]
        evidence = row.get("jit_lidar_evidence") or row.get("jit_target_association") or {}
        stop = row.get("stopped_monotonic_seconds")
        receipt = scan.get("received_monotonic_seconds")
        sequence, baseline = scan.get("acquisition_sequence"), evidence.get("acquisition_sequence")
        age = scan.get("effective_age_seconds")
        geometry = scan.get("local_motion_geometry")
        if (row["first_post_action_lidar"] is None and stop is not None
                and type(receipt) in (int, float) and receipt > stop
                and scan.get("producer_session") == evidence.get("producer_session")
                and type(sequence) is int and type(baseline) is int and sequence > baseline
                and scan.get("available") is True and scan.get("valid") is True
                and isinstance(geometry, dict) and geometry.get("valid") is True
                and geometry.get("frame_id") == "lidar_link" and isinstance(geometry.get("points"), list)
                and type(age) in (int, float) and 0 <= age <= .30):
            row["first_post_action_lidar"] = copy.deepcopy(scan)
            row["first_post_action_lidar"]["target_associated"] = False

    def observe(self, observation, *, reacquisition=False):
        with self.lock:
            self.report["last_observation"] = copy.deepcopy(observation)
            camera = camera_metadata(observation)
            if camera.get("bbox") is not None:
                self.report["last_camera"] = camera
            association = observation.get("arrival") or {}
            # ALIGN has no control-side target range. Retain an explicitly
            # diagnostic association against already cached producer evidence;
            # never acquire another scan or feed this back into the controller.
            tracker = observation.get("opencv_tracker") or {}
            receipt = observation.get("received_monotonic_seconds")
            if (association.get("ok") is not True and self.lidar
                    and observation.get("identity_confirmed") is True and tracker.get("matched") is True
                    and type(tracker.get("quality")) in (int, float) and tracker["quality"] >= .80
                    and type(receipt) in (int, float) and 0 <= time.monotonic() - receipt <= 1.0):
                from lidar_perception import read_lidar_state
                from marvin_lidar_standoff import evaluate_marvin_lidar_standoff
                cached = read_lidar_state(self.lidar[-1], expected_session=self.expected_session)
                association = dict(evaluate_marvin_lidar_standoff(tracker, cached, self.camera_model,
                    expected_session=self.expected_session), diagnostic_only=True,
                    diagnostic_camera_source_frame_stamp_ns=observation.get("source_frame_stamp_ns"))
            if association.get("ok") is True:
                self.report["last_target_association"] = copy.deepcopy(association)
            if not self.report["actions"]:
                return
            row = self.report["actions"][-1]
            refresh = observation.get("post_action_tracker_diagnostics")
            if isinstance(refresh, dict):
                row["tracker_refreshes"].append(copy.deepcopy(refresh))
                fresh = next((f for f in refresh.get("frames", []) if f.get("camera_returned_cached_frame") is False), None)
                if fresh is not None and row.get("first_new_post_action_camera") is None:
                    row["first_new_post_action_camera"] = copy.deepcopy(fresh)
            if reacquisition:
                row["reacquisition_used"] = True
            elif (row.get("first_new_post_action_camera") is None
                  and type(observation.get("source_frame_stamp_ns")) is int
                  and observation["source_frame_stamp_ns"] > row["authorizing_camera"]["source_frame_stamp_ns"]):
                row["first_new_post_action_camera"] = camera_metadata(observation)
            baseline = (row.get("jit_target_association") or {}).get("acquisition_sequence")
            if (row["next_target_association"] is None and association.get("ok") is True
                    and type(baseline) is int and type(association.get("acquisition_sequence")) is int
                    and association["acquisition_sequence"] > baseline
                    and association.get("producer_session") == row["jit_target_association"].get("producer_session")):
                row["next_target_association"] = copy.deepcopy(association)
                row["next_associated_camera"] = camera_metadata(observation)

    def avoidance_reassessment(self, route, association, improved, progress=None):
        from marvin_route_obstruction import evaluate_route_progress
        with self.lock:
            if self.report and self.report["actions"]:
                row = self.report["actions"][-1]
                if row.get("action_type") is not None and row.get("post_action_avoidance") is None:
                    selection = row.get("local_avoidance_selection") or row.get("pre_action_avoidance") or {}
                    progress = progress or evaluate_route_progress(selection.get("route"), route)
                    row["post_action_avoidance"] = copy.deepcopy({"route": route,
                        "target_association": association, "progress_improved": improved,
                        "actual_route_occupancy": route.get("route_occupancy"),
                        "actual_max_overlap_m": route.get("corridor_overlap_m"),
                        "actual_blocker_centerline_clearance_m": route.get("blocking_obstacle_centerline_clearance_m"),
                        **progress})

    def perception_event(self, phase, metadata):
        with self.lock:
            if (self.report is None or self.report["terminal"] is not None
                    or threading.get_ident() != self.owner_thread):
                return
            if phase == "semantic":
                self.report["last_semantic_frame"] = copy.deepcopy(metadata)
                if self.report["actions"]:
                    self.report["actions"][-1]["reacquisition_used"] = True
                    frames = self.report["actions"][-1]["semantic_reacquisitions"]
                    if frames and frames[-1].get("source_frame_stamp_ns") == metadata.get("source_frame_stamp_ns"):
                        frames[-1] = copy.deepcopy(metadata)
                    else:
                        frames.append(copy.deepcopy(metadata))
            elif phase == "post_action_frame" and self.report["actions"]:
                row = self.report["actions"][-1]
                metadata = dict(metadata)
                tracker = metadata.get("opencv_tracker") or {}
                metadata.update(camera_metadata(dict(metadata, opencv_tracker=tracker,
                    bbox=metadata.get("tracker_bbox") or metadata.get("tracker_candidate_bbox"),
                    identity_source="marvin_locked_tracker_continuity")))
                frames = row.setdefault("post_action_frames", [])
                frames.append(copy.deepcopy(metadata))
                del frames[:-128]
                if metadata.get("camera_returned_cached_frame") is False:
                    first = row.get("first_new_post_action_camera")
                    if first is None or first.get("source_frame_stamp_ns") == metadata.get("source_frame_stamp_ns"):
                        row["first_new_post_action_camera"] = copy.deepcopy(metadata)

    def _resolve_odom(self):
        if self.report is None:
            return
        for row in self.report["actions"]:
            pre, stop = row.get("pre_odom"), row.get("stopped_monotonic_seconds")
            if stop is None or row["post_odom"] is not None:
                continue
            end = row.get("next_command_start_monotonic_seconds", float("inf"))
            post = next((s for s in self.odom if stop < s["received_monotonic_seconds"] < end
                         and isinstance(s.get("publishers"), list) and len(s["publishers"]) == 1
                         and type(s.get("source_age_seconds")) in (int, float)
                         and 0 <= s["source_age_seconds"] <= 1.0
                         and s["received_monotonic_seconds"] - s["source_age_seconds"] > stop
                         and (pre is None or (s["stamp_ns"] > pre["stamp_ns"] and s["frame_id"] == pre["frame_id"]
                              and s["child_frame_id"] == pre["child_frame_id"]
                              and s.get("publishers") == pre.get("publishers")))), None)
            if post:
                row["post_odom"] = copy.deepcopy(post)
                if pre is not None:
                    dx, dy, yaw = post["x"] - pre["x"], post["y"] - pre["y"], post["yaw"] - pre["yaw"]
                    row["odom_delta"] = {"x": dx, "y": dy, "planar_translation_m": math.hypot(dx, dy),
                                         "yaw_radians": math.atan2(math.sin(yaw), math.cos(yaw))}

    def mission_stop(self, stop, zero, completed_at):
        with self.lock:
            self.report["mission_stop"] = copy.deepcopy({"stop_result": stop,
                "bridge_after_stop": zero, "completed_monotonic_seconds": completed_at})
            if (self.report["actions"] and isinstance(stop, dict) and stop.get("ok") is True
                    and zero.get("ok") is True and zero.get("status") == "READY"):
                row = self.report["actions"][-1]
                if row.get("command") is not None and row.get("stopped_monotonic_seconds") is None:
                    row["stopped_monotonic_seconds"] = completed_at
                    row["stop_time_source"] = "confirmed_terminal_stop"
                    self._resolve_odom()
                    for scan in self.lidar:
                        self._attach_lidar(scan)

    def terminal(self, state, reason):
        with self.lock:
            self.report["terminal"] = {"state": state, "reason": reason,
                "ended_monotonic_seconds": time.monotonic(),
                "last_observation": copy.deepcopy(self.report["last_observation"]),
                "last_target_association": copy.deepcopy(self.report["last_target_association"]),
                "last_camera": copy.deepcopy(self.report["last_camera"]),
                "last_lidar": copy.deepcopy(self.report["last_lidar"]),
                "last_odom": copy.deepcopy(self.odom[-1]) if self.odom else None}

    def clearance_refusal(self, evidence):
        """Freeze at the refusal, before STOP; independent of last_lidar."""
        with self.lock:
            if self.report is None or self.report["terminal"] is not None:
                return
            rows = self.report.setdefault("clearance_refusals", [])
            rows.append(copy.deepcopy(evidence))
            if len(rows) > 16:
                del rows[0]
                self.report["clearance_refusals_dropped"] = self.report.get("clearance_refusals_dropped", 0) + 1

    def odometry_snapshot(self):
        """Available before mission submission for a stationary source check."""
        with self.lock:
            result = copy.deepcopy(self.source_status)
            last = self.odom[-1] if self.odom else None
            result["last_sample"] = copy.deepcopy(last)
            age = max(0.0, time.monotonic() - last["received_monotonic_seconds"]) if last else None
            source_age = last.get("source_age_seconds") if last else None
            result["last_receipt_age_seconds"] = age
            result["current"] = bool(
                result["available"] is True and type(source_age) in (int, float)
                and type(age) in (int, float) and 0 <= source_age + age <= 1.0)
            result["single_publisher"] = bool(last and isinstance(last.get("publishers"), list)
                                              and len(last["publishers"]) == 1)
            return result

    def snapshot(self):
        # Capture mutable containers briefly, then serialize/copy outside the
        # cache lock so telemetry readers cannot hold up command callbacks.
        with self.lock:
            if self.report is None:
                return None
            result = dict(self.report)
            if 'evidence_events' in result:
                result['evidence_events'] = list(result['evidence_events'])
            if "clearance_refusals" in result:
                result["clearance_refusals"] = list(result["clearance_refusals"])
            result["actions"] = []
            for row in self.report["actions"]:
                captured = dict(row)
                captured["command"] = dict(row["command"]) if row.get("command") else None
                for key in ("tracker_refreshes", "semantic_reacquisitions", "post_action_frames"):
                    if key in row:
                        captured[key] = list(row[key])
                result["actions"].append(captured)
            if result["terminal"] is not None:
                result["terminal"] = dict(result["terminal"])
            result["odometry_source"] = self.odometry_snapshot()
        result = copy.deepcopy(result)
        result["action_summary"] = []
        for row in result["actions"]:
            command = row.get("command") or {}
            row["odometry_reason"] = ("no_current_pre_action_odometry" if row["pre_odom"] is None
                else "no_new_matching_post_stop_odometry" if row["post_odom"] is None else "samples_retained_independence_unverified")
            jit, after = row.get("jit_target_association") or {}, row.get("next_target_association") or {}
            before_range, after_range = jit.get("measured_distance_m"), after.get("measured_distance_m")
            delta = after_range - before_range if type(before_range) in (int, float) and type(after_range) in (int, float) else None
            result["action_summary"].append({
                "action_number": row["action_number"], "type": row["type"],
                "action_type": row.get("action_type"),
                "pre_action_avoidance": row.get("pre_action_avoidance"),
                "post_action_avoidance": row.get("post_action_avoidance"),
                "motion_executed": row["motion_executed"],
                "interrupted": row.get("interrupted", False),
                "interruption_reason": row.get("interruption_reason"),
                "source_stamp_consumed": row.get("source_stamp_consumed"),
                "full_step_completed": row.get("full_step_completed", row["motion_executed"]),
                "actual_confirmed_run_duration_seconds": row.get("actual_confirmed_run_duration_seconds"),
                "source_frame_stamp_ns": row["authorizing_camera"]["source_frame_stamp_ns"],
                "tracker_quality": row["authorizing_camera"]["tracker_quality"],
                "command_linear_speed": command.get("linear_x"), "command_linear_y": command.get("linear_y", 0.0),
                "command_angular_speed": command.get("angular_z"),
                "requested_nominal_lateral_displacement_m": abs(command.get("linear_y", 0.0)) * command.get("duration", 0),
                "nominal_lateral_displacement_m": (abs(command.get("linear_y", 0.0)) * command.get("duration", 0)
                    if row.get("full_step_completed") is True else None),
                "command_duration_seconds": command.get("duration"),
                "requested_duration_seconds": command.get("requested_duration"),
                "command_start_monotonic_seconds": command.get("start_monotonic_seconds"),
                "command_completion_monotonic_seconds": command.get("completion_monotonic_seconds"),
                "stop_monotonic_seconds": row.get("stopped_monotonic_seconds"),
                "requested_nominal_displacement_m": command.get("linear_x", 0) * command.get("duration", 0) if command else None,
                "nominal_displacement_m": (command.get("linear_x", 0) * command.get("duration", 0)
                                           if command and row["motion_executed"] else None),
                "odom_translation_m": (row.get("odom_delta") or {}).get("planar_translation_m"),
                "odom_yaw_change_radians": (row.get("odom_delta") or {}).get("yaw_radians"),
                "jit_measured_target_distance_m": before_range, "jit_conservative_target_distance_m": jit.get("target_distance_m"),
                "next_measured_target_distance_m": after_range, "next_conservative_target_distance_m": after.get("target_distance_m"),
                "target_range_delta_m": delta, "jit_selected_return": jit.get("selected_return"),
                "next_selected_return": after.get("selected_return"),
                "jit_lidar_sequence": (row.get("jit_lidar_evidence") or jit).get("acquisition_sequence"),
                "first_post_action_lidar_sequence": (row.get("first_post_action_lidar") or {}).get("acquisition_sequence"),
                "reacquisition_used": row["reacquisition_used"],
            })
        return result


# Existing bounded evidence collector, shared by the cooperative control callers.
# This context carries attribution only. It is never read by an admission guard.
from contextlib import contextmanager
from contextvars import ContextVar
from datetime import datetime, timezone
import sys

_control_origin = ContextVar("cooperative_control_origin", default={})
CONTROL_REASONS = frozenset({"page_hidden", "page_closed", "page_restored", "live_motion_off",
    "renewal_rejected", "response_no_longer_current", "authorization_expired",
    "command_not_accepted", "replace_session", "operator_attest", "operator_renew",
    "live_motion_or_supervision_withdrawn", "explicit_stop", "lease_not_current",
    "lease_closed", "keepalive_failed", "cooperative_final_cleanup", "cooperative_cancelled",
    "admission_cancelled", "admission_invalidated", "fleet_invalidated", "participant_exception",
    "follower_normal_stop_unverified", "follower_stationary_identity_unverified",
    "follower_arrival_or_stop_unverified", "follower_terminal_authorization_withdrawn",
    "leader_arrival_or_native_stop_unverified", "cooperative_turn_authority_lost",
    "follower_angular_turn_or_stop_unverified", "cooperative_turn_cancelled",
    "native_status_not_advancing", "native_status_expired", "native_status_observation_unavailable",
    "post_enable_stationary_acquisition_deadline", "post_enable_authority_not_current",
    "post_enable_native_scope_changed", "post_enable_ownership_unverified",
    "cooperative_recovery_stationary_verification_failed", "follower_visual_sweep_exhausted",
    "follower_visual_evidence_invalid", "follower_visual_turn_or_stop_failed",
    "follower_visual_search_turn_or_stop_failed", "follower_approach_or_stop_failed",
    "follower_authority_identity_or_stationary_lost", "follower_stationary_status_retry_failed"})

@contextmanager
def cooperative_control_origin(component, route=None, reason_code=None, *, initiating=True):
    value = dict(component=component, route=route, trace_id=time.monotonic_ns(),
        reason_code=reason_code if type(reason_code) is str and reason_code in CONTROL_REASONS else None,
        initiating=initiating)
    token = _control_origin.set(value)
    try:
        yield
    finally:
        _control_origin.reset(token)

def cooperative_auth_state(owner):
    # No tokens, session strings, keys or network reads. Snapshot may race a
    # transition; the original decision's failed predicate is recorded separately.
    a = getattr(owner, "attestation", None)
    if not a:
        return dict(present=False, fresh=False, expired=False)
    from jackie_commissioning import ATTEST_TTL
    age = owner.clock() - a['seen']
    return dict(present=True, live_motion=a['live_motion'], supervised=a['supervised'],
        age_seconds=age, ttl_seconds=ATTEST_TTL, expired=age >= ATTEST_TTL,
        fresh=a['live_motion'] is True and a['supervised'] is True and 0 <= age < ATTEST_TTL,
        scope=a.get('robot_scope', 'jackie'))

def cooperative_control_snapshot(fleet):
    try:
        return fleet.control_diagnostics.snapshot()
    except Exception:
        return None

def cooperative_control_event(fleet, kind, *, action=None, reason_code=None,
                              robot_scope=None, initiating=False, detail=None, affected_parent_id=None):
    """Best-effort, allowlisted metadata; never changes a control return value."""
    try:
        sink = fleet.control_diagnostics
        origin = _control_origin.get()
        owner = fleet.commissioning
        active = fleet.runtime.mission_manager.get_active_mission()
        parent = active if getattr(active, 'robot_id', None) == 'both' else None
        attempt = getattr(owner, 'attempt', None) or {}
        run = getattr(fleet, 'job', None)
        owner_id = sink.report['mission_id']
        if affected_parent_id is not None and affected_parent_id != owner_id:
            return  # A retired run cannot label a successor's cancellation.
        parent_id = getattr(parent, 'mission_id', None)
        if parent_id is None and attempt.get('robot_scope') == 'both' and attempt.get('status') in ('RESERVED','RUNNING'):
            parent_id = attempt.get('mission_id')
        children = ({robot+':'+stage:child.mission_id for (robot,stage),child in dict(run.children).items()}
            if run is not None and run.parent.mission_id == owner_id else {})
        frame = sys._getframe(1)
        invoker = frame.f_back
        safe_reason = origin.get('reason_code') or (reason_code if type(reason_code) is str
            and reason_code in CONTROL_REASONS else 'unclassified_reason')
        if safe_reason == 'unclassified_reason' and type(reason_code) is str:
            # Known preparation refusals retain their actual observation cause.
            # Never copy arbitrary exception text (which may contain secrets).
            prefix='Fresh native stationary ownership unverified: '
            clauses=reason_code.split('; ')
            predicates=[c[len(prefix):].removeprefix('status_observation.')
                for c in clauses if c.startswith(prefix)]
            codes=dict(native_not_advancing='native_status_not_advancing',
                source_sample_expired='native_status_expired',
                ownership_binding_mismatch='post_enable_ownership_unverified',
                native_scope_changed='post_enable_native_scope_changed')
            if len(predicates)==len(clauses) and predicates and all(p in codes for p in predicates):
                safe_reason=(codes[predicates[0]] if len(set(predicates))==1
                    else 'native_status_observation_unavailable')
                detail=dict(detail or{},failed_predicates=predicates,
                    reason_source='retained_preparation_refusal')
            parts = reason_code.split(':')
            if (len(parts) == 3 and parts[0] == 'participant_failed' and parts[1] in ('mayday','jackie')
                    and parts[2] in ('BLOCKED','FAILED','STOPPED','CANCELLED','SEARCH_TIMEOUT',
                        'APPROACH_TIMEOUT','SEARCH_DEADLINE_EXCEEDED','SEARCH_INCOMPLETE',
                        'REVERIFY_REQUIRED','OWNERSHIP_REJECTED','FIND_MARVIN_FAILED')):
                safe_reason = reason_code
        pinned = sink.report.get('first_cooperative_cancellation') or {}
        metadata = dict(mission_id=owner_id, parent_mission_id=parent_id,
            event_id=time.monotonic_ns(), first_cause_event_id=(pinned.get('metadata') or {}).get('event_id'),
            utc=datetime.now(timezone.utc).isoformat(), monotonic_seconds=time.monotonic(),
            component=origin.get('component') or frame.f_globals.get('__name__'),
            route=origin.get('route'), caller=frame.f_code.co_name, trace_id=origin.get('trace_id'),
            invoker_component=invoker.f_globals.get('__name__') if invoker else None,
            invoker_function=invoker.f_code.co_name if invoker else None,
            invoker_line=invoker.f_lineno if invoker else None,
            active_parent_present=parent is not None,
            retained_parent_state=getattr(getattr(run, 'parent', None), 'status', None),
            cooperative_state=getattr(run, 'phase', None),
            requested_action=action, reason_code=safe_reason,
            robot_scope=robot_scope, initiating=bool(initiating and origin.get('initiating', True)
                and parent is not None), auth_state=cooperative_auth_state(owner),
            parent_lease=dict(mission_id=parent_id, attempt_id=attempt.get('attempt_id'),
                status=attempt.get('status'), control_generation=attempt.get('control_generation')),
            child_leases=children, runtime_generation=fleet.runtime._control_generation,
            snapshot_consistency='best_effort_read_only', detail=detail)
        sink.record_evidence(kind, metadata)
    except Exception:
        pass  # Diagnostics must not suppress or turn cancellation into failure.

def begin_cooperative_control_evidence(fleet, mission):
    try:
        previous = cooperative_control_snapshot(fleet) or {}
        recent = [dict(kind=e['kind'], metadata={k:v for k,v in e['metadata'].items()
            if k in ('parent_mission_id','utc','monotonic_seconds','requested_action','reason_code','auth_state','detail')})
            for e in previous.get('evidence_events', [])
            if e.get('kind') in ('cooperative_auth_request','cooperative_auth_result')][-8:]
        fleet.control_diagnostics.begin(mission.mission_id)
        cooperative_control_event(fleet, 'cooperative_parent_admitted', action='submit',
            robot_scope='both', detail=dict(prior_auth_events=recent))
    except Exception:
        pass

@contextmanager
def cooperative_auth_evidence(fleet, data, route):
    # Only fixed action/booleans and fixed reason codes are retained. Never data.
    action = data.get('action') if data.get('action') in ('attest','renew') else 'other'
    supplied = data.get('diagnostic_reason')
    reason = supplied if type(supplied) is str and supplied in CONTROL_REASONS else (
        'live_motion_or_supervision_withdrawn' if action == 'attest'
        and (data.get('live_motion') is False or data.get('supervised') is False)
        else 'operator_'+action if action in ('attest','renew') else None)
    result = {}
    with cooperative_control_origin('RuntimeAPI.authorization', route, reason):
        cooperative_control_event(fleet, 'cooperative_auth_request', action=action,
            robot_scope=data.get('mission_scope', 'jackie') if data.get('mission_scope', 'jackie') in ('both','jackie') else 'unknown',
            detail=dict(live_motion_requested=data.get('live_motion') if type(data.get('live_motion')) is bool else None,
                supervised_requested=data.get('supervised') if type(data.get('supervised')) is bool else None,
                reason_source='client_reported' if type(supplied) is str and supplied in CONTROL_REASONS else 'request_flags'))
        try:
            yield result
        finally:
            try:
                value = result.get('result') or {}
                enabled = data.get('live_motion') is True and data.get('supervised') is True
                state = cooperative_auth_state(fleet.commissioning)
                outcome = ('revoked' if value.get('revoked') is True else
                    'enabled' if action=='attest' and value.get('ok') is True and enabled else
                    'unchanged' if action=='attest' and value.get('ok') is True else
                    'renewed' if action=='renew' and value.get('ok') is True else
                    'expired' if state.get('expired') else 'rejected')
                cooperative_control_event(fleet, 'cooperative_auth_result', action=action,
                    robot_scope=data.get('mission_scope', 'jackie') if data.get('mission_scope', 'jackie') in ('both','jackie') else 'unknown',
                    detail=dict(accepted=value.get('ok') is True, revoked=value.get('revoked'),
                        enabled=(value.get('operator_authorization') or {}).get('live_motion'),
                        fresh=(value.get('operator_authorization') or {}).get('fresh'), outcome=outcome))
            except Exception:
                pass


def acoustic_stationary_evidence(bridge, native_check, *, bound, accepted):
    """Allowlisted inputs from the ONE status response already checked.

    No fetch, retry, cache reuse, authority, phrase, token or request body.
    Missing measurements remain unknown. Clocks are not interchanged.
    """
    native = bridge.get('guarded_controller') or {}
    age = native.get('effective_age_seconds')
    rtt = bridge.get('controller_status_round_trip_seconds')
    combined = age+rtt if (type(age) in (int,float) and type(rtt) in (int,float)
        and math.isfinite(age) and math.isfinite(rtt)) else None
    native_keys = (
        'available','protocol_version','controller_session','bridge_epoch',
        'generation','sequence','evaluated_ns','deadline_ns','effective_age_seconds',
        'active','command_pending','admission_quarantined','gait_zero',
        'linear_x','linear_y','angular_z','last_operation','last_request_accepted',
        'last_request_generation','last_request_sequence','last_request_issued_ns')
    rejected = bridge.get('rejected_bridge_status')
    rejected_native = (rejected.get('guarded_controller') or {}) if isinstance(rejected,dict) else {}
    interlock = native_check.get('interlock_snapshot')
    return dict(accepted=accepted, configured_robot_binding=bound,
        failed_predicate=('configured_robot_binding' if not bound else native_check.get('failed_predicate')),
        status_age_seconds=age, request_rtt_seconds=rtt, age_plus_rtt_seconds=combined,
        bridge_failure_reason=bridge.get('reason') if bridge.get('reason') in (
            'bridge_status_unavailable','bridge_status_error','bridge_status_malformed',
            'bridge_motion_state_missing','bridge_not_ready_or_not_stopped') else None,
        bridge_status={k:bridge.get(k) if type(bridge.get(k)) in (bool,int,float,str) else None
            for k in ('ok','status','ros_ready','robot_id')},
        bridge_motion={k:(bridge.get('motion') or {}).get(k)
            for k in ('linear_x','linear_y','angular_z','streaming')},
        native_status={k:native.get(k) for k in native_keys},
        rejected_native_status={k:rejected_native.get(k) for k in native_keys} if rejected_native else None,
        interlock_status={k:interlock.get(k) if isinstance(interlock,dict) else None
            for k in ('active_forward','pending_forward','stop_pending')},
        interlock_stop_error_present=interlock.get('last_stop_error') is not None
            if isinstance(interlock,dict) else None)
