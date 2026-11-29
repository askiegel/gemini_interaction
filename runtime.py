#!/usr/bin/env python3

from marvin_apriltag import TAG_SOURCE, tag_identity_valid, tag_frame_current, visual_reference_valid, evaluate_tag_found, required_arrival_observations

from marvin_motion_config import FIND_MARVIN_FORWARD_MAX_SECONDS, MAYDAY_COLLISION_RADIUS_M

import argparse
import copy
import hashlib
import json
import logging
import math
import os
import signal
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, replace
from datetime import datetime, timezone
from typing import Any, Dict, Optional

from behavior_manager import (
    BehaviorManager, FIND_MARVIN_FORWARD_SPEED_MPS,
    LOCAL_AVOIDANCE_LIDAR_POLL_INTERVAL_SECONDS,
)
from guarded_turn_policy import ROTATIONAL_SWEPT_FOOTPRINT
from marvin_arrival_policy import evaluate_marvin_pursuit_arrival, MARVIN_VISUAL_ARRIVAL_FRAMES
from marvin_route_obstruction import route_progress, evaluate_route_progress
from marvin_blocked_wait import (
    BLOCKED_WAIT_REASONS, INITIAL_RECHECK_SECONDS, MAX_RECHECK_SECONDS,
    MAX_RECHECKS, MAX_STATIONARY_SECONDS, blocked_wait_diagnostics,
    material_route_change, stationary_geometry_epoch,
    pre_transport_jit_veto_evidence, explicit_pre_transport_jit_veto,
)
from marvin_local_bypass import plan_local_bypass, evaluate_avoidance_progress
from marvin_obstacle_phases import DetourContext, Frontier, Phase, plan_phase_action
from marvin_detour_watchdog import Passage, MATERIAL_GEOMETRY_CHANGE_M
from marvin_progress_diagnostics import MarvinProgressDiagnostics
from marvin_local_obstacle_avoidance import (
    MAX_LOCAL_AVOIDANCE_ACTIONS, TURN_SPEED, TURN_DURATION, select_marvin_detour,
    select_marvin_escape_action, LOCAL_AVOIDANCE_STRAFE_SPEED_MPS, LOCAL_AVOIDANCE_STRAFE_MAX_SECONDS,
)
from marvin_search_policy import MAX_SCAN_TURNS, SCAN_DIRECTION
from marvin_apriltag_search import (SearchCoverage, SEARCH_SPEED,
    MAX_TURNS_PER_LOCATION, MAX_RELOCATIONS, RELOCATION_SPEED,
    RELOCATION_SECONDS, select_relocation, FULL_SEARCH_MOTION_ENABLED)
from marvin_imu_yaw import ImuYawObserver
from marvin_apriltag_proof import (PROFILE as APRILTAG_PROOF_PROFILE,
    AprilTagSearchProofCompletion, valid_duration as valid_apriltag_proof_duration,
    valid_completion as valid_apriltag_proof_completion, run_search_proof)
from marvin_detour_watchdog import DETOUR_MAX_SECONDS
from marvin_pursuit_state import (
    FIND_CENTER_TOLERANCE_PIXELS,
    VISUAL_READY_TO_ALIGN,
    VISUAL_READY_TO_APPROACH,
    evaluate_marvin_pursuit_state,
)
from config import load_config
from lidar_perception import (
    LidarPerceptionWorker, MAXIMUM_EFFECTIVE_AGE_SECONDS, unavailable_state, read_lidar_state,
)
from robot_bridge.forward_interlock import (
    ForwardMotionInterlock,
    evaluate_lidar_state,
)
from mission_manager import MissionManager
from provider_factory import create_provider
from robot_bridge.client import RobotBridgeClient
from robot_bridge.http_response import (certified_active_lidar_interruption,
    certified_pre_start_stale_refusal, certified_pre_start_collision_refusal,
    certified_pre_start_cache_busy_refusal, completed_response)
from tracking_state import build_tracking_state, empty_tracking_state
from tony2_localization_facade import Tony2LocalizationFacade
from vision_adapter import VisionAdapter
from semantic_vision import SemanticVisionClient
from world_model import WorldModel
from local_reactive_obstacle_avoidance import (
    FORWARD_CLEAR,
    STOP_BLOCKED,
    TURN_LEFT,
    TURN_RIGHT,
    decide_forward_reaction,
)
from local_motion_safety_envelope import (
    EXPECTED_LIDAR_FRAME,
    MINIMUM_VALID_SAMPLES_PER_REQUIRED_SECTOR,
    OCTANT_SECTORS,
    evaluate_local_motion_safety, _distance_to_segment, LOCAL_LIDAR_PROTECTED_RADIUS_M,
)


def _bounded_alignment_number(value, *, maximum):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
        and 0.0 < float(value) <= maximum
    )


def _marvin_alignment_lidar_is_current(value, session):
    return (
        isinstance(value, dict)
        and value.get("available") is True
        and value.get("valid") is True
        and value.get("reason") == "fresh"
        and value.get("producer_session") == session
        and isinstance(value.get("local_motion_geometry"), dict)
        and value["local_motion_geometry"].get("valid") is True
    )


def _marvin_complete_lidar_is_current(value, session):
    """Stopped recovery admits sensing only, never motion."""
    if not _marvin_alignment_lidar_is_current(value, session):
        return False
    age = value.get("effective_age_seconds")
    sectors = value["local_motion_geometry"].get("sectors")
    return (type(age) in (int, float) and math.isfinite(age)
            and 0 <= age <= MAXIMUM_EFFECTIVE_AGE_SECONDS
            and isinstance(sectors, dict) and all(
                isinstance(sectors.get(name), dict)
                and sectors[name].get("available") is True
                and type(sectors[name].get("valid_sample_count")) is int
                and sectors[name]["valid_sample_count"] >= MINIMUM_VALID_SAMPLES_PER_REQUIRED_SECTOR
                for name, _, _ in OCTANT_SECTORS))


def _marvin_native_lidar_identity(snapshot):
    native = snapshot.get("bridge_scan_identity") if isinstance(snapshot, dict) else None
    if (isinstance(native, dict) and isinstance(native.get("producer_session"), str)
            and 0 < len(native["producer_session"]) <= 64
            and all(type(native.get(k)) is int and 0 < native[k] < 2**64
                    for k in ("acquisition_sequence", "source_stamp_ns"))):
        return {k: native[k] for k in ("producer_session", "acquisition_sequence", "source_stamp_ns")}
    return None


@dataclass
class _MarvinLiveProofOwner:
    """Exclusive proof lease, never a MissionManager mission."""
    mission_id: str  # Diagnostic correlation ID used by the shared loop.
    generation: int
    thread_id: int
    dispatch_opportunities: int = 0


@dataclass(frozen=True)
class _MarvinLiveProofContinuation:
    """Process-local planning checkpoint; contains no dispatch authority.

    Old geometry is comparison history only. Rearm discards the visual episode;
    the next invocation reacquires semantic identity without resetting planning.
    """
    generation: int
    producer_session: str
    avoidance: dict
    previous_selection: Optional[dict]
    previous_clearances: Optional[dict]
    avoidance_history: list
    avoidance_lidar_refresh_history: list
    action_history: list
    last_action_state: str
    previous_stamp: int
    camera_floor_stamp: int
    action_finished_monotonic_seconds: float
    action_lidar_evidence: tuple
    post_lidar_sequence: int
    identity_source_frame_stamp_ns: int
    acquired: bool
    search_turns: int
    reacquisition_attempts: int
    consecutive_reacquisition_failures: int
    range_association: dict
    completion: dict
    detour_context: DetourContext = DetourContext()


@dataclass(frozen=True)
class _MarvinLiveProofReverify:
    """Retry freshness only; never changes the sealed completion certificate."""
    checkpoint_digest: str
    camera_floor_stamp: int
    lidar_sequence: int


def _marvin_proof_selection_history(selection):
    """Retain selector inputs, never old permission, options or JIT results."""
    if selection is None:
        return None
    return copy.deepcopy({key: selection[key] for key in (
        "action_type", "direction", "route", "left_clearance_m", "right_clearance_m",
        "ineffective_action_types", "first_post_action_bypass_progress",
        "post_bypass_lateral_recovery_used", "post_bypass_lateral_recovery_selected",
        "first_post_action_lateral_recovery_progress",
        "first_post_action_strafe_progress",
        "bypass_handoff_from_strafe",
        "bypass_episode", "bypass_step_completion", "bypass_step_outcome",
        "stationary_lateral_reconsidered",
    ) if key in selection})


def _marvin_proof_checkpoint_digest(checkpoint):
    return hashlib.sha256(json.dumps(asdict(checkpoint), sort_keys=True,
        allow_nan=False, separators=(",", ":")).encode()).hexdigest()


def _forward_arc_point_distance(x, y, speed, yaw, seconds):
    """Exact point-to-centreline distance for a forward constant-twist arc.

    Matches the existing native guard geometry, including both endpoints.
    Used only to wake stationary recovery; it grants no command authority.
    """
    theta = yaw * seconds
    if theta == 0.0:
        ex = speed * seconds
        t = max(0.0, min(1.0, x / ex)) if ex else 0.0
        return math.hypot(x - t * ex, y)
    ex = speed * seconds * math.sin(theta) / theta
    ey = speed * seconds * 2.0 * math.sin(theta / 2.0) ** 2 / theta
    distance = min(math.hypot(x, y), math.hypot(x - ex, y - ey))
    curvature = yaw / speed
    angle = math.atan2(curvature * x, 1.0 - curvature * y)
    if min(0.0, theta) <= angle <= max(0.0, theta):
        radial = abs(curvature * (x*x + y*y) - 2.0*y) / (
            math.hypot(curvature*x, 1.0-curvature*y) + 1.0)
        distance = min(distance, radial)
    return distance


class CognitiveRuntime:
    """
    Persistent cognitive runtime for Mini Pupper 2.

    This class owns the long-lived instances of:

        Provider
        MissionManager
        WorldModel
        VisionAdapter
        RobotBridgeClient
        BehaviorManager

    Mission submission and mission execution remain separate operations.

    The runtime executes one active mission at a time. When that mission
    finishes, MissionManager automatically activates the next queued mission.
    """

    LOOP_INTERVAL_SECONDS = 0.03
    FIND_MARVIN_AUTONOMOUS_MAX_ACTIONS = 6
    FIND_MARVIN_MAX_EPISODES = 4
    FIND_MARVIN_SCAN_MAX_EPISODES = 6
    MARVIN_APRILTAG_SEARCH_TIMEOUT_SECONDS = 360.0
    MARVIN_APRILTAG_APPROACH_TIMEOUT_SECONDS = 300.0
    MARVIN_APRILTAG_MISSION_TIMEOUT_SECONDS = 660.0
    MARVIN_APRILTAG_SLOW_SEARCH_TURN_SPEED = 0.60  # 25% below the initial 0.80.
    MAX_CONSECUTIVE_MARVIN_REACQUISITION_FAILURES = 3
    # One recovery per existing full-search turn allowance is a secondary
    # mission bound; successes reset failures, but cannot recover forever.
    MAX_MARVIN_REACQUISITION_EPISODES = MAX_SCAN_TURNS
    MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES = 3
    MAX_LOCAL_AVOIDANCE_ACTIONS = MAX_LOCAL_AVOIDANCE_ACTIONS
    MARVIN_MOTION_OBSERVATION_MAX_AGE_SECONDS = 1.0
    # LD06 acquisition polls every 0.08 s with a 0.25 s request deadline.
    # Allow two freshness windows for a new publication, without relaxing age.
    MARVIN_NEW_LIDAR_TIMEOUT_SECONDS = 2 * MAXIMUM_EFFECTIVE_AGE_SECONDS
    MARVIN_NEW_LIDAR_POLL_SECONDS = LOCAL_AVOIDANCE_LIDAR_POLL_INTERVAL_SECONDS
    MARVIN_BLOCKED_WAIT_MAX_RECHECKS = MAX_RECHECKS
    MARVIN_BLOCKED_WAIT_MAX_SECONDS = MAX_STATIONARY_SECONDS
    MAX_ACTIVE_LOCALIZATION_TURNS = 6
    ACTIVE_LOCALIZATION_TURN_SPEED = 0.25
    ACTIVE_LOCALIZATION_TURN_DURATION = 0.50
    MAX_LOCAL_REACTIVE_ACTIONS_PER_STEP = 1
    MAX_REACTIVE_STEPS = 4

    def __init__(
        self,
        provider=None,
        mission_manager=None,
        world_model=None,
        vision_adapter=None,
        robot_client=None,
        behavior_manager=None,
        loop_interval=None,
        lidar_worker_factory=None,
        semantic_vision=None,
        localization_facade=None,
        marvin_camera_model=None,
    ):
        self._find_marvin_fleet = None
        self.config = None
        # Default-off diagnostics never control motion or change constructor API.
        self._marvin_navigation_shadow = None
        self._marvin_navigation_shadow_service = None
        self._marvin_navigation_shadow_startup_error = None
        self._marvin_navigation_shadow_mission_id = None
        self._marvin_navigation_shadow_geometry = None

        if provider is None:
            self.config = load_config()
            provider = create_provider(self.config)

        self.provider = provider
        self.mission_manager = mission_manager or MissionManager()
        self.world_model = world_model or WorldModel()

        self.vision_adapter = vision_adapter or VisionAdapter(
            world_model=self.world_model,
        )

        if semantic_vision is None and self.config is not None:
            semantic_vision = SemanticVisionClient.from_config(self.config)

        self.robot_client = robot_client or RobotBridgeClient(
            timeout=15.0,
        )
        self.localization_facade = (
            localization_facade or Tony2LocalizationFacade()
        )

        self.behavior_manager = behavior_manager or BehaviorManager(
            robot_client=self.robot_client,
            vision_adapter=self.vision_adapter,
            world_model=self.world_model,
            semantic_vision=semantic_vision,
        )
        if (self._marvin_navigation_shadow is None
                and os.getenv("MARVIN_NAVIGATION_SHADOW_ENABLED", "").strip().lower() == "true"):
            self._initialize_marvin_navigation_shadow()
        # Measured camera intrinsics/extrinsics only; absence blocks V2 approach.
        # See marvin_lidar_standoff.py for the calibration JSON fields.
        if marvin_camera_model is None:
            try:
                marvin_camera_model = json.loads(os.getenv("MARVIN_CAMERA_LIDAR_CALIBRATION", "null"))
            except (ValueError, TypeError):
                marvin_camera_model = {}
        self.marvin_camera_model = marvin_camera_model
        self._marvin_last_action_lidar_evidence = None
        self.marvin_progress_diagnostics = MarvinProgressDiagnostics()
        self.marvin_search_yaw = ImuYawObserver()
        self.behavior_manager.marvin_camera_clock_evidence = self._marvin_camera_clock_evidence
        self.behavior_manager.marvin_command_diagnostic_callback = (
            lambda *args: self._retain_marvin_diagnostic("command_event", *args)
        )
        self.behavior_manager.marvin_perception_diagnostic_callback = (
            lambda *args: self._retain_marvin_diagnostic("perception_event", *args)
        )

        self.loop_interval = (
            float(loop_interval)
            if loop_interval is not None
            else self.LOOP_INTERVAL_SECONDS
        )

        self.running = False
        self.started_at = None
        self.last_result: Optional[Dict[str, Any]] = None
        self.last_error: Optional[str] = None
        # One startup check also covers historical inhibition surviving a Runtime
        # restart. A Bridge restart starts inhibited until this real zero proof.
        self._stationary_recovery_pending = {'mayday','jackie'}
        self._next_stationary_recovery = 0.
        self.tracking_state: Dict[str, Any] = empty_tracking_state()
        self._state_lock = threading.RLock()
        # Alignment authorization is observation-scoped: a strict V2 tracker
        # frame may admit at most one physical turn, never one per process.
        self._marvin_alignment_observation = None
        self._marvin_alignment_consensus = []
        self._marvin_alignment_geometry_history = []
        self._marvin_alignment_consumed_source_frame_stamps = set()
        self._marvin_approach_step_consumed = False
        self._marvin_autonomous_run_consumed = False
        self._marvin_live_proof_consumed = False
        self._marvin_live_proof_owner = None
        self._marvin_live_proof_state = "UNINITIALIZED"
        self._marvin_live_proof_continuation = None
        self._marvin_live_proof_checkpoint_digest = None
        self._marvin_live_proof_reverify = None
        self._marvin_live_proof_reverify_digest = None
        self._marvin_live_proof_invalidation_reason = None
        self._marvin_controller_lock = threading.RLock()
        self._active_localization_lock = threading.Lock()
        self._local_reactive_step_lock = threading.Lock()
        self._bounded_local_reactive_avoidance_lock = threading.Lock()
        # This lock serializes only high-level routing.  Lower coordinators
        # retain their own ownership locks while they perform physical work.
        self._local_progress_with_avoidance_lock = threading.Lock()
        self._physical_action_lock = threading.Lock()
        self._last_runtime_state = None
        self._control_generation = 0
        self._behavior_execution_generation = None
        self._behavior_execution_thread_id = None
        self._find_object_progress_context = threading.local()
        self._find_marvin_progress_context = threading.local()
        self._lidar_lifecycle_lock = threading.RLock()
        self._lidar_started = False
        self._lidar_stopped = False
        self._lidar_error = None
        self.lidar_worker = None
        self.forward_interlock = None
        self.behavior_manager.tracking_state_callback = (
            self._publish_behavior_tracking
        )
        self.behavior_manager.execution_authorization_provider = (
            self._behavior_execution_is_current
        )
        self.behavior_manager.local_progress_with_avoidance_handler = (
            self._run_find_object_local_progress
        )
        self.behavior_manager.marvin_local_progress_with_avoidance_handler = (
            self._run_find_marvin_local_progress
        )
        try:
            factory = lidar_worker_factory or LidarPerceptionWorker
            worker_options = {"base_url": getattr(self.robot_client, "base_url", None)}
            if lidar_worker_factory is None:
                # Same existing GET/timeout, with passive diagnostic timestamps.
                worker_options["fetch"] = self._fetch_lidar_with_imu_clock
                robot=getattr(self,'robot_id',None)
                from cooperative_camera_lidar import load_policy
                if robot=='jackie' or (robot=='mayday' and load_policy(primary_arrival=True,
                        follower=robot,leader='jackie') is not None):
                    worker_options['source_verifier'] = self._verify_robot_lidar_source
                    worker_options['source_robot'] = robot
            self.lidar_worker = factory(self.world_model, **worker_options)
            try:
                self.lidar_worker.diagnostic_sample_callback = lambda sample: self._retain_marvin_diagnostic("record_lidar", sample)
            except Exception:
                pass  # Optional retention cannot disable the safety producer.
            self.forward_interlock = ForwardMotionInterlock(
                self.world_model.get_lidar_obstacles,
                expected_session=self.lidar_worker.session,
                stop_callback=self.robot_client.stop,
                bridge_guarded_bounded=type(self.robot_client) is RobotBridgeClient,
            )
            self.behavior_manager.lidar_session_provider = (
                lambda: self.lidar_worker.session
            )
            configure = getattr(self.robot_client, "configure_forward_interlock", None)
            if callable(configure):
                configure(self.forward_interlock)
        except Exception as exc:
            self._lidar_error = str(exc)
            try:
                self.world_model.publish_lidar_obstacles(unavailable_state("worker_creation_failed"))
            except Exception:
                pass

    def _verify_robot_lidar_source(self):
        """One bounded read on a new scan source, never motion/renewal authority.

        Scan intake already owns its robot-specific route. Verify that route's
        current native identity while stopped; camera domain/publisher identity
        is checked independently by the existing camera reader at arrival use.
        """
        from lidar_perception import REQUEST_TIMEOUT_SECONDS
        from robot_bridge.status_observation import validate
        robot=getattr(self,'robot_id',None);domain=42 if robot=='mayday'else 43
        if (robot not in ('mayday','jackie')
                or self.robot_config.get('domain_id') != domain
                or self.robot_config.get('bridge_url', '').rstrip('/') != self.robot_client.base_url.rstrip('/')):
            raise ValueError('lidar_source_robot_route_mismatch')
        client = RobotBridgeClient(base_url=self.robot_client.base_url, timeout=REQUEST_TIMEOUT_SECONDS)
        status = client.find_marvin_status()
        received = time.monotonic()
        native = status.get('guarded_controller') or {}
        if (not validate(status, now=received)[0]
                or ('robot_id'in status and status['robot_id']!=robot)
                or robot=='jackie'and status.get('robot_id')!=robot
                or status.get('service') != 'mini_pupper_robot_bridge'
                or status.get('controller') != '/quadruped_controller_node'
                or status.get('status') != 'READY' or status.get('ros_ready') is not True
                or native.get('gait_zero') is not True or native.get('last_request_accepted') is not True
                or any(native.get(k) is not False for k in ('active', 'command_pending', 'admission_quarantined'))
                or any(native.get(k) != 0 for k in ('linear_x', 'linear_y', 'angular_z'))
                or status.get('motion', {}).get('streaming') is not False):
            raise ValueError('lidar_source_stationary_identity_unverified')
        return dict(robot_id=robot, domain_id=domain,
            controller_session=native['controller_session'], bridge_epoch=native['bridge_epoch'],
            boot_id=(status.get('ownership_admission') or {}).get('boot_id'),
            verified_monotonic=received, native_evaluated_ns=native['evaluated_ns'])

    def _marvin_camera_clock_evidence(self):
        """Reuse independently bounded clock evidence from existing telemetry GETs."""
        proof = self.marvin_search_yaw.clock.snapshot(time.monotonic())
        expected = getattr(self.robot_client, 'base_url', '').rstrip('/') + '/telemetry/lidar'
        source = proof.get('source')
        if (getattr(self, 'robot_id', 'mayday') not in ('mayday','jackie', None)
                or not isinstance(source, (tuple, list)) or len(source) != 3
                or source[0] != expected or source[2] != getattr(self.lidar_worker, 'session', None)):
            return dict(ready=False, reason='camera_clock_source_binding_invalid')
        robot=getattr(self,'robot_id','mayday')or'mayday'
        return dict(proof, robot_id=robot, domain_id=42 if robot=='mayday'else 43)

    def _fetch_lidar_with_imu_clock(self):
        """Reuse one existing telemetry response; diagnostics cannot affect LiDAR.

        No additional request/thread, and the response/exception is passed back
        unchanged to the existing perception worker. No collision data enters
        yaw integration or movement authorization.
        """
        from lidar_perception import REQUEST_TIMEOUT_SECONDS
        client = RobotBridgeClient(base_url=getattr(self.robot_client, "base_url", None),
                                   timeout=REQUEST_TIMEOUT_SECONDS)
        started_mono, started_wall = time.monotonic(), time.time_ns()
        payload = client._request("GET", "/telemetry/lidar")
        ended_wall, ended_mono = time.time_ns(), time.monotonic()
        try:
            self.marvin_search_yaw.record_telemetry_clock(payload,
                endpoint=client.base_url.rstrip('/')+"/telemetry/lidar",
                worker_session=self.lidar_worker.session,
                sent_wall_ns=started_wall, received_wall_ns=ended_wall,
                sent_monotonic=started_mono, received_monotonic=ended_mono)
        except Exception:
            pass  # Optional diagnostics cannot affect the telemetry producer.
        return payload

    def _retain_marvin_diagnostic(self, method, *args, **kwargs):
        """Diagnostics have no return path into control or safety admission."""
        try:
            return getattr(self.marvin_progress_diagnostics, method)(*args, **kwargs)
        except Exception:
            return None

    def _emit_marvin_navigation_shadow(self, kind, **payload):
        """Capture only. STOP/safety results and return values are untouched."""
        if getattr(self, "_marvin_navigation_shadow", None) is None:
            return
        try:
            from marvin_navigation_instrumentation import passive_capture
            passive_capture(self._marvin_navigation_shadow, kind,
                mission_id=payload.pop("mission_id", self._marvin_navigation_shadow_mission_id),
                event_time=time.monotonic(), provenance="CURRENT_RUNTIME_PRODUCER_BOUNDARY",
                payload=payload)
        except Exception:
            pass  # Diagnostic failure has no path into control.

    def _initialize_marvin_navigation_shadow(self):
        """Opt-in startup is diagnostic only; even initialization failure is local."""
        try:
            from marvin_navigation_shadow_runtime import from_environment
            self._marvin_navigation_shadow_service = from_environment()
            if self._marvin_navigation_shadow_service is not None:
                self._marvin_navigation_shadow = self._marvin_navigation_shadow_service.buffer
                self.behavior_manager._marvin_shadow_capture_enabled = True
            else:
                self._marvin_navigation_shadow_startup_error = "INVALID_SHADOW_CONFIGURATION"
        except Exception as exc:
            self._marvin_navigation_shadow = None
            self._stop_marvin_navigation_shadow()  # Request only; startup failure is diagnostic.
            self._marvin_navigation_shadow_service = None
            self._marvin_navigation_shadow_startup_error = type(exc).__name__

    def _marvin_navigation_shadow_health(self):
        try:
            service = getattr(self, "_marvin_navigation_shadow_service", None)
            if service is not None:
                return service.status()
        except Exception:
            return {"enabled": False}
        return {"enabled": False}

    def _stop_marvin_navigation_shadow(self, *, join=False):
        try:
            service = getattr(self, "_marvin_navigation_shadow_service", None)
            if service is not None:
                if join:
                    service.shutdown()
                else:
                    service.request_shutdown()
        except Exception:
            pass

    def _start_lidar(self):
        with self._lidar_lifecycle_lock:
            if self._lidar_started or self._lidar_stopped or self.lidar_worker is None:
                return
            self._lidar_started = True
            try:
                self.lidar_worker.start()
            except Exception as exc:
                self._lidar_error = str(exc)
                self._stop_lidar()

    def _publish_behavior_tracking(self, result):
        """Publish in-progress visual behavior telemetry safely.

        BehaviorManager calls this only for transient FIND_OBJECT states.
        The execution generation check prevents a late callback from
        overwriting an operator STOP state.
        """
        with self._state_lock:
            if (
                self._behavior_execution_generation is None
                or self._behavior_execution_generation != self._control_generation
            ):
                return
            self.tracking_state = build_tracking_state(
                result,
                previous=self.tracking_state,
            )

    def _behavior_execution_is_current(self):
        """Report whether the active behavior generation is still valid."""
        with self._state_lock:
            return (
                self._behavior_execution_generation is not None
                and self._behavior_execution_generation
                == self._control_generation
            )

    def build_find_marvin_controller_state(self, *, require_fresh_gemini=False):
        """Return one fresh Marvin controller evidence bundle without action."""
        builder = getattr(
            self.behavior_manager,
            "build_find_marvin_controller_state",
            None,
        )
        if not callable(builder):
            raise RuntimeError("find_marvin_state_provider_unavailable")
        if require_fresh_gemini:
            return builder(require_fresh_gemini=True)
        return builder()

    def dry_run_find_marvin_controller(self, *, execute=False):
        """Evaluate one Find-Marvin controller decision with action disabled."""
        if execute is not False:
            return {
                "ok": False,
                "target": "marvin",
                "execution_authorized": False,
                "motion_executed": False,
                "reason": "find_marvin_execution_not_authorized",
            }
        controller = getattr(
            self.behavior_manager,
            "execute_find_marvin_controller",
            None,
        )
        if not callable(controller):
            return {
                "ok": False,
                "target": "marvin",
                "execution_authorized": False,
                "motion_executed": False,
                "reason": "find_marvin_controller_unavailable",
            }
        try:
            result = controller(
                self.build_find_marvin_controller_state,
                max_actions=1,
                dry_run=True,
            )
        except Exception as exc:
            return {
                "ok": False,
                "target": "marvin",
                "execution_authorized": False,
                "motion_executed": False,
                "reason": "find_marvin_dry_run_exception",
                "error": str(exc),
                "error_type": type(exc).__name__,
            }
        if not isinstance(result, dict):
            return {
                "ok": False,
                "target": "marvin",
                "execution_authorized": False,
                "motion_executed": False,
                "reason": "find_marvin_dry_run_result_malformed",
            }
        history = result.get("history")
        latest = history[-1] if isinstance(history, list) and history else {}
        return dict(
            result,
            target="marvin",
            controller_ready=result.get("ok") is True,
            pursuit_state=(
                latest.get("pursuit_state")
                if isinstance(latest, dict) else None
            ),
            next_route=result.get("next_route", "none"),
            execution_authorized=False,
            motion_executed=False,
        )

    def _observe_cooperative_apriltag(self, mission, current, *, source_floor=None,
                                     allow_tracker_continuity=False, camera_deadline=None):
        """Join response-gate expiry to the existing stopped fresh-acquisition path."""
        behavior = self.behavior_manager
        window = behavior.MARVIN_POST_TURN_FRAME_TIMEOUT_SECONDS
        run = getattr(self, 'cooperative_run', lambda: None)()
        if (mission.robot_id == 'mayday' and run is not None
                and getattr(behavior, 'cooperative_camera_acquisition', False)
                and type(source_floor) is int
                and getattr(behavior, '_marvin_apriltag_stopped_at', None) is not None
                and current() and run.motion_authorized(mission.robot_id)
                and type(camera_deadline) in (int, float) and math.isfinite(camera_deadline)):
            # Waiting for delivery/clock proof does not authorize motion. Reuse
            # the real owned STOP before allowing two original sensing windows;
            # the unchanged outer mission/approach deadline still caps the wait.
            stopper = getattr(self, '_marvin_cooperative_final_stop', None)
            proof = stopper() if callable(stopper) else {}
            certificate = proof.get('stop_certificate') or {}
            if (proof.get('ok') is not True or proof.get('native_operation') != 'STOP'
                    or proof.get('robot_id') != mission.robot_id
                    or proof.get('child_mission_id') != mission.mission_id
                    or proof.get('parent_mission_id') != mission.parent_mission_id
                    or certificate.get('last_operation') != 3
                    or not self._marvin_interruption_stationary(
                        proof.get('bridge_after_stop') or {}, certificate)):
                return dict(ok=False, identity_confirmed=False,
                    reason='find_marvin_dispatch_reverify_stop_unverified')
            window *= 2
        deadline = time.monotonic() + window
        if camera_deadline is not None:
            deadline = min(deadline, camera_deadline)
        value = (self.observe_find_marvin_v2() if source_floor is None else
            self._observe_find_marvin_v2(reacquisition_source_floor=source_floor,
                allow_tracker_continuity=allow_tracker_continuity, camera_deadline=deadline,
                cooperative_recovery_deadline=camera_deadline))
        attempts = 0
        def authorized():
            return bool(current() and run is not None and run.motion_authorized(mission.robot_id))
        while (mission.robot_id == 'mayday' and getattr(behavior, 'cooperative_camera_acquisition', False)
                and value.get('reason') == 'find_marvin_v2_fresh_identity_required'
                and value.get('identity_source') == TAG_SOURCE
                and isinstance(value.get('apriltag'), dict)
                and value['apriltag'].get('source_freshness_required') is True
                and tag_identity_valid(value, now=value.get('received_monotonic_seconds'))
                and any(not tag_frame_current(t) for t in value.get('apriltag_support', []))):
            # This image once qualified but has expired. It never authorizes a
            # motion step, resets a mission budget, or consumes a source stamp.
            if (not authorized() or time.monotonic() >= deadline
                    or attempts >= self.MAX_CONSECUTIVE_MARVIN_REACQUISITION_FAILURES):
                return value
            stopper = getattr(self, '_marvin_cooperative_final_stop', None)
            proof = stopper() if callable(stopper) else {}
            certificate = proof.get('stop_certificate') or {}
            if (proof.get('ok') is not True or proof.get('native_operation') != 'STOP'
                    or proof.get('robot_id') != mission.robot_id
                    or proof.get('child_mission_id') != mission.mission_id
                    or proof.get('parent_mission_id') != mission.parent_mission_id
                    or certificate.get('last_operation') != 3
                    or not self._marvin_interruption_stationary(
                        proof.get('bridge_after_stop') or {}, certificate)):
                return dict(value, reason='find_marvin_dispatch_reverify_stop_unverified')
            if not authorized() or time.monotonic() >= deadline:
                return value
            attempts += 1
            floor = value['source_frame_stamp_ns']
            self._reset_marvin_alignment_consensus()
            behavior.mark_strict_v2_action_stopped(floor, time.monotonic())
            self._retain_marvin_diagnostic('record_evidence', 'cooperative_preparation_camera_expired',
                dict(retired_source_frame_stamp_ns=floor, attempts=attempts,
                    acquisition_deadline_monotonic_seconds=deadline, movement_retried=False))
            value = self._observe_find_marvin_v2(reacquisition_source_floor=floor,
                camera_deadline=deadline)
        return value

    def observe_find_marvin_v2(self):
        # Diagnostics must not supersede a mission-owned observation.
        lock = getattr(self, "_marvin_controller_lock", None)
        if lock is not None and not lock.acquire(blocking=False):
            return {"ok": False, "read_only": True, "executed": False,
                    "reason": "find_marvin_controller_owned"}
        try:
            return self._observe_find_marvin_v2()
        finally:
            if lock is not None:
                lock.release()

    def _observe_find_marvin_v2(self, *, reacquisition_source_floor=None,
                                allow_tracker_continuity=False, camera_deadline=None,
                                cooperative_recovery_deadline=None):
        """Return one strict V2 decision without controller or motion side effects."""
        base = {
            "ok": False,
            "read_only": True,
            "authoritative": False,
            "executed": False,
            "fresh_gemini_required": True,
            "session_continuity_used": False,
            "identity_confirmed": False,
            "identity_source": None,
            "proposal_label": None,
            "proposal_confidence": None,
            "opencv_tracker": None,
            "strict_tracker_episode": None,
            "controller": {
                "state": "INSUFFICIENT_EVIDENCE",
                "decision": "REVERIFY_REQUIRED",
                "reason": None,
                "center_tolerance_pixels": FIND_CENTER_TOLERANCE_PIXELS,
            },
        }
        # A V2 observation supersedes any prior alignment authorization even
        # when it is non-authorizing or fails closed.  This prevents a later
        # POST from using an older strict frame after the current scene has
        # changed.  A qualifying observation is installed below only after
        # the current V2 result has been evaluated.
        with self._state_lock:
            self._marvin_alignment_observation = None
        observer = getattr(self.behavior_manager, "observe_find_marvin_v2", None)
        if not callable(observer):
            self._reset_marvin_alignment_consensus()
            return dict(base, reason="find_marvin_v2_observer_unavailable")
        try:
            if reacquisition_source_floor is None:
                evidence = observer()
            else:
                evidence = self.behavior_manager.reacquire_find_marvin_v2(
                    minimum_source_frame_stamp_ns=reacquisition_source_floor,
                    **({"allow_tracker_continuity": True} if allow_tracker_continuity else {}),
                    **({"camera_deadline": camera_deadline} if camera_deadline is not None else {}),
                )
        except Exception as exc:
            self._reset_marvin_alignment_consensus()
            failure = dict(base, reason="find_marvin_v2_observation_failed",
                           error=str(exc), error_type=type(exc).__name__)
            if (getattr(self.behavior_manager, "_marvin_target_mode", "gemini") == "apriltag"
                    and isinstance(exc, ValueError) and str(exc) == "apriltag_new_camera_frame_timeout"):
                failure.update(target_mode="apriltag", fresh_gemini_required=False,
                    perception_reason="apriltag_detection_unverified", reason="apriltag_detection_unverified")
            return failure
        if not isinstance(evidence, dict):
            self._reset_marvin_alignment_consensus()
            return dict(base, reason="find_marvin_v2_observation_malformed")
        preview = evidence.get("preview_result")
        if not isinstance(preview, dict):
            self._reset_marvin_alignment_consensus()
            return dict(base, reason="find_marvin_v2_preview_malformed")
        tracker = preview.get("opencv_tracker")
        identity_source = preview.get("identity_source")
        common = dict(
            # Tony2 process-relative diagnostic, not a portable timestamp.
            received_monotonic_seconds=(tracker.get("received_monotonic_seconds")
                if isinstance(tracker, dict) and tracker.get("active") is True
                else preview.get("received_monotonic_seconds")),
            received_monotonic_clock="local_process_relative",
            target_mode=preview.get("target_mode", "gemini"),
            apriltag=preview.get("apriltag"), apriltag_support=preview.get("apriltag_support"),
            apriltag_pair_reacquired=preview.get("apriltag_pair_reacquired") is True,
            camera_acquisition_failure=preview.get("camera_acquisition_failure"),
            source_frame_stamp_ns=(tracker.get("source_frame_stamp_ns")
                                   if isinstance(tracker, dict) and tracker.get("active") is True
                                   else preview.get("source_frame_stamp_ns")),
            target_found=preview.get("target_found") is True,
            target_absence_confirmed=preview.get("target_absence_confirmed") is True,
            perception_reason=preview.get("reason"),
            identity_confirmed=preview.get("identity_confirmed") is True,
            identity_source=identity_source,
            identity_source_frame_stamp_ns=preview.get("identity_source_frame_stamp_ns"),
            proposal_label=preview.get("proposal_label"),
            proposal_confidence=preview.get("proposal_confidence"),
            opencv_tracker=dict(tracker) if isinstance(tracker, dict) else None,
            strict_tracker_episode=(
                dict(preview["strict_tracker_episode"])
                if isinstance(preview.get("strict_tracker_episode"), dict)
                else None
            ),
            session_continuity_used=(identity_source == "marvin_session_continuity"),
            marvin_tracking_episode=preview.get("marvin_tracking_episode"),
            post_action_tracker_diagnostics=preview.get("post_action_tracker_diagnostics"),
            semantic_gap_tracker_continuity=preview.get("semantic_gap_tracker_continuity"),
            identity_selection=(dict(preview["identity_selection"])
                if isinstance(preview.get("identity_selection"), dict) else None),
        )
        post_action_continuity = (
            preview.get("post_action_tracker_continuity") is True
            and identity_source == "marvin_locked_tracker_continuity"
        )
        if preview.get("target_mode") == "apriltag":
            common["fresh_gemini_required"] = False
        if isinstance(common["semantic_gap_tracker_continuity"], dict):
            common["fresh_gemini_required"] = False
        if post_action_continuity:
            common["fresh_gemini_required"] = False
            common["post_action_tracker_continuity"] = True
            common["post_action_source_frame_stamp_ns"] = preview.get(
                "post_action_source_frame_stamp_ns"
            )
        # V2 verification is deliberately repeated here as a response gate:
        # generic Gemini proposal labels are accepted, continuity is not.
        verifier = getattr(self.behavior_manager, "_marvin_v2_preview_is_verified", None)
        verified = callable(verifier) and verifier(preview) is True
        if not verified:
            self._reset_marvin_alignment_consensus()
            return dict(base, **common, reason="find_marvin_v2_fresh_identity_required",
                        controller=dict(base["controller"], state="SEARCHING",
                                        decision="REVERIFY_REQUIRED",
                                        reason="find_marvin_v2_fresh_identity_required"))
        pursuit = evaluate_marvin_pursuit_state(
            preview, evidence.get("target_lock_result"),
            evidence.get("target_lock_snapshot"),
            selected_identity_id=evidence.get("selected_identity_id"),
            identity_evidence=evidence.get("identity_evidence"),
            bridge_result=evidence.get("bridge_result"),
        )
        state = pursuit.get("state", "INSUFFICIENT_EVIDENCE") if isinstance(pursuit, dict) else "INSUFFICIENT_EVIDENCE"
        reason = pursuit.get("reason") if isinstance(pursuit, dict) else "pursuit_result_malformed"
        visual_arrival = evaluate_marvin_pursuit_arrival(preview)
        arrival = {"ok": False, "arrived_at_marvin": False,
                   "authority": "visual_tracking", "reason": "marvin_not_centered"}
        if visual_arrival.get("candidate"):
            # A camera candidate stops pursuit for bounded confirmation; no
            # LiDAR planning read can veto or authorize this completion path.
            state, decision = "VISUAL_ARRIVAL_PENDING", "STOP"
            reason = visual_arrival["reason"]
            arrival = dict(ok=True, authority="visual_tracking", arrived_at_marvin=False,
                reason=reason, motion_authorized=False)
        elif preview.get("target_mode") == "apriltag" and state in {VISUAL_READY_TO_ALIGN, VISUAL_READY_TO_APPROACH}:
            arrival = dict(ok=True, authority="visual_tracking", arrived_at_marvin=False,
                motion_safety_authority="robot_bridge", motion_authorized=False)
            error = tracker["center_x"] - tracker["image_width"] / 2
            decision = ("TURN_LEFT" if error < 0 else "TURN_RIGHT") if state == VISUAL_READY_TO_ALIGN else "FORWARD"
        elif state == VISUAL_READY_TO_ALIGN:
            # Camera bearing selects alignment; LiDAR gates motion independently.
            arrival = dict(self._marvin_v2_motion_clearance(tracker),
                           arrived_at_marvin=False)  # Centering is mandatory even at close range.
            error = pursuit.get("horizontal_error")
            decision = "TURN_LEFT" if error < 0 else "TURN_RIGHT" if error > 0 else "BLOCKED"
        elif state == VISUAL_READY_TO_APPROACH:
            arrival = self._marvin_v2_motion_clearance(tracker)
            reason = arrival["reason"]
            if visual_arrival.get("calibration_verified") is True and visual_arrival.get("arrived_at_marvin") is True:
                arrival = dict(arrival, ok=True, arrived_at_marvin=True, visual_arrival=visual_arrival)
                state, decision = "ARRIVED", "ARRIVED"
            elif arrival.get("ok") is not True:
                state, decision = "BLOCKED", "BLOCKED"
            elif arrival.get("direct_path_blocked") is True or arrival.get("route_to_marvin_obstructed") is True:
                decision = "AVOID"
            else:
                decision = "FORWARD"
        elif state == "SEARCHING":
            decision = "SEARCH"
        else:
            decision = "BLOCKED"
        result = dict(base, **common, ok=True, reason=reason,
                      controller={"state": state, "decision": decision,
                                  "reason": reason,
                                  "distance_state": ("ARRIVED" if decision == "ARRIVED" else
                                                     "APPROACH" if decision == "FORWARD" else "UNKNOWN"),
                                  "center_tolerance_pixels": FIND_CENTER_TOLERANCE_PIXELS},
                      arrival=arrival, visual_arrival=visual_arrival)
        result.update({key: arrival.get(key) for key in (
            "nearest_forward_obstacle_distance_m", "candidate_target_return_distance_m",
            "verified_marvin_distance_m", "target_range_association_trusted",
            "target_range_association_reason", "direct_path_blocked", "route_to_marvin_obstructed",
            "blocking_obstacle_distance_m", "blocking_obstacle_bearing_deg",
            "blocking_obstacle_x_m", "blocking_obstacle_y_m")})
        if decision == "AVOID":
            result["controller"]["path_state"] = "DIRECT_PATH_BLOCKED"
        geometry_continuity = self._update_marvin_alignment_geometry_continuity(
            result, tracker, state, decision,
        )
        result["geometry_continuity"] = geometry_continuity
        # A current strict tracker observation authorizes at most one bounded
        # action.  The former three-observation turn consensus made normal
        # closed-loop pursuit brittle: one transient tracker-quality miss
        # discarded otherwise current Marvin evidence.  Geometry continuity
        # still gates turns, while a centered strict observation independently
        # authorizes one guarded forward step.  In both cases the exact source
        # stamp is consumed before physical dispatch below.
        action_observation = None
        if geometry_continuity["accepted"] is True:
            action_observation = self._marvin_v2_action_observation(
                result, tracker, state, decision,
            )
        elif state == VISUAL_READY_TO_APPROACH and decision in {"FORWARD", "AVOID"}:
            action_observation = self._marvin_v2_action_observation(
                result, tracker, state, decision,
            )
        with self._state_lock:
            self._marvin_alignment_consensus = []
            self._marvin_alignment_observation = action_observation
        return result

    def _marvin_visible_center_tolerance(self, image_width, target_mode):
        # Cooperative AprilTag pursuit reuses the existing alignment tolerance.
        # Its former 60%-wide forward band let a visible target drift out of
        # view before recentering. Solo/non-tag pursuit keeps its existing band.
        if target_mode == "apriltag" and callable(getattr(self, "_marvin_verified_acquisition", None)):
            return FIND_CENTER_TOLERANCE_PIXELS
        return .30 * image_width

    def _prefer_visible_marvin_forward(self, observation):
        """Keep solo forward preference; recenter cooperative AprilTag pursuit."""
        controller = observation.get("controller") or {}
        original_state, original_decision = controller.get("state"), controller.get("decision")
        if original_state not in {VISUAL_READY_TO_ALIGN, VISUAL_READY_TO_APPROACH}:
            return observation
        tracker = observation.get("opencv_tracker") or {}
        strict = self._marvin_v2_action_observation(
            observation, tracker, original_state, original_decision)
        width = tracker.get("image_width")
        box = tracker.get("bbox") or {}
        geometry = BehaviorManager._validated_marvin_confirmation_geometry({}, tracker)
        valid = (strict is not None and geometry is not None
            and self._marvin_motion_stamp_is_fresh(observation.get("source_frame_stamp_ns"),
                observation.get("received_monotonic_seconds")))
        error = ((tracker.get("center_x") if observation.get("target_mode") == "apriltag"
            else (box["x1"] + box["x2"]) / 2) - width / 2) if valid else None
        band = self._marvin_visible_center_tolerance(width, observation.get("target_mode")) if valid else None
        if valid and abs(error) > band:
            decision = "TURN_LEFT" if error < 0 else "TURN_RIGHT"
            result = dict(observation, reason="marvin_visible_recenter_required",
                controller=dict(controller, state=VISUAL_READY_TO_ALIGN, decision=decision,
                    reason="marvin_visible_recenter_required", center_tolerance_pixels=band,
                    normalized_horizontal_error=error / width))
            # Existing off-center observations retain their geometry-gated turn
            # lease. Small images can require a turn inside the legacy 50px band;
            # evaluate the same geometry gate before installing that lease.
            if original_state != VISUAL_READY_TO_ALIGN:
                continuity = self._update_marvin_alignment_geometry_continuity(
                    result, tracker, VISUAL_READY_TO_ALIGN, decision)
                result["geometry_continuity"] = continuity
                with self._state_lock:
                    self._marvin_alignment_observation = (self._marvin_v2_action_observation(
                        result, tracker, VISUAL_READY_TO_ALIGN, decision)
                        if continuity["accepted"] is True else None)
            return result
        clearance = observation.get("arrival") or {}
        valid = valid and clearance.get("ok") is True
        decision = ("AVOID" if clearance.get("direct_path_blocked") is True
            or clearance.get("route_to_marvin_obstructed") is True else "FORWARD") if valid else "BLOCKED"
        state = VISUAL_READY_TO_APPROACH if valid else "BLOCKED"
        reason = "marvin_visible_forward_preferred" if valid else "marvin_visible_forward_evidence_invalid"
        result = dict(observation, reason=reason,
            controller=dict(controller, state=state, decision=decision, reason=reason,
                center_tolerance_pixels=band,
                normalized_horizontal_error=error / width if error is not None else None))
        with self._state_lock:
            self._marvin_alignment_observation = self._marvin_v2_action_observation(
                result, tracker, state, decision)
        return result

    def _marvin_forward_duration(self, tracker, lidar, maximum=FIND_MARVIN_FORWARD_MAX_SECONDS):
        """Shorten the existing forward bound; this supplies no authorization."""
        distance = FIND_MARVIN_FORWARD_SPEED_MPS * maximum
        radius = LOCAL_LIDAR_PROTECTED_RADIUS_M
        for point in (lidar.get("local_motion_geometry") or {}).get("points", []):
            x, y = point.get("x_m"), point.get("y_m")
            if type(x) not in (int, float) or type(y) not in (int, float):
                continue  # The independent geometry evaluator refuses invalid data.
            if abs(y) <= radius and x > 0:
                distance = min(distance, max(0., x - math.sqrt(max(0., radius * radius - y * y))))
        # Stay strictly outside the closed collision capsule. Sub-poll commands
        # stay stopped and use ordinary BLOCKED_WAIT rather than inching closer.
        if distance >= FIND_MARVIN_FORWARD_SPEED_MPS * maximum:
            return maximum
        seconds = max(0., distance - 1e-6) / FIND_MARVIN_FORWARD_SPEED_MPS
        return min(maximum, seconds) if seconds >= self.MARVIN_NEW_LIDAR_POLL_SECONDS else 0.

    def _marvin_v2_motion_clearance(self, tracker, lidar=None, *, current_action_jit=False,
                                    maximum_duration=FIND_MARVIN_FORWARD_MAX_SECONDS,
                                    refusal_evidence=None):
        """Camera bearing plus independent LiDAR collision geometry, never depth.

        A local corridor describes the bounded command, not Marvin's surface,
        identity or distance. Global freshness/coverage and swept clearance
        remain authoritative at planning, final-JIT and active command stages.
        """
        worker = getattr(self, "lidar_worker", None)
        session = getattr(worker, "session", None)
        if lidar is None and getattr(worker, "running", False) is True:
            reader = getattr(getattr(self, "world_model", None), "get_lidar_obstacles", None)
            if callable(reader):
                try:
                    lidar = reader(expected_session=session)
                except Exception:
                    lidar = None
        base = dict(ok=False, authority="visual_tracking", arrived_at_marvin=False,
                    producer_session=session, acquisition_sequence=None,
                    motion_safety_only=True, target_bearing_degrees=None,
                    direct_path_blocked=False, route_to_marvin_obstructed=False)
        # Preserve the previous observation gate's explicit age/sequence
        # requirements as well as aging the receipt against the host clock.
        age = lidar.get("effective_age_seconds") if isinstance(lidar, dict) else None
        if (type(age) not in (int, float) or not math.isfinite(age)
                or not 0 <= age <= MAXIMUM_EFFECTIVE_AGE_SECONDS
                or type(lidar.get("acquisition_sequence")) is not int
                or lidar["acquisition_sequence"] < 0):
            return dict(base, reason="find_marvin_lidar_not_current")
        state = read_lidar_state(lidar, expected_session=session,
                                decision_evidence=refusal_evidence)
        if not _marvin_alignment_lidar_is_current(state, session):
            if refusal_evidence is not None:
                refusal_evidence["gate"] = "marvin_clearance.planning_currentness"
            # Retain the actual aged copy only for a previously complete, clear
            # planning snapshot that expired here. This is sensing-recovery
            # eligibility, never motion authority or a refreshed timestamp.
            if (state.get("reason") == "stale"
                    and _marvin_complete_lidar_is_current(lidar, session)
                    and state.get("effective_age_seconds", 0) > MAXIMUM_EFFECTIVE_AGE_SECONDS
                    and lidar["local_motion_geometry"].get("frame_id") == EXPECTED_LIDAR_FRAME
                    and self._marvin_interrupted_envelope_clear(lidar, {
                        "axes": (FIND_MARVIN_FORWARD_SPEED_MPS, 0., 0.), "duration": FIND_MARVIN_FORWARD_MAX_SECONDS})):
                return dict(base, reason="find_marvin_lidar_not_current",
                            expired_planning_snapshot=state)
            return dict(base, reason="find_marvin_lidar_not_current")
        sequence = state["acquisition_sequence"]
        base["acquisition_sequence"] = sequence
        prior = getattr(self, "_marvin_last_action_lidar_evidence", None)
        if prior is not None and (session != prior[0] or
                (sequence < prior[1] if current_action_jit else sequence <= prior[1])):
            return dict(base, reason="find_marvin_new_lidar_evidence_required")
        # Camera steering owns target bearing. LiDAR describes only this
        # bounded command's swept footprint, never target identity or range.
        duration = self._marvin_forward_duration(tracker, state, maximum_duration)
        base["forward_duration"] = duration
        direct = evaluate_local_motion_safety(state, expected_session=session,
            linear_x=FIND_MARVIN_FORWARD_SPEED_MPS, duration=duration or maximum_duration, complete_swept_footprint=True,
            decision_evidence=refusal_evidence)
        if direct.get("permitted") is not True and refusal_evidence is not None:
            refusal_evidence.update(gate="marvin_clearance.inner_forward_probe", reason=direct.get("reason"))
        if (direct.get("reason") == "stale" and _marvin_complete_lidar_is_current(lidar, session)
                and _marvin_native_lidar_identity(lidar) is not None
                and refusal_evidence is not None):
            # Same certified stopped recovery as planning/outer-probe expiry.
            # Keep the original inner-probe decision, never a later scan.
            return dict(base, reason="find_marvin_lidar_not_current",
                expired_planning_snapshot=dict(state, valid=False, available=False,
                    reason="stale", effective_age_seconds=refusal_evidence["effective_age_seconds"]))
        if direct.get("reason") not in {"protected_region_clear", "translation_protected_region_violated"}:
            return dict(base, reason=direct.get("reason"))
        result = dict(base, ok=True, reason="marvin_visual_pursuit",
                      association_forward_probe={k:direct.get(k) for k in (
                          "permitted", "reason", "protected_radius_m", "violating_point")},
                      direct_path_blocked=direct.get("permitted") is not True)
        if duration == 0.:
            result.update(direct_path_blocked=True, reason="marvin_stopped_proximity_check_required")
        result["route"] = dict(valid=True, route_to_marvin_obstructed=result["direct_path_blocked"],
            reason="bounded_forward_collision_clearance", route_lookahead_m=FIND_MARVIN_FORWARD_SPEED_MPS * duration,
            route_depth_source="bounded_command_envelope", route_occupancy=int(result["direct_path_blocked"]))
        result["route_to_marvin_obstructed"] = result["direct_path_blocked"]
        if getattr(self, "_marvin_navigation_shadow", None) is not None:
            self._marvin_navigation_shadow_geometry = (lidar, result)
        return result

    MARVIN_ALIGNMENT_GEOMETRY_HISTORY_WINDOW = 3
    MARVIN_ALIGNMENT_MAX_SEED_CENTER_DELTA_PIXELS = 30.0

    def _reset_marvin_alignment_consensus(self):
        """Clear all pending alignment evidence after a failed V2 observation."""
        with self._state_lock:
            self._marvin_alignment_observation = None
            self._marvin_alignment_consensus = []
            self._marvin_alignment_geometry_history = []

    def _marvin_motion_stamp_is_fresh(self, stamp, received_monotonic_seconds=None):
        """Remote stamp identifies a frame; only local receipt measures age."""
        receipt = received_monotonic_seconds
        now = time.monotonic()
        return (type(stamp) is int and stamp >= 0
                and type(receipt) in (int, float)
                and 0 <= receipt <= now and math.isfinite(receipt)
                and 0 <= now - receipt
                <= self.MARVIN_MOTION_OBSERVATION_MAX_AGE_SECONDS)

    @staticmethod
    def _marvin_alignment_consensus_sample(result, tracker, state, decision):
        """Extract one strictly valid current observation for turn consensus."""
        if (
            not isinstance(result, dict)
            or result.get("identity_confirmed") is not True
            or result.get("identity_source") not in {
                "gemini_marvin_candidate_selection", TAG_SOURCE,
                "marvin_locked_tracker_continuity",
            }
            or (result.get("identity_source") == TAG_SOURCE and not tag_identity_valid(result))
            or (result.get("identity_source") == "marvin_locked_tracker_continuity"
                and not BehaviorManager._marvin_v2_locked_tracker_source_is_valid(result, tracker))
            or state != VISUAL_READY_TO_ALIGN
            or decision not in {"TURN_LEFT", "TURN_RIGHT"}
            or not isinstance(tracker, dict)
            or tracker.get("active") is not True
            or tracker.get("matched") is not True
        ):
            return None
        stamp = tracker.get("source_frame_stamp_ns")
        quality = tracker.get("quality")
        threshold = tracker.get("threshold")
        bbox = tracker.get("bbox")
        if (
            type(stamp) is not int
            or stamp < 0
            or not isinstance(quality, (int, float))
            or isinstance(quality, bool)
            or not math.isfinite(float(quality))
            or not isinstance(threshold, (int, float))
            or isinstance(threshold, bool)
            or not math.isfinite(float(threshold))
            or float(quality) < max(.80, float(threshold))
            or not isinstance(bbox, dict)
        ):
            return None
        try:
            x1, y1, x2, y2 = (
                bbox[key] for key in ("x1", "y1", "x2", "y2")
            )
        except KeyError:
            return None
        values = (x1, y1, x2, y2)
        if (
            any(not isinstance(value, (int, float)) or isinstance(value, bool)
                or not math.isfinite(float(value)) for value in values)
            or float(x2) <= float(x1)
            or float(y2) <= float(y1)
        ):
            return None
        return {
            "source_frame_stamp_ns": stamp,
            "direction": decision,
            "identity_source": result["identity_source"],
            "center_x": (float(x1) + float(x2)) / 2.0,
        }

    @staticmethod
    def _marvin_v2_action_observation(result, tracker, state, decision):
        """Return the one current strict V2 observation eligible for action.

        This is deliberately current-frame scoped, not a temporal-motion
        consensus.  It accepts only the existing two controller states that
        map to bounded local actions and preserves every identity/tracker
        validation used by the older alignment gate.
        """
        if (
            not isinstance(result, dict)
            or result.get("identity_confirmed") is not True
            or result.get("identity_source") not in {
                "gemini_marvin_candidate_selection", TAG_SOURCE,
                "marvin_locked_tracker_continuity",
            }
            or (result.get("identity_source") == TAG_SOURCE and not tag_identity_valid(result))
            or (result.get("identity_source") == "marvin_locked_tracker_continuity"
                and not BehaviorManager._marvin_v2_locked_tracker_source_is_valid(result, tracker))
            or not isinstance(tracker, dict)
            or tracker.get("active") is not True
            or tracker.get("matched") is not True
            or state not in {VISUAL_READY_TO_ALIGN, VISUAL_READY_TO_APPROACH}
            or (state == VISUAL_READY_TO_ALIGN and decision not in {"TURN_LEFT", "TURN_RIGHT"})
            or (state == VISUAL_READY_TO_APPROACH and decision not in {"FORWARD", "AVOID"})
        ):
            return None
        arrival = result.get("arrival")
        if isinstance(arrival, dict) and arrival.get("arrived_at_marvin") is True:
            return None
        if state == VISUAL_READY_TO_APPROACH and (
            not isinstance(arrival, dict) or arrival.get("ok") is not True
            or arrival.get("authority") != "visual_tracking"
            or (decision == "FORWARD" and not (result.get("target_mode") == "apriltag"
                and arrival.get("motion_safety_authority") == "robot_bridge") and (
                arrival.get("direct_path_blocked") is not False
                or arrival.get("route_to_marvin_obstructed") is not False))
            or (decision == "AVOID" and (
                arrival.get("direct_path_blocked") is not True
                and arrival.get("route_to_marvin_obstructed") is not True))
        ):
            return None
        stamp = tracker.get("source_frame_stamp_ns")
        quality = tracker.get("quality")
        threshold = tracker.get("threshold")
        bbox = tracker.get("bbox")
        if (
            type(stamp) is not int or stamp < 0
            or not isinstance(quality, (int, float)) or isinstance(quality, bool)
            or not math.isfinite(float(quality))
            or not isinstance(threshold, (int, float)) or isinstance(threshold, bool)
            or not math.isfinite(float(threshold))
            or float(quality) < max(.80, float(threshold))
            or not isinstance(bbox, dict)
        ):
            return None
        try:
            x1, y1, x2, y2 = (bbox[key] for key in ("x1", "y1", "x2", "y2"))
        except KeyError:
            return None
        values = (x1, y1, x2, y2)
        if (
            any(not isinstance(value, (int, float)) or isinstance(value, bool)
                or not math.isfinite(float(value)) for value in values)
            or float(x2) <= float(x1) or float(y2) <= float(y1)
        ):
            return None
        return {
            "source_frame_stamp_ns": stamp,
            "received_monotonic_seconds": tracker.get("received_monotonic_seconds"),
            "identity_confirmed": True,
            "target_found": result.get("target_found") is True,
            "identity_source": result["identity_source"],
            "identity_source_frame_stamp_ns": result.get("identity_source_frame_stamp_ns"),
            "post_action_tracker_continuity": (
                result.get("post_action_tracker_continuity") is True
            ),
            "post_action_source_frame_stamp_ns": result.get(
                "post_action_source_frame_stamp_ns"
            ),
            "semantic_gap_tracker_continuity": result.get("semantic_gap_tracker_continuity"),
            "opencv_tracker": dict(tracker),
            "controller_state": state,
            "controller_decision": decision,
            "target_standoff": result.get("arrival"),
            "target_mode": result.get("target_mode", "gemini"),
            "apriltag": result.get("apriltag"), "apriltag_support": result.get("apriltag_support"),
        }

    def _update_marvin_alignment_geometry_continuity(
        self, result, tracker, state, decision,
    ):
        """Admit only locally continuous fresh tracker geometry to consensus.

        Strict V2 GET observations intentionally create a new local tracker
        from a new Gemini-selected seed.  Its match score validates that one
        short episode, not continuity with the prior GET.  Keep a tiny
        in-memory history of accepted tracker centers so a grossly different
        newly seeded box cannot immediately become motion evidence.
        """
        if result.get("identity_source") == TAG_SOURCE:
            return dict(accepted=tag_identity_valid(result),
                reason="apriltag_current_decoded_identity", source_frame_stamp_ns=result.get("source_frame_stamp_ns"))
        sample = self._marvin_alignment_consensus_sample(
            result, tracker, state, decision,
        )
        diagnostic = {
            "accepted": False,
            "reason": None,
            "history_length": 0,
            "center_delta_px": None,
        }
        with self._state_lock:
            previous = list(getattr(self, "_marvin_alignment_geometry_history", []))
            if sample is None:
                self._marvin_alignment_geometry_history = []
                diagnostic["reason"] = "not_strict_alignment_geometry"
            elif not previous:
                self._marvin_alignment_geometry_history = [sample]
                diagnostic.update(
                    accepted=True,
                    reason="geometry_baseline_established",
                    history_length=1,
                )
            else:
                last = previous[-1]
                if sample["identity_source"] != last.get("identity_source"):
                    self._marvin_alignment_geometry_history = []
                    diagnostic["reason"] = "geometry_identity_source_changed"
                elif sample["source_frame_stamp_ns"] <= last.get(
                    "source_frame_stamp_ns", -1,
                ):
                    self._marvin_alignment_geometry_history = []
                    diagnostic["reason"] = "geometry_source_stamp_non_monotonic"
                else:
                    centers = sorted(entry["center_x"] for entry in previous)
                    midpoint = len(centers) // 2
                    reference_center = (
                        centers[midpoint]
                        if len(centers) % 2
                        else (centers[midpoint - 1] + centers[midpoint]) / 2.0
                    )
                    center_delta = abs(sample["center_x"] - reference_center)
                    diagnostic["center_delta_px"] = center_delta
                    if center_delta > self.MARVIN_ALIGNMENT_MAX_SEED_CENTER_DELTA_PIXELS:
                        # Do not turn the rejected seed into a new baseline:
                        # recovery needs a wholly new stable sequence.
                        self._marvin_alignment_geometry_history = []
                        diagnostic["reason"] = "geometry_center_discontinuity"
                    else:
                        history = (previous + [sample])[(-self.MARVIN_ALIGNMENT_GEOMETRY_HISTORY_WINDOW):]
                        self._marvin_alignment_geometry_history = history
                        diagnostic.update(
                            accepted=True,
                            reason="geometry_continuous",
                            history_length=len(history),
                        )
            if diagnostic["accepted"] is not True:
                self._marvin_alignment_consensus = []
                self._marvin_alignment_observation = None
            return diagnostic

    def execute_bounded_find_marvin_autonomous(self, *, max_actions):
        """Run one explicitly-authorized, finite Marvin controller episode.

        The controller obtains a new Preview after every action.  Forward
        safety remains inside the active BehaviorManager immediately before
        dispatch; this method deliberately does not cache or pre-authorize a
        LiDAR snapshot. This public test endpoint retains its one-shot guard.
        """
        return self._execute_bounded_find_marvin_episode(
            max_actions=max_actions,
            consume_one_shot=True,
            require_fresh_gemini=True,
        )

    def _invalidate_marvin_live_proof(self, reason):
        """An unrelated owner or failed gate cannot start a fresh proof episode."""
        if not getattr(self, "_marvin_live_proof_consumed", False):
            return
        with self._state_lock:
            self._marvin_live_proof_continuation = None
            self._marvin_live_proof_checkpoint_digest = None
            self._marvin_live_proof_reverify = None
            self._marvin_live_proof_reverify_digest = None
            self._marvin_live_proof_state = "FAILED_LOCKED"
            self._marvin_live_proof_invalidation_reason = reason

    def _marvin_live_proof_idle(self):
        return (self.running is True and self._marvin_live_proof_owner is None
            and self._behavior_execution_generation is None
            and self.mission_manager.get_active_mission() is None
            and not self.mission_manager.get_queue()
            and self.world_model.robot_state.get("runtime_state") == "IDLE")

    def _marvin_live_proof_checkpoint_valid(self):
        """Verify the sealed checkpoint and its stopped completion certificate.

        Historical freshness is checked at completion, never used as current
        motion authority. Rearm and the next step independently read sensors.
        """
        c = self._marvin_live_proof_continuation
        try:
            if type(c) is AprilTagSearchProofCompletion:
                return (_marvin_proof_checkpoint_digest(c) == self._marvin_live_proof_checkpoint_digest
                        and valid_apriltag_proof_completion(self, c))
            if (type(c) is not _MarvinLiveProofContinuation
                    or _marvin_proof_checkpoint_digest(c) != self._marvin_live_proof_checkpoint_digest
                    or c.generation != self._control_generation
                    or c.producer_session != getattr(self.lidar_worker, "session", None)
                    or type(c.previous_stamp) is not int or type(c.camera_floor_stamp) is not int
                    or not 0 <= c.previous_stamp < c.camera_floor_stamp
                    or c.previous_stamp not in self._marvin_alignment_consumed_source_frame_stamps
                    or type(c.post_lidar_sequence) is not int
                    or c.action_lidar_evidence[0] != c.producer_session
                    or type(c.action_lidar_evidence[1]) is not int
                    or c.post_lidar_sequence <= c.action_lidar_evidence[1]
                    or c.acquired is not True
                    or type(c.identity_source_frame_stamp_ns) is not int
                    or not 0 <= c.identity_source_frame_stamp_ns < c.camera_floor_stamp
                    or not 0 <= c.avoidance["local_avoidance_actions"] <= self.MAX_LOCAL_AVOIDANCE_ACTIONS
                    or not 0 <= c.avoidance["local_bypass_actions"] <= c.avoidance["local_avoidance_actions"]):
                return False
            proof = c.completion
            if (proof["state"] != "PROOF_COMPLETE" or proof["stop_confirmed"] is not True
                    or proof["full_step_completed"] is not True
                    or proof["actions_executed"] != 1 or proof["dispatch_opportunities"] != 1
                    or proof["physical_dispatches_or_uncertain"] != 1
                    or proof["delivery_uncertain"] is not False
                    or proof["lidar_valid"] is not True or proof["lidar_reason"] != "fresh"
                    or proof["tracker_matched"] is not True
                    or proof["identity_confirmed"] is not True
                    or proof["tracker_quality"] < max(.80, proof["tracker_threshold"])
                    or proof["camera_received_monotonic_seconds"] <= c.action_finished_monotonic_seconds):
                return False
            episode = getattr(self.behavior_manager, "_marvin_v2_tracker_episode", None)
            retry = self._marvin_live_proof_reverify
            if (retry is None) != (self._marvin_live_proof_reverify_digest is None):
                return False
            if retry is not None and (
                    type(retry) is not _MarvinLiveProofReverify
                    or _marvin_proof_checkpoint_digest(retry) != self._marvin_live_proof_reverify_digest
                    or retry.checkpoint_digest != self._marvin_live_proof_checkpoint_digest
                    or type(retry.camera_floor_stamp) is not int
                    or retry.camera_floor_stamp <= c.camera_floor_stamp
                    or retry.camera_floor_stamp in self._marvin_alignment_consumed_source_frame_stamps
                    or type(retry.lidar_sequence) is not int
                    or retry.lidar_sequence < c.post_lidar_sequence):
                return False
            if self._marvin_live_proof_state == "REVERIFY_DISARMED" and retry is None:
                return False
            if self._marvin_live_proof_state in {"ARMED", "REVERIFY_DISARMED"}:
                # The sealed completion certificate remains authoritative for
                # history. No visual episode may survive into a new arm.
                return episode is None
            return (isinstance(episode, dict)
                and episode.get("last_tracker_source_frame_stamp_ns") == c.camera_floor_stamp
                and episode.get("identity_source_frame_stamp_ns") == c.identity_source_frame_stamp_ns)
        except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError, RecursionError):
            return False

    def rearm_find_marvin_live_proof(self, *, rearm, profile=None, execute=False):
        """Grant one later continuation invocation; never execute or observe."""
        base = {"ok": False, "action": "find_marvin_live_proof_rearm",
                "max_physical_actions": 1, "motion_executed": False}
        if rearm is not True:
            return dict(base, reason="marvin_live_proof_rearm_invalid")
        if (profile is not None and (profile != APRILTAG_PROOF_PROFILE or execute is not True)
                or profile is None and execute is not False):
            return dict(base, reason="apriltag_search_proof_authorization_required")
        if not self._marvin_controller_lock.acquire(blocking=False):
            return dict(base, reason="marvin_live_proof_owner_busy")
        physical_acquired = False
        try:
            admission = self.get_find_marvin_admission_snapshot() if profile == APRILTAG_PROOF_PROFILE else None
            with self._state_lock:
                if not self._marvin_live_proof_idle():
                    return dict(base, reason="marvin_live_proof_runtime_not_idle")
                if self._marvin_live_proof_state not in {"COMPLETE_DISARMED", "REVERIFY_DISARMED"}:
                    return dict(base, reason="marvin_live_proof_not_complete_disarmed",
                                proof_state=self._marvin_live_proof_state)
                if not self._marvin_live_proof_checkpoint_valid():
                    self._invalidate_marvin_live_proof("marvin_live_proof_continuation_invalid")
                    return dict(base, reason="marvin_live_proof_continuation_invalid")
                c = self._marvin_live_proof_continuation
                apriltag = type(c) is AprilTagSearchProofCompletion
                if apriltag != (profile == APRILTAG_PROOF_PROFILE):
                    return dict(base, reason="marvin_live_proof_profile_mismatch")
                if apriltag:
                    if (admission.get("apriltag_admission") or {}).get("admission_ready") is not True:
                        return dict(base, reason="apriltag_search_proof_admission_refused", admission=admission)
                if not self._physical_action_lock.acquire(blocking=False):
                    return dict(base, reason="marvin_live_proof_physical_owner_busy")
                physical_acquired = True
                bridge = self._marvin_bridge_ready_and_stopped()
                if bridge.get("ok") is not True or bridge.get("status") != "READY":
                    self._invalidate_marvin_live_proof("marvin_live_proof_bridge_not_stopped")
                    return dict(base, reason="marvin_live_proof_bridge_not_stopped")
                if apriltag:
                    native = c.result["history"][0]["result"]["approach_result"]["forward_result"]
                    if not self._marvin_interruption_stationary(bridge, native):
                        self._invalidate_marvin_live_proof("marvin_live_proof_bridge_not_stopped")
                        return dict(base, reason="marvin_live_proof_bridge_not_stopped")
                else:
                    session, lidar = self._active_localization_lidar_is_current()
                if not apriltag and (session != c.producer_session or lidar is None
                        or type(lidar.get("acquisition_sequence")) is not int
                        or lidar["acquisition_sequence"] < max(c.post_lidar_sequence,
                            self._marvin_live_proof_reverify.lidar_sequence
                            if self._marvin_live_proof_reverify else c.post_lidar_sequence)):
                    self._invalidate_marvin_live_proof("marvin_live_proof_lidar_discontinuity")
                    return dict(base, reason="marvin_live_proof_lidar_discontinuity")
                try:
                    self.behavior_manager._clear_marvin_v2_tracker_episode()
                    self._reset_marvin_alignment_consensus()
                    if self.behavior_manager._marvin_v2_tracker_episode is not None:
                        raise ValueError("visual_episode_not_cleared")
                except Exception:
                    self._invalidate_marvin_live_proof("marvin_live_proof_visual_reset_failed")
                    return dict(base, reason="marvin_live_proof_visual_reset_failed")
                self._marvin_live_proof_state = "ARMED"
                return dict(base, ok=True, reason="marvin_live_proof_rearmed", proof_state="ARMED",
                    reverify_camera_floor_source_frame_stamp_ns=(self._marvin_live_proof_reverify.camera_floor_stamp
                        if self._marvin_live_proof_reverify else c.camera_floor_stamp))
        finally:
            if physical_acquired:
                self._physical_action_lock.release()
            self._marvin_controller_lock.release()

    def _preserve_marvin_proof_semantic_miss(self, result, owner, checkpoint,
                                           checkpoint_digest, retry_floor, lidar_floor, consumed_before):
        """Recover only the shared loop's fresh negative, before any planning.

        The old checkpoint is restored verbatim. This separate sealed floor
        prevents replay without claiming the negative frame completed an action.
        No exception, tracker/JIT failure or ambiguous delivery is recoverable.
        """
        if checkpoint is None or not self._marvin_live_proof_owner_is_current(owner):
            return False
        proof = result.get("proof") or {}
        miss = proof.get("semantic_reverify_miss") or {}
        stamp = miss.get("source_frame_stamp_ns")
        if (self._marvin_live_proof_invalidation_reason is not None
                or self._marvin_live_proof_state != "EXECUTING"
                or self._physical_action_lock.locked()
                or _marvin_proof_checkpoint_digest(checkpoint) != checkpoint_digest
                or result.get("state") != "REVERIFY_REQUIRED"
                or result.get("reason") not in {
                    "marvin_identity_not_confirmed",
                    "Marvin was not found in the current camera frame."}
                or miss.get("reason") != result.get("reason")
                or type(stamp) is not int or stamp <= retry_floor
                or result.get("actions_executed") != 0 or result.get("history") != []
                or owner.dispatch_opportunities != 0
                or proof.get("dispatch_opportunities") != 0
                or proof.get("physical_dispatches_or_uncertain") != 0
                or proof.get("source_stamps") != []
                or proof.get("post_action_evidence") is not None
                or type(miss.get("lidar_sequence")) is not int
                or miss["lidar_sequence"] < lidar_floor
                or self._marvin_alignment_consumed_source_frame_stamps != consumed_before
                or self._marvin_alignment_observation is not None
                or self.behavior_manager._marvin_v2_tracker_episode is not None
                or self._marvin_last_action_lidar_evidence != checkpoint.action_lidar_evidence
                or (result.get("stop_result") or {}).get("ok") is not True
                or (result.get("bridge_after_stop") or {}).get("ok") is not True):
            return False
        # Re-read stopped state and current producer evidence after finish/STOP.
        bridge = self._marvin_bridge_ready_and_stopped()
        session, lidar = self._active_localization_lidar_is_current()
        if (bridge.get("ok") is not True or bridge.get("status") != "READY"
                or (bridge.get("motion") or {}).get("last_command_at") != miss.get("last_command_at")
                or ((result.get("bridge_after_stop") or {}).get("motion") or {}).get("last_command_at")
                    != miss.get("last_command_at")
                or session != checkpoint.producer_session or lidar is None
                or type(lidar.get("acquisition_sequence")) is not int
                or lidar["acquisition_sequence"] < miss["lidar_sequence"]):
            return False
        self._marvin_live_proof_continuation = checkpoint
        self._marvin_live_proof_checkpoint_digest = checkpoint_digest
        retry = _MarvinLiveProofReverify(checkpoint_digest, stamp, lidar["acquisition_sequence"])
        self._marvin_live_proof_reverify = retry
        self._marvin_live_proof_reverify_digest = _marvin_proof_checkpoint_digest(retry)
        self._marvin_live_proof_state = "REVERIFY_DISARMED"
        if not self._marvin_live_proof_checkpoint_valid():
            return False
        proof["cumulative_actions_completed"] = len(checkpoint.action_history)
        proof["planning_checkpoint_preserved"] = True
        return True

    def execute_find_marvin_live_proof_step(self, *, max_physical_actions,
                                          profile=None, duration=None, execute=False):
        """One explicitly armed step of the real loop, with no queued mission.

        The explicit lease shares generation/thread admission and all existing
        dispatch locks. It never impersonates or registers an active mission.
        """
        base = {"ok": False, "action": "find_marvin_live_proof_step",
                "execution_authorized": False, "motion_executed": False,
                "actions_executed": 0, "max_physical_actions": 1}
        if type(max_physical_actions) is not int or max_physical_actions != 1:
            return dict(base, reason="marvin_live_proof_limit_invalid")
        apriltag = profile == APRILTAG_PROOF_PROFILE
        if profile is not None and not apriltag or (profile is None and (duration is not None or execute is not False)):
            return dict(base, reason="marvin_live_proof_profile_invalid")
        if apriltag and (execute is not True or not valid_apriltag_proof_duration(duration)):
            return dict(base, reason="apriltag_search_proof_authorization_or_duration_invalid")
        lock = self._marvin_controller_lock
        if not lock.acquire(blocking=False):
            return dict(base, reason="marvin_live_proof_owner_busy")
        owner = None
        consumed_before = set()
        try:
            # HTTP acquisition must not hold the state lock needed by STOP.
            admission_generation = self._control_generation
            admission = self.get_find_marvin_admission_snapshot() if apriltag else None
            with self._state_lock:
                if self._marvin_live_proof_state not in {"UNINITIALIZED", "ARMED"}:
                    return dict(base, reason="marvin_live_proof_already_consumed",
                                proof_state=self._marvin_live_proof_state)
                if (self.running is not True or self._marvin_live_proof_owner is not None
                        or self._behavior_execution_generation is not None
                        or self.mission_manager.get_active_mission() is not None
                        or self.mission_manager.get_queue()
                        or self.world_model.robot_state.get("runtime_state") != "IDLE"):
                    return dict(base, reason="marvin_live_proof_runtime_not_idle")
                continuation = None
                checkpoint = None
                checkpoint_digest = None
                retry_floor = None
                lidar_floor = None
                if self._marvin_live_proof_state == "ARMED":
                    if not self._marvin_live_proof_checkpoint_valid():
                        self._invalidate_marvin_live_proof("marvin_live_proof_continuation_invalid")
                        return dict(base, reason="marvin_live_proof_continuation_invalid")
                    continuation = copy.deepcopy(self._marvin_live_proof_continuation)
                    checkpoint = self._marvin_live_proof_continuation
                    if (type(checkpoint) is AprilTagSearchProofCompletion) != apriltag:
                        return dict(base, reason="marvin_live_proof_profile_mismatch")
                    checkpoint_digest = self._marvin_live_proof_checkpoint_digest
                    retry = self._marvin_live_proof_reverify
                    retry_floor = retry.camera_floor_stamp if retry else checkpoint.camera_floor_stamp
                    if not apriltag:
                        lidar_floor = (retry.lidar_sequence
                            if retry else checkpoint.post_lidar_sequence)
                if apriltag:
                    base["admission"] = admission
                    if (admission_generation != self._control_generation
                            or (admission.get("apriltag_admission") or {}).get("admission_ready") is not True):
                        return dict(base, reason="apriltag_search_proof_admission_refused")
                if self._physical_action_lock.locked():
                    return dict(base, reason="marvin_live_proof_physical_owner_busy")
                self._marvin_live_proof_consumed = True
                self._marvin_live_proof_state = "EXECUTING"  # Consume before observation/dispatch.
                self._marvin_live_proof_continuation = None
                self._marvin_live_proof_checkpoint_digest = None
                self._marvin_live_proof_reverify = None
                self._marvin_live_proof_reverify_digest = None
                self._marvin_live_proof_invalidation_reason = None
                consumed_before = set(self._marvin_alignment_consumed_source_frame_stamps)
                owner = _MarvinLiveProofOwner("marvin-proof-" + uuid.uuid4().hex,
                    self._control_generation, threading.get_ident())
                self._marvin_live_proof_owner = owner
                self._behavior_execution_generation = owner.generation
                self._behavior_execution_thread_id = owner.thread_id
                self._set_runtime_state("EXECUTING_PROOF")
            base["execution_authorized"] = True
            try:
                if apriltag:
                    result = run_search_proof(self, owner, duration=duration, camera_floor=retry_floor,
                                             seal_checkpoint=_marvin_proof_checkpoint_digest)
                else:
                    result = self._execute_normal_marvin_find_mission_locked(
                        owner, control_generation=owner.generation,
                        proof_max_physical_actions=1, proof_continuation=continuation,
                        proof_reverify_camera_floor=retry_floor, proof_reverify_lidar_floor=lidar_floor)
            except Exception as exc:
                try:
                    stopped = self.robot_client.stop()
                except Exception as stop_exc:
                    stopped = {"ok": False, "error": str(stop_exc)}
                result = dict(base, reason="marvin_live_proof_exception", error=str(exc),
                    stop_result=stopped, bridge_after_stop=self._marvin_bridge_ready_and_stopped(),
                    proof={"max_physical_actions": 1, "action_complete": False,
                        "dispatch_opportunities": owner.dispatch_opportunities,
                        "physical_dispatches_or_uncertain": int(bool(
                            self._marvin_alignment_consumed_source_frame_stamps - consumed_before)),
                        "post_action_evidence": None,
                        "source_stamps": [{"source_frame_stamp_ns": stamp, "consumed": True}
                            for stamp in sorted(self._marvin_alignment_consumed_source_frame_stamps - consumed_before)]})
            with self._state_lock:
                recovered = False
                if not apriltag and result.get("state") != "PROOF_COMPLETE":
                    try:
                        recovered = self._preserve_marvin_proof_semantic_miss(result, owner,
                            checkpoint, checkpoint_digest, retry_floor, lidar_floor, consumed_before)
                    except Exception:
                        # Verification errors never turn into recoverable perception.
                        recovered = False
                if (result.get("state") == "PROOF_COMPLETE"
                        and self._marvin_live_proof_checkpoint_valid()):
                    self._marvin_live_proof_state = "COMPLETE_DISARMED"
                elif recovered:
                    pass  # Disarmed; only an explicit re-arm can invoke another attempt.
                else:
                    self._invalidate_marvin_live_proof(result.get("reason") or "marvin_live_proof_failed")
                    if result.get("state") == "ARRIVED" and result.get("ok") is True:
                        self._marvin_live_proof_state = "ARRIVED_DISARMED"
                    clear = getattr(self.behavior_manager, "_clear_marvin_v2_tracker_episode", None)
                    if callable(clear):
                        clear()
                if owner.generation == self._control_generation:
                    self.last_result = result
                    self.tracking_state = build_tracking_state(result, previous=self.tracking_state)
                    self.tracking_state["active"] = False
            return dict(base, ok=result.get("ok") is True,
                actions_executed=result.get("actions_executed", 0),
                motion_executed=result.get("actions_executed", 0) > 0,
                reason=result.get("reason"), controller_result=result,
                proof_state=self._marvin_live_proof_state,
                continuation_available=self._marvin_live_proof_continuation is not None,
                reverify_camera_floor_source_frame_stamp_ns=(self._marvin_live_proof_reverify.camera_floor_stamp
                    if self._marvin_live_proof_reverify else None))
        finally:
            try:
                if owner is not None:
                    try:
                        clear_scan = getattr(self.behavior_manager, "clear_find_marvin_room_scan", None)
                        if callable(clear_scan):
                            clear_scan(owner.mission_id)
                    finally:
                        with self._state_lock:
                            if self._marvin_live_proof_state == "EXECUTING":
                                self._invalidate_marvin_live_proof("marvin_live_proof_exception")
                            self._marvin_live_proof_owner = None
                            if self._behavior_execution_thread_id == owner.thread_id:
                                self._behavior_execution_generation = None
                                self._behavior_execution_thread_id = None
                            if owner.generation == self._control_generation:
                                self._set_runtime_state("IDLE")
            finally:
                lock.release()

    def _marvin_live_proof_owner_is_current(self, owner=None):
        """A proof lease is valid only in its owning thread, while idle otherwise."""
        current = getattr(self, "_marvin_live_proof_owner", None)
        return bool(current is not None and (owner is None or current is owner)
            and self.running is True and current.generation == self._control_generation
            and current.thread_id == threading.get_ident()
            and self._behavior_execution_generation == current.generation
            and self._behavior_execution_thread_id == current.thread_id
            and self.mission_manager.get_active_mission() is None
            and not self.mission_manager.get_queue())

    def _marvin_detour_owner_is_current(self):
        """Require a normal mission owner or the exclusive one-action proof lease."""
        return (self._marvin_live_proof_owner_is_current()
                or (self.mission_manager.get_active_mission() is not None
                    and self._marvin_motion_owner_is_current()))

    def _execute_bounded_find_marvin_episode(
        self, *, max_actions, consume_one_shot,
        require_fresh_gemini=False,
    ):
        """Execute exactly one existing bounded controller episode.

        Normal Marvin mission continuation calls this private boundary with
        ``consume_one_shot=False``; the dedicated autonomous test endpoint
        continues to call the public one-shot wrapper above.
        """
        base = {
            "ok": False,
            "action": "bounded_find_marvin_autonomous_run",
            "execution_authorized": False,
            "motion_executed": False,
            "actions_executed": 0,
            "max_actions": max_actions,
            "controller_result": None,
            "reason": None,
        }
        if (
            not isinstance(max_actions, int)
            or isinstance(max_actions, bool)
            or not 0 < max_actions <= self.FIND_MARVIN_AUTONOMOUS_MAX_ACTIONS
        ):
            return dict(base, reason="marvin_autonomous_action_limit_invalid")
        if self.running is not True:
            return dict(base, reason="marvin_autonomous_runtime_not_running")
        behavior = getattr(self, "behavior_manager", None)
        controller = getattr(behavior, "execute_find_marvin_controller", None)
        robot = getattr(behavior, "robot", None)
        stop = getattr(robot, "stop", None)
        worker = getattr(self, "lidar_worker", None)
        session = getattr(worker, "session", None)
        if not callable(controller) or not callable(stop):
            return dict(base, reason="marvin_autonomous_controller_or_stop_unavailable")
        if worker is None or worker.running is not True or not isinstance(session, str) or not session:
            return dict(base, reason="marvin_autonomous_lidar_session_unavailable")
        controller_lock = getattr(self, "_marvin_controller_lock", None)
        if controller_lock is None or not controller_lock.acquire(blocking=False):
            return dict(base, reason="marvin_autonomous_controller_already_running")
        try:
            if getattr(self, "_marvin_live_proof_owner", None) is not None:
                return dict(base, reason="marvin_autonomous_controller_already_running")
            if consume_one_shot:
                with self._state_lock:
                    if self._marvin_autonomous_run_consumed:
                        return dict(base, reason="marvin_autonomous_run_already_consumed")
                    self._marvin_autonomous_run_consumed = True
            self._invalidate_marvin_live_proof("another_physical_behavior")
            base["execution_authorized"] = True
            state_provider = self.build_find_marvin_controller_state
            if require_fresh_gemini:
                state_provider = lambda: self.build_find_marvin_controller_state(
                    require_fresh_gemini=True,
                )
            try:
                result = controller(
                    state_provider,
                    max_actions=max_actions,
                    dry_run=False,
                    stop_after_action=stop,
                    require_fresh_gemini=require_fresh_gemini,
                )
            except Exception as exc:
                return dict(
                    base,
                    reason="marvin_autonomous_controller_exception",
                    error=str(exc),
                    error_type=type(exc).__name__,
                )
            if not isinstance(result, dict):
                return dict(base, reason="marvin_autonomous_controller_result_malformed")
            history = result.get("history")
            moved = bool(isinstance(history, list) and any(
                isinstance(entry, dict)
                and (
                    isinstance(entry.get("pursuit_step_result"), dict)
                    and entry["pursuit_step_result"].get("motion_executed") is True
                    or isinstance(entry.get("search_step_result"), dict)
                    and entry["search_step_result"].get("motion_executed") is True
                )
                for entry in history
            ))
            return dict(
                base,
                ok=result.get("ok") is True,
                motion_executed=moved,
                actions_executed=result.get("actions_executed", 0),
                controller_result=result,
                reason=result.get("reason", "marvin_autonomous_controller_complete"),
            )
        finally:
            controller_lock.release()

    @staticmethod
    def _is_normal_marvin_find_mission(mission):
        """Identify only the normal MissionManager FIND_OBJECT Marvin route."""
        return bool(
            getattr(mission, "mission_type", None) == "FIND_OBJECT"
            and str(getattr(mission, "target", "") or "").strip().lower()
            == "marvin"
        )

    def _execute_normal_marvin_find_mission(
        self, mission, *, control_generation=None,
    ):
        controller_lock = getattr(self, "_marvin_controller_lock", None)
        if controller_lock is None or not controller_lock.acquire(blocking=False):
            return {
                "ok": False,
                "completed": True,
                "behavior": "FIND_OBJECT",
                "target": "marvin",
                "mission_route": "marvin_v2_closed_loop",
                "mission_id": getattr(mission, "mission_id", None),
                "arrived_at_marvin": False,
                "mission_outcome": "safe_failure",
                "state": "FIND_MARVIN_FAILED",
                "reason": "marvin_autonomous_controller_already_running",
            }
        mode = getattr(mission, "marvin_target_mode", "gemini")
        setter = getattr(self.behavior_manager, "set_marvin_target_mode", None)
        try:
            if callable(setter):
                setter(mode)
            return self._execute_normal_marvin_find_mission_locked(
                mission,
                control_generation=control_generation,
            )
        finally:
            if callable(setter):
                setter("gemini")
            clear_scan = getattr(
                getattr(self, "behavior_manager", None),
                "clear_find_marvin_room_scan", None,
            )
            if callable(clear_scan):
                clear_scan(getattr(mission, "mission_id", None))
            controller_lock.release()

    def _wait_for_new_marvin_lidar_evidence(
        self, *, expected_session, previous_sequence, execution_guard,
        timeout_seconds=None, allow_transient_stale=False, allow_stationary_currentness=False,
        previous_native_identity=None,
    ):
        """Poll World Model telemetry while stopped; never acquire or mint scans."""
        timeout = (self.MARVIN_NEW_LIDAR_TIMEOUT_SECONDS if timeout_seconds is None
                   else timeout_seconds)
        started = time.monotonic()
        polls = 0
        last = None
        sequence_seen = previous_sequence
        native_seen = previous_native_identity

        def finish(reason, *, ok=False):
            return {"ok": ok, "reason": reason, "snapshot": last,
                    "producer_session": expected_session,
                    "previous_acquisition_sequence": previous_sequence,
                    "poll_count": polls,
                    "wait_elapsed_seconds": max(0.0, time.monotonic() - started)}

        if (not isinstance(expected_session, str) or not expected_session
                or type(previous_sequence) is not int or previous_sequence < 0
                or not _bounded_alignment_number(timeout, maximum=1.0)
                or not callable(execution_guard)):
            return finish("find_marvin_lidar_wait_request_invalid")
        if (previous_native_identity is not None
                and _marvin_native_lidar_identity({"bridge_scan_identity": previous_native_identity}) is None):
            return finish("find_marvin_lidar_wait_request_invalid")
        deadline = started + timeout
        while True:
            if not execution_guard():
                return finish("find_marvin_mission_preempted")
            worker = self.lidar_worker
            if worker.session != expected_session:
                return finish("find_marvin_lidar_producer_session_changed")
            if worker.running is not True:
                return finish("find_marvin_lidar_not_current")
            if time.monotonic() >= deadline:
                return finish("find_marvin_new_lidar_evidence_timeout")
            polls += 1
            try:
                last = self.world_model.get_lidar_obstacles(expected_session=expected_session)
            except Exception:
                if not execution_guard():
                    return finish("find_marvin_mission_preempted")
                return finish("find_marvin_lidar_read_failed")
            if not execution_guard():
                return finish("find_marvin_mission_preempted")
            if (worker.session != expected_session or isinstance(last, dict)
                    and last.get("producer_session") != expected_session):
                return finish("find_marvin_lidar_producer_session_changed")
            if worker.running is not True or not isinstance(last, dict):
                return finish("find_marvin_lidar_not_current")
            sequence = last.get("acquisition_sequence")
            if (allow_stationary_currentness and sequence is None
                    and last.get("available") is False):
                sequence = sequence_seen  # Missing unavailable data never releases the wait.
            if type(sequence) is not int or sequence < sequence_seen:
                return finish("find_marvin_lidar_acquisition_sequence_invalid")
            if allow_stationary_currentness:
                sequence_seen = sequence
            if time.monotonic() >= deadline:
                return finish("find_marvin_new_lidar_evidence_timeout")
            native_advanced = True
            if previous_native_identity is not None:
                native = _marvin_native_lidar_identity(last)
                native_advanced = False
                if native is not None:
                    if native["producer_session"] != native_seen["producer_session"]:
                        return finish("find_marvin_lidar_native_session_changed")
                    if (any(native[k] < native_seen[k] for k in ("acquisition_sequence", "source_stamp_ns"))
                            or (native["acquisition_sequence"] == native_seen["acquisition_sequence"]) !=
                               (native["source_stamp_ns"] == native_seen["source_stamp_ns"])):
                        return finish("find_marvin_lidar_native_identity_invalid")
                    native_seen = native
                    native_advanced = all(native[k] > previous_native_identity[k]
                        for k in ("acquisition_sequence", "source_stamp_ns"))
            if sequence > previous_sequence:
                age = last.get("effective_age_seconds")
                fresh = (_marvin_alignment_lidar_is_current(last, expected_session)
                         and type(age) in (int, float) and math.isfinite(age)
                         and 0 <= age <= MAXIMUM_EFFECTIVE_AGE_SECONDS)
                if allow_stationary_currentness:
                    fresh = fresh and _marvin_complete_lidar_is_current(last, expected_session)
                if fresh and native_advanced:
                    return finish("find_marvin_new_lidar_evidence_received", ok=True)
                if not (allow_stationary_currentness or allow_transient_stale and last.get("reason") in {"stale", "stale_lidar"}):
                    return finish("find_marvin_lidar_not_current")
            # The old acquisition may age out while stopped. It cannot release
            # this wait; only a new scan's freshness/validity can admit progress.
            # STOP/preemption is checked on both sides of every poll and sleep.
            if not execution_guard():
                return finish("find_marvin_mission_preempted")
            time.sleep(min(self.MARVIN_NEW_LIDAR_POLL_SECONDS,
                           max(0.0, deadline - time.monotonic())))

    def _recover_marvin_stationary_lidar(self, *, snapshot, expected_session,
                                         sequence_floors, execution_guard, entry_point, delivery_resolved):
        """Certify resolved stationary delivery, then wait for sensing only.

        The caller retires visual authority and must reacquire it. No command,
        phase transition, progress, or action count is produced here.
        """
        worker = self.lidar_worker
        sample = snapshot if isinstance(snapshot, dict) else {}
        native_required = entry_point in {"pre_dispatch_forward_currentness",
            "late_pre_dispatch_clearance", "outer_forward_currentness",
            "pre_http_forward_currentness", "bridge_pre_start_currentness",
            "initial_alignment_currentness"}
        geometry = sample.get("local_motion_geometry") or {}
        sectors = geometry.get("sectors") if isinstance(geometry, dict) else None
        front = (sample.get("sectors") or {}).get("front") if isinstance(sample.get("sectors"), dict) else None
        front = front if isinstance(front, dict) else {}
        scalar = lambda v: v[:128] if type(v) is str else v if v is None or type(v) in (bool, int, float, str) and (
            type(v) is not float or math.isfinite(v)) else None
        evidence = {"recovery_class": "STATIONARY_LIDAR_CURRENTNESS",
            "entry_point": entry_point, "producer_session": scalar(sample.get("producer_session")),
            "worker_running": worker.running is True,
            **{k: scalar(sample.get(k)) for k in ("acquisition_sequence", "effective_age_seconds",
                "reason", "available", "valid")},
            "geometry_valid": geometry.get("valid") is True if isinstance(geometry, dict) else False,
            "required_sectors_valid": isinstance(sectors, dict) and all(
                isinstance(sectors.get(n), dict) and sectors[n].get("available") is True
                and type(sectors[n].get("valid_sample_count")) is int
                and sectors[n]["valid_sample_count"] >= MINIMUM_VALID_SAMPLES_PER_REQUIRED_SECTOR
                for n, _, _ in OCTANT_SECTORS),
            "front_state": scalar(front.get("state")),
            "motion_executed": False, "source_stamp_consumed": False,
            "delivery_resolved": delivery_resolved is True,
            "wait_poll_count": 0, "wait_elapsed_seconds": 0.0}

        def done(reason, ok=False, wait=None):
            evidence.update(final_recovery_result=reason, ok=ok)
            if wait is not None:
                evidence.update(wait_poll_count=wait["poll_count"],
                    wait_elapsed_seconds=wait["wait_elapsed_seconds"],
                    new_sequence=(wait.get("snapshot") or {}).get("acquisition_sequence") if ok else None)
                if native_required:
                    evidence["new_native_identity"] = _marvin_native_lidar_identity(wait.get("snapshot")) if ok else None
            return evidence

        def stationary():
            if not execution_guard() or not self._marvin_motion_owner_is_current():
                return "find_marvin_mission_preempted"
            if worker.session != expected_session:
                return "find_marvin_lidar_producer_session_changed"
            if worker.running is not True:
                return "find_marvin_lidar_worker_stopped"
            bridge = self._marvin_bridge_ready_and_stopped()
            motion = bridge.get("motion") or {}
            evidence["bridge_zero"] = (bridge.get("ok") is True and bridge.get("status") == "READY"
                and all(type(motion.get(k)) in (int, float) and motion[k] == 0
                        for k in ("linear_x", "linear_y", "angular_z"))
                and motion.get("streaming") is False)
            if not evidence["bridge_zero"]:
                return "find_marvin_lidar_recovery_bridge_not_stopped"
            try:
                interlock = self.forward_interlock.status()
            except Exception:
                return "find_marvin_lidar_recovery_interlock_unknown"
            if not isinstance(interlock, dict):
                return "find_marvin_lidar_recovery_interlock_unknown"
            evidence.update(interlock_active=scalar(interlock.get("active_forward")),
                            interlock_pending=scalar(interlock.get("pending_forward")))
            if interlock.get("active_forward") is not False or interlock.get("pending_forward") is not False:
                return "find_marvin_lidar_recovery_interlock_not_stopped"
            return None

        if delivery_resolved is not True:
            return done("find_marvin_action_delivery_uncertain")
        if (not isinstance(expected_session, str) or not expected_session
                or not isinstance(snapshot, dict) or sample.get("producer_session") != expected_session):
            return done("find_marvin_lidar_recovery_evidence_invalid")
        floors = [(name, seq) for name, session, seq in sequence_floors
                  if session == expected_session and type(seq) is int and seq > 0]
        if any(session != expected_session for _, session, _ in sequence_floors):
            return done("find_marvin_lidar_producer_session_changed")
        sequence = sample.get("acquisition_sequence")
        if type(sequence) is int and sequence > 0:
            # A certified client refusal can retain an older monitor snapshot
            # than the successful JIT. Keep both identities; wait above the
            # newest floor rather than relabeling the refused acquisition.
            if (floors and sequence < max(seq for _, seq in floors)
                    and entry_point != "pre_http_forward_currentness"):
                return done("find_marvin_lidar_acquisition_sequence_invalid")
            floors.append(("failing_snapshot", sequence))
        elif not (sequence is None and sample.get("available") is False and floors):
            return done("find_marvin_lidar_acquisition_sequence_invalid")
        if not floors:
            return done("find_marvin_lidar_acquisition_sequence_invalid")
        native_floor = None
        if native_required:
            native_floor = _marvin_native_lidar_identity(sample)
            if entry_point == "pre_http_forward_currentness":
                evidence["refused_native_identity"] = native_floor
                native_floor = _marvin_native_lidar_identity({"bridge_scan_identity": sample.get("recovery_native_floor")})
            if entry_point == "bridge_pre_start_currentness":
                # Remote Bridge receipt/evaluation clocks stay inside the
                # original certificate, never a local World Model timestamp.
                evidence["bridge_pre_start_refusal"] = copy.deepcopy(sample["bridge_pre_start_refusal"])
                native_floor = _marvin_native_lidar_identity({"bridge_scan_identity": sample.get("recovery_native_floor")})
            evidence["previous_native_identity"] = native_floor
            if native_floor is None:
                return done("find_marvin_lidar_native_identity_invalid")
        source, floor = max(floors, key=lambda row: row[1])
        evidence.update(selected_sequence_floor=floor, sequence_floor_source=source)
        failure = stationary()
        if failure:
            return done(failure)
        try:
            stop = self.robot_client.stop()
        except Exception:
            stop = None
        evidence["stop_ok"] = isinstance(stop, dict) and stop.get("ok") is True
        if not evidence["stop_ok"]:
            return done("find_marvin_lidar_recovery_stop_unconfirmed")
        failure = stationary()
        if failure:
            return done(failure)
        # Recheck zero/ownership/session on both sides of every wait poll.
        failure = None
        def guard():
            nonlocal failure
            failure = stationary()
            return failure is None
        wait = self._wait_for_new_marvin_lidar_evidence(expected_session=expected_session,
            previous_sequence=floor, execution_guard=guard, allow_stationary_currentness=True,
            **({"previous_native_identity": native_floor} if native_floor is not None else {}))
        return done(failure or wait["reason"], wait["ok"] is True and failure is None, wait)

    def _marvin_bridge_stale_turn_refusal(self, result, *, stamp, expected_session):
        """Resolved HTTP refusal only; a new scan/frame must authorize any action."""
        if not isinstance(result, dict):
            return None
        turn = result.get("turn_result") or {}
        if not isinstance(turn, dict):
            return None
        original = turn.get("transport_result")
        certificate = certified_pre_start_stale_refusal(original)
        stop = result.get("stop_result") or {}
        if not isinstance(stop, dict):
            return None
        zero = stop.get("stop_result") or {}
        if not isinstance(zero, dict):
            return None
        if (certificate is None or result.get("action") != "single_marvin_alignment_turn"
                or any(result.get(k) is not False for k in ("ok", "motion_executed", "interrupted", "full_step_completed"))
                or result.get("execution_authorized") is not True or result.get("source_stamp_consumed") is not True
                or result.get("producer_session") != expected_session
                or type(stamp) is not int or result.get("source_frame_stamp_ns") != stamp
                or stamp not in self._marvin_alignment_consumed_source_frame_stamps
                or result.get("reason") != certificate["reason"]
                or turn.get("bridge_pre_start_refusal") != certificate
                or turn.get("delivery_uncertain") is not False or turn.get("delivery_resolved") is not True
                or turn.get("transport_attempted") is not False or turn.get("http_request_attempted") is not True
                or turn.get("permitted") is not True or turn.get("confirmed_forwarded") is not False
                or turn.get("ok") is not False
                or certificate["axes"] != (0., 0., turn.get("angular_z"))
                or certificate["duration"] != turn.get("duration")
                or stop.get("ok") is not True or zero.get("ok") is not True or zero.get("controller_gait_zero") is not True
                or stop.get("delivery_uncertain") not in (None, False) or zero.get("delivery_uncertain") not in (None, False)
                or self.lidar_worker.running is not True or self.lidar_worker.session != expected_session):
            return None
        jit = turn.get("action_lidar_evidence") or {}
        if not isinstance(jit, dict):
            return None
        native = _marvin_native_lidar_identity(jit)
        refused = _marvin_native_lidar_identity({"bridge_scan_identity": certificate["lidar_safety"]})
        if (jit.get("producer_session") != expected_session or type(jit.get("acquisition_sequence")) is not int
                or jit["acquisition_sequence"] <= 0 or native is None or refused is None
                or native["producer_session"] != refused["producer_session"]
                or (native["acquisition_sequence"] == refused["acquisition_sequence"]) !=
                   (native["source_stamp_ns"] == refused["source_stamp_ns"])
                or (native["acquisition_sequence"] < refused["acquisition_sequence"]) !=
                   (native["source_stamp_ns"] < refused["source_stamp_ns"])):
            return None
        return dict(copy.deepcopy(jit), bridge_pre_start_refusal=certificate,
            recovery_native_floor=max((native, refused), key=lambda x: x["acquisition_sequence"]))

    def _marvin_certified_forward_stale_lidar(self, result, *, stamp, expected_session):
        """Recognize only original, resolved pre-HTTP forward refusal evidence.

        This returns negative sensing provenance, never a motion permission.
        In particular, a later valid World Model scan cannot replace it.
        """
        if not isinstance(result, dict):
            return None
        approach = result.get("approach_result") or {}
        forward = approach.get("forward_result") if isinstance(approach, dict) else None
        refusal = RobotBridgeClient.certified_pre_http_refusal(forward)
        stop = result.get("stop_result") or {}
        zero = (stop.get("stop_result") or {}) if isinstance(stop, dict) else {}
        if (refusal is None or refusal.get("gate") != "ForwardMotionInterlock.begin_positive_dispatch"
                or refusal.get("reason") not in {"stale", "stale_lidar", "not_fresh"}
                or result.get("action") != "single_marvin_approach_step"
                or any(result.get(k) is not False for k in ("ok", "motion_executed", "full_step_completed", "interrupted"))
                or result.get("execution_authorized") is not True
                or type(result.get("actions_executed")) is not int or result["actions_executed"] != 0
                or type(stamp) is not int or stamp <= 0
                or type(result.get("source_frame_stamp_ns")) is not int or result["source_frame_stamp_ns"] != stamp
                or result.get("source_stamp_consumed") is not True
                or stamp not in self._marvin_alignment_consumed_source_frame_stamps
                or result.get("delivery_uncertain") not in (None, False)
                or result.get("transport_attempted") not in (None, False)
                or result.get("reason") != refusal["reason"] or approach.get("reason") != refusal["reason"]
                or approach.get("pre_dispatch_refusal") != refusal
                or approach.get("ok") is not False or approach.get("motion_executed") is not False
                or approach.get("decision") != "approach_forward" or approach.get("executed_primitive") != "forward"
                or approach.get("transport_attempted") is not False or approach.get("delivery_resolved") is not True
                or approach.get("delivery_uncertain") is not False
                or approach.get("transport_result") is not None
                or (approach.get("forward_safety") or {}).get("permitted") is not True
                or not isinstance(stop, dict) or stop.get("ok") is not True
                or stop.get("delivery_uncertain") not in (None, False)
                or not isinstance(zero, dict) or zero.get("ok") is not True or zero.get("controller_gait_zero") is not True
                or zero.get("delivery_uncertain") not in (None, False)
                or any(forward.get(k) not in (None, False) for k in (
                    "executed", "completed_progress_credit", "interrupted", "full_step_completed"))
                or any(forward.get(k) is not None for k in (
                    "transport_result", "controller_acceptance", "generation", "start_ns", "deadline_ns", "state"))):
            return None
        sample = refusal.get("lidar_evidence")
        observation = self._marvin_alignment_observation or {}
        if (not isinstance(sample, dict) or sample.get("reason") != refusal["reason"]
                or refusal.get("expected_producer_session") != expected_session
                or sample.get("producer_session") != expected_session or result.get("producer_session") != expected_session
                or self.lidar_worker.session != expected_session or self.lidar_worker.running is not True
                or type(sample.get("acquisition_sequence")) is not int or sample["acquisition_sequence"] <= 0
                or observation.get("source_frame_stamp_ns") != stamp):
            return None
        receipt, received_age, age, refused, observed = (sample.get("received_monotonic_seconds"),
            sample.get("age_at_receipt_seconds"), sample.get("effective_age_seconds"),
            refusal.get("refusal_monotonic_seconds"), observation.get("received_monotonic_seconds"))
        if (any(type(v) not in (int, float) or not math.isfinite(v)
                for v in (receipt, received_age, age, refused, observed))
                or not 0 <= receipt <= refused <= time.monotonic() or not 0 <= observed <= refused
                or received_age < 0 or age <= MAXIMUM_EFFECTIVE_AGE_SECONDS):
            return None
        original = dict(copy.deepcopy(sample), bridge_scan_identity=copy.deepcopy(refusal.get("bridge_scan_identity")),
            source=copy.deepcopy(refusal.get("source")), pre_dispatch_refusal=copy.deepcopy(refusal))
        jit = approach.get("action_lidar_evidence") or {}
        rejected_native, jit_native = _marvin_native_lidar_identity(original), _marvin_native_lidar_identity(jit)
        if (not isinstance(jit, dict) or jit.get("producer_session") != expected_session
                or type(jit.get("acquisition_sequence")) is not int or jit["acquisition_sequence"] <= 0
                or rejected_native is None or jit_native is None
                or rejected_native["producer_session"] != jit_native["producer_session"]
                or (rejected_native["acquisition_sequence"] == jit_native["acquisition_sequence"]) !=
                   (rejected_native["source_stamp_ns"] == jit_native["source_stamp_ns"])
                or (rejected_native["acquisition_sequence"] < jit_native["acquisition_sequence"]) !=
                   (rejected_native["source_stamp_ns"] < jit_native["source_stamp_ns"])):
            return None
        # These are wait floors, not substituted rejected scan identities.
        original["recovery_native_floor"] = copy.deepcopy(max((rejected_native, jit_native),
            key=lambda item: item["acquisition_sequence"]))
        original["pre_dispatch_jit_lidar"] = copy.deepcopy(jit)
        return original

    def _marvin_primitive_approach_stale_lidar(self, result, *, stamp, expected_session,
                                             planning_sequence):
        """Negative primitive-boundary provenance, after visual consumption.

        Unlike the initial Runtime check, the primitive has run, but has not
        called the robot client. Only resolved STOP and independently measured
        staleness can enter the existing stationary sensing recovery.
        """
        if not isinstance(result, dict):
            return None
        approach = result.get("approach_result") or {}
        if (result.get("action") != "single_marvin_approach_step"
                or result.get("reason") != "marvin_single_approach_lidar_not_trusted"
                or any(result.get(k) is not False for k in ("ok", "motion_executed", "full_step_completed", "interrupted"))
                or result.get("execution_authorized") is not True
                or type(result.get("actions_executed")) is not int or result["actions_executed"] != 0
                or type(stamp) is not int or stamp <= 0
                or type(result.get("source_frame_stamp_ns")) is not int or result["source_frame_stamp_ns"] != stamp
                or result.get("source_stamp_consumed") is not True
                or stamp not in self._marvin_alignment_consumed_source_frame_stamps
                or result.get("delivery_uncertain") not in (None, False)
                or (result.get("stop_result") or {}).get("ok") is not True
                or not isinstance(approach, dict)
                or approach.get("reason") != result["reason"]
                or approach.get("ok") is not False or approach.get("motion_executed") is not False
                or approach.get("decision") != "no_motion" or approach.get("executed_primitive") is not None
                or approach.get("transport_attempted") is not False or approach.get("delivery_resolved") is not True
                or approach.get("delivery_uncertain") not in (None, False)
                or any(approach.get(k) is not None for k in ("forward_result", "transport_result"))
                or (approach.get("forward_safety") or {}).get("permitted") is not False
                or (approach.get("forward_safety") or {}).get("reason") != "stale"):
            return None
        sample = approach.get("lidar")
        if (not isinstance(sample, dict) or sample.get("reason") != "stale"
                or sample.get("producer_session") != expected_session
                or result.get("producer_session") != expected_session
                or self.lidar_worker.session != expected_session or self.lidar_worker.running is not True
                or type(planning_sequence) is not int or planning_sequence <= 0
                or type(sample.get("acquisition_sequence")) is not int
                or sample["acquisition_sequence"] < planning_sequence):
            return None
        refusal = approach.get("pre_dispatch_refusal")
        if isinstance(refusal, dict):
            native = _marvin_native_lidar_identity(sample)
            if (refusal.get("gate") != "marvin_primitive.approach.clearance" or refusal.get("reason") != "stale"
                    or native is None or any(refusal.get(k) != sample.get(k) for k in (
                        "acquisition_sequence", "received_monotonic_seconds", "age_at_receipt_seconds", "effective_age_seconds"))
                    or refusal.get("expected_producer_session") != expected_session
                    or refusal.get("observed_producer_session") != expected_session
                    or any(refusal.get(k) != native[n] for k, n in (
                        ("native_producer_session", "producer_session"),
                        ("native_acquisition_sequence", "acquisition_sequence"), ("source_timestamp_ns", "source_stamp_ns")))
                    or any(type(refusal.get(k)) not in (int, float) or not math.isfinite(refusal[k]) for k in (
                        "effective_age_seconds", "received_monotonic_seconds", "age_at_receipt_seconds"))
                    or refusal["effective_age_seconds"] <= MAXIMUM_EFFECTIVE_AGE_SECONDS
                    or refusal["age_at_receipt_seconds"] < 0):
                return None
            evaluated = refusal.get("evaluated_monotonic_seconds")
            if evaluated is None:
                if (refusal.get("input_lidar_reason") != "stale"
                        or (approach.get("action_lidar_evidence") or {}).get("effective_age_seconds") != sample["effective_age_seconds"]):
                    return None  # An already-stale input needs no invented later age.
            elif (type(evaluated) not in (int, float) or not math.isfinite(evaluated)
                    or evaluated < refusal["received_monotonic_seconds"]):
                return None
            return dict(copy.deepcopy(sample), pre_dispatch_refusal=copy.deepcopy(refusal))
        receipt, receipt_age, now = sample.get("received_monotonic_seconds"), sample.get("age_at_receipt_seconds"), time.monotonic()
        if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (receipt, receipt_age, now))
                or receipt_age < 0 or now < receipt):
            return None
        age = receipt_age + now - receipt
        if not math.isfinite(age) or age <= MAXIMUM_EFFECTIVE_AGE_SECONDS:
            return None
        return dict(sample, effective_age_seconds=age)

    def _marvin_certified_dispatch_rejection(self, result, stamp):
        """Validate negative transport provenance; never admits movement."""
        if not isinstance(result, dict):
            return None
        approach = result.get("approach_result") or {}
        lateral = result.get("lateral_step") or {}
        transports = [v for v in (approach.get("forward_result"), lateral.get("lateral_result"))
            if isinstance(v, dict)]
        if len(transports) != 1:
            return None
        forward = transports[0]
        certificate = result.get("dispatch_guard_rejection")
        if (not isinstance(certificate, dict) or certificate != forward.get("dispatch_guard_rejection")
                or type(certificate.get("version")) is not int or certificate["version"] != 1
                or certificate.get("transport_boundary") != "before_POST_motion"
                or forward.get("error") != "motion_dispatch_preempted"
                or any(value.get("transport_attempted") is not False
                    or value.get("delivery_uncertain") is not False for value in (certificate, forward))
                or forward.get("ok") is not False or forward.get("forwarded") is not False
                or result.get("ok") is not False or result.get("motion_executed") is not False
                or type(result.get("actions_executed")) is not int or result["actions_executed"] != 0
                or type(stamp) is not int or type(certificate.get("source_stamp")) is not int
                or certificate["source_stamp"] != stamp or type(result.get("source_frame_stamp_ns")) is not int
                or result.get("source_frame_stamp_ns") != stamp
                or result.get("source_stamp_consumed") is not True
                or stamp not in self._marvin_alignment_consumed_source_frame_stamps
                or (result.get("stop_result") or {}).get("ok") is not True
                or result.get("bridge_stop_confirmed") is not True):
            return None
        reason = certificate.get("reason")
        if reason == "SOURCE_OBSERVATION_STALE":
            age = certificate.get("source_age_seconds")
            if (certificate.get("source_fresh") is not False or type(age) not in (int, float)
                    or not math.isfinite(age) or age <= self.MARVIN_MOTION_OBSERVATION_MAX_AGE_SECONDS):
                return None
        elif reason == "LOCAL_SELECTION_REJECTED" and certificate.get("local_selection_accepted") is not False:
            return None
        elif reason == "LOCAL_MOTION_SAFETY_REJECTED" and certificate.get("local_safety_permitted") is not False:
            return None
        elif reason == "FORWARD_INTERLOCK_REJECTED" and certificate.get("interlock_permitted") is not False:
            return None
        # A refusal cannot conceal any contradictory delivery/motion evidence.
        stack = [(result, 0)]
        while stack:
            value, depth = stack.pop()
            if depth > 30:
                return None
            if isinstance(value, dict):
                for key, item in value.items():
                    if key in {"transport_attempted", "delivery_uncertain", "motion_executed", "forwarded",
                               "confirmed_forwarded", "physical_dispatch_confirmed", "full_step_completed",
                               "interrupted"} and item is not False:
                        return None
                    if key == "transport_result" and item is not None:
                        return None
                    stack.append((item, depth+1))
            elif isinstance(value, list):
                stack.extend((item, depth+1) for item in value)
        return certificate

    def _marvin_initial_approach_stale_lidar(self, result, *, stamp, expected_session):
        """Admit sensing recovery, never motion, at an early approach/alignment boundary.

        This refusal precedes stamp consumption and all primitive/client calls.
        It is not a selection veto: no current selection or JIT is certified.
        STOP, ownership, sequence floors and a new strict observation are still
        independently required by the normal stationary recovery path.
        """
        if not isinstance(result, dict):
            return None
        certificate = result.get("initial_currentness_refusal")
        alignment = isinstance(certificate, dict) and certificate.get("stage") == "INITIAL_ALIGNMENT_CURRENTNESS"
        if (not isinstance(certificate, dict)
                or certificate.get("stage") not in {"INITIAL_APPROACH_CURRENTNESS", "APPROACH_CLEARANCE_CURRENTNESS",
                    "INITIAL_ALIGNMENT_CURRENTNESS"}
                or result.get("action") != ("single_marvin_alignment_turn" if alignment else "single_marvin_approach_step")
                or result.get("reason") != ("marvin_alignment_lidar_not_current" if alignment else "marvin_approach_lidar_not_current")
                or type(stamp) is not int or stamp <= 0
                or type(result.get("source_frame_stamp_ns")) is not int
                or result["source_frame_stamp_ns"] != stamp
                or type(certificate.get("source_frame_stamp_ns")) is not int
                or certificate["source_frame_stamp_ns"] != stamp
                or stamp in self._marvin_alignment_consumed_source_frame_stamps
                or any(result.get(k) is not False for k in (
                    "ok", "motion_executed", "execution_authorized", "transport_attempted", "source_stamp_consumed"))
                or type(result.get("actions_executed")) is not int or result["actions_executed"] != 0
                or result.get("delivery_resolved") is not True
                or certificate.get("transport_attempted") is not False
                or certificate.get("source_stamp_consumed") is not False
                or certificate.get("delivery_resolved") is not True
                or result.get("delivery_uncertain") not in (None, False)
                or any(result.get(k) is not None for k in (
                    "approach_result", "lateral_step", "turn_result", "transport_result"))
                or result.get("stop_result") is not None):
            return None
        snapshot = result.get("lidar")
        if (not isinstance(snapshot, dict) or not isinstance(expected_session, str) or not expected_session
                or any(v != expected_session for v in (
                    snapshot.get("producer_session"), certificate.get("producer_session"),
                    result.get("producer_session")))
                or self.lidar_worker.running is not True or self.lidar_worker.session != expected_session
                or type(snapshot.get("acquisition_sequence")) is not int or snapshot["acquisition_sequence"] <= 0
                or type(certificate.get("acquisition_sequence")) is not int
                or certificate["acquisition_sequence"] != snapshot["acquisition_sequence"]
                or certificate.get("lidar_reason") != "stale" or snapshot.get("reason") != "stale"):
            return None
        if alignment:
            # Preserve the original evaluated snapshot; do not recompute its age
            # after STOP or substitute a later World Model read.
            age, receipt, receipt_age = (snapshot.get(k) for k in (
                "effective_age_seconds", "received_monotonic_seconds", "age_at_receipt_seconds"))
            if (_marvin_native_lidar_identity(snapshot) is None
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in (age, receipt, receipt_age))
                    or receipt_age < 0 or receipt < 0 or receipt > time.monotonic()
                    or age < receipt_age or age <= MAXIMUM_EFFECTIVE_AGE_SECONDS):
                return None
            return copy.deepcopy(snapshot)
        if certificate["stage"] == "APPROACH_CLEARANCE_CURRENTNESS":
            evidence = result.get("pre_dispatch_refusal")
            if not isinstance(evidence, dict):
                return None
            native = _marvin_native_lidar_identity(snapshot)
            age, evaluated = evidence.get("effective_age_seconds"), evidence.get("evaluated_monotonic_seconds")
            if (result.get("forwarded") is not False
                    or native is None or evidence.get("reason") != "stale"
                    or evidence.get("gate") not in {"marvin_clearance.approach_wrapper.planning_currentness",
                        "marvin_clearance.approach_wrapper.inner_forward_probe"}
                    or evidence.get("expected_producer_session") != expected_session
                    or evidence.get("observed_producer_session") != expected_session
                    or evidence.get("acquisition_sequence") != snapshot["acquisition_sequence"]
                    or any(evidence.get(k) != snapshot.get(k) for k in (
                        "received_monotonic_seconds", "age_at_receipt_seconds", "effective_age_seconds"))
                    or any(evidence.get(k) != native[n] for k, n in (
                        ("native_producer_session", "producer_session"),
                        ("native_acquisition_sequence", "acquisition_sequence"), ("source_timestamp_ns", "source_stamp_ns")))
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in (
                        age, evaluated, snapshot.get("received_monotonic_seconds"), snapshot.get("age_at_receipt_seconds")))
                    or snapshot["age_at_receipt_seconds"] < 0
                    or evaluated < snapshot["received_monotonic_seconds"]
                    or age <= MAXIMUM_EFFECTIVE_AGE_SECONDS):
                return None
            return dict(snapshot, pre_dispatch_refusal=copy.deepcopy(evidence))
        receipt, receipt_age = snapshot.get("received_monotonic_seconds"), snapshot.get("age_at_receipt_seconds")
        now = time.monotonic()
        if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (receipt, receipt_age, now))
                or receipt_age < 0 or now < receipt):
            return None
        age = receipt_age + (now - receipt)
        sample = read_lidar_state(snapshot, expected_session=expected_session, now=now)
        if not math.isfinite(age) or sample.get("reason") != "stale" or age <= MAXIMUM_EFFECTIVE_AGE_SECONDS:
            return None  # A stale label alone cannot turn an unknown fault into recovery.
        return dict(sample, effective_age_seconds=age)

    def _marvin_pre_transport_stale_lidar(self, result, *, stamp, expected_session,
                                           planning_sequence):
        """Negative dispatch evidence for LiDAR aging inside bypass selection.

        A stale bypass admission is not evidence that lateral repair is safe.
        The ordinary geometric-veto path needs a current scan and cannot admit
        this case. Only the existing stopped, bounded currentness recovery may
        use the returned snapshot; it never authorizes a replacement primitive.
        """
        if not explicit_pre_transport_jit_veto(result):
            return None
        selection = result.get("local_detour")
        bypass = selection.get("local_bypass") if isinstance(selection, dict) else None
        if not isinstance(bypass, dict) or bypass.get("local_bypass_reason") != "stale":
            return None
        if (type(stamp) is not int or stamp <= 0
                or type(result.get("source_frame_stamp_ns")) is not int
                or result["source_frame_stamp_ns"] != stamp
                or result.get("source_stamp_consumed", stamp in self._marvin_alignment_consumed_source_frame_stamps)
                    is not (stamp in self._marvin_alignment_consumed_source_frame_stamps)):
            return None
        stop = result.get("stop_result")
        if stop is not None and (not isinstance(stop, dict) or stop.get("ok") is not True):
            return None
        evidence = result["pre_transport_jit_veto"]
        snapshot, association = evidence.get("lidar_snapshot"), evidence.get("target_association")
        if not isinstance(snapshot, dict) or not isinstance(association, dict):
            return None
        sequence = snapshot.get("acquisition_sequence")
        if (snapshot.get("producer_session") != expected_session
                or type(sequence) is not int or sequence <= 0
                or type(planning_sequence) is not int or planning_sequence <= 0 or sequence < planning_sequence
                or association.get("ok") is not True
                or association.get("producer_session") != expected_session
                or type(association.get("acquisition_sequence")) is not int
                or association["acquisition_sequence"] != sequence):
            return None
        geometry = snapshot.get("local_motion_geometry")
        points = geometry.get("points") if isinstance(geometry, dict) else None
        if (not isinstance(geometry, dict) or geometry.get("valid") is not True
                or not isinstance(points, list) or not points
                or any(not isinstance(p, dict) or any(type(p.get(k)) not in (int, float)
                    or not math.isfinite(p[k]) for k in ("x_m", "y_m")) for p in points)):
            return None
        receipt, age_at_receipt = snapshot.get("received_monotonic_seconds"), snapshot.get("age_at_receipt_seconds")
        now = time.monotonic()
        if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (receipt, age_at_receipt, now))
                or age_at_receipt < 0 or now < receipt):
            return None
        age = age_at_receipt + (now - receipt)
        sample = read_lidar_state(snapshot, expected_session=expected_session, now=now)
        if sample.get("reason") != "stale" or age <= MAXIMUM_EFFECTIVE_AGE_SECONDS:
            return None
        return dict(sample, effective_age_seconds=age)

    def _marvin_jit_veto_wait_evidence(self, result, *, stamp, expected_session,
                                     planning_sequence, execution_guard):
        """Fail-closed admission for a certified pre-transport production veto."""
        rejection = self._marvin_certified_dispatch_rejection(result, stamp)
        if rejection is not None and (
                rejection.get("reason") in {"LOCAL_SELECTION_REJECTED", "LOCAL_MOTION_SAFETY_REJECTED"}
                or rejection.get("reason") == "FORWARD_INTERLOCK_REJECTED"
                    and rejection.get("interlock_reason") == "front_blocked"):
            # Independently certified final-boundary zero transport can use the
            # existing native snapshot/association/STOP/phase-veto validation.
            result = dict(result, reason="marvin_local_bypass_jit_veto")
            container, transport = ("approach_result", "forward_result") if result.get("approach_result") else (
                "lateral_step", "lateral_result")
            result[container] = dict(result[container])
            result[container].pop(transport, None)
        if not explicit_pre_transport_jit_veto(result) or not execution_guard():
            return None
        evidence = result["pre_transport_jit_veto"]
        snapshot, association = evidence.get("lidar_snapshot"), evidence.get("target_association")
        if not isinstance(snapshot, dict) or not isinstance(association, dict):
            return None
        if rejection is not None and rejection.get("final_jit_lidar_sequence") is not None and (
                type(rejection["final_jit_lidar_sequence"]) is not int
                or rejection["final_jit_lidar_sequence"] != snapshot.get("acquisition_sequence")
                or rejection.get("producer_session") != snapshot.get("producer_session")):
            return None  # The refusal must describe the exact veto scan, not an earlier evaluation.
        if (type(stamp) is not int or type(result.get("source_frame_stamp_ns")) is not int
                or result.get("source_frame_stamp_ns") != stamp
                or result.get("source_stamp_consumed", stamp in self._marvin_alignment_consumed_source_frame_stamps)
                    is not (stamp in self._marvin_alignment_consumed_source_frame_stamps)):
            return None
        if result.get("stop_result") is not None and (
                not isinstance(result["stop_result"], dict) or result["stop_result"].get("ok") is not True):
            return None  # A failed STOP is never repaired into wait admission.
        worker = self.lidar_worker
        if worker.running is not True or worker.session != expected_session:
            return None
        snapshot = read_lidar_state(snapshot, expected_session=expected_session)
        sequence = snapshot.get("acquisition_sequence")
        if (not _marvin_alignment_lidar_is_current(snapshot, expected_session)
                or type(sequence) is not int or type(planning_sequence) is not int
                or sequence < planning_sequence or association.get("ok") is not True
                or association.get("producer_session") != expected_session
                or type(association.get("acquisition_sequence")) is not int
                or association.get("acquisition_sequence") != sequence):
            return None
        sectors = snapshot["local_motion_geometry"].get("sectors") or {}
        if not isinstance(sectors, dict) or any(not isinstance(sectors.get(name), dict)
                or (sectors.get(name) or {}).get("available") is not True
                or type((sectors.get(name) or {}).get("valid_sample_count")) is not int
                or (sectors.get(name) or {}).get("valid_sample_count", 0) < MINIMUM_VALID_SAMPLES_PER_REQUIRED_SECTOR
                for name, _, _ in OCTANT_SECTORS):
            return None
        points = snapshot["local_motion_geometry"].get("points")
        if not isinstance(points, list) or any(not isinstance(point, dict) for point in points):
            return None
        # A stopped collision veto needs the bounded command envelope, never
        # camera-to-LiDAR target bearing or target distance.
        collision = self._marvin_v2_motion_clearance({}, snapshot, current_action_jit=True)
        route = collision.get("route") or {}
        turn = association.get("blocked_turn")
        turn_blocked = False
        if turn in ("LEFT", "RIGHT"):
            turn_blocked = not self._marvin_interrupted_envelope_clear(snapshot,
                {"axes":(0.,0.,.25),"duration":.50})
        if route.get("valid") is not True or not (route.get("route_to_marvin_obstructed") is True or turn_blocked):
            return None
        try:
            interlock = self.forward_interlock.status() if self.forward_interlock is not None else {}
        except Exception:
            return None
        if (not isinstance(interlock, dict) or interlock.get("active_forward") is not False
                or interlock.get("pending_forward") is not False):
            return None
        try:
            stop = self.robot_client.stop()
        except Exception:
            return None
        bridge = self._marvin_bridge_ready_and_stopped()
        if (not isinstance(stop, dict) or stop.get("ok") is not True
                or bridge.get("ok") is not True or bridge.get("status") != "READY"
                or any((bridge.get("motion") or {}).get(k) != 0 for k in ("linear_x", "linear_y", "angular_z"))
                or not execution_guard() or worker.session != expected_session or worker.running is not True):
            return None
        snapshot = read_lidar_state(snapshot, expected_session=expected_session)
        if not _marvin_alignment_lidar_is_current(snapshot, expected_session):
            return None
        try:
            interlock = self.forward_interlock.status()
        except Exception:
            return None
        if (not isinstance(interlock, dict) or interlock.get("active_forward") is not False
                or interlock.get("pending_forward") is not False):
            return None
        if getattr(self, "_marvin_navigation_shadow", None) is not None:
            self._emit_marvin_navigation_shadow("JIT_VETO_RECORDED", result=result,
                source_frame_stamp_ns=stamp,
                source_stamp_consumed=stamp in self._marvin_alignment_consumed_source_frame_stamps,
                planning_sequence=planning_sequence, producer_session=expected_session,
                producer_running=worker.running, mission_owned=True, stop_result=stop,
                bridge=bridge, interlock=interlock,
                planning_selection=result.get("local_detour"))
        return {"snapshot": snapshot, "association": dict(association, route=route)}

    @staticmethod
    def _marvin_bridge_lidar_interruption(result):
        """Recognize exact resolved Bridge evidence without erasing uncertainty."""
        if not isinstance(result, dict) or result.get("delivery_uncertain") is True:
            return None
        transport = ((result.get("lateral_step") or {}).get("lateral_result") or
                     (result.get("approach_result") or {}).get("forward_result") or
                     result.get("turn_result") or result)
        if not isinstance(transport, dict) or transport.get("delivery_uncertain") is True:
            return None
        if transport.get("generation_invalidated") is True:
            # A local turn monitor may also see the same footprint intrusion.
            # Operator/ownership/deadline invalidation is never normalized away.
            events = transport.get("stop_events")
            if (transport.get("monitor_reason") != "rotational_protected_region_violated"
                    or not BehaviorManager._is_valid_rotational_occupancy_validation(
                        transport.get("monitor_validation"), transport.get("producer_session"))
                    or transport.get("transport_began") is not True
                    or transport.get("transport_returned") is not True
                    or transport.get("transport_error") is not None
                    or (transport.get("stop_fallback_result") or {}).get("ok") is not True
                    or transport.get("stop_fallback_error") is not None
                    or transport.get("last_stop_error") is not None
                    or not isinstance(events, list) or not 0 < len(events) <= 16
                    or any(not isinstance(e, dict) or e.get("source") != "monitor"
                        or e.get("error") is not None or (e.get("result") or {}).get("ok") is not True
                        for e in events)):
                return None
        nested = transport.get("transport_result")
        if isinstance(nested, dict):
            if (transport.get("bounded_forward_invalidated") is True
                    or transport.get("bounded_lateral_invalidated") is True
                    or transport.get("bounded_command_invalidated") is True):
                if transport.get("interlock_stop_succeeded") is not True:
                    return None
            transport = nested
        return certified_active_lidar_interruption(transport)

    @staticmethod
    def _marvin_interrupted_envelope_clear(snapshot, interruption):
        """Full Bridge-equivalent swept capsule; wakeup only, never authority."""
        points = (snapshot.get("local_motion_geometry") or {}).get("points")
        if not isinstance(points, list) or not 0 < len(points) <= 8192:
            return False
        x, y, yaw = interruption["axes"]
        duration = interruption["duration"]
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in (x, y, yaw, duration)):
            return False
        arc = (x == .15 and y == 0. and 0 < abs(yaw) <= .20
            and duration in (.5, 1., 1.5))
        if ((sum(v != 0 for v in (x, y, yaw)) != 1 and not arc) or not 0 < duration <= 2):
            return False
        for point in points:
            if not isinstance(point, dict) or any(type(point.get(k)) not in (int, float)
                    or not math.isfinite(point[k]) for k in ("x_m", "y_m")):
                return False
            # Existing native steering arc and 30cm radius. This only wakes
            # stationary reassessment; the next command needs new native gates.
            gap = (_forward_arc_point_distance(point["x_m"], point["y_m"], x, yaw, duration)
                if arc else _distance_to_segment(point["x_m"], point["y_m"], x*duration, y*duration))
            if gap <= (MAYDAY_COLLISION_RADIUS_M if arc else LOCAL_LIDAR_PROTECTED_RADIUS_M):
                return False
        return True

    @staticmethod
    def _record_marvin_stationary_refusal(predicate, bridge, owner, interlock, diagnostics=None):
        """Retain the rejected inputs only; never read status again or grant motion."""
        try:
            timing=bridge.get('_status_timing')
            if isinstance(timing,dict):
                from robot_bridge import status_timing
                verdict=dict(timing,kind='client_status_verification_refusal',failed_predicate=predicate,
                    monotonic_ns=dict(timing['monotonic_ns']),
                    status_rtt_seconds=bridge.get('controller_status_round_trip_seconds'))
                status_timing.client_mark(verdict,'verification_refused')
                status_timing.client_collector().submit(verdict)
        except Exception:
            pass  # A diagnostic failure never changes the original False result.
        def snapshot(value):
            # JSON has no NaN/Infinity; label invalid values rather than emit
            # invalid mission JSON or replace them with plausible measurements.
            if isinstance(value, float) and not math.isfinite(value):
                return {"nonfinite_float": repr(value)}
            if isinstance(value, dict):
                return {key: snapshot(item) for key, item in value.items()}
            if isinstance(value, list):
                return [snapshot(item) for item in value]
            return copy.deepcopy(value)
        evidence = dict(diagnostic_only=True, failed_predicate=predicate)
        try:
            context = snapshot(diagnostics) if diagnostics is not None else {}
            evidence.update(context)
            evidence.update(diagnostic_only=True, failed_predicate=predicate)
            raw = bridge.get("rejected_bridge_status", bridge)
            native_status = raw.get("guarded_controller") if isinstance(raw, dict) else None
            native = native_status if isinstance(native_status, dict) else {}
            evidence.update(snapshot(dict(
                bridge_status=bridge, rejected_bridge_status=raw,
                bridge_status_failure_reason=bridge.get("reason"),
                expected_command_identity=owner,
                bridge_epoch=native.get("bridge_epoch"),
                controller_session=native.get("controller_session"),
                generation=native.get("generation"), sequence=native.get("sequence"),
                status_sample_age_seconds=native.get("effective_age_seconds"),
                request_round_trip_seconds=bridge.get("controller_status_round_trip_seconds"),
                controller_state=native_status,
                native_request_acknowledgment={key: native.get(key) for key in (
                    "last_operation", "last_request_accepted", "last_request_generation",
                    "last_request_sequence", "last_request_issued_ns")},
                ownership_state={key: native.get(key) for key in (
                    "available", "active", "command_pending", "admission_quarantined")},
                interlock_snapshot=interlock,
                stop_result=context.get("stop_result"),
                native_stop_certificate=context.get("native_stop_certificate"),
                stop_evidence_availability=context.get("stop_evidence_availability", "not_provided"),
            )))
            evidence["unavailable_fields"] = [key for key in (
                "bridge_epoch", "controller_session", "generation", "sequence",
                "status_sample_age_seconds", "request_round_trip_seconds", "controller_state", "interlock_snapshot",
                "stop_result", "native_stop_certificate"
            ) if evidence[key] is None]
        except Exception as exc:
            # Diagnostic formatting must not turn a refusal into an exception.
            evidence.update(evidence_error=str(exc), unavailable_fields=["rejected_inputs"])
        if diagnostics is not None:
            diagnostics.update(evidence)
            evidence = diagnostics
        try:
            logging.getLogger(__name__).warning(
                "marvin_stationary_refusal %s", json.dumps(evidence, default=str, sort_keys=True))
        except Exception:
            pass  # Logging failure cannot change the guard's False result.
        return False

    def _marvin_interruption_stationary(self, bridge, interruption, *, interlock_status=None,
                                       diagnostics=None):
        controller = bridge.get("guarded_controller") or {}
        interlock = None
        def refuse(predicate):
            refused = self._record_marvin_stationary_refusal(
                predicate, bridge, interruption, interlock, diagnostics)
            try:
                from marvin_progress_diagnostics import cooperative_control_event
                owner = getattr(self, 'parent', self)
                cooperative_control_event(getattr(owner, '_find_marvin_fleet', None),
                    'cooperative_native_refusal', action='stationary_check', robot_scope=getattr(self, 'robot_id', 'mayday'),
                    detail=dict(failed_predicate=predicate,
                        status_age_seconds=controller.get('effective_age_seconds'),
                        request_rtt_seconds=bridge.get('controller_status_round_trip_seconds'),
                        cancellation_triggered=False))
            except Exception:
                pass
            return refused
        try:
            interlock = interlock_status if interlock_status is not None else (
                self.forward_interlock.status() if self.forward_interlock is not None else {})
        except Exception as exc:
            if diagnostics is None:
                diagnostics = {}
            diagnostics["interlock_status_error"] = str(exc)
            return refuse("interlock.status_exception")
        if not isinstance(controller, dict):
            return refuse("controller.status_is_dict")
        if not isinstance(interlock, dict):
            return refuse("interlock.status_is_dict")
        age, rtt = controller.get("effective_age_seconds"), bridge.get("controller_status_round_trip_seconds")
        # HTTP duration remains diagnostic. Validate native source/progression separately.
        if type(age) not in (int, float):
            return refuse("controller.status_age_numeric")
        if type(rtt) not in (int, float):
            return refuse("bridge.request_rtt_numeric")
        if not math.isfinite(age):
            return refuse("controller.status_age_finite")
        if not math.isfinite(rtt):
            return refuse("bridge.request_rtt_finite")
        if age < 0:
            return refuse("controller.status_age_nonnegative")
        if rtt < 0:
            return refuse("bridge.request_rtt_nonnegative")
        from robot_bridge.status_observation import validate as validate_status_observation
        observed, predicate = validate_status_observation(bridge, now=time.monotonic())
        if not observed:
            return refuse("status_observation." + predicate)
        if type(controller.get("protocol_version")) is not int:
            return refuse("controller.protocol_version_integer")
        if type(controller.get("generation")) is not int:
            return refuse("controller.generation_integer")
        if controller["generation"] < 0:
            return refuse("controller.generation_nonnegative")
        for key in ("controller_session", "bridge_epoch"):
            if not isinstance(controller.get(key), str):
                return refuse("controller." + key + "_string")
            if not controller[key]:
                return refuse("controller." + key + "_nonempty")
            if controller[key] != interruption.get(key):
                return refuse("controller." + key + "_matches_owner")
        for key in ("sequence", "last_operation", "last_request_generation",
                    "last_request_sequence", "last_request_issued_ns"):
            if type(controller.get(key)) is not int:
                return refuse("controller." + key + "_integer")
            if controller[key] < 0:
                return refuse("controller." + key + "_nonnegative")
        if controller.get("last_request_accepted") is not True:
            return refuse("controller.last_request_accepted")
        if bridge.get("ok") is not True:
            return refuse("bridge.ok")
        if bridge.get("status") != "READY":
            return refuse("bridge.ready")
        if bridge.get("ros_ready") is not True:
            return refuse("bridge.ros_ready")
        for key in ("linear_x", "linear_y", "angular_z"):
            motion = bridge.get("motion") or {}
            if type(motion.get(key)) not in (int, float) or motion[key] != 0:
                return refuse("bridge.motion." + key + "_zero")
        if bridge["motion"].get("streaming") is not False:
            return refuse("bridge.motion.not_streaming")
        if controller.get("available") is not True:
            return refuse("controller.available")
        if controller.get("protocol_version") != 1:
            return refuse("controller.protocol_version_one")
        for key in ("controller_session", "bridge_epoch", "generation"):
            if controller.get(key) != interruption.get(key):
                return refuse("controller." + key + "_matches_owner")
        for key, expected in (("active", False), ("gait_zero", True),
                              ("command_pending", False), ("admission_quarantined", False)):
            if controller.get(key) is not expected:
                return refuse("controller." + key + ("_true" if expected else "_false"))
        for key in ("linear_x", "linear_y", "angular_z"):
            if type(controller.get(key)) not in (int, float) or controller[key] != 0:
                return refuse("controller." + key + "_zero")
        for key in ("active_forward", "pending_forward", "stop_pending"):
            if interlock.get(key) is not False:
                return refuse("interlock." + key + "_false")
        if interlock.get("last_stop_error") is not None:
            return refuse("interlock.no_stop_error")
        return True

    def _marvin_visual_arrival_evidence(self, observation):
        """One camera candidate; no LiDAR, calibration, or distance inference."""
        result = evaluate_marvin_pursuit_arrival(observation)
        return dict(result, observation=copy.deepcopy(observation), motion_authorized=False)

    def _marvin_stationary_arrival_deadline(self, observation, state, mission_deadline=None):
        """One stopped sensing budget; never extends evidence or motion leases."""
        started = time.monotonic()
        base = self.behavior_manager.MARVIN_POST_TURN_FRAME_TIMEOUT_SECONDS
        window = base
        if observation.get("target_mode") == "apriltag":
            support = observation.get("apriltag_support") or []
            receipts = [item.get("received_monotonic_seconds") for item in support]
            # Both receipts belong to this Runtime, unlike camera source clocks.
            if (len(receipts) == 2 and all(type(x) in (int, float) and math.isfinite(x)
                    for x in receipts) and 0 < receipts[1] - receipts[0] <= 1.0):
                cadence = receipts[1] - receipts[0]
                rtt = state["controller_status_round_trip_seconds"]  # Already native-validated.
                poll = BehaviorManager.MARVIN_POST_TURN_FRAME_POLL_SECONDS
                # One extra pair at the observed delivery cadence, with room for
                # the existing stationary check/poll; at most two original windows.
                window += min(base, max(2 * cadence, 2 * rtt, 2 * poll))
        deadline = started + window
        if mission_deadline is not None:
            if type(mission_deadline) not in (int, float) or not math.isfinite(mission_deadline):
                return started  # An invalid outer bound cannot authorize waiting.
            deadline = min(deadline, mission_deadline)
        return deadline

    def _confirm_marvin_visual_arrival(self, observation, execution_guard, *, verified_stop=None,
                                      confirmation_deadline=None):
        """Use existing bounded camera refresh while STOP/ownership stay verified."""
        result = self._marvin_visual_arrival_evidence(observation)
        stopper = getattr(self, '_marvin_cooperative_final_stop', None)
        if not result.get("candidate"):
            # A cooperative pair may expire between the caller's candidate
            # check and this entry. Classify that handoff at original receipt;
            # it grants only the existing stopped refresh, no arrival credit.
            receipt = observation.get("received_monotonic_seconds")
            previous = (evaluate_marvin_pursuit_arrival(observation, now_monotonic=receipt)
                if callable(stopper) and observation.get("target_mode") == "apriltag"
                and type(receipt) in (int, float) and math.isfinite(receipt)
                and 0 <= receipt <= time.monotonic() else {})
            if not (result.get("reason") == "apriltag_identity_unverified"
                    and previous.get("candidate") is True
                    and previous.get("arrival_basis") == "operator_reference_apriltag_area"
                    and required_arrival_observations(previous) == 2
                    and (observation.get("apriltag") or {}).get("source_freshness_required") is True
                    and any(not tag_frame_current(t) for t in observation.get("apriltag_support", []))):
                # Observation validity is not successful arrival confirmation.
                return dict(result, ok=False)
            result = dict(previous, observation=copy.deepcopy(observation), motion_authorized=False)
        try:
            stop = ((stopper() if callable(stopper) else self.robot_client.stop())
                if verified_stop is None else verified_stop)
        except Exception:
            return dict(result, ok=False, reason="find_marvin_visual_arrival_stop_unverified")
        state = self._marvin_bridge_ready_and_stopped()
        owner = state.get("guarded_controller") or {}
        if (not execution_guard() or not isinstance(stop, dict) or stop.get("ok") is not True
                or not self._marvin_interruption_stationary(state, owner)):
            return dict(result, ok=False, reason="find_marvin_visual_arrival_stop_unverified")
        required_frames=required_arrival_observations(result)
        if required_frames is None:
            return dict(result,ok=False,reason="operator_arrival_reference_invalid")
        frames = [observation]
        tag_mode = observation.get("target_mode") == "apriltag"
        source_floor = observation["source_frame_stamp_ns"]
        receipt_floor = observation["received_monotonic_seconds"]
        identity = observation.get("identity_source_frame_stamp_ns")
        deadline = self._marvin_stationary_arrival_deadline(observation, state, confirmation_deadline)
        # The cooperative operator-reference contract uses two disjoint ID0
        # pairs observed while this same native STOP remains current. Validate
        # EACH pair while fresh, rather than re-aging an already accepted pair
        # after waiting for the next one. This grants no cached motion authority.
        sequential_stationary = (tag_mode and callable(stopper) and required_frames == 2
            and result.get("arrival_basis") == "operator_reference_apriltag_area")
        accepted_at = []
        def record_candidate(value, evidence, accepted):
            checked = time.monotonic()
            self._retain_marvin_diagnostic("record_evidence", "stationary_arrival_observation", dict(
                source_frame_stamp_ns=value.get("source_frame_stamp_ns"),
                identity_source_frame_stamp_ns=value.get("identity_source_frame_stamp_ns"),
                checked_monotonic_seconds=checked, accepted=accepted,
                reason=evidence.get("reason"), streak=len(frames),
                confirmation_deadline_monotonic_seconds=deadline,
                minimum_normalized_area=evidence.get("minimum_normalized_area"),
                measured_normalized_area=evidence.get("measured_normalized_area")))
            return checked
        if sequential_stationary:
            # STOP/status acquisition may itself age the initial camera pair.
            result = self._marvin_visual_arrival_evidence(observation)
            if not result.get("candidate"):
                frames = []
            checked = record_candidate(observation, result, bool(frames))
            if frames: accepted_at.append(checked)
        try:
            while len(frames) < required_frames:
                if not execution_guard() or time.monotonic() >= deadline:
                    return dict(result, ok=False, reason="find_marvin_visual_arrival_confirmation_expired")
                frame = self._observe_find_marvin_v2(
                    reacquisition_source_floor=source_floor, allow_tracker_continuity=True,
                    **({"camera_deadline": deadline} if tag_mode else {}))
                if tag_mode:
                    self._retain_marvin_diagnostic("observe", frame)
                fresh = self._marvin_visual_arrival_evidence(frame)
                after = self._marvin_bridge_ready_and_stopped()
                if (not execution_guard() or not self._marvin_interruption_stationary(after, owner)
                        or (after.get("motion") or {}).get("last_command_at") != (state.get("motion") or {}).get("last_command_at")):
                    return dict(result, ok=False, reason="find_marvin_visual_arrival_stop_unverified")
                if sequential_stationary:
                    fresh = self._marvin_visual_arrival_evidence(frame)  # After the native status request too.
                stamp, receipt = frame.get("source_frame_stamp_ns"), frame.get("received_monotonic_seconds")
                advancing = (type(stamp) is int and stamp > source_floor
                    and type(receipt) in (int, float) and math.isfinite(receipt) and receipt > receipt_floor)
                if (not fresh.get("candidate") or not advancing
                        or frame.get("target_mode", "gemini") != observation.get("target_mode", "gemini")
                        or (frame.get("identity_source_frame_stamp_ns") != identity
                            and not tag_mode)
                        or tag_mode and (type(frame.get("identity_source_frame_stamp_ns")) is not int
                            or frame["identity_source_frame_stamp_ns"] <= source_floor)):
                    if not tag_mode or frame.get("target_mode") != "apriltag":
                        return dict(fresh, ok=False, reason="find_marvin_visual_arrival_consistency_unverified")
                    frames = []  # A visual miss resets the streak, never the stationary deadline.
                    if sequential_stationary:
                        accepted_at = []
                        record_candidate(frame, fresh, False)
                    result = fresh
                    if type(stamp) is int:
                        source_floor = max(source_floor, stamp)
                    if type(receipt) in (int, float) and math.isfinite(receipt):
                        receipt_floor = max(receipt_floor, receipt)
                    remaining = deadline - time.monotonic()
                    if remaining > 0:
                        time.sleep(min(BehaviorManager.MARVIN_POST_TURN_FRAME_POLL_SECONDS, remaining))
                    continue
                if tag_mode and frame.get("apriltag_pair_reacquired") is True:
                    frames = []  # This recovered pair starts a new streak after its internal miss.
                    if sequential_stationary: accepted_at = []
                frames.append(frame)
                if sequential_stationary:
                    accepted_at.append(record_candidate(frame, fresh, True))
                source_floor, receipt_floor = stamp, receipt
                if tag_mode:
                    result = fresh
                    while not sequential_stationary and frames and not self._marvin_visual_arrival_evidence(frames[0]).get("candidate"):
                        frames.pop(0)  # Expired prefix cannot supply completion credit.
            if time.monotonic() >= deadline or not all(
                    self._marvin_visual_arrival_evidence(f).get("candidate")
                    for f in (frames[-1:] if sequential_stationary else frames)):
                return dict(result, ok=False, reason="find_marvin_visual_arrival_confirmation_expired")
            return dict(result, ok=True, reason=("find_marvin_apriltag_safe_approach_complete" if observation.get("target_mode") == "apriltag"
                    else "find_marvin_camera_safe_approach_complete"),
                controller_owner=dict(owner), visual_frames=copy.deepcopy(frames),
                required_observations=required_frames,observation=copy.deepcopy(frames[-1]),
                stationary_observation_acceptance_monotonic_seconds=accepted_at,
                confirmation_freshness_basis=("each_pair_fresh_under_unchanged_native_STOP"
                    if sequential_stationary else "simultaneously_fresh_observations"))
        finally:
            self._reset_marvin_alignment_consensus()  # Confirmation never dispatches.

    def _wait_for_marvin_blocked_route(self, *, expected_session, lidar, association,
                                     execution_guard, diagnostics, history, detour_context=None, interruption=None,
                                     camera_source_floor=None, open_space_confirmed=False, camera_only=False,
                                     pre_start_cache_busy=False, completed_forward_actions=0,
                                     camera_deadline=None):
        """Stationary wakeup or conditional terminal evidence, never motion authority.

        The historical camera bearing only selects when to acquire fresh
        identity. It cannot authorize movement, arrival or reuse a camera stamp.
        Counters/time are cumulative across every blocked episode in a mission.
        """
        failure = None
        started = time.monotonic()
        _marvin_navigation_shadow_wait_stationary = False
        prior_total = diagnostics["blocked_wait_total_seconds"]
        entry_route = association.get("route") or {}
        blocked_turn = association.get("blocked_turn")
        sequence = lidar.get("acquisition_sequence") if isinstance(lidar, dict) else None
        diagnostics.update(blocked_wait_active=True,
            blocked_wait_initial_lidar_sequence=sequence,
            blocked_wait_latest_lidar_sequence=sequence,
            blocked_wait_route_obstructed=(entry_route.get("route_to_marvin_obstructed")
                if interruption is not None else True), blocked_wait_geometry_changed=False,
            blocked_wait_camera_recheck_performed=False, blocked_wait_resume_reason=None)
        with self._state_lock:
            self._marvin_alignment_observation = None  # Expire, never consume, old authority.
        self._reset_marvin_alignment_consensus()

        def publish():
            diagnostics["blocked_wait_total_seconds"] = prior_total + max(0.0, time.monotonic() - started)
            self._publish_behavior_tracking({"behavior": "FIND_OBJECT", "target": "marvin",
                "state": "BLOCKED_WAIT", **diagnostics})
            if getattr(self, "_marvin_navigation_shadow", None) is not None and _marvin_navigation_shadow_wait_stationary:
                self._emit_marvin_navigation_shadow("BLOCKED_WAIT", diagnostics=diagnostics,
                    producer_session=expected_session, acquisition_sequence=sequence)

        def done(reason, *, ok=False, route=None, completion=None, found=None):
            publish()
            diagnostics["blocked_wait_active"] = False
            diagnostics["blocked_wait_resume_reason"] = reason if ok else None
            return {"ok": ok, "reason": reason, "entry_route": entry_route, "route": route,
                    "camera_floor": camera_source_floor, "safe_approach_evidence": completion,
                    "marvin_found_evidence": found}

        if not camera_only and (interruption is None and (entry_route.get("valid") is not True
                or (entry_route.get("route_to_marvin_obstructed") is not True
                    and blocked_turn not in ("LEFT","RIGHT") and not open_space_confirmed))
                or type(sequence) is not int or sequence < 0):
            return done("find_marvin_blocked_wait_evidence_invalid")
        if not execution_guard():
            return done(failure or "find_marvin_mission_preempted")
        try:
            # A correlated interruption already stopped this child. Revalidate
            # its current exact scoped receipt instead of revoking ownership.
            scoped_stop = getattr(self, '_marvin_cooperative_final_stop', None)
            stop = scoped_stop() if interruption is not None and callable(scoped_stop) else self.robot_client.stop()
        except Exception:
            return done("find_marvin_blocked_wait_stop_failed")
        bridge = self._marvin_bridge_ready_and_stopped()
        if (not isinstance(stop, dict) or stop.get("ok") is not True
                or stop.get("delivery_uncertain") not in (None, False)
                or (stop.get("stop_result") or {}).get("delivery_uncertain") not in (None, False)
                or bridge.get("ok") is not True or bridge.get("status") != "READY"):
            return done("find_marvin_blocked_wait_stop_failed")
        stationary_owner = interruption or bridge.get("guarded_controller") or {}
        if (camera_only or interruption is not None or open_space_confirmed) and not self._marvin_interruption_stationary(bridge, stationary_owner):
            return done("find_marvin_interruption_stationary_unverified")
        command_at = (bridge.get("motion") or {}).get("last_command_at")
        native_floor = interruption["scan_floor"] if interruption is not None else None
        native_seen = native_floor if interruption is not None else (
            _marvin_native_lidar_identity(lidar) if open_space_confirmed and not camera_only else None)
        revision_fields = ("sequence", "last_operation", "last_request_generation", "last_request_sequence", "last_request_issued_ns")
        controller_revision = tuple((bridge.get("guarded_controller") or {}).get(k) for k in revision_fields)
        failure = None
        original_guard = execution_guard
        def stopped_guard():
            nonlocal failure
            if not original_guard():
                return False
            if camera_only or interruption is not None or open_space_confirmed:
                state = self._marvin_bridge_ready_and_stopped()
                if (not self._marvin_interruption_stationary(state, stationary_owner)
                        or (state.get("motion") or {}).get("last_command_at") != command_at):
                    failure = "find_marvin_interruption_stationary_unverified"
                    return False
                if tuple((state.get("guarded_controller") or {}).get(k) for k in revision_fields) != controller_revision:
                    failure = "find_marvin_interruption_owner_changed"
                    return False
            return True
        execution_guard = stopped_guard

        boundary_checked = False
        completion = None
        found = None
        identity_ready = not open_space_confirmed
        def observe_stopped_target(snapshot):
            nonlocal camera_source_floor, failure, completion, found, identity_ready, association
            if type(camera_source_floor) is not int or not execution_guard():
                return
            state = self._marvin_bridge_ready_and_stopped()
            owner = state.get("guarded_controller") or {}
            if not self._marvin_interruption_stationary(state, owner):
                failure = "find_marvin_interruption_stationary_unverified"
                return
            observation = self._observe_find_marvin_v2(
                reacquisition_source_floor=camera_source_floor, allow_tracker_continuity=True)
            if camera_only:
                self._retain_marvin_diagnostic("observe", observation)
            self._reset_marvin_alignment_consensus()
            frame = observation.get("source_frame_stamp_ns")
            identity = observation.get("identity_source_frame_stamp_ns")
            absent = (observation.get("target_absence_confirmed") is True
                and observation.get("identity_confirmed") is False
                and type(identity) is int and type(frame) is int
                and camera_source_floor < identity < frame
                and self._marvin_motion_stamp_is_fresh(frame, observation.get("received_monotonic_seconds")))
            if type(frame) is int and frame > camera_source_floor:
                camera_source_floor = frame
            evidence = self._marvin_visual_arrival_evidence(observation)
            diagnostics["blocked_wait_camera_recheck_performed"] = True
            diagnostics["blocked_wait_last_proximity_reason"] = evidence["reason"]
            if evidence.get("candidate"):
                confirmed = self._confirm_marvin_visual_arrival(observation, execution_guard,
                    verified_stop=stop, confirmation_deadline=camera_deadline)
                if confirmed.get("ok"):
                    completion = confirmed
                else:
                    failure = confirmed["reason"]
                    if failure == "find_marvin_visual_arrival_confirmation_expired":
                        observation = confirmed.get("observation") or observation
            # A known native refusal and an accounted stopped approach may
            # finish identification without claiming calibrated arrival. Cache
            # contention keeps its existing fresh-sensing continuation instead.
            if (camera_only and not pre_start_cache_busy and completion is None
                    and type(completed_forward_actions) is int and completed_forward_actions > 0
                    and (stop.get("stop_result") or {}).get("ok") in (None, True)
                    and (stop.get("stop_result") or {}).get("controller_gait_zero") in (None, True)
                    and failure in (None, "find_marvin_visual_arrival_confirmation_expired")
                    and execution_guard()):
                identified = evaluate_tag_found(observation)
                if identified["identified"] and identified["near_target"]:
                    failure = None
                    found = dict(identified, observation=copy.deepcopy(observation),
                        controller_owner=dict(stationary_owner), blocking_reason=diagnostics["blocked_wait_reason"],
                        completed_forward_actions=completed_forward_actions)
            identity_ready = absent or (observation.get("ok") is True
                and observation.get("identity_confirmed") is True
                and self._marvin_motion_stamp_is_fresh(frame, observation.get("received_monotonic_seconds")))
            if identity_ready:
                association = observation.get("arrival") or association
            return snapshot

        _marvin_navigation_shadow_wait_stationary = True
        publish()
        # Camera completion is independent of whether collision scans can
        # advance now. No movement can resume without the existing fresh gates.
        observe_stopped_target(lidar)
        if completion is not None:
            return done(completion["reason"], completion=completion)
        if found is not None:
            return done("find_marvin_found_approach_stopped", found=found)
        if failure is not None:
            return done(failure)
        if pre_start_cache_busy:
            # A failed cache read supplies no rejected scan. Capture a new
            # stopped floor, then reuse the bounded advancing-scan wait below.
            expected_session, lidar = self._active_localization_lidar_is_current(include_noncurrent=True)
            native_seen = _marvin_native_lidar_identity(lidar)
            sequence = lidar.get("acquisition_sequence") if isinstance(lidar, dict) else None
            if not camera_only or native_seen is None or type(sequence) is not int:
                return done("find_marvin_cache_busy_refresh_evidence_unavailable")
            diagnostics.update(blocked_wait_initial_lidar_sequence=sequence,
                blocked_wait_route_obstructed=None)  # Contention proves no obstacle.
        while execution_guard():
            remaining = self.MARVIN_BLOCKED_WAIT_MAX_SECONDS - (prior_total + time.monotonic() - started)
            if diagnostics["blocked_wait_recheck_count"] >= self.MARVIN_BLOCKED_WAIT_MAX_RECHECKS or remaining <= 0:
                return done("find_marvin_blocked_wait_exhausted")
            interval = min(MAX_RECHECK_SECONDS,
                INITIAL_RECHECK_SECONDS * 2 ** min(diagnostics["blocked_wait_recheck_count"], 2))
            diagnostics["blocked_wait_interval_seconds"] = interval
            if open_space_confirmed or camera_only:
                diagnostics["blocked_wait_recheck_count"] += 1
            publish()
            wake_at = time.monotonic() + min(interval, remaining)
            while time.monotonic() < wake_at:
                if not execution_guard():
                    return done(failure or "find_marvin_mission_preempted")
                sleep_seconds = wake_at - time.monotonic()
                if not math.isfinite(sleep_seconds) or sleep_seconds <= 0:
                    break
                time.sleep(min(self.MARVIN_NEW_LIDAR_POLL_SECONDS, sleep_seconds))
            if not execution_guard():
                return done(failure or "find_marvin_mission_preempted")
            if camera_only:
                if pre_start_cache_busy:
                    remaining = self.MARVIN_BLOCKED_WAIT_MAX_SECONDS - (prior_total + time.monotonic() - started)
                    if remaining <= 0:
                        return done("find_marvin_blocked_wait_exhausted")
                    wait = self._wait_for_new_marvin_lidar_evidence(
                        expected_session=expected_session, previous_sequence=sequence,
                        previous_native_identity=native_seen, execution_guard=execution_guard,
                        timeout_seconds=min(self.MARVIN_NEW_LIDAR_TIMEOUT_SECONDS, remaining),
                        allow_stationary_currentness=True)
                    history.append({"cache_busy_refresh": wait, "motion_executed": False})
                    if wait.get("ok") is not True:
                        return done(failure or wait["reason"])
                    snapshot = wait["snapshot"]
                    sequence = snapshot["acquisition_sequence"]
                    native_seen = _marvin_native_lidar_identity(snapshot)
                    diagnostics["blocked_wait_latest_lidar_sequence"] = sequence
                observe_stopped_target(None)
                if completion is not None:
                    return done(completion["reason"], completion=completion)
                if found is not None:
                    return done("find_marvin_found_approach_stopped", found=found)
                if failure is not None:
                    return done(failure)
                if pre_start_cache_busy and identity_ready:
                    if prior_total + time.monotonic() - started >= self.MARVIN_BLOCKED_WAIT_MAX_SECONDS:
                        return done("find_marvin_blocked_wait_exhausted")
                    if not execution_guard():
                        return done(failure or "find_marvin_mission_preempted")
                    return done("find_marvin_cache_busy_fresh_evidence_received", ok=True)
                continue  # Collision refusal cannot authorize a test/replay of the old motion.
            bridge = self._marvin_bridge_ready_and_stopped()
            if (bridge.get("ok") is not True or bridge.get("status") != "READY"
                    or (bridge.get("motion") or {}).get("last_command_at") != command_at):
                return done("find_marvin_blocked_wait_bridge_changed")
            remaining = self.MARVIN_BLOCKED_WAIT_MAX_SECONDS - (prior_total + time.monotonic() - started)
            if remaining <= 0:
                return done("find_marvin_blocked_wait_exhausted")
            wait = self._wait_for_new_marvin_lidar_evidence(
                expected_session=expected_session, previous_sequence=sequence, execution_guard=execution_guard,
                timeout_seconds=min(self.MARVIN_NEW_LIDAR_TIMEOUT_SECONDS, remaining),
                allow_stationary_currentness=interruption is not None or open_space_confirmed,
                previous_native_identity=native_seen if open_space_confirmed else None)
            if wait.get("ok") is not True:
                return done(failure or wait["reason"])
            snapshot = wait["snapshot"]
            geometry = snapshot.get("local_motion_geometry") or {}
            sectors = geometry.get("sectors") or {}
            if (geometry.get("valid") is not True or any(
                    (sectors.get(name) or {}).get("available") is not True
                    or (sectors.get(name) or {}).get("valid_sample_count", 0) < MINIMUM_VALID_SAMPLES_PER_REQUIRED_SECTOR
                    for name, _, _ in OCTANT_SECTORS)):
                return done("find_marvin_blocked_wait_geometry_invalid")
            sequence = snapshot["acquisition_sequence"]
            collision = self._marvin_v2_motion_clearance({}, snapshot, current_action_jit=True)
            route = collision.get("route") or {}
            if collision.get("reason") in {"stale", "find_marvin_lidar_not_current"}:
                continue  # Existing stopped wait budget; never stale movement authority.
            if route.get("valid") is not True and interruption is None:
                return done(route.get("reason") or "find_marvin_blocked_wait_geometry_invalid")
            envelope_clear = False
            if open_space_confirmed and interruption is None:
                native_seen = _marvin_native_lidar_identity(snapshot)
            if interruption is not None:
                native = snapshot.get("bridge_scan_identity")
                if (not isinstance(native, dict) or native.get("producer_session") != native_floor["producer_session"]
                        or any(type(native.get(k)) is not int for k in ("acquisition_sequence", "source_stamp_ns"))
                        or native["acquisition_sequence"] < native_seen["acquisition_sequence"]
                        or native["source_stamp_ns"] < native_seen["source_stamp_ns"]
                        or (native["acquisition_sequence"] == native_seen["acquisition_sequence"]) !=
                           (native["source_stamp_ns"] == native_seen["source_stamp_ns"])):
                    return done("find_marvin_interruption_scan_identity_invalid")
                native_seen = native
                envelope_clear = (native["acquisition_sequence"] > native_floor["acquisition_sequence"]
                    and native["source_stamp_ns"] > native_floor["source_stamp_ns"]
                    and self._marvin_interrupted_envelope_clear(snapshot, interruption))
            if (interruption is None or
                    native_seen["acquisition_sequence"] > native_floor["acquisition_sequence"]
                    and native_seen["source_stamp_ns"] > native_floor["source_stamp_ns"]):
                refreshed = observe_stopped_target(snapshot)
                if isinstance(refreshed, dict):
                    snapshot = refreshed
                    sequence = snapshot["acquisition_sequence"]
                    if open_space_confirmed:
                        native_seen = _marvin_native_lidar_identity(snapshot)
                    collision = self._marvin_v2_motion_clearance({}, snapshot, current_action_jit=True)
                    route = collision.get("route") or {}
            if failure is not None or not execution_guard():
                return done(failure or "find_marvin_mission_preempted")
            if prior_total + time.monotonic() - started >= self.MARVIN_BLOCKED_WAIT_MAX_SECONDS:
                return done("find_marvin_blocked_wait_exhausted")
            if completion is not None:
                return done(completion["reason"], completion=completion)
            changed = material_route_change(entry_route, route) if route.get("valid") else False
            direct = evaluate_local_motion_safety(snapshot, expected_session=expected_session,
                linear_x=FIND_MARVIN_FORWARD_SPEED_MPS,
                duration=association.get("forward_duration") or FIND_MARVIN_FORWARD_MAX_SECONDS,
                complete_swept_footprint=True)
            cleared = route.get("route_to_marvin_obstructed") is False and direct.get("permitted") is True
            if blocked_turn in ("LEFT","RIGHT"):
                # An alignment intrusion waits for that same swept footprint,
                # not a different forward corridor. Never synthesize a Bridge
                # interruption certificate for this zero-transport refusal.
                cleared = self._marvin_interrupted_envelope_clear(snapshot,
                    {"axes":(0.,0.,.25),"duration":.50})
            diagnostics.update(blocked_wait_recheck_count=diagnostics["blocked_wait_recheck_count"] + (not open_space_confirmed),
                blocked_wait_latest_lidar_sequence=sequence,
                blocked_wait_route_obstructed=route.get("route_to_marvin_obstructed", None if interruption is not None else True),
                blocked_wait_geometry_changed=changed)
            history.append({"lidar_sequence": sequence, "producer_session": expected_session,
                "route": route, "direct_safety_permitted": direct.get("permitted") is True,
                "geometry_changed": changed, "camera_recheck_performed": False,
                "motion_executed": False, "source_stamp_consumed": False, "wait": wait,
                **({"bridge_scan_identity": native_seen, "protected_envelope_clear": envelope_clear,
                    "interrupted_stamp_transport_consumed": True} if interruption is not None else {})})
            publish()
            if identity_ready and (envelope_clear or interruption is None and cleared):
                return done("find_marvin_protected_envelope_cleared" if envelope_clear else
                    "find_marvin_blocked_wait_route_cleared", ok=True, route=route)
        return done(failure or "find_marvin_mission_preempted")

    def _refresh_marvin_avoidance_plan(self, *, tracker, expected_session,
                                      blocked_sequence, execution_guard):
        """Rebuild a stopped avoidance decision from one newer World Model scan.

        This is planning evidence only. The existing executor still consumes
        the camera stamp and independently obtains its final JIT safety scan.
        """
        wait = self._wait_for_new_marvin_lidar_evidence(
            expected_session=expected_session, previous_sequence=blocked_sequence,
            execution_guard=execution_guard)
        result = {
            "ok": False, "decision": None, "wait": wait,
            "blocked_forward_lidar_sequence": blocked_sequence,
            "avoidance_planning_lidar_sequence": None,
            "avoidance_lidar_refresh_required": True,
            "avoidance_lidar_refresh_wait_seconds": wait["wait_elapsed_seconds"],
            "avoidance_lidar_refresh_result": wait["reason"],
        }
        if wait["ok"] is not True:
            reason = ("find_marvin_avoidance_new_lidar_required"
                      if wait["reason"] == "find_marvin_new_lidar_evidence_timeout"
                      else wait["reason"])
            return dict(result, reason=reason, avoidance_lidar_refresh_result=reason)
        lidar = wait["snapshot"]
        result["avoidance_planning_lidar_sequence"] = lidar["acquisition_sequence"]
        if not execution_guard():
            return dict(result, reason="find_marvin_mission_preempted")
        if not self._marvin_motion_stamp_is_fresh(
                tracker.get("source_frame_stamp_ns"), tracker.get("received_monotonic_seconds")):
            return dict(result, reason="marvin_motion_observation_stale")
        association = self._marvin_v2_motion_clearance(tracker, lidar)
        result.update(lidar=lidar, association=association)
        if association.get("ok") is not True:
            return dict(result, reason=association.get("reason"))
        route = association.get("route") or {}
        if route.get("valid") is not True:
            return dict(result, reason=route.get("reason") or "marvin_route_geometry_unavailable")
        # Collision refresh cannot establish arrival or target distance.
        duration = association.get("forward_duration", FIND_MARVIN_FORWARD_MAX_SECONDS)
        direct = evaluate_local_motion_safety(
            lidar, expected_session=expected_session,
            linear_x=FIND_MARVIN_FORWARD_SPEED_MPS, duration=duration or FIND_MARVIN_FORWARD_MAX_SECONDS,
            complete_swept_footprint=True)
        result.update(direct=direct, forward_duration=duration)
        if direct.get("reason") not in {"protected_region_clear", "translation_protected_region_violated"}:
            return dict(result, reason=direct.get("reason"))
        if direct.get("permitted") and not route.get("route_to_marvin_obstructed"):
            return dict(result, ok=True, decision="FORWARD", reason="direct_path_restored")
        return dict(result, ok=True, decision="AVOID", reason="marvin_route_obstructed")

    def _execute_normal_marvin_find_mission_locked(
        self, mission, *, control_generation=None, proof_max_physical_actions=None,
        proof_continuation=None,
        proof_reverify_camera_floor=None,
        proof_reverify_lidar_floor=None,
    ):
        """Own the complete V2 observe/action/STOP loop for one mission."""
        if proof_max_physical_actions is not None and (
                type(proof_max_physical_actions) is not int or proof_max_physical_actions != 1
                or not self._marvin_live_proof_owner_is_current(mission)):
            return {"ok": False, "reason": "marvin_live_proof_owner_or_limit_invalid"}
        proof_dispatches = 0
        proof_post_action_evidence = None
        proof_semantic_miss = None
        behavior = self.behavior_manager
        camera_only = (getattr(mission, "marvin_target_mode", "gemini") == "apriltag"
            and proof_max_physical_actions is None and proof_continuation is None)
        continuous_camera_search = camera_only and not FULL_SEARCH_MOTION_ENABLED
        open_space_confirmed = (getattr(mission, "marvin_open_space_confirmed", False) is True
                                and proof_max_physical_actions is None)
        if control_generation is None:
            control_generation = self._control_generation
        history = []
        reacquisition_history = []
        tracker_loss_history = []
        lidar_wait_history = []
        lidar_recovery_history = []
        stationary_lidar_recovery_history = []
        stationary_lidar_reobserve_floor = None
        stationary_lidar_scan_pending = False
        avoidance_history = []
        avoidance_lidar_refresh_history = []
        blocked_wait = blocked_wait_diagnostics()
        blocked_wait_history = []
        blocked_resume_context = None
        avoidance = {"local_avoidance_active": False, "local_avoidance_actions": 0,
                     "last_detour_direction": None, "left_clearance_m": None,
                     "right_clearance_m": None, "direct_path_blocked": False,
                     "avoidance_reason": None, "last_detour_improved_direct_path": None,
                     "route_to_marvin_obstructed": False, "previous_action_type": None,
                     "progress_improved": None, "selected_action_type": None,
                     "blocked_forward_lidar_sequence": None,
                     "avoidance_planning_lidar_sequence": None,
                     "avoidance_lidar_refresh_required": False,
                     "avoidance_lidar_refresh_wait_seconds": None,
                     "avoidance_lidar_refresh_result": None,
                     "local_bypass_active": False, "local_bypass_side": None,
                     "local_bypass_target_x_m": None, "local_bypass_target_y_m": None,
                     "local_bypass_actions": 0, "local_bypass_reason": None}
        previous_clearances = None
        previous_selection = None
        lateral_progress = None  # First stopped measured outcome, never a motion grant.
        detour_context = DetourContext()
        phase_history = []
        veto_reobserve_floor = None
        dispatch_reobserve_floor = None
        dispatch_reverify_count = 0
        watchdog_dispatch_deadline_reached = False
        planned_action_duration = .50
        consecutive_lidar_interruptions = 0
        consecutive_lidar_currentness_failures = 0
        lidar_currentness_reobserve_pending = False
        reacquisition_attempts = 0
        consecutive_reacquisition_failures = 0
        search_turns = 0
        commanded_left_search_radians = 0.0
        slow_search_latched = False
        search_coverage = SearchCoverage()
        search_locations = []
        relocations = 0
        relocation_evidence = None
        # Admission is process-local and never renewed by queueing or duplicate
        # submissions. Acquisition changes the applicable deadline only once.
        admitted_at = getattr(mission, "_marvin_apriltag_admitted_monotonic_seconds", None)
        admission_valid = (type(admitted_at) in (int, float) and math.isfinite(admitted_at)
            and 0 <= admitted_at <= time.monotonic())
        mission_deadline = (admitted_at + self.MARVIN_APRILTAG_MISSION_TIMEOUT_SECONDS
            if continuous_camera_search and admission_valid else None)
        search_deadline = (admitted_at + self.MARVIN_APRILTAG_SEARCH_TIMEOUT_SECONDS
            if continuous_camera_search and admission_valid else None)
        first_acquired_at = None
        approach_deadline = None
        camera_deadline = (min(search_deadline, mission_deadline)
            if continuous_camera_search and admission_valid else None)
        acquired = False
        last_visible_reference = None
        lost_search_reference = None
        observation = None
        previous_stamp = None
        action_finished_monotonic_seconds = None
        prior_action_state = None
        camera_floor_stamp = None
        expected_identity_stamp = None
        proof_resume_observation_pending = proof_continuation is not None
        if proof_continuation is not None:
            c = proof_continuation
            avoidance = copy.deepcopy(c.avoidance)
            previous_selection = copy.deepcopy(c.previous_selection)
            detour_context = c.detour_context
            previous_clearances = copy.deepcopy(c.previous_clearances)
            avoidance_history = copy.deepcopy(c.avoidance_history)
            avoidance_lidar_refresh_history = copy.deepcopy(c.avoidance_lidar_refresh_history)
            previous_stamp = c.previous_stamp
            camera_floor_stamp = max(c.camera_floor_stamp,
                proof_reverify_camera_floor if proof_reverify_camera_floor is not None else c.camera_floor_stamp)
            # Prior identity is historical evidence, never resumed authority.
            action_finished_monotonic_seconds = c.action_finished_monotonic_seconds
            prior_action_state = c.last_action_state
            acquired = c.acquired
            search_turns = c.search_turns
            reacquisition_attempts = c.reacquisition_attempts
            consecutive_reacquisition_failures = c.consecutive_reacquisition_failures
            self._marvin_last_action_lidar_evidence = c.action_lidar_evidence
        retain = self._retain_marvin_diagnostic
        retain("begin", mission.mission_id,
               expected_session=getattr(self.lidar_worker, "session", None),
               camera_model=self.marvin_camera_model)
        if getattr(self, "_marvin_navigation_shadow", None) is not None:
            self._marvin_navigation_shadow_mission_id = mission.mission_id
            self._marvin_navigation_shadow_geometry = None
            self._emit_marvin_navigation_shadow("MISSION_BEGIN", mission_id=mission.mission_id)
        self._reset_marvin_alignment_consensus()
        clear_episode = getattr(behavior, "_clear_marvin_v2_tracker_episode", None)
        if proof_continuation is None and callable(clear_episode):
            handoff = getattr(behavior, "prepare_find_marvin_tracker_handoff", None)
            if proof_max_physical_actions is None and callable(handoff):
                handoff()  # Retains recent identity only; fresh semantics/frames still required.
            else:
                clear_episode()  # Proof boundaries still require new semantic acquisition.

        def current():
            mission_current = self._marvin_mission_context_is_current(mission, control_generation)
            watchdog_ok = (not watchdog_dispatch_deadline_reached
                and detour_context.watchdog.exhaustion(time.monotonic(), include_phase=False) is None)
            deadline_ok = camera_deadline is None or time.monotonic() < camera_deadline
            current.decision = dict(mission_context_current=mission_current,
                watchdog_not_exhausted=watchdog_ok, mission_deadline_not_exhausted=deadline_ok)
            return mission_current and watchdog_ok and deadline_ok

        def action_current():
            nonlocal watchdog_dispatch_deadline_reached
            if not current():
                action_current.decision = dict(current.decision, action_fits_deadline=None,
                    reason="MISSION_CONTEXT_LOST" if not current.decision["mission_context_current"]
                        else "MISSION_DEADLINE_EXHAUSTED" if not current.decision["mission_deadline_not_exhausted"]
                        else "DETOUR_DEADLINE_EXHAUSTED")
                return False
            if camera_deadline is not None and time.monotonic() + planned_action_duration > camera_deadline:
                watchdog_dispatch_deadline_reached = True
                action_current.decision = dict(current.decision, action_fits_deadline=False,
                    reason="ACTION_NO_LONGER_FITS_MISSION_DEADLINE")
                return False
            if not detour_context.watchdog.action_fits_deadline(time.monotonic(), planned_action_duration):
                watchdog_dispatch_deadline_reached = True
                action_current.decision = dict(current.decision, action_fits_deadline=False,
                    reason="ACTION_NO_LONGER_FITS_DEADLINE")
                return False
            action_current.decision = dict(current.decision, action_fits_deadline=True, reason=None)
            return True

        def enter_phase(phase, evidence, *, side=None):
            nonlocal detour_context, lateral_progress
            before = detour_context.phase
            prior_side = detour_context.committed_side
            detour_context = detour_context.enter(phase, evidence, side=side,
                now=time.monotonic() if proof_max_physical_actions is None else None)
            if (detour_context.phase in {Phase.PASS_OBSTACLE, Phase.REJOIN, Phase.DIRECT, Phase.ARRIVED}
                    or prior_side != detour_context.committed_side):
                lateral_progress = None
            if before != detour_context.phase:
                phase_history.append(dict(from_phase=before.value, phase=phase.value,
                    committed_side=detour_context.committed_side, evidence=asdict(evidence)))

        def clear_bypass(reason):
            avoidance.update(local_bypass_active=False, local_bypass_side=None,
                local_bypass_target_x_m=None, local_bypass_target_y_m=None, local_bypass_reason=reason,
                bypass_target_x_m=None, bypass_target_y_m=None, bypass_distance_m=None,
                bypass_bearing_deg=None, route_to_bypass_obstructed=None,
                bypass_corridor_occupancy=None, bypass_corridor_overlap_m=None, bypass_forward_permitted=False)

        def record_avoidance_reassessment(route, association):
            nonlocal lateral_progress
            # Capture the first valid reassessment of the last physical detour.
            # Later alignment or planning must not overwrite that action's outcome.
            if (not previous_selection or
                    (history and history[-1].get("motion_executed") is not True) or
                    (history[-1]["state"] if history else prior_action_state) != "AVOIDING"
                    or not route.get("valid") or not avoidance_history
                    or avoidance_history[-1].get("actual_route_occupancy") is not None):
                return
            bypass = (association.get("local_bypass_candidates") or {}).get(previous_selection.get("direction"))
            progress = evaluate_avoidance_progress(previous_selection, route, bypass)
            avoidance_history[-1]["post_action_bypass"] = bypass
            improved = progress["meaningful_progress"]
            if (previous_selection.get("action_type") in {"STRAFE_LEFT", "STRAFE_RIGHT"}
                    and (not history or history[-1]["result"].get("full_step_completed") is True
                         and history[-1]["result"].get("interrupted") is not True)):
                # Historical measured outcome only. Alignment/replanning cannot
                # create handoff credit; every bypass still needs fresh JIT.
                before_passage = Passage.from_selection(previous_selection)
                after_passage = Passage.from_native(association, previous_selection.get("direction"))
                if (before_passage is not None and after_passage is not None
                        and before_passage.session == after_passage.session
                        and after_passage.sequence > before_passage.sequence):
                    # Reuse the watchdog's measured CLEAR_SIDE criterion. This
                    # frozen first outcome survives alignment and vetoes, but
                    # expires when passage is established or the side changes.
                    gain = after_passage.center_separation_m - before_passage.center_separation_m
                    opposite = "RIGHT" if after_passage.side == "LEFT" else "LEFT"
                    old_clearance = previous_selection.get(opposite.lower() + "_clearance_m")
                    lateral_progress = dict(completed_strafe=True,
                        producer_session=after_passage.session, side=after_passage.side,
                        acquisition_sequence=after_passage.sequence,
                        meaningful_progress=(after_passage.pass_safe and not before_passage.pass_safe
                            or gain >= MATERIAL_GEOMETRY_CHANGE_M),
                        center_separation_gain_m=gain,
                        alternative_clearance_m=old_clearance)
                previous_selection["first_post_action_strafe_progress"] = {
                    "progress": dict(progress), "producer_session": association.get("producer_session"),
                    "action_acquisition_sequence": previous_selection.get("acquisition_sequence"),
                    "acquisition_sequence": association.get("acquisition_sequence"),
                }
            if previous_selection.get("action_type") == "BYPASS_FORWARD":
                # Freeze this action's first actual outcome before any ordinary
                # alignment changes the coordinate frame. Later turns cannot
                # manufacture longitudinal passage for an ineffective bypass.
                previous_selection["first_post_action_bypass_progress"] = dict(progress)
                completion = previous_selection.get("bypass_step_completion") or {}
                previous_selection["bypass_step_outcome"] = {
                    "producer_session": association.get("producer_session"),
                    "action_acquisition_sequence": completion.get("acquisition_sequence"),
                    "acquisition_sequence": association.get("acquisition_sequence"),
                    "progress": dict(progress),
                }
            if (previous_selection.get("post_bypass_lateral_recovery_selected") is True
                    or previous_selection.get("stationary_lateral_reconsidered") is True):
                previous_selection["first_post_action_lateral_recovery_progress"] = dict(progress)
            avoidance_history[-1].update(post_action_route=route, progress_improved=improved,
                post_action_target_association=association, actual_route_occupancy=route["route_occupancy"],
                actual_max_overlap_m=route["corridor_overlap_m"],
                actual_blocker_centerline_clearance_m=route.get("blocking_obstacle_centerline_clearance_m"),
                meaningful_progress=improved, meaningful_progress_reason=progress["meaningful_progress_reason"],
                actual_route_progress=progress)
            retain("avoidance_reassessment", route, association, improved, progress)
            if getattr(self, "_marvin_navigation_shadow", None) is not None:
                self._emit_marvin_navigation_shadow("ROUTE_REASSESSED",
                    source_frame_stamp_ns=previous_stamp, route=route, association=association,
                    meaningful_progress=improved,
                    meaningful_progress_reason=progress["meaningful_progress_reason"], progress=progress)

        def finish(state, reason, *, safe_approach=None, found=None):
            nonlocal blocked_resume_context
            exhausted = detour_context.watchdog.exhaustion(time.monotonic(), include_phase=False)
            if ((exhausted or watchdog_dispatch_deadline_reached)
                    and self._marvin_mission_context_is_current(mission, control_generation)
                    and reason != "find_marvin_action_delivery_uncertain"):
                state, reason = "BLOCKED", exhausted or "find_marvin_detour_watchdog_exhausted"
            if (camera_deadline is not None
                    and (time.monotonic() >= camera_deadline or watchdog_dispatch_deadline_reached)
                    and reason != "find_marvin_action_delivery_uncertain"
                    and self._marvin_mission_context_is_current(mission, control_generation)):
                state, reason = (("APPROACH_TIMEOUT", "find_marvin_approach_timeout")
                    if continuous_camera_search and first_acquired_at is not None else
                    ("SEARCH_TIMEOUT", "find_marvin_search_timeout")
                    if continuous_camera_search else
                    ("SEARCH_DEADLINE_EXCEEDED", "find_marvin_mission_deadline_exhausted"))
            self._reset_marvin_alignment_consensus()
            try:
                stopper = getattr(self, '_marvin_cooperative_final_stop', None)
                stop = stopper() if callable(stopper) else self.robot_client.stop()
            except Exception as exc:
                stop = {"ok": False, "error": str(exc)}
            stop_completed_monotonic_seconds = time.monotonic()
            zero = self._marvin_bridge_ready_and_stopped()
            safe = (isinstance(stop, dict) and stop.get("ok") is True
                    and zero.get("ok") is True and zero.get("status") == "READY")
            if camera_only and safe:
                stopped = stop.get("stop_result") or {}
                safe = (stop.get("delivery_uncertain") in (None, False)
                    and (stopped.get("ok") in (None, True)
                        or stop.get('action') == 'verified_interrupted_safe_stop'
                        and certified_active_lidar_interruption(stopped) is not None)
                    and stopped.get("controller_gait_zero") in (None, True)
                    and stopped.get("delivery_uncertain") in (None, False))
            if not safe:
                state, reason = "BLOCKED", "find_marvin_stop_or_bridge_failed"
            if state == "SAFE_APPROACH_COMPLETE":
                prior_owner = (safe_approach or {}).get("controller_owner") or {}
                frames = (safe_approach or {}).get("visual_frames") or []
                if not current() or not self._marvin_interruption_stationary(zero, prior_owner):
                    safe = False
                    state, reason = "BLOCKED", "find_marvin_visual_arrival_stop_unverified"
                # This mission's successful confirmation already validated all
                # frames while fresh, stopped and owned. Final STOP may age
                # those frames; it must still verify current native ownership.
                elif ((safe_approach or {}).get("ok") is not True
                        or len(frames) != required_arrival_observations(safe_approach or {})):
                    state, reason = "BLOCKED", "find_marvin_visual_arrival_confirmation_expired"
                else:
                    safe_approach.update(safe_approach_complete=True,
                        completion_conditional_on="camera_only_visual_arrival_not_metric_distance")
            if state == "MARVIN_FOUND":
                evidence = evaluate_tag_found((found or {}).get("observation") or {})
                if (not current() or stop.get("delivery_uncertain") not in (None, False)
                        or (stop.get("stop_result") or {}).get("ok") not in (None, True)
                        or (stop.get("stop_result") or {}).get("controller_gait_zero") not in (None, True)
                        or (stop.get("stop_result") or {}).get("delivery_uncertain") not in (None, False)
                        or not self._marvin_interruption_stationary(zero,
                            (found or {}).get("controller_owner") or {})):
                    safe = False
                    state, reason = "BLOCKED", "find_marvin_found_stop_unverified"
                elif (not evidence["identified"] or not evidence["near_target"]
                        or not any(h["state"] == "ADVANCING"
                            and h["result"].get("full_step_completed") is True for h in history)):
                    state, reason = "BLOCKED", "find_marvin_found_identity_expired_or_unverified"
            if (previous_selection and previous_selection.get("bypass_episode")
                    and state not in {"PROOF_COMPLETE", "REVERIFY_REQUIRED"}):
                # Termination is final, never an admission for a later step.
                previous_selection["bypass_episode"] = dict(
                    previous_selection["bypass_episode"], active=False, ended_reason=reason)
                previous_selection["bypass_continuation"] = False
                if (state != "ARRIVED" and
                        (previous_selection.get("first_post_action_bypass_progress") or {}).get("meaningful_progress") is not True):
                    from marvin_bypass_episode import end_bypass_episode
                    previous_selection.update(end_bypass_episode(previous_selection, reason))
            # Capture planning state before terminal reporting clears bypass
            # telemetry. No returned mutable result is the checkpoint authority.
            planning_avoidance = copy.deepcopy(avoidance)
            clear_bypass(reason)
            avoidance["local_avoidance_active"] = False
            if safe_approach is not None and state != "SAFE_APPROACH_COMPLETE":
                safe_approach.update(safe_approach_complete=False, reason=reason)
            resumable = (proof_max_physical_actions is not None and safe
                         and state == "PROOF_COMPLETE" and acquired)
            if not resumable and callable(clear_episode):
                clear_episode()
            retain("mission_stop", stop, zero, stop_completed_monotonic_seconds)
            retain("terminal", state, reason)
            if getattr(self, "_marvin_navigation_shadow", None) is not None:
                self._emit_marvin_navigation_shadow("TERMINAL", state=state, reason=reason,
                    avoidance_count=avoidance["local_avoidance_actions"], blocked_wait=blocked_wait,
                    stop_result=stop, bridge=zero, stopped_monotonic_seconds=stop_completed_monotonic_seconds,
                    last_action=history[-1] if history else None)
            result = {
                "ok": safe, "completed": True, "behavior": "FIND_OBJECT",
                "target": "marvin", "target_mode": getattr(mission, "marvin_target_mode", "gemini"),
                "lidar_mode": "display_only" if camera_only else "collision_protected",
                "mission_id": mission.mission_id,
                "mission_route": "marvin_v2_closed_loop", "state": state,
                "reason": reason, "arrived_at_marvin": state == "ARRIVED",
                "safe_approach_complete": state == "SAFE_APPROACH_COMPLETE",
                "completion_conditional_on": (("operator_accepted_apriltag_visual_size"
                    if getattr(mission, "marvin_target_mode", "gemini") == "apriltag"
                    else "camera_only_visual_arrival_not_metric_distance")
                    if state == "SAFE_APPROACH_COMPLETE" else None),
                "safe_approach_evidence": safe_approach,
                "marvin_found": state in {"MARVIN_FOUND", "SAFE_APPROACH_COMPLETE", "ARRIVED"},
                "target_identified": (state in {"MARVIN_FOUND", "SAFE_APPROACH_COMPLETE", "ARRIVED"}
                    or any((h.get("observation") or {}).get("identity_source") == TAG_SOURCE
                        and (h.get("observation") or {}).get("identity_confirmed") is True for h in history)),
                "approach_complete": state in {"SAFE_APPROACH_COMPLETE", "ARRIVED"},
                "marvin_found_evidence": found,
                "display_outcome": ("MARVIN FOUND — APPROACH COMPLETE" if state in {"SAFE_APPROACH_COMPLETE", "ARRIVED"}
                    else "MARVIN FOUND — approach stopped before calibrated arrival" if state == "MARVIN_FOUND" else None),
                "mission_outcome": ("arrived_at_marvin" if state == "ARRIVED"
                                    else "safe_approach_complete" if state == "SAFE_APPROACH_COMPLETE"
                                    else "marvin_found" if state == "MARVIN_FOUND"
                                    else "safe_incomplete" if safe else "safe_failure"),
                "search_turns": search_turns, "max_search_turns": (
                    None if continuous_camera_search else
                    MAX_TURNS_PER_LOCATION * (MAX_RELOCATIONS+1) if camera_only and FULL_SEARCH_MOTION_ENABLED else MAX_SCAN_TURNS),
                "apriltag_search": (dict(motion_measurement_only=not FULL_SEARCH_MOTION_ENABLED,
                    speed_policy=dict(basis="credited_commanded_left_rotation_not_physical_yaw",
                        commanded_left_radians=commanded_left_search_radians,
                        threshold_radians=math.tau, slow_search_latched=slow_search_latched,
                        next_search_speed=(self.MARVIN_APRILTAG_SLOW_SEARCH_TURN_SPEED
                            if slow_search_latched else behavior.MARVIN_APRILTAG_SEARCH_TURN_SPEED)),
                    imu_diagnostics=self._marvin_search_yaw_sample(),
                    locations=search_locations + [search_coverage.snapshot()],
                    relocations_completed=relocations,
                    relocation_limit=0 if continuous_camera_search else MAX_RELOCATIONS,
                    relocation_evidence=relocation_evidence, mission_deadline_monotonic=camera_deadline,
                    admitted_monotonic_seconds=admitted_at if continuous_camera_search else None,
                    search_deadline_monotonic=search_deadline,
                    first_acquired_monotonic_seconds=first_acquired_at,
                    approach_deadline_monotonic=approach_deadline,
                    absolute_mission_deadline_monotonic=mission_deadline,
                    relocation_lidar_mode="collision_protected") if camera_only else None),
                "actions_executed": sum(row["result"].get("actions_consumed",int(row.get("motion_executed")is True))for row in history),
                "completed_bypass_forward_actions": sum(row["result"].get("action_type") == "BYPASS_FORWARD"
                    and row["result"].get("full_step_completed") is True for row in history),
                "interrupted_bypass_forward_attempts": sum(row["result"].get("action_type") == "BYPASS_FORWARD"
                    and row["result"].get("interrupted") is True for row in history),
                "completed_forward_actions": sum(row["state"] == "ADVANCING"
                    and row["result"].get("full_step_completed") is True for row in history),
                "interrupted_forward_attempts": sum(row["state"] == "ADVANCING"
                    and row["result"].get("interrupted") is True for row in history),
                "completed_strafe_actions": sum((row["result"].get("action_type") or "").startswith("STRAFE")
                    and row["result"].get("full_step_completed") is True for row in history),
                "interrupted_strafe_attempts": sum((row["result"].get("action_type") or "").startswith("STRAFE")
                    and row["result"].get("interrupted") is True for row in history),
                "consecutive_lidar_interruptions": consecutive_lidar_interruptions,
                "consecutive_lidar_currentness_failures": consecutive_lidar_currentness_failures,
                "max_consecutive_lidar_interruptions": self.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES,
                "max_lidar_recovery_episodes": self.MAX_MARVIN_REACQUISITION_EPISODES,
                "lidar_recovery_history": lidar_recovery_history,
                "stationary_lidar_recovery_history": stationary_lidar_recovery_history,
                **avoidance, "max_local_avoidance_actions": self.MAX_LOCAL_AVOIDANCE_ACTIONS,
                "local_avoidance_history": avoidance_history,
                "avoidance_lidar_refresh_history": avoidance_lidar_refresh_history,
                "history": history, "stop_result": stop, "bridge_after_stop": zero,
                "reacquisition_attempts": reacquisition_attempts,
                "consecutive_reacquisition_failures": consecutive_reacquisition_failures,
                "max_consecutive_reacquisition_failures": self.MAX_CONSECUTIVE_MARVIN_REACQUISITION_FAILURES,
                "max_reacquisition_episodes": self.MAX_MARVIN_REACQUISITION_EPISODES,
                "max_reacquisition_attempts": (self.MAX_MARVIN_REACQUISITION_EPISODES
                                              * self.MAX_CONSECUTIVE_MARVIN_REACQUISITION_FAILURES),
                "reacquisition_history": reacquisition_history,
                "tracker_loss_history": tracker_loss_history,
                "lidar_wait_history": lidar_wait_history,
                "final_observation": ((found or {}).get("observation")
                    if state == "MARVIN_FOUND" else observation),
                "progress_diagnostics": retain("snapshot"),
                "navigation_phase": detour_context.phase.value,
                "detour_context": detour_context.record(), "navigation_phase_history": phase_history,
                "legacy_avoidance_counter_only": proof_max_physical_actions is None,
            }
            if proof_max_physical_actions is None:
                result.update(**blocked_wait, blocked_wait_history=blocked_wait_history,
                    blocked_wait_max_rechecks=self.MARVIN_BLOCKED_WAIT_MAX_RECHECKS,
                    blocked_wait_max_seconds=self.MARVIN_BLOCKED_WAIT_MAX_SECONDS)
            if proof_max_physical_actions is not None:
                consumed = self._marvin_alignment_consumed_source_frame_stamps
                result["proof"] = {
                    "max_physical_actions": 1, "physical_dispatches_or_uncertain": proof_dispatches,
                    "dispatch_opportunities": mission.dispatch_opportunities,
                    "source_stamps": [{"source_frame_stamp_ns": row["source_frame_stamp_ns"],
                        "consumed": row["source_frame_stamp_ns"] in consumed} for row in history],
                    "post_action_evidence": proof_post_action_evidence,
                    "action_complete": safe and state == "PROOF_COMPLETE",
                }
                if proof_semantic_miss is not None:
                    result["proof"]["semantic_reverify_miss"] = proof_semantic_miss
                if resumable:
                    evidence = proof_post_action_evidence
                    post = evidence["observation"]
                    tracker = post["opencv_tracker"]
                    snapshot = evidence["lidar_wait"]["snapshot"]
                    action_result = history[-1]["result"]
                    transport = ((action_result.get("lateral_step") or {}).get("lateral_result") or
                        (action_result.get("approach_result") or {}).get("forward_result") or {})
                    # Retain side memory, not a target or permission from an
                    # old corridor. The existing selector rebuilds both sides.
                    for key in list(planning_avoidance):
                        if key.startswith("bypass_") or key in {
                                "local_bypass_active", "local_bypass_target_x_m", "local_bypass_target_y_m"}:
                            planning_avoidance[key] = False if key.endswith(("active", "permitted")) else None
                    retained_avoidance_history = []
                    for row in avoidance_history:
                        item = {key: copy.deepcopy(row[key]) for key in (
                            "source_frame_stamp_ns", "previous_clearances", "previous_action_type",
                            "last_detour_improved_direct_path", "dispatched", "physical_dispatch_confirmed",
                            "motion_executed", "action_lidar_evidence", "action_type",
                            "actual_route_occupancy", "actual_max_overlap_m",
                            "actual_blocker_centerline_clearance_m", "meaningful_progress",
                            "meaningful_progress_reason", "post_action_route", "actual_route_progress",
                            "progress_improved",
                        ) if key in row}
                        item["selection"] = _marvin_proof_selection_history(row.get("selection"))
                        retained_avoidance_history.append(item)
                    action_history = list(proof_continuation.action_history) if proof_continuation else []
                    action_history.append({"state": history[-1]["state"],
                        "source_frame_stamp_ns": previous_stamp,
                        "action_type": action_result.get("action_type"),
                        "action_lidar_evidence": self._marvin_last_action_lidar_evidence})
                    checkpoint = _MarvinLiveProofContinuation(
                        generation=control_generation,
                        producer_session=snapshot["producer_session"],
                        avoidance=planning_avoidance,
                        previous_selection=_marvin_proof_selection_history(previous_selection),
                        previous_clearances=copy.deepcopy(previous_clearances),
                        avoidance_history=retained_avoidance_history,
                        avoidance_lidar_refresh_history=[{key: copy.deepcopy(value)
                            for key, value in row.items() if not isinstance(value, (dict, list))}
                            for row in avoidance_lidar_refresh_history],
                        action_history=copy.deepcopy(action_history), last_action_state=history[-1]["state"],
                        previous_stamp=previous_stamp, camera_floor_stamp=post["source_frame_stamp_ns"],
                        action_finished_monotonic_seconds=action_finished_monotonic_seconds,
                        action_lidar_evidence=self._marvin_last_action_lidar_evidence,
                        post_lidar_sequence=snapshot["acquisition_sequence"],
                        identity_source_frame_stamp_ns=post["identity_source_frame_stamp_ns"],
                        acquired=acquired, search_turns=search_turns,
                        reacquisition_attempts=reacquisition_attempts,
                        consecutive_reacquisition_failures=consecutive_reacquisition_failures,
                        range_association={},  # Retired historical checkpoint field; no range authority.
                        detour_context=detour_context,
                        completion={"state": state, "stop_confirmed": safe,
                            "full_step_completed": action_result.get("full_step_completed",
                                action_result.get("ok") is True) is True,
                            "actions_executed": result["actions_executed"],
                            "dispatch_opportunities": mission.dispatch_opportunities,
                            "physical_dispatches_or_uncertain": proof_dispatches,
                            "delivery_uncertain": bool(action_result.get("delivery_uncertain")
                                or transport.get("delivery_uncertain")),
                            "lidar_valid": snapshot.get("valid"), "lidar_reason": snapshot.get("reason"),
                            "tracker_matched": tracker.get("active") is True and tracker.get("matched") is True,
                            "identity_confirmed": post.get("identity_confirmed"),
                            "tracker_quality": tracker.get("quality"), "tracker_threshold": tracker.get("threshold"),
                            "camera_received_monotonic_seconds": post.get("received_monotonic_seconds")})
                    with self._state_lock:
                        if current():
                            self._marvin_live_proof_continuation = checkpoint
                            self._marvin_live_proof_checkpoint_digest = _marvin_proof_checkpoint_digest(checkpoint)
                    result["proof"]["cumulative_actions_completed"] = len(action_history)
            return result

        def record_clearance_refusal(evidence, *, recovery_entered=False):
            if evidence and evidence.get("gate"):
                retain("clearance_refusal", dict(evidence,
                    mission_id=mission.mission_id,
                    completed_movement_count=sum(row.get("motion_executed") is True
                        and row["result"].get("full_step_completed", row["result"].get("ok") is True) is True
                        and row["result"].get("interrupted") is not True for row in history),
                    proposed_primitive="FORWARD", bounded_recovery_entered=recovery_entered,
                    movement_transport_attempted=False))

        def recover_stationary(snapshot, entry_point, floors, *, refusal_evidence=None):
            nonlocal consecutive_lidar_currentness_failures, lidar_currentness_reobserve_pending
            nonlocal stationary_lidar_reobserve_floor
            nonlocal stationary_lidar_scan_pending, detour_context, camera_floor_stamp
            if proof_max_physical_actions is not None or proof_continuation is not None:
                record_clearance_refusal(refusal_evidence)
                return "find_marvin_lidar_not_current"
            # This path is entered only before dispatch or after its resolved
            # STOP result. Delivery uncertainty exits earlier and never retries.
            old_stamp = (observation or {}).get("source_frame_stamp_ns") or previous_stamp
            if type(old_stamp) is not int or old_stamp <= 0:
                record_clearance_refusal(refusal_evidence)
                return "find_marvin_lidar_recovery_evidence_invalid"
            consecutive_lidar_currentness_failures += 1
            if (consecutive_lidar_currentness_failures >= self.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES
                    or len(stationary_lidar_recovery_history) + len(lidar_recovery_history)
                        >= self.MAX_MARVIN_REACQUISITION_EPISODES):
                stationary_lidar_recovery_history.append({"ok": False, "entry_point": entry_point,
                    "final_recovery_result": "find_marvin_lidar_recovery_exhausted",
                    "consecutive_failures": consecutive_lidar_currentness_failures})
                record_clearance_refusal(refusal_evidence)
                return "find_marvin_lidar_recovery_exhausted"
            record_clearance_refusal(refusal_evidence, recovery_entered=True)
            recovery = self._recover_marvin_stationary_lidar(snapshot=snapshot,
                expected_session=getattr(self.lidar_worker, "session", None),
                sequence_floors=floors, execution_guard=current, entry_point=entry_point, delivery_resolved=True)
            recovery.update(phase=detour_context.phase.value, committed_side=detour_context.committed_side,
                avoidance_count=avoidance["local_avoidance_actions"],
                bypass_count=avoidance["local_bypass_actions"],
                phase_action_count=detour_context.phase_action_count,
                watchdog=detour_context.watchdog.record(),
                consecutive_failures=consecutive_lidar_currentness_failures,
                retired_source_stamp_ns=old_stamp,
                source_stamp_transport_consumed=old_stamp in self._marvin_alignment_consumed_source_frame_stamps)
            stationary_lidar_recovery_history.append(recovery)
            # Retirement is not transport consumption. Never add to the consumed set.
            if type(recovery.get("selected_sequence_floor")) is int:
                detour_context = detour_context.retire(Frontier(recovery["producer_session"],
                    recovery["selected_sequence_floor"], old_stamp))
            camera_floor_stamp = max(camera_floor_stamp or 0, old_stamp)
            # Retire motion authority, preserving the independent tracker for
            # a genuinely newer bounded confirmation after the stationary wait.
            self._reset_marvin_alignment_consensus()
            if not recovery["ok"]:
                return recovery["final_recovery_result"]
            stationary_lidar_reobserve_floor = old_stamp
            stationary_lidar_scan_pending = True
            lidar_currentness_reobserve_pending = True
            return None

        def current_absence(value, source_floor):
            tracker = value.get("opencv_tracker") or {}
            identity_stamp = value.get("identity_source_frame_stamp_ns")
            frame_stamp = value.get("source_frame_stamp_ns")
            return (value.get("target_absence_confirmed") is True
                and value.get("identity_confirmed") is False
                and value.get("target_found") is False
                and value.get("perception_reason") in {
                    "Marvin was not found in the current camera frame.", "marvin_identity_not_confirmed"}
                and tracker.get("matched") is not True and tracker.get("bbox") is None
                and type(source_floor) is int and type(identity_stamp) is int
                and type(frame_stamp) is int and source_floor < identity_stamp < frame_stamp
                and self._marvin_motion_stamp_is_fresh(frame_stamp,
                    value.get("received_monotonic_seconds")))

        def observe_for_mission(*, reacquisition_source_floor=None,
                                allow_tracker_continuity=False):
            if (camera_only and getattr(behavior, 'cooperative_camera_acquisition', False)
                    and mission.robot_id == 'mayday'):
                # Semantic retries can enter here during the existing shared
                # recovery. Finish that handoff before starting a camera window;
                # its unchanged outer deadline still bounds the wait.
                cooperative = getattr(self, 'cooperative_run', lambda: None)()
                if cooperative is not None:
                    cooperative.observation_boundary(self.robot_id, deadline=camera_deadline)
                value = self._observe_cooperative_apriltag(mission, current,
                    source_floor=reacquisition_source_floor,
                    allow_tracker_continuity=allow_tracker_continuity, camera_deadline=camera_deadline)
            else:
                value = (self.observe_find_marvin_v2() if reacquisition_source_floor is None
                    else self._observe_find_marvin_v2(reacquisition_source_floor=reacquisition_source_floor,
                        allow_tracker_continuity=allow_tracker_continuity))
            if camera_only and history:
                prior = history[-1]['result']
                measure = prior.get('search_yaw_measurement') or {}
                if measure.get('post_stop_sample_pending'):
                    post = self.marvin_search_yaw.first_after(measure['stopped_monotonic_seconds'])
                    if post is not None:
                        prior['search_yaw_measurement'] = self.marvin_search_yaw.measure_turn(
                            measure['before'], post, commanded_angle_rad=measure['commanded_angle_rad'],
                            stopped_monotonic_seconds=measure['stopped_monotonic_seconds'])
                        retain('search_yaw_evidence', history[-1]['source_frame_stamp_ns'], prior['search_yaw_measurement'])
            # Legacy alignment/proof tools retain their existing movement policy.
            return (self._prefer_visible_marvin_forward(value)
                if proof_max_physical_actions is None and proof_continuation is None else value)

        if continuous_camera_search and not admission_valid:
            return finish("BLOCKED", "find_marvin_admission_time_unverified")
        if getattr(mission, "marvin_target_mode", "gemini") == "apriltag":
            from marvin_apriltag import load_calibration
            calibration = load_calibration()
            if not visual_reference_valid(calibration, calibration.get("image_width"), calibration.get("image_height")):
                return finish("BLOCKED", "apriltag_visual_reference_unverified")

        while current():
            cooperative=getattr(self,'cooperative_run',lambda:None)()
            if cooperative is not None:
                cooperative.observation_boundary(self.robot_id,deadline=camera_deadline)
            bridge = self._marvin_bridge_ready_and_stopped()
            if bridge.get("ok") is not True or bridge.get("status") != "READY":
                return finish("BLOCKED", "find_marvin_bridge_not_ready_or_stopped")
            resumed_blocked_wait = blocked_resume_context
            prior = ((resumed_blocked_wait["session"], resumed_blocked_wait["lidar_sequence"])
                     if resumed_blocked_wait else self._marvin_last_action_lidar_evidence)
            if stationary_lidar_reobserve_floor is not None:
                observation = observe_for_mission(
                    reacquisition_source_floor=stationary_lidar_reobserve_floor,
                    allow_tracker_continuity=True)
                identity_stamp = observation.get("identity_source_frame_stamp_ns")
                action_stamp = observation.get("source_frame_stamp_ns")
                tracker = observation.get("opencv_tracker") or {}
                fresh_identity = (
                    observation.get("identity_source") in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                    and type(identity_stamp) is int and identity_stamp > stationary_lidar_reobserve_floor
                    and type(action_stamp) is int and action_stamp > identity_stamp)
                continuous_identity = (
                    observation.get("identity_source") == "marvin_locked_tracker_continuity"
                    and observation.get("post_action_tracker_continuity") is True
                    and type(identity_stamp) is int and type(action_stamp) is int
                    and identity_stamp < action_stamp)
                if (observation.get("identity_confirmed") is not True
                        or not (fresh_identity or continuous_identity)
                        or type(action_stamp) is not int or action_stamp <= stationary_lidar_reobserve_floor
                        or tracker.get("active") is not True or tracker.get("matched") is not True
                        or type(tracker.get("quality")) not in (int, float)
                        or not math.isfinite(tracker["quality"])
                        or type(tracker.get("threshold")) not in (int, float)
                        or not math.isfinite(tracker["threshold"])
                        or tracker["quality"] < max(.8, tracker["threshold"])):
                    return finish("REVERIFY_REQUIRED", "find_marvin_lidar_recovery_fresh_identity_required")
                stationary_lidar_scan_pending = False
            elif dispatch_reobserve_floor is not None:
                # No resumption of old camera authority: fresh semantic frame,
                # followed by the normal strictly newer native tracker frame.
                if callable(clear_episode):
                    clear_episode()
                observation = observe_for_mission(
                    reacquisition_source_floor=dispatch_reobserve_floor)
                identity_stamp = observation.get("identity_source_frame_stamp_ns")
                action_stamp = observation.get("source_frame_stamp_ns")
                if (observation.get("identity_confirmed") is not True
                        or observation.get("identity_source") not in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                        or type(identity_stamp) is not int or identity_stamp <= dispatch_reobserve_floor
                        or type(action_stamp) is not int or action_stamp <= identity_stamp):
                    return finish("REVERIFY_REQUIRED", "find_marvin_dispatch_fresh_identity_required")
                dispatch_reobserve_floor = None
            elif proof_resume_observation_pending:
                session, resume_lidar = self._active_localization_lidar_is_current()
                if (session != proof_continuation.producer_session or resume_lidar is None
                        or type(resume_lidar.get("acquisition_sequence")) is not int
                        or resume_lidar["acquisition_sequence"] < proof_reverify_lidar_floor):
                    return finish("BLOCKED", "marvin_live_proof_lidar_discontinuity")
                # Reuse the normal stopped semantic reacquisition path. It
                # obtains fresh Gemini identity and a subsequent action frame.
                observation = observe_for_mission(
                    reacquisition_source_floor=camera_floor_stamp)
            elif resumed_blocked_wait:
                blocked_wait["blocked_wait_camera_recheck_performed"] = True
                blocked_wait_history[-1]["camera_recheck_performed"] = True
                observation = observe_for_mission(
                    reacquisition_source_floor=resumed_blocked_wait["camera_floor"], allow_tracker_continuity=True)
            elif lost_search_reference is not None:
                # Each search turn changes the scene: Gemini's negative or
                # reacquired identity must also come from after that turn.
                observation = observe_for_mission(reacquisition_source_floor=previous_stamp)
            else:
                observation = observe_for_mission()
            retain("observe", observation)
            if not current():
                return finish("STOPPED", "find_marvin_mission_preempted")
            tracker = observation.get("opencv_tracker") or {}
            stamp = observation.get("source_frame_stamp_ns")
            strict_episode = observation.get("strict_tracker_episode")
            if proof_resume_observation_pending:
                identity_stamp = observation.get("identity_source_frame_stamp_ns")
                # Explicit fresh negatives are the only recovery candidates.
                # This point precedes range/route planning and all JIT/dispatch.
                miss_reason = observation.get("perception_reason")
                miss_stamp = (identity_stamp if miss_reason == "marvin_identity_not_confirmed"
                              else stamp)
                if (miss_reason in {"marvin_identity_not_confirmed",
                                    "Marvin was not found in the current camera frame."}
                        and observation.get("identity_confirmed") is False
                        and observation.get("target_found") is False
                        and observation.get("strict_tracker_episode") is None
                        and tracker.get("active") is False
                        and tracker.get("matched") is False
                        and tracker.get("source_frame_stamp_ns") is None
                        and type(miss_stamp) is int and miss_stamp > camera_floor_stamp):
                    proof_semantic_miss = {"reason": miss_reason, "source_frame_stamp_ns": miss_stamp,
                        "lidar_sequence": resume_lidar["acquisition_sequence"],
                        "last_command_at": (bridge.get("motion") or {}).get("last_command_at")}
                    return finish("REVERIFY_REQUIRED", miss_reason)
                if (observation.get("ok") is not True
                        or observation.get("identity_confirmed") is not True
                        or observation.get("identity_source") not in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                        or type(identity_stamp) is not int or identity_stamp <= camera_floor_stamp
                        or type(stamp) is not int or stamp <= identity_stamp
                        or not isinstance(strict_episode, dict)
                        or strict_episode.get("initialized_this_observation") is not True
                        or strict_episode.get("continued_existing_tracker") is not False
                        or tracker.get("active") is not True or tracker.get("matched") is not True
                        or type(tracker.get("quality")) not in (int, float)
                        or type(tracker.get("threshold")) not in (int, float)
                        or not math.isfinite(tracker["quality"])
                        or not math.isfinite(tracker["threshold"])
                        or tracker["quality"] < max(.80, tracker["threshold"])):
                    return finish("REVERIFY_REQUIRED", observation.get("perception_reason")
                                  or "marvin_live_proof_fresh_identity_required")
                expected_identity_stamp = identity_stamp
                proof_resume_observation_pending = False
            if proof_continuation is not None and (
                    observation.get("identity_source") == "marvin_locked_tracker_continuity"
                    and observation.get("identity_source_frame_stamp_ns")
                        != expected_identity_stamp):
                return finish("REVERIFY_REQUIRED", "marvin_live_proof_identity_discontinuity")
            if (proof_max_physical_actions is None and proof_continuation is None
                    and acquired and last_visible_reference is not None
                    and last_visible_reference["direction"] in {"LEFT", "RIGHT"}
                    and current_absence(observation, max(previous_stamp or 0, camera_floor_stamp or 0))):
                # A current explicit negative already resolves tracker uncertainty;
                # it needs no additional identity reacquisition before guarded search.
                lost_search_reference = dict(last_visible_reference)
            if (acquired and lost_search_reference is None
                    and observation.get("identity_confirmed") is not True
                    and (observation.get("perception_reason") == "post_action_tracker_continuity_lost"
                         or observation.get("target_mode") == "apriltag"
                            and observation.get("perception_reason") == "apriltag_detection_unverified"
                         or resumed_blocked_wait is not None and observation.get("perception_reason") in {
                             "marvin_identity_not_confirmed", "Marvin was not found in the current camera frame."})):
                # The mission owns stopped recovery. Fresh verified identity
                # permits pursuit; explicit absence plus a newer action frame
                # permits search through the normal sensing and motion gates.
                clear_bypass("marvin_identity_reacquisition")
                if previous_selection:
                    previous_selection = dict(previous_selection, local_bypass=None)
                    # Expire the local target through semantic recovery. Fresh
                    # geometry may re-establish it; retain side and action history.
                loss = observation
                tracker_loss_history.append(loss)
                if len(tracker_loss_history) > self.MAX_MARVIN_REACQUISITION_EPISODES:
                    return finish("REVERIFY_REQUIRED", "find_marvin_recovery_backstop_exhausted")
                self._reset_marvin_alignment_consensus()
                if callable(clear_episode):
                    clear_episode()
                floor = max(value for value in (previous_stamp, stamp,
                            resumed_blocked_wait["camera_floor"] if resumed_blocked_wait else None)
                            if type(value) is int)
                recovered = False
                while consecutive_reacquisition_failures < self.MAX_CONSECUTIVE_MARVIN_REACQUISITION_FAILURES:
                    if not current():
                        return finish("STOPPED", "find_marvin_mission_preempted")
                    try:
                        # Cooperative recovery must verify its current scoped STOP;
                        # public emergency STOP supersedes that owned certificate.
                        stopper = getattr(self, '_marvin_cooperative_final_stop', None)
                        stop = stopper() if callable(stopper) else self.robot_client.stop()
                    except Exception:
                        return finish("BLOCKED", "find_marvin_reacquisition_stop_failed")
                    bridge = self._marvin_bridge_ready_and_stopped()
                    if (not isinstance(stop, dict) or stop.get("ok") is not True
                            or bridge.get("ok") is not True or bridge.get("status") != "READY"):
                        return finish("BLOCKED", "find_marvin_reacquisition_stop_failed")
                    reacquisition_attempts += 1  # Cumulative telemetry, not the failure budget.
                    self._publish_behavior_tracking({
                        "behavior": "FIND_OBJECT", "target": "marvin", "state": "REACQUIRE",
                        "reacquisition_attempt": reacquisition_attempts,
                        "post_action_tracker_diagnostics": loss.get("post_action_tracker_diagnostics"),
                    })
                    if not current():
                        return finish("STOPPED", "find_marvin_mission_preempted")
                    observation = observe_for_mission(reacquisition_source_floor=floor)
                    retain("observe", observation, reacquisition=True)
                    reacquisition_history.append({
                        "state": "REACQUIRE", "attempt": reacquisition_attempts,
                        "loss_observation": loss, "source_floor": floor,
                        "observation": observation, "motion_executed": False,
                    })
                    if not current():
                        return finish("STOPPED", "find_marvin_mission_preempted")
                    identity_stamp = observation.get("identity_source_frame_stamp_ns")
                    action_stamp = observation.get("source_frame_stamp_ns")
                    if (observation.get("ok") is True
                            and observation.get("identity_confirmed") is True
                            and observation.get("identity_source") in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                            and type(identity_stamp) is int and identity_stamp > floor
                            and type(action_stamp) is int and action_stamp > identity_stamp):
                        recovered = True
                        consecutive_reacquisition_failures = 0
                        reacquisition_history[-1].update(succeeded=True, consecutive_failures_after=0)
                        break
                    consecutive_reacquisition_failures += 1
                    reacquisition_history[-1].update(
                        succeeded=False, consecutive_failures_after=consecutive_reacquisition_failures)
                    # Neither an old identity nor a failed action observation
                    # may survive into the next attempt.
                    self._reset_marvin_alignment_consensus()
                    if callable(clear_episode):
                        clear_episode()
                    # Only a fresh explicit absence may use the current episode's
                    # remembered side. Quality/identity/camera errors are not loss
                    # directions, and the old frame never authorizes this turn.
                    if (proof_max_physical_actions is None and proof_continuation is None
                            and last_visible_reference is not None
                            and last_visible_reference["direction"] in {"LEFT", "RIGHT"}
                            and current_absence(observation, floor)):
                        lost_search_reference = dict(last_visible_reference)
                        stamp = observation["source_frame_stamp_ns"]
                        tracker = observation.get("opencv_tracker") or {}
                        break
                    floor = max([floor] + [value for value in (identity_stamp, action_stamp)
                                           if type(value) is int])
                if not recovered and lost_search_reference is None:
                    return finish("REVERIFY_REQUIRED", "find_marvin_semantic_reacquisition_exhausted")
                tracker = observation.get("opencv_tracker") or {}
                stamp = observation.get("source_frame_stamp_ns")
            if resumed_blocked_wait:
                identity_stamp = observation.get("identity_source_frame_stamp_ns")
                if lost_search_reference is None and (
                        observation.get("identity_confirmed") is not True
                        or type(identity_stamp) is not int
                        or type(stamp) is not int or stamp <= resumed_blocked_wait["camera_floor"]
                        or not (observation.get("identity_source") in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                            and identity_stamp > resumed_blocked_wait["camera_floor"]
                            or observation.get("identity_source") == "marvin_locked_tracker_continuity"
                            and BehaviorManager._marvin_v2_locked_tracker_source_is_valid(observation, tracker))
                        or stamp <= identity_stamp):
                    return finish("REVERIFY_REQUIRED", "find_marvin_blocked_wait_fresh_identity_required")
                blocked_resume_context = None
            if acquired and observation.get("identity_confirmed") is not True and lost_search_reference is None:
                return finish("REVERIFY_REQUIRED", observation.get("perception_reason")
                              or observation.get("reason") or "marvin_identity_lost")
            if observation.get("perception_reason") in {
                "find_marvin_post_semantic_tracker_refresh_failed",
                "find_marvin_search_fresh_frame_unavailable",
                "apriltag_detection_unverified",
            }:
                return finish("REVERIFY_REQUIRED", observation["perception_reason"])
            if observation.get("perception_reason") == "marvin_empty_selection_reacquisition_required":
                return finish("REVERIFY_REQUIRED", "marvin_empty_selection_reacquisition_required")
            receipt = observation.get("received_monotonic_seconds")
            if not self._marvin_motion_stamp_is_fresh(stamp, receipt):
                return finish("BLOCKED", "marvin_motion_observation_stale")
            if (stamp <= detour_context.retired_source_stamp_ns
                    or veto_reobserve_floor is not None and stamp <= veto_reobserve_floor):
                return finish("REVERIFY_REQUIRED", "find_marvin_new_camera_frame_required")
            veto_reobserve_floor = None
            if (previous_stamp is not None and stamp <= previous_stamp
                    or camera_floor_stamp is not None and stamp <= camera_floor_stamp
                    or action_finished_monotonic_seconds is not None
                    and receipt <= action_finished_monotonic_seconds):
                return finish("REVERIFY_REQUIRED", "find_marvin_new_camera_frame_required")
            if observation.get("identity_confirmed") is True:
                if lost_search_reference is not None:
                    identity_stamp = observation.get("identity_source_frame_stamp_ns")
                    if (observation.get("identity_source") not in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                            or type(identity_stamp) is not int or identity_stamp <= previous_stamp
                            or stamp <= identity_stamp):
                        return finish("REVERIFY_REQUIRED", "find_marvin_search_fresh_identity_required")
                strict = self._marvin_v2_action_observation(observation, tracker,
                    (observation.get("controller") or {}).get("state"),
                    (observation.get("controller") or {}).get("decision"))
                if strict is not None or (
                        continuous_camera_search and first_acquired_at is None
                        and callable(getattr(self, "_marvin_verified_acquisition", None))
                        and tag_identity_valid(observation)
                        and self._marvin_visual_arrival_evidence(observation).get("candidate") is True):
                    # A cooperative child already at Marvin still needs the
                    # same election and follower STOP handoff before arrival.
                    if continuous_camera_search and first_acquired_at is None and tag_identity_valid(observation):
                        first_acquired_at = time.monotonic()
                        if first_acquired_at >= camera_deadline:
                            first_acquired_at = None
                            return finish("STOPPED", "find_marvin_mission_preempted")
                        acquisition_gate = getattr(self, "_marvin_verified_acquisition", None)
                        if acquisition_gate is not None and acquisition_gate(mission, observation, current) is not True:
                            return finish("STOPPED", "cooperative_acquisition_gate_closed")
                        approach_deadline = first_acquired_at + self.MARVIN_APRILTAG_APPROACH_TIMEOUT_SECONDS
                        camera_deadline = min(approach_deadline, mission_deadline)
                        if acquisition_gate is not None:
                            # The STOP handshake can outlive this camera pair.
                            # Reacquire before planning any leader command.
                            dispatch_reobserve_floor = stamp
                            continue
                    box = tracker["bbox"]
                    error = ((tracker["center_x"] if observation.get("target_mode") == "apriltag"
                        else (box["x1"] + box["x2"]) / 2) - tracker["image_width"] / 2)
                    if lost_search_reference is not None:
                        consecutive_reacquisition_failures = 0
                        reacquisition_history.append({"state": "REACQUIRED_AFTER_SEARCH",
                            "last_verified_bearing": lost_search_reference, "observation": observation,
                            "succeeded": True, "motion_executed": False})
                    last_visible_reference = {"direction": "LEFT" if error < 0 else "RIGHT" if error > 0 else None,
                        "horizontal_error_pixels": error, "source_frame_stamp_ns": stamp,
                        "camera_bearing_degrees": (observation.get("arrival") or {}).get("target_bearing_degrees"),
                        "identity_source_frame_stamp_ns": observation.get("identity_source_frame_stamp_ns"),
                        "episode_id": (observation.get("marvin_tracking_episode") or {}).get("episode_id")}
                    lost_search_reference = None
            if proof_max_physical_actions is None and proof_continuation is None:
                visual = self._marvin_visual_arrival_evidence(observation)
                if visual.get("candidate") and not observation.get("leader_final_alignment_required"):
                    confirmed = self._confirm_marvin_visual_arrival(observation, current,
                        confirmation_deadline=camera_deadline)
                    if (confirmed.get("ok") is False and confirmed.get("candidate") is False
                            and observation.get("target_mode") == "apriltag"
                            and confirmed.get("reason") == "apriltag_arrival_goal_not_reached"):
                        # Stopped camera recovery may return a valid, smaller tag.
                        # Reobserve for normal pursuit; this grants no arrival or motion.
                        floor = (confirmed.get("observation") or {}).get("source_frame_stamp_ns")
                        if type(floor) is int and floor >= stamp:
                            dispatch_reobserve_floor = floor
                            continue
                    if confirmed.get("ok"):
                        return finish("SAFE_APPROACH_COMPLETE", confirmed["reason"], safe_approach=confirmed)
                    return finish("STOPPED" if not current() else "BLOCKED", confirmed["reason"])
            if camera_only:
                session, sequence, lidar = None, None, None
                decision = (observation.get("controller") or {}).get("decision")
                observed_route = {}
                standoff = {"forward_duration": (observation.get("leader_steering") or {}).get(
                    "duration", FIND_MARVIN_FORWARD_MAX_SECONDS)}
            else:
                # BLOCKED_WAIT already verified an advancing stopped scan. Start
                # fresh camera acquisition without an arbitrary extra generation;
                # observation, planning and JIT still recheck current sensing below.
                if (prior is not None and not stationary_lidar_scan_pending
                        and resumed_blocked_wait is None):
                    wait = self._wait_for_new_marvin_lidar_evidence(
                        expected_session=prior[0], previous_sequence=prior[1], execution_guard=current,
                    )
                    lidar_wait_history.append(wait)
                    if isinstance(wait.get("snapshot"), dict):
                        retain("record_lidar", wait["snapshot"])
                        if getattr(self, "_marvin_navigation_shadow", None) is not None:
                            self._emit_marvin_navigation_shadow("STOPPED_LIDAR_RECEIVED", wait=wait)
                    if wait["ok"] is not True:
                        if wait["reason"] == "find_marvin_lidar_not_current":
                            reason = recover_stationary(wait.get("snapshot"), "stopped_post_action_wait",
                                [("last_action_jit", prior[0], prior[1])])
                            if reason is None:
                                continue
                            return finish("BLOCKED", reason)
                        return finish("STOPPED" if not current() else "BLOCKED", wait["reason"])
                session, lidar = (self._active_localization_lidar_is_current()
                                  if proof_max_physical_actions is not None or proof_continuation is not None
                                  else self._active_localization_lidar_is_current(include_noncurrent=True))
                prior = getattr(self, "_marvin_last_action_lidar_evidence", None)
                observation_currentness_failed = (observation.get("arrival") or {}).get("reason") == "find_marvin_lidar_not_current"
                if not _marvin_complete_lidar_is_current(lidar, session) or observation_currentness_failed:
                    floors = [("last_action_jit", prior[0], prior[1])] if prior else []
                    if stationary_lidar_recovery_history and stationary_lidar_recovery_history[-1].get("ok"):
                        recovered = stationary_lidar_recovery_history[-1]
                        floors.append(("stationary_recovery_scan", recovered["producer_session"],
                                       recovered["new_sequence"]))
                    if lidar_wait_history and lidar_wait_history[-1].get("ok"):
                        stopped = lidar_wait_history[-1]["snapshot"]
                        floors.append(("stopped_post_action_scan", stopped.get("producer_session"),
                                       stopped.get("acquisition_sequence")))
                    reason = recover_stationary(lidar, "observation_route_reassessment"
                        if observation_currentness_failed else "planning_reassessment", floors)
                    if reason is None:
                        continue
                    return finish("BLOCKED", reason)
                if (stationary_lidar_reobserve_floor is not None and
                        (type(lidar.get("acquisition_sequence")) is not int or
                         lidar["acquisition_sequence"] < stationary_lidar_recovery_history[-1]["new_sequence"])):
                    return finish("BLOCKED", "find_marvin_lidar_acquisition_sequence_invalid")
                if stationary_lidar_reobserve_floor is not None:
                    native_floor = stationary_lidar_recovery_history[-1].get("new_native_identity")
                    if native_floor is not None:
                        native = _marvin_native_lidar_identity(lidar)
                        if (native is None or native["producer_session"] != native_floor["producer_session"]
                                or any(native[k] < native_floor[k] for k in ("acquisition_sequence", "source_stamp_ns"))
                                or (native["acquisition_sequence"] == native_floor["acquisition_sequence"]) !=
                                   (native["source_stamp_ns"] == native_floor["source_stamp_ns"])):
                            return finish("BLOCKED", "find_marvin_lidar_native_identity_invalid")
                    stationary_lidar_recovery_history[-1]["new_camera_source_stamp_ns"] = stamp
                    # The new recovery counter resets only after both evidence gates pass.
                    stationary_lidar_reobserve_floor = None
                if (lidar_currentness_reobserve_pending and observation.get("identity_confirmed") is True
                        and tracker.get("active") is True and tracker.get("matched") is True
                        and type(tracker.get("quality")) in (int, float)
                        and math.isfinite(tracker["quality"]) and tracker["quality"] >= .8):
                    consecutive_lidar_currentness_failures = 0
                    lidar_currentness_reobserve_pending = False
                sequence = lidar.get("acquisition_sequence")
                if prior is not None and session != prior[0]:
                    return finish("BLOCKED", "find_marvin_lidar_producer_session_changed")
                if type(sequence) is not int or sequence < 0 or (prior is not None and sequence <= prior[1]):
                    return finish("BLOCKED", "find_marvin_lidar_acquisition_sequence_invalid")
                if resumed_blocked_wait and session != resumed_blocked_wait["session"]:
                    return finish("BLOCKED", "find_marvin_lidar_producer_session_changed")
                if (resumed_blocked_wait
                        and sequence < resumed_blocked_wait["lidar_sequence"]):
                    return finish("BLOCKED", "find_marvin_lidar_acquisition_sequence_invalid")
                if (proof_continuation is not None
                        and sequence < proof_continuation.post_lidar_sequence):
                    return finish("BLOCKED", "marvin_live_proof_lidar_discontinuity")
                if observation.get("identity_confirmed") is True:
                    expected_identity_stamp = observation.get("identity_source_frame_stamp_ns")
                # Proximity evidence never changes movement admission or clearance.
                # One native post-action observation resolves watchdog progress before
                # any alignment can change the frame. Missing geometry is UNPROVEN.
                detour_context = replace(detour_context, watchdog=detour_context.watchdog.reassess(
                    observation.get("arrival") or {}, side=detour_context.committed_side))
                decision = (observation.get("controller") or {}).get("decision")
                observed_route = (observation.get("arrival") or {}).get("route") or {}
                if resumed_blocked_wait and observed_route.get("valid"):
                    blocked_wait["blocked_wait_route_obstructed"] = observed_route["route_to_marvin_obstructed"]
                    blocked_wait_history[-1]["semantic_route"] = observed_route
                    if observed_route["route_to_marvin_obstructed"] is False:
                        blocked_wait["blocked_wait_resume_reason"] = "find_marvin_blocked_wait_route_cleared"
                    # Phase ownership uses current geometry; no stationary credit.
                if observed_route.get("valid") and not observed_route.get("route_to_marvin_obstructed"):
                    clear_bypass("direct_path_restored")
                    if detour_context.phase not in {Phase.DIRECT, Phase.REJOIN, Phase.ARRIVED}:
                        enter_phase(Phase.REJOIN, Frontier(session, sequence, stamp))
                if previous_selection and observation.get("identity_confirmed") is True:
                    new_association = observation.get("arrival") or {}
                    new_route = new_association.get("route") or {}
                    record_avoidance_reassessment(new_route, new_association)
                if getattr(self, "_marvin_navigation_shadow", None) is not None:
                    strict_reference = self._marvin_alignment_observation
                    accepted = (isinstance(strict_reference, dict)
                        and strict_reference.get("source_frame_stamp_ns") == stamp)
                    self._emit_marvin_navigation_shadow(
                        "STRICT_OBSERVATION_ACCEPTED" if accepted else "OBSERVATION_RECORDED",
                        observation=observation, source_frame_stamp_ns=stamp,
                        camera_floor_stamp_ns=camera_floor_stamp, previous_source_frame_stamp_ns=previous_stamp,
                        producer_session=session, producer_running=self.lidar_worker.running,
                        mission_owned=True, geometry_pair=self._marvin_navigation_shadow_geometry,
                        bridge=bridge, delivery_resolved=True,
                        reacquisition_attempts=reacquisition_attempts,
                        fresh_semantic_wait_recheck=bool(resumed_blocked_wait),
                        avoidance_count=avoidance["local_avoidance_actions"])
                if proof_max_physical_actions is not None and proof_dispatches >= 1:
                    # The ordinary stopped LiDAR wait, strict tracker/reacquisition,
                    # fresh frame, exact stamp and session checks above run first.
                    # Return before evaluating or dispatching action number two.
                    proof_post_action_evidence = {"lidar_wait": lidar_wait_history[-1],
                        "observation": observation, "current_lidar": lidar,
                        "action_lidar_evidence": history[-1]["action_lidar_evidence"],
                        "action_source_frame_stamp_ns": previous_stamp}
                    if acquired and (observation.get("ok") is not True
                            or tracker.get("active") is not True or tracker.get("matched") is not True
                            or type(tracker.get("quality")) not in (int, float)
                            or type(tracker.get("threshold")) not in (int, float)
                            or not math.isfinite(tracker["quality"])
                            or not math.isfinite(tracker["threshold"])
                            or tracker["quality"] < max(.80, tracker["threshold"])
                            or tracker.get("source_frame_stamp_ns") != stamp):
                        return finish("REVERIFY_REQUIRED", "find_marvin_live_proof_post_action_tracker_invalid")
                    complete = history[-1]["result"].get("full_step_completed",
                        history[-1]["result"].get("ok") is True) is True
                    action_result = history[-1]["result"]
                    transport = ((action_result.get("lateral_step") or {}).get("lateral_result") or
                        (action_result.get("approach_result") or {}).get("forward_result") or {})
                    complete = (complete and action_result.get("interrupted") is not True
                        and action_result.get("delivery_uncertain") is not True
                        and transport.get("delivery_uncertain") is not True)
                    return finish("PROOF_COMPLETE" if complete else "PROOF_INTERRUPTED",
                        "find_marvin_live_proof_action_complete" if complete else
                        "find_marvin_live_proof_action_interrupted")
            if observation.get("identity_confirmed") is not True:
                # Only a fresh, explicit negative perception result permits
                # initial search. Camera/semantic errors are not "no target".
                absent = observation.get("perception_reason") in {
                    "Marvin was not found in the current camera frame.",
                    "marvin_identity_not_confirmed",
                }
                if (acquired and (lost_search_reference is None
                        or not current_absence(observation, previous_stamp))) or not absent:
                    return finish("REVERIFY_REQUIRED", observation.get("perception_reason")
                                  or observation.get("reason") or "marvin_identity_lost")
                if not camera_only and search_turns >= MAX_SCAN_TURNS:
                    return finish("SEARCH_EXHAUSTED", "find_marvin_search_exhausted")
                state = "SEARCHING"
                direction = (SCAN_DIRECTION if continuous_camera_search else
                    (lost_search_reference or {}).get("direction", SCAN_DIRECTION))
                observation = dict(observation, last_verified_bearing=lost_search_reference)
                if camera_only:
                    if FULL_SEARCH_MOTION_ENABLED and camera_deadline is None:
                        camera_deadline = time.monotonic() + DETOUR_MAX_SECONDS
                    # Identity was evaluated first: a valid pair always exits
                    # search directly, even at the final coverage boundary.
                    if not FULL_SEARCH_MOTION_ENABLED:
                        kind = "SEARCH_" + direction
                        planned_action_duration = behavior.MARVIN_SEARCH_TURN_SECONDS
                    elif search_coverage.complete:
                        if relocations >= MAX_RELOCATIONS:
                            return finish("SEARCH_EXHAUSTED", "find_marvin_search_locations_exhausted")
                        session, scan = self._active_localization_lidar_is_current()
                        relocation_evidence = select_relocation(scan, session)
                        if not relocation_evidence["available"]:
                            return finish("RELOCATION_UNAVAILABLE", relocation_evidence["reason"])
                        state = "RELOCATING"
                        kind = "STRAFE_" + relocation_evidence["direction"]
                        planned_action_duration = RELOCATION_SECONDS
                    else:
                        planned_action_duration = search_coverage.next_duration()
                        if planned_action_duration is None:
                            return finish("SEARCH_COVERAGE_UNVERIFIED", "find_marvin_physical_search_coverage_unverified")
                        kind = "SEARCH_" + direction
                    action = lambda: self._dispatch_marvin_observation_action(
                        self._execute_apriltag_motion, kind=kind, duration=planned_action_duration,
                        search_speed=(self.MARVIN_APRILTAG_SLOW_SEARCH_TURN_SPEED
                            if slow_search_latched else behavior.MARVIN_APRILTAG_SEARCH_TURN_SPEED)
                            if continuous_camera_search else None,
                        relocation_evidence=relocation_evidence if state == "RELOCATING" else None,
                        source_frame_stamp_ns=stamp, search_received_monotonic_seconds=receipt,
                        search_observation=observation, mission_execution_guard=action_current)
                else:
                    action = lambda: self._execute_marvin_v2_search_turn(stamp, receipt, direction=direction)
            elif camera_only:
                acquired = True
                if decision not in {"FORWARD", "TURN_LEFT", "TURN_RIGHT"}:
                    return finish("REVERIFY_REQUIRED", observation.get("reason"))
                state = "ADVANCING" if decision == "FORWARD" else "ALIGNING"
                planned_action_duration = standoff["forward_duration"] if decision == "FORWARD" else .50
                action = lambda: self._dispatch_marvin_observation_action(
                    self._execute_apriltag_motion, kind=decision, source_frame_stamp_ns=stamp,
                    duration=standoff["forward_duration"] if decision == "FORWARD" else .50,
                    mission_execution_guard=action_current)
            else:
                acquired = True
                if observation.get("ok") is not True:
                    return finish("REVERIFY_REQUIRED", observation.get("reason"))
                collision = observation.get("arrival") or {}
                if (resumed_blocked_wait is None and proof_max_physical_actions is None
                        and decision in {"FORWARD", "AVOID"}
                        and collision.get("ok") is True
                        and (collision.get("direct_path_blocked") is True
                             or collision.get("route_to_marvin_obstructed") is True)):
                    route = collision.get("route") or {}
                    if route.get("valid") is not True:
                        return finish("BLOCKED", "find_marvin_collision_geometry_unavailable")
                    blocked_wait["blocked_wait_reason"] = "find_marvin_lidar_motion_obstructed"
                    waited = self._wait_for_marvin_blocked_route(
                        expected_session=session, lidar=lidar, association=collision,
                        execution_guard=current, diagnostics=blocked_wait,
                        history=blocked_wait_history, detour_context=detour_context,
                        camera_source_floor=stamp,
                        open_space_confirmed=open_space_confirmed, camera_deadline=camera_deadline)
                    retain("blocked_wait", blocked_wait, waited)
                    if waited.get("safe_approach_evidence") is not None:
                        completed = finish("SAFE_APPROACH_COMPLETE", waited["reason"],
                            safe_approach=waited["safe_approach_evidence"])
                        if completed is not None:
                            return completed
                        continue
                    if waited["ok"] is not True:
                        reason = waited["reason"]
                        if reason == "find_marvin_blocked_wait_exhausted" and not open_space_confirmed:
                            reason = "marvin_collision_boundary_association_unverified"
                        return finish("STOPPED" if not current() else "BLOCKED", reason)
                    blocked_resume_context = {"camera_floor":waited["camera_floor"], "session":session,
                        "lidar_sequence":blocked_wait["blocked_wait_latest_lidar_sequence"],
                        "entry_route":waited["entry_route"]}
                    continue  # Retire old frame; fresh camera identity and JIT must pass.
                if decision == "ARRIVED":
                    arrival = observation.get("arrival") or {}
                    if (arrival.get("ok") is True
                            and arrival.get("authority") == "visual_tracking"
                            and (arrival.get("visual_arrival") or {}).get("calibration_verified") is True
                            and arrival.get("arrived_at_marvin") is True
                            and (arrival.get("visual_arrival") or {}).get("arrived_at_marvin") is True):
                        enter_phase(Phase.ARRIVED, Frontier(session, sequence, stamp))
                        return finish("ARRIVED", "arrived_at_marvin")
                    return finish("BLOCKED", "find_marvin_arrival_evidence_invalid")
                if decision in {"TURN_LEFT", "TURN_RIGHT"}:
                    state = "ALIGNING"
                    action = lambda: self.execute_single_marvin_alignment(
                        direction="LEFT" if decision == "TURN_LEFT" else "RIGHT",
                        angular_speed=0.25, duration=0.50, source_frame_stamp_ns=stamp,
                        mission_execution_guard=action_current)
                elif decision in {"FORWARD", "AVOID"}:
                    state = "ADVANCING"
                    action = lambda: self.execute_single_marvin_approach(
                        linear_speed=FIND_MARVIN_FORWARD_SPEED_MPS,
                        duration=standoff.get("forward_duration", FIND_MARVIN_FORWARD_MAX_SECONDS), source_frame_stamp_ns=stamp)
                    # Use the same producer-bound World Model snapshot for the
                    # direct-path check and both advisory escape candidates.
                    clearance_evidence = {}
                    standoff = self._marvin_v2_motion_clearance(tracker, lidar,
                        refusal_evidence=clearance_evidence)
                    if standoff.get("ok") is not True:
                        expired = standoff.get("expired_planning_snapshot")
                        if isinstance(expired, dict):
                            floors = [("planning_snapshot", session, sequence)]
                            if prior:
                                floors.append(("last_action_jit", prior[0], prior[1]))
                            reason = recover_stationary(expired, "late_pre_dispatch_clearance", floors,
                                refusal_evidence=clearance_evidence)
                            if reason is None:
                                continue
                            return finish("BLOCKED", reason)
                        record_clearance_refusal(clearance_evidence)
                        return finish("BLOCKED", standoff.get("reason"))
                    record_clearance_refusal(clearance_evidence)
                    if standoff.get("forward_duration") == 0.:
                        blocked_wait["blocked_wait_reason"] = "marvin_stopped_proximity_check_required"
                        waited = self._wait_for_marvin_blocked_route(
                            expected_session=session, lidar=lidar, association=standoff,
                            execution_guard=current, diagnostics=blocked_wait,
                            history=blocked_wait_history, camera_source_floor=stamp,
                            open_space_confirmed=open_space_confirmed, camera_deadline=camera_deadline)
                        retain("blocked_wait", blocked_wait, waited)
                        if waited.get("safe_approach_evidence") is not None:
                            completed = finish("SAFE_APPROACH_COMPLETE", waited["reason"],
                                safe_approach=waited["safe_approach_evidence"])
                            if completed is not None:
                                return completed
                            continue
                        if waited["ok"] is not True:
                            return finish("STOPPED" if not current() else "BLOCKED", waited["reason"])
                        blocked_resume_context = {"camera_floor": waited["camera_floor"], "session": session,
                            "lidar_sequence": blocked_wait["blocked_wait_latest_lidar_sequence"],
                            "entry_route": waited["entry_route"]}
                        continue
                    if not standoff.get("arrived_at_marvin"):
                        forward_duration = standoff.get("forward_duration", FIND_MARVIN_FORWARD_MAX_SECONDS)
                        direct_evidence = {}
                        direct = evaluate_local_motion_safety(
                            lidar, expected_session=session,
                            linear_x=FIND_MARVIN_FORWARD_SPEED_MPS, duration=forward_duration, complete_swept_footprint=True,
                            decision_evidence=direct_evidence)
                        route = standoff.get("route") or {}
                        if direct.get("permitted") is not True:
                            direct_evidence.update(gate="marvin_clearance.outer_forward_probe", reason=direct.get("reason"))
                            age = direct_evidence.get("effective_age_seconds")
                            if (proof_max_physical_actions is None and proof_continuation is None
                                    and direct.get("reason") == direct_evidence.get("reason") == "stale"
                                    and _marvin_complete_lidar_is_current(lidar, session)
                                    and _marvin_native_lidar_identity(lidar) is not None
                                    and type(age) in (int, float) and math.isfinite(age)
                                    and age > MAXIMUM_EFFECTIVE_AGE_SECONDS):
                                # Freeze the original evaluation, not a later read or age.
                                expired = dict(lidar, available=False, valid=False,
                                    reason="stale", effective_age_seconds=age)
                                floors = [("planning_snapshot", session, sequence)]
                                if prior:
                                    floors.append(("last_action_jit", prior[0], prior[1]))
                                reason = recover_stationary(expired, "outer_forward_currentness", floors,
                                    refusal_evidence=direct_evidence)
                                if reason is None:
                                    continue  # New scan, Gemini/OpenCV and normal planning/JIT.
                                return finish("STOPPED" if not current() else "BLOCKED", reason)
                            record_clearance_refusal(direct_evidence)
                        if direct.get("reason") not in {"protected_region_clear", "translation_protected_region_violated"}:
                            return finish("BLOCKED", direct.get("reason"))
                        route_blocked = route.get("valid") and route.get("route_to_marvin_obstructed")
                        if direct.get("permitted") and not route_blocked and decision == "FORWARD":
                            if detour_context.phase != Phase.DIRECT:
                                frontier = Frontier(session, sequence, stamp)
                                if detour_context.phase != Phase.REJOIN:
                                    enter_phase(Phase.REJOIN, frontier)
                                enter_phase(Phase.DIRECT, frontier)
                            if avoidance["local_avoidance_active"]:
                                avoidance.update(local_avoidance_active=False, direct_path_blocked=False,
                                    route_to_marvin_obstructed=False, avoidance_reason="direct_path_restored",
                                    last_detour_improved_direct_path=True, progress_improved=True)
                                previous_clearances = None
                                previous_selection = None  # End episode, retain mission budget.
                        else:
                            stopped = self.robot_client.stop()
                            zero = self._marvin_bridge_ready_and_stopped()
                            if not current():
                                return finish("STOPPED", "find_marvin_mission_preempted")
                            if (not isinstance(stopped, dict) or stopped.get("ok") is not True
                                    or zero.get("ok") is not True or zero.get("status") != "READY"):
                                return finish("BLOCKED", "find_marvin_local_avoidance_stop_failed")
                            # The blocked scan justified STOP, never the action
                            # after the STOP/status round trips. Refresh first.
                            refreshed = self._refresh_marvin_avoidance_plan(
                                tracker=tracker, expected_session=session,
                                blocked_sequence=sequence, execution_guard=current)
                            avoidance_lidar_refresh_history.append(refreshed)
                            avoidance.update({key: refreshed[key] for key in (
                                "blocked_forward_lidar_sequence", "avoidance_planning_lidar_sequence",
                                "avoidance_lidar_refresh_required", "avoidance_lidar_refresh_wait_seconds",
                                "avoidance_lidar_refresh_result")})
                            if not current():
                                return finish("STOPPED", "find_marvin_mission_preempted")
                            if refreshed["ok"] is not True:
                                if refreshed["reason"] == "find_marvin_lidar_not_current":
                                    reason = recover_stationary(refreshed["wait"].get("snapshot"),
                                        "avoidance_plan_refresh", [("route_planning_snapshot", session, sequence)])
                                    if reason is None:
                                        continue
                                    return finish("BLOCKED", reason)
                                history.append({"state": "ADVANCING", "decision_only": True,
                                    "source_frame_stamp_ns": stamp, "observation": observation,
                                    "motion_executed": False, "action_lidar_evidence": None,
                                    "result": {"ok": False, "motion_executed": False,
                                        "execution_authorized": False, "actions_executed": 0,
                                        "source_stamp_consumed": False, "full_step_completed": False,
                                        "reason": refreshed["reason"],
                                        "approach_result": {"forward_safety": direct}}})
                                return finish("BLOCKED", refreshed["reason"])
                            lidar, standoff = refreshed["lidar"], refreshed["association"]
                            decision = refreshed["decision"]
                            route = standoff["route"]
                            observation = dict(observation, arrival=standoff,
                                reason=standoff["reason"],
                                controller=dict(observation["controller"], decision=decision,
                                    state="ARRIVED" if decision == "ARRIVED" else VISUAL_READY_TO_APPROACH,
                                    reason=standoff["reason"],
                                    distance_state="ARRIVED" if decision == "ARRIVED" else
                                        "APPROACH" if decision == "FORWARD" else "UNKNOWN",
                                    path_state="DIRECT_PATH_BLOCKED" if decision == "AVOID" else "DIRECT_PATH_CLEAR"),
                                **{key: standoff.get(key) for key in (
                                    "nearest_forward_obstacle_distance_m", "candidate_target_return_distance_m",
                                    "verified_marvin_distance_m", "target_range_association_trusted",
                                    "target_range_association_reason", "direct_path_blocked",
                                    "route_to_marvin_obstructed", "blocking_obstacle_distance_m",
                                    "blocking_obstacle_bearing_deg", "blocking_obstacle_x_m", "blocking_obstacle_y_m")})
                            retain("observe", observation)
                            if decision == "ARRIVED":
                                enter_phase(Phase.ARRIVED, Frontier(session, lidar["acquisition_sequence"], stamp))
                                avoidance.update(local_avoidance_active=False, direct_path_blocked=False,
                                    route_to_marvin_obstructed=False, avoidance_reason="arrived_at_marvin")
                                return finish("ARRIVED", "arrived_at_marvin")
                            # Rebind the existing, unconsumed visual reference
                            # to the new route decision without new Gemini work.
                            # Strict identity and stamp gates remain authoritative.
                            action_observation = self._marvin_v2_action_observation(
                                observation, tracker, VISUAL_READY_TO_APPROACH, decision)
                            with self._state_lock:
                                self._marvin_alignment_observation = action_observation
                            direct = refreshed["direct"]
                            forward_duration = refreshed["forward_duration"]
                            route_blocked = route["route_to_marvin_obstructed"]
                            if decision == "FORWARD":
                                frontier = Frontier(session, lidar["acquisition_sequence"], stamp)
                                if detour_context.phase != Phase.DIRECT:
                                    enter_phase(Phase.REJOIN, frontier)
                                    enter_phase(Phase.DIRECT, frontier)
                                avoidance.update(local_avoidance_active=False, direct_path_blocked=False,
                                    route_to_marvin_obstructed=False, avoidance_reason="direct_path_restored",
                                    selected_action_type=None, left_clearance_m=None, right_clearance_m=None,
                                    last_detour_improved_direct_path=True, progress_improved=True)
                                previous_clearances = None
                                previous_selection = None
                            else:
                                previous_direction = (avoidance["last_detour_direction"]
                                    if avoidance["local_avoidance_active"] else None)
                                avoidance.update(local_avoidance_active=True,
                                    direct_path_blocked=direct.get("permitted") is not True,
                                    route_to_marvin_obstructed=bool(route_blocked),
                                    last_detour_improved_direct_path=route_progress(
                                        (previous_selection or {}).get("route"), route) if previous_selection else None)
                                if (proof_max_physical_actions is not None
                                        and avoidance["local_avoidance_actions"] >= self.MAX_LOCAL_AVOIDANCE_ACTIONS):
                                    avoidance["avoidance_reason"] = "find_marvin_local_avoidance_exhausted"
                                    return finish("BLOCKED", avoidance["avoidance_reason"])
                                allow_strafe = (zero.get("motion_capabilities") or {}).get("linear_y") is True
                                four_primitives = True
                                entering_detour = detour_context.phase in {Phase.DIRECT, Phase.REJOIN}
                                detour = plan_phase_action(lidar, standoff, expected_session=session,
                                    allow_strafe=allow_strafe, committed_side=detour_context.committed_side,
                                    entering_detour=entering_detour, lateral_progress=lateral_progress,
                                    remaining_avoidance_actions=(self.MAX_LOCAL_AVOIDANCE_ACTIONS - avoidance["local_avoidance_actions"]
                                        if proof_max_physical_actions is not None else None))
                                if detour.get("phase") is None:
                                    return finish("BLOCKED", detour["reason"])
                                frontier = Frontier(session, lidar["acquisition_sequence"], stamp)
                                if detour_context.phase == Phase.DIRECT:
                                    enter_phase(Phase.CLEAR_SIDE, frontier, side=detour["committed_side"])
                                enter_phase(Phase(detour["phase"]), frontier, side=detour["committed_side"])
                                bypass = detour.get("local_bypass") or {}
                                avoidance.update({key: bypass.get(key) for key in (
                                    "local_bypass_side", "local_bypass_target_x_m",
                                    "local_bypass_target_y_m", "local_bypass_reason", "route_to_bypass_obstructed",
                                    "bypass_corridor_occupancy", "bypass_corridor_overlap_m", "bypass_forward_permitted",
                    "bypass_target_x_m", "bypass_target_y_m", "bypass_distance_m", "bypass_bearing_deg")})
                                avoidance["local_bypass_active"] = detour.get("action_type") == "BYPASS_FORWARD"
                                avoidance.update(left_clearance_m=detour["left_clearance_m"],
                                    right_clearance_m=detour["right_clearance_m"], avoidance_reason=detour["reason"],
                                    selected_action_type=detour["action_type"],
                                    progress_improved=detour.get("progress_improved"))
                                if previous_selection:
                                    record_avoidance_reassessment(route, standoff)
                                    progress = (previous_selection.get("first_post_action_bypass_progress") or
                                        (previous_selection.get("first_post_action_strafe_progress") or {}).get("progress") or
                                        evaluate_avoidance_progress(previous_selection, route,
                                            (standoff.get("local_bypass_candidates") or {}).get(previous_selection.get("direction"))))
                                    detour.update(progress_improved=progress["meaningful_progress"],
                                        meaningful_progress=progress["meaningful_progress"],
                                        meaningful_progress_reason=progress["meaningful_progress_reason"],
                                        actual_route_progress=progress)
                                avoidance_history.append({"source_frame_stamp_ns": stamp,
                                    "selection": detour, "previous_clearances": previous_clearances,
                                    "previous_action_type": (previous_selection or {}).get("action_type"),
                                    "last_detour_improved_direct_path": avoidance["last_detour_improved_direct_path"]})
                                if detour["direction"] is None:
                                    history.append({"state": "ADVANCING", "decision_only": True,
                                        "source_frame_stamp_ns": stamp, "observation": observation,
                                        "motion_executed": False, "action_lidar_evidence": None,
                                        "result": {"ok": False, "motion_executed": False,
                                            "execution_authorized": False, "actions_executed": 0,
                                            "source_stamp_consumed": False, "full_step_completed": False,
                                            "reason": detour["reason"], "approach_result": {"forward_safety": direct}}})
                                    if proof_max_physical_actions is None and detour["reason"] in BLOCKED_WAIT_REASONS:
                                        blocked_wait["blocked_wait_reason"] = detour["reason"]
                                        waited = self._wait_for_marvin_blocked_route(
                                            expected_session=session, lidar=lidar, association=standoff,
                                            execution_guard=current, diagnostics=blocked_wait,
                                            history=blocked_wait_history, detour_context=detour_context,
                                            camera_source_floor=stamp, camera_deadline=camera_deadline)
                                        retain("blocked_wait", blocked_wait, waited)
                                        if waited["ok"] is not True:
                                            return finish("STOPPED" if not current() else "BLOCKED", waited["reason"])
                                        blocked_resume_context = {
                                            "camera_floor": waited["camera_floor"], "session": session,
                                            "lidar_sequence": blocked_wait["blocked_wait_latest_lidar_sequence"],
                                            "entry_route": waited["entry_route"],
                                        }
                                        continue  # Fresh identity; never dispatch this expired observation.
                                    return finish("BLOCKED", detour["reason"])
                                context = {"previous_direction": previous_direction,
                                    "previous_clearances": previous_clearances,
                                    "four_primitives": four_primitives, "phase_owned": True,
                                    "entering_detour": entering_detour,
                                    "committed_side": detour_context.committed_side,
                                    "lateral_progress": copy.deepcopy(lateral_progress),
                                    "remaining_avoidance_actions": (self.MAX_LOCAL_AVOIDANCE_ACTIONS - avoidance["local_avoidance_actions"]
                                        if proof_max_physical_actions is not None else None),
                                    "selected_action_type": detour["action_type"], "allow_strafe": allow_strafe,
                                    "planning_lidar_sequence": detour["acquisition_sequence"],
                                    "selected_direction": detour["direction"]}
                                state = "AVOIDING"
                                if detour["action_type"] == "BYPASS_FORWARD":
                                    action = lambda: self._dispatch_marvin_observation_action(
                                        self._execute_single_marvin_approach,
                                        linear_speed=FIND_MARVIN_FORWARD_SPEED_MPS, duration=FIND_MARVIN_FORWARD_MAX_SECONDS,
                                        source_frame_stamp_ns=stamp, local_detour_context=context,
                                        mission_execution_guard=action_current)
                                elif detour["action_type"].startswith("STRAFE"):
                                    action = lambda: self._dispatch_marvin_observation_action(
                                        self._execute_single_marvin_strafe, source_frame_stamp_ns=stamp,
                                        local_detour_context=context, mission_execution_guard=action_current)
                                else:
                                    action = lambda: self._dispatch_marvin_observation_action(
                                        self._execute_single_marvin_alignment, direction=detour["direction"],
                                        angular_speed=TURN_SPEED, duration=TURN_DURATION,
                                        source_frame_stamp_ns=stamp, local_detour_context=context,
                                        mission_execution_guard=action_current)
                else:
                    return finish("BLOCKED", observation.get("reason") or "find_marvin_unexpected_controller_state")
            exhausted = detour_context.watchdog.exhaustion(time.monotonic())
            if exhausted:
                return finish("BLOCKED", exhausted)
            if not camera_only:
                planned_action_duration = ((detour.get("options", {}).get(detour["action_type"]) or {}).get(
                    "requested_duration", .50) if state == "AVOIDING" else (standoff.get("forward_duration", FIND_MARVIN_FORWARD_MAX_SECONDS) if state == "ADVANCING" else .50))
            if not action_current():
                return finish("STOPPED", "find_marvin_mission_preempted")
            self._publish_behavior_tracking({
                "behavior": "FIND_OBJECT", "target": "marvin", "state": state,
                "opencv_tracker": tracker, "source_frame_stamp_ns": stamp,
                **avoidance,
                "navigation_phase": detour_context.phase.value,
                "committed_obstacle_side": detour_context.committed_side,
                **(blocked_wait if proof_max_physical_actions is None else {}),
                **{key: (observation.get("arrival") or {}).get(key) for key in (
                    "nearest_forward_obstacle_distance_m", "candidate_target_return_distance_m",
                    "verified_marvin_distance_m", "target_range_association_trusted",
                    "target_range_association_reason", "route_to_marvin_obstructed",
                    "blocking_obstacle_distance_m", "blocking_obstacle_bearing_deg",
                    "blocking_obstacle_x_m", "blocking_obstacle_y_m")},
            })
            if not current():
                return finish("STOPPED", "find_marvin_mission_preempted")
            try:
                if state == "AVOIDING":
                    observation = dict(observation, local_avoidance_action=detour["action_type"],
                        local_avoidance_selection=detour)
                retain("prepare_action", state, observation)
                if getattr(self, "_marvin_navigation_shadow", None) is not None:
                    pair = self._marvin_navigation_shadow_geometry
                    self._emit_marvin_navigation_shadow("GEOMETRY_EVALUATED",
                        source_frame_stamp_ns=stamp, observation=observation,
                        lidar=pair[0] if pair else None, association=pair[1] if pair else None,
                        selection=detour if state == "AVOIDING" else None,
                        old_outcome={"action_type": detour["action_type"] if state == "AVOIDING" else decision,
                            "state": state, "reason": detour["reason"] if state == "AVOIDING" else observation.get("reason")},
                        producer_session=session, producer_running=self.lidar_worker.running,
                        mission_owned=True, bridge=bridge, delivery_resolved=True,
                        reacquisition_attempts=reacquisition_attempts,
                        avoidance_count=avoidance["local_avoidance_actions"], blocked_wait=blocked_wait)
                yaw_before = self._marvin_search_yaw_sample() if camera_only and state == "SEARCHING" else None
                if (camera_only and state=='ADVANCING' and getattr(self,'guided_walking_enabled',False)
                        and proof_max_physical_actions is None and proof_continuation is None):
                    from guided_walking import Episode,leader_velocity
                    used=sum(row['result'].get('actions_consumed',int(row.get('motion_executed')is True))for row in history)
                    if used>=64:return finish('BLOCKED','find_marvin_action_budget_exhausted')
                    episode=Episode(self,mission,deadline=camera_deadline,remaining_actions=64-used)
                    result=episode.walk(observation,observe=lambda:self._observe_find_marvin_v2(),
                        plan=lambda value:leader_velocity(self,value))
                    history.append(dict(state='ADVANCING',source_frame_stamp_ns=stamp,observation=observation,
                        result=result,motion_executed=result['motion_executed'],action_lidar_evidence=None))
                    retain('action_result',result)
                    if not current():return finish('STOPPED','find_marvin_mission_preempted')
                    if result.get('ok')is not True:return finish('BLOCKED',result.get('reason','guided_STOP_failed'))
                    if not result['motion_executed']:
                        # Same existing refusal budget; an unavailable clock or
                        # refused update cannot become an unbounded zero-action loop.
                        dispatch_reverify_count+=1
                        if dispatch_reverify_count>self.MAX_CONSECUTIVE_MARVIN_REACQUISITION_FAILURES:
                            return finish('REVERIFY_REQUIRED',result.get('reason','guided_fresh_acquisition_unavailable'))
                    else:dispatch_reverify_count=0
                    previous_stamp=camera_floor_stamp=dispatch_reobserve_floor=max(stamp,episode.last_stamp)
                    action_finished_monotonic_seconds=time.monotonic()
                    mark_stopped=getattr(behavior,'mark_strict_v2_action_stopped',None)
                    if callable(mark_stopped):mark_stopped(dispatch_reobserve_floor,action_finished_monotonic_seconds)
                    self._reset_marvin_alignment_consensus()
                    continue
                result = action()
                yaw_stop_mono = time.monotonic()
                yaw_after = self._marvin_search_yaw_sample() if camera_only and state == "SEARCHING" else None
                if camera_only and state == "SEARCHING" and isinstance(result, dict):
                    result.update(search_yaw_before=yaw_before, search_yaw_after=yaw_after,
                        search_yaw_measurement=self.marvin_search_yaw.measure_turn(yaw_before,yaw_after,
                            commanded_angle_rad=result.get('angular_speed',0.)*result.get('duration',0.),
                            stopped_monotonic_seconds=yaw_stop_mono))
                if state == "AVOIDING" and isinstance(result, dict) and isinstance(result.get("local_detour"), dict):
                    # Historical measured outcome, never consulted by JIT or
                    # the phase selector. Alignment cannot relabel traversal.
                    result["local_detour"].update({key: detour[key] for key in (
                        "progress_improved", "meaningful_progress", "meaningful_progress_reason",
                        "actual_route_progress") if key in detour})
            except Exception as exc:
                if proof_max_physical_actions is not None:
                    consumed = stamp in self._marvin_alignment_consumed_source_frame_stamps
                    proof_dispatches += int(consumed)  # Delivery cannot be ruled out.
                    history.append({"state": state, "source_frame_stamp_ns": stamp,
                        "observation": observation, "action_lidar_evidence": self._marvin_last_action_lidar_evidence,
                        "motion_executed": False, "result": {"ok": False,
                            "source_stamp_consumed": consumed, "delivery_uncertain": consumed,
                            "full_step_completed": False, "error": str(exc)}})
                return finish("BLOCKED", "find_marvin_action_exception: " + str(exc))
            if not isinstance(result, dict):
                if proof_max_physical_actions is not None:
                    consumed = stamp in self._marvin_alignment_consumed_source_frame_stamps
                    proof_dispatches += int(consumed)
                    history.append({"state": state, "source_frame_stamp_ns": stamp,
                        "observation": observation, "action_lidar_evidence": self._marvin_last_action_lidar_evidence,
                        "motion_executed": False, "result": {"ok": False,
                            "source_stamp_consumed": consumed, "delivery_uncertain": consumed,
                            "full_step_completed": False}})
                return finish("BLOCKED", "find_marvin_action_result_malformed")
            history.append({"state": state, "source_frame_stamp_ns": stamp,
                            "observation": observation, "result": result,
                            "action_lidar_evidence": self._marvin_last_action_lidar_evidence,
                            "motion_executed": result.get("motion_executed") is True})
            if state != "AVOIDING" and result.get("motion_executed") is True and previous_selection:
                # A stationary geometry epoch expires at the first physical
                # action. Alignment must never carry its reconsideration grant.
                previous_selection = dict(previous_selection)
                previous_selection.pop("stationary_geometry_epoch", None)
            if proof_max_physical_actions is not None:
                forward = ((result.get("lateral_step") or {}).get("lateral_result") or
                           (result.get("approach_result") or {}).get("forward_result") or {})
                proof_dispatches += int(result.get("motion_executed") is True
                    or (result.get("turn_result") or {}).get("confirmed_forwarded") is True
                    or forward.get("transport_attempted") is True
                    or forward.get("delivery_uncertain") is True
                    or result.get("reason") == "marvin_alignment_turn_exception"
                    or (result.get("approach_result") or {}).get("reason")
                        == "marvin_single_approach_forward_exception"
                    or (result.get("lateral_step") or {}).get("reason") == "marvin_lateral_transport_failed")
            retain("action_result", result)
            if (camera_only and getattr(behavior,'cooperative_camera_acquisition',False)is True
                    and result.get('camera_reacquisition_required')is True
                    and result.get('motion_executed')is False and result.get('execution_authorized')is False
                    and all(result.get(k)is False for k in('transport_attempted','delivery_uncertain','forwarded'))
                    and result.get('source_frame_stamp_ns')==stamp
                    and ((result.get('source_stamp_consumed')is False
                            and stamp not in self._marvin_alignment_consumed_source_frame_stamps)
                        or (result.get('source_stamp_consumed')is True
                            and (result.get('cooperative_pause_recovered')is True
                                or result.get('camera_expired_before_transport')is True)
                            and stamp in self._marvin_alignment_consumed_source_frame_stamps))):
                # Proven no-POST refusal never dispatched a motion command.
                # A late cooperative fence keeps its image consumed/retired.
                # Reuse the real scoped STOP and enter the SAME
                # existing fresh-camera path used after election handoff.
                if not current():return finish('STOPPED','find_marvin_mission_preempted')
                stop_reader=getattr(self,'_marvin_cooperative_final_stop',None)
                proof=stop_reader()if callable(stop_reader)else{}
                certificate=proof.get('stop_certificate')or{}
                if (proof.get('ok')is not True or proof.get('native_operation')!='STOP'
                        or proof.get('child_mission_id')!=mission.mission_id
                        or proof.get('parent_mission_id')!=getattr(mission,'parent_mission_id',None)
                        or certificate.get('last_operation')!=3
                        or not self._marvin_interruption_stationary(
                            proof.get('bridge_after_stop')or{},certificate)):
                    return finish('BLOCKED','find_marvin_dispatch_reverify_stop_unverified')
                dispatch_reverify_count+=int(result.get('cooperative_pause_recovered') is not True)
                if dispatch_reverify_count>self.MAX_CONSECUTIVE_MARVIN_REACQUISITION_FAILURES:
                    return finish('BLOCKED','find_marvin_dispatch_reverify_exhausted')
                retain('record_evidence','cooperative_pre_dispatch_camera_expired',dict(
                    mission_id=mission.mission_id,read_only=True,movement_retried=False,
                    retired_source_frame_stamp_ns=stamp,refusal=result['camera_expiry'],
                    acquisition_number=dispatch_reverify_count))
                previous_stamp=camera_floor_stamp=dispatch_reobserve_floor=stamp
                action_finished_monotonic_seconds=time.monotonic()
                # Reuse the normal post-STOP source barrier and pursuit window;
                # initial acquisition may otherwise return on two transient misses.
                mark_stopped = getattr(behavior, "mark_strict_v2_action_stopped", None)
                if callable(mark_stopped):
                    mark_stopped(stamp, action_finished_monotonic_seconds)
                self._reset_marvin_alignment_consensus()
                continue
            if state == "AVOIDING":
                dispatched = bool(result.get("execution_authorized") is True)
                lateral = ((result.get("lateral_step") or {}).get("lateral_result") or
                    (result.get("approach_result") or {}).get("forward_result") or {})
                physical_dispatch = (result.get("motion_executed") is True
                    or (result.get("turn_result") or {}).get("confirmed_forwarded") is True
                    or (lateral.get("transport_attempted") is True and
                        (lateral.get("transport_result") or {}).get("ok") is True)
                    or self._marvin_bridge_lidar_interruption(result) is not None)
                if physical_dispatch:
                    avoidance["local_avoidance_actions"] += 1
                    if detour["action_type"] == "BYPASS_FORWARD":
                        avoidance["local_bypass_actions"] += 1
                    avoidance["last_detour_direction"] = detour["direction"]
                    jit_detour = result["local_detour"]
                    previous_selection = jit_detour
                    avoidance["previous_action_type"] = detour["action_type"]
                    previous_clearances = {"LEFT": jit_detour["left_clearance_m"],
                                           "RIGHT": jit_detour["right_clearance_m"]}
                    avoidance.update(left_clearance_m=jit_detour["left_clearance_m"],
                                     right_clearance_m=jit_detour["right_clearance_m"])
                avoidance_history[-1].update(dispatched=dispatched,
                    physical_dispatch_confirmed=physical_dispatch,
                    motion_executed=result.get("motion_executed") is True,
                    action_lidar_evidence=self._marvin_last_action_lidar_evidence)
                prediction = ((result.get("local_detour") or detour).get("options") or {}).get(
                    detour["action_type"], {})
                avoidance_history[-1].update(action_type=detour["action_type"],
                    predicted_route_occupancy=prediction.get("predicted_route_occupancy"),
                    predicted_max_overlap_m=prediction.get("predicted_max_overlap_m"),
                    predicted_blocker_centerline_clearance_m=prediction.get("predicted_blocker_centerline_clearance_m"),
                    actual_route_occupancy=None, actual_max_overlap_m=None,
                    actual_blocker_centerline_clearance_m=None,
                    meaningful_progress=None, meaningful_progress_reason=None)
            if not current():
                return finish("STOPPED", "find_marvin_mission_preempted")
            transport = ((result.get("lateral_step") or {}).get("lateral_result") or
                (result.get("approach_result") or {}).get("forward_result") or
                result.get("turn_result") or {})
            if (result.get("motion_executed") is True or transport.get("transport_attempted") is True
                    or transport.get("confirmed_forwarded") is True):
                detour_context = replace(detour_context, watchdog=detour_context.watchdog.physical_action())
            if proof_max_physical_actions is None and (
                    result.get("delivery_uncertain") is True or transport.get("delivery_uncertain") is True
                    or (transport.get("transport_result") or {}).get("delivery_uncertain") is True):
                return finish("BLOCKED", "find_marvin_action_delivery_uncertain")
            collision_refusal = certified_pre_start_collision_refusal(transport)
            if (not camera_only and proof_max_physical_actions is None and state == "ADVANCING"
                    and observation.get("target_mode") == "apriltag" and open_space_confirmed
                    and collision_refusal is not None):
                stop = result.get("stop_result") or {}
                zero = stop.get("stop_result") or {}
                if (result.get("motion_executed") is not False or stop.get("ok") is not True
                        or stop.get("delivery_uncertain") not in (None, False)
                        or zero.get("ok") not in (None, True)
                        or zero.get("delivery_uncertain") not in (None, False)
                        or stamp not in self._marvin_alignment_consumed_source_frame_stamps):
                    return finish("BLOCKED", "find_marvin_interruption_stop_or_stamp_unverified")
                blocked_wait["blocked_wait_reason"] = collision_refusal["reason"]
                waited = self._wait_for_marvin_blocked_route(
                    expected_session=session, lidar=lidar, association=observation.get("arrival") or {},
                    execution_guard=current, diagnostics=blocked_wait, history=blocked_wait_history,
                    detour_context=detour_context, camera_source_floor=stamp,
                    open_space_confirmed=open_space_confirmed, camera_deadline=camera_deadline)
                retain("blocked_wait", blocked_wait, waited)
                if waited.get("safe_approach_evidence") is not None:
                    completed = finish("SAFE_APPROACH_COMPLETE", waited["reason"],
                        safe_approach=waited["safe_approach_evidence"])
                    if completed is not None:
                        return completed
                    continue
                if waited["ok"] is not True:
                    return finish("STOPPED" if not current() else "BLOCKED", waited["reason"])
                blocked_resume_context = {"camera_floor": waited["camera_floor"], "session": session,
                    "lidar_sequence": blocked_wait["blocked_wait_latest_lidar_sequence"],
                    "entry_route": waited["entry_route"]}
                continue  # New observation and authorization, never replay the refused command.
            interruption = self._marvin_bridge_lidar_interruption(result)
            from robot_bridge.http_response import certified_pre_start_sensing_refusal
            sensing_refusal = certified_pre_start_sensing_refusal(transport)
            if (camera_only and state in {'SEARCHING', 'ALIGNING', 'ADVANCING'} and proof_max_physical_actions is None
                    and callable(getattr(self, '_both_marvin_lidar_navigation', None))
                    and self._both_marvin_lidar_navigation()
                    and (sensing_refusal is not None or interruption is not None
                        and result.get('completion_outcome') == 'INTERRUPTED_SAFE_STOP')
                    and result.get('bridge_stop_confirmed') is True):
                # A refusal retains the preceding child STOP; an interruption
                # owns its new STOP. Neither earns completion credit. Reuse the
                # cooperative sensing pause and require a new camera decision.
                proof = self._marvin_cooperative_final_stop()
                if (proof.get('ok') is not True or proof.get('native_operation') != 'STOP'
                        or proof.get('child_mission_id') != mission.mission_id
                        or proof.get('parent_mission_id') != mission.parent_mission_id
                        or (interruption is not None
                            and proof.get('stop_certificate') != transport.get('stop_certificate'))
                        or stamp not in self._marvin_alignment_consumed_source_frame_stamps):
                    return finish('BLOCKED', 'find_marvin_interruption_stop_or_stamp_unverified')
                consecutive_lidar_currentness_failures += 1
                if (consecutive_lidar_currentness_failures >= self.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES
                        or len(lidar_recovery_history) + len(stationary_lidar_recovery_history)
                            >= self.MAX_MARVIN_REACQUISITION_EPISODES):
                    return finish('BLOCKED', 'find_marvin_lidar_recovery_exhausted')
                recovery = dict(interruption or sensing_refusal, source_frame_stamp_ns=stamp,
                    source_stamp_consumed=True, transported_interruption=interruption is not None,
                    completed_progress_credit=False)
                lidar_recovery_history.append(recovery)
                self.cooperative_run().recover(self.robot_id, (interruption or sensing_refusal)['reason'],
                    deadline=camera_deadline, source_floor=stamp)
                previous_stamp = camera_floor_stamp = stamp
                action_finished_monotonic_seconds = time.monotonic()
                behavior.mark_strict_v2_action_stopped(stamp, action_finished_monotonic_seconds)
                self._reset_marvin_alignment_consensus()
                continue
            if camera_only and (result.get("ok") is not True or result.get("motion_executed") is not True):
                # Only a verified protected forward interruption may use the
                # existing stationary recovery, never a search/relocation retry.
                if not (state == "ADVANCING" and result.get('action_type') == 'FORWARD'
                        and result.get('bridge_stop_confirmed') is True and interruption is not None
                        and (result.get('stop_result') or {}).get('completion_outcome') == 'INTERRUPTED_SAFE_STOP'):
                    return finish("BLOCKED", result.get("reason") or "find_marvin_guarded_action_failed")
            if proof_max_physical_actions is None and interruption is not None:
                if ((result.get("stop_result") or {}).get("ok") is not True
                        or stamp not in self._marvin_alignment_consumed_source_frame_stamps):
                    return finish("BLOCKED", "find_marvin_interruption_stop_or_stamp_unverified")
                bridge = self._marvin_bridge_ready_and_stopped()
                if not self._marvin_interruption_stationary(bridge, interruption):
                    return finish("BLOCKED", "find_marvin_interruption_stationary_unverified")
                if camera_only:
                    # Camera-led planning does not carry a worker scan. Acquire
                    # the existing robot-bound LiDAR state for stationary wait.
                    session, lidar = self._active_localization_lidar_is_current(include_noncurrent=True)
                # Collision STOP resolves before camera completion; exhausted
                # motion recovery never discards an independently valid goal.
                stopped_observation = self._observe_find_marvin_v2(
                    reacquisition_source_floor=stamp, allow_tracker_continuity=True)
                try:
                    if self._marvin_visual_arrival_evidence(stopped_observation).get("candidate"):
                        confirmed = self._confirm_marvin_visual_arrival(stopped_observation, current,
                            verified_stop=result["stop_result"], confirmation_deadline=camera_deadline)
                        if confirmed.get("ok"):
                            return finish("SAFE_APPROACH_COMPLETE", confirmed["reason"], safe_approach=confirmed)
                        return finish("BLOCKED", confirmed["reason"])
                finally:
                    self._reset_marvin_alignment_consensus()
                consecutive_lidar_interruptions += 1
                consecutive_lidar_currentness_failures += 1
                if (consecutive_lidar_interruptions >= self.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES
                        or consecutive_lidar_currentness_failures >= self.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES
                        or len(lidar_recovery_history) + len(stationary_lidar_recovery_history)
                            >= self.MAX_MARVIN_REACQUISITION_EPISODES):
                    return finish("BLOCKED", "find_marvin_lidar_recovery_exhausted")
                recovery = dict(interruption, source_frame_stamp_ns=stamp,
                    source_stamp_consumed=True, transported_interruption=True,
                    completed_progress_credit=False, phase=detour_context.phase.value,
                    committed_side=detour_context.committed_side,
                    watchdog=detour_context.watchdog.record())
                lidar_recovery_history.append(recovery)
                previous_stamp = camera_floor_stamp = stamp
                action_finished_monotonic_seconds = time.monotonic()
                mark_stopped = getattr(behavior, "mark_strict_v2_action_stopped", None)
                if callable(mark_stopped):
                    mark_stopped(stamp, action_finished_monotonic_seconds)
                self._reset_marvin_alignment_consensus()
                blocked_wait["blocked_wait_reason"] = interruption["reason"]
                association = dict(observation.get("arrival") or {}, route=observed_route)
                waited = self._wait_for_marvin_blocked_route(expected_session=session,
                    lidar=lidar, association=association, execution_guard=current,
                    diagnostics=blocked_wait, history=blocked_wait_history,
                    detour_context=detour_context, interruption=interruption,
                    camera_source_floor=stamp,
                    open_space_confirmed=open_space_confirmed, camera_deadline=camera_deadline)
                recovery["wait_result"] = waited
                if waited.get("safe_approach_evidence") is not None:
                    completed = finish("SAFE_APPROACH_COMPLETE", waited["reason"],
                        safe_approach=waited["safe_approach_evidence"])
                    if completed is not None:
                        return completed
                    continue
                if waited["ok"] is not True:
                    return finish("STOPPED" if not current() else "BLOCKED", waited["reason"])
                blocked_resume_context = {"camera_floor": waited["camera_floor"], "session": session,
                    "lidar_sequence": blocked_wait["blocked_wait_latest_lidar_sequence"],
                    "entry_route": waited["entry_route"]}
                lidar_currentness_reobserve_pending = True
                continue  # New semantic + strict tracker evidence; never replay transport.
            if result.get("ok") is not True or result.get("motion_executed") is not True:
                if proof_max_physical_actions is None and state == "ALIGNING":
                    stale = self._marvin_bridge_stale_turn_refusal(result, stamp=stamp, expected_session=session)
                    if stale is not None:
                        floors = [("route_planning_scan", session, sequence),
                            ("turn_jit", session, stale["acquisition_sequence"])]
                        prior = self._marvin_last_action_lidar_evidence
                        if prior:
                            floors.append(("last_action_jit", prior[0], prior[1]))
                        result["lidar_currentness_failure"] = "STALE_AT_BRIDGE_PRE_START"
                        reason = recover_stationary(stale, "bridge_pre_start_currentness", floors)
                        if reason is None:
                            continue  # Same mission, new identity/scan/selection/JIT; no HTTP replay.
                        return finish("STOPPED" if not current() else "BLOCKED", reason)
                if proof_max_physical_actions is None and state == "ADVANCING":
                    certified = self._marvin_certified_forward_stale_lidar(result, stamp=stamp, expected_session=session)
                    stale = certified if certified is not None else self._marvin_primitive_approach_stale_lidar(
                        result, stamp=stamp, expected_session=session, planning_sequence=sequence)
                    if stale is not None:
                        result["lidar_currentness_failure"] = ("STALE_AT_FORWARD_INTERLOCK" if certified is not None
                            else "STALE_AT_FORWARD_PRIMITIVE")
                        floors = [("route_planning_scan", session, sequence)]
                        prior = self._marvin_last_action_lidar_evidence
                        if prior:
                            floors.append(("last_action_jit", prior[0], prior[1]))
                        if certified is not None:
                            jit = stale["pre_dispatch_jit_lidar"]
                            floors.append(("forward_primitive_jit", jit["producer_session"], jit["acquisition_sequence"]))
                        reason = recover_stationary(stale,
                            "pre_http_forward_currentness" if certified is not None else "pre_dispatch_forward_currentness", floors,
                            refusal_evidence=stale.get("pre_dispatch_refusal"))
                        if reason is None:
                            continue  # Old frame stays consumed; new identity, planning and JIT required.
                        return finish("STOPPED" if not current() else "BLOCKED", reason)
                if proof_max_physical_actions is None and state in {"ADVANCING", "AVOIDING", "ALIGNING"}:
                    stale = self._marvin_initial_approach_stale_lidar(
                        result, stamp=stamp, expected_session=session)
                    if stale is not None:
                        alignment = result.get("action") == "single_marvin_alignment_turn"
                        result["lidar_currentness_failure"] = ("STALE_AT_INITIAL_ALIGNMENT" if alignment else
                            "STALE_AT_APPROACH_CLEARANCE" if stale.get("pre_dispatch_refusal") else "STALE_AT_INITIAL_APPROACH")
                        floors = [("route_planning_scan", session, lidar.get("acquisition_sequence"))]
                        prior = self._marvin_last_action_lidar_evidence
                        if prior:
                            floors.append(("last_action_jit", prior[0], prior[1]))
                        reason = recover_stationary(stale,
                            "initial_alignment_currentness" if alignment else
                            "late_pre_dispatch_clearance" if stale.get("pre_dispatch_refusal") else "initial_approach_currentness",
                            floors, refusal_evidence=stale.get("pre_dispatch_refusal"))
                        if reason is None:
                            continue  # Retired, not consumed; fresh identity and ordinary JIT next.
                        return finish("STOPPED" if not current() else "BLOCKED", reason)
                if (proof_max_physical_actions is None and state in {"ADVANCING","ALIGNING"}
                        and result.get("reason") in {"marvin_approach_collision_jit_veto",
                                                     "marvin_alignment_collision_jit_veto"}):
                    veto = self._marvin_jit_veto_wait_evidence(result,stamp=stamp,
                        expected_session=session,planning_sequence=sequence,execution_guard=current)
                    if veto is None:
                        return finish("BLOCKED",result["reason"])
                    # This frame was refused before transport. Retire it,
                    # STOP/wait on actual swept clearance, then obtain fresh
                    # camera identity; no old action or permission is replayed.
                    self._marvin_alignment_consumed_source_frame_stamps.add(stamp)
                    self._reset_marvin_alignment_consensus()
                    blocked_wait["blocked_wait_reason"] = result["reason"]
                    waited = self._wait_for_marvin_blocked_route(
                        expected_session=session,lidar=veto["snapshot"],association=veto["association"],
                        execution_guard=current,diagnostics=blocked_wait,history=blocked_wait_history,
                        detour_context=detour_context, camera_source_floor=stamp,
                        open_space_confirmed=open_space_confirmed, camera_deadline=camera_deadline)
                    retain("blocked_wait",blocked_wait,waited)
                    if waited.get("safe_approach_evidence") is not None:
                        completed = finish("SAFE_APPROACH_COMPLETE", waited["reason"],
                            safe_approach=waited["safe_approach_evidence"])
                        if completed is not None:
                            return completed
                        continue
                    if waited["ok"] is not True:
                        reason = waited["reason"]
                        if reason == "find_marvin_blocked_wait_exhausted" and not open_space_confirmed:
                            reason = "marvin_collision_boundary_association_unverified"
                        return finish("STOPPED" if not current() else "BLOCKED",reason)
                    blocked_resume_context = {"camera_floor":waited["camera_floor"],"session":session,
                        "lidar_sequence":blocked_wait["blocked_wait_latest_lidar_sequence"],
                        "entry_route":waited["entry_route"]}
                    continue
                if proof_max_physical_actions is None and state == "AVOIDING":
                    stale = self._marvin_pre_transport_stale_lidar(result, stamp=stamp,
                        expected_session=session, planning_sequence=detour.get("acquisition_sequence"))
                    if stale is not None:
                        result["lidar_currentness_failure"] = "STALE_DURING_PRE_TRANSPORT_JIT"
                        floors = [("route_planning_scan", session, detour["acquisition_sequence"])]
                        prior = self._marvin_last_action_lidar_evidence
                        if prior:
                            floors.append(("last_action_jit", prior[0], prior[1]))
                        reason = recover_stationary(stale, "pre_transport_jit_currentness", floors)
                        if reason is None:
                            continue  # New scan AND strict visual authority; never substitute this action.
                        return finish("STOPPED" if not current() else "BLOCKED", reason)
                rejection = self._marvin_certified_dispatch_rejection(result, stamp)
                rejection_reason = rejection.get("reason") if rejection else None
                stale_interlock = (rejection_reason == "FORWARD_INTERLOCK_REJECTED"
                    and rejection.get("interlock_reason") in {"stale", "stale_lidar", "not_fresh"})
                if (proof_max_physical_actions is None and rejection is not None
                        and (rejection_reason == "SOURCE_OBSERVATION_STALE" or stale_interlock)):
                    # No action or progress credit. The consumed stamp remains
                    # retired, the phase/side stay owned, and the next cycle
                    # obtains fresh semantic + newer strict tracker authority.
                    owner_ok = all(rejection.get(k) is True for k in (
                        "control_generation_current", "motion_owner_current", "mission_context_current",
                        "watchdog_not_exhausted", "action_fits_deadline"))
                    bridge = self._marvin_bridge_ready_and_stopped()
                    interlock = self.forward_interlock.status() if self.forward_interlock is not None else {}
                    if (not owner_ok or not current() or bridge.get("ok") is not True
                            or bridge.get("status") != "READY"
                            or interlock.get("active_forward") is not False
                            or interlock.get("pending_forward") is not False
                            or self.lidar_worker.running is not True or self.lidar_worker.session != session):
                        return finish("BLOCKED", "find_marvin_dispatch_reverify_not_safe")
                    baseline = self._marvin_last_action_lidar_evidence
                    if (baseline is None or baseline[0] != session or type(baseline[1]) is not int
                            or rejection.get("producer_session") != session
                            or type(rejection.get("acquisition_sequence")) is not int
                            or rejection["acquisition_sequence"] < baseline[1]):
                        return finish("BLOCKED", "find_marvin_dispatch_reverify_evidence_invalid")
                    dispatch_reverify_count += 1
                    if dispatch_reverify_count > self.MAX_MARVIN_REACQUISITION_EPISODES:
                        return finish("BLOCKED", "find_marvin_dispatch_reverify_exhausted")
                    detour_context = replace(detour_context, watchdog=detour_context.watchdog.veto(
                        detour["action_type"] if state == "AVOIDING" else decision,
                        detour_context.committed_side, rejection_reason))
                    wait = self._wait_for_new_marvin_lidar_evidence(
                        expected_session=session, previous_sequence=rejection["acquisition_sequence"],
                        execution_guard=current, allow_transient_stale=True)
                    lidar_wait_history.append(wait)
                    if wait["ok"] is not True:
                        return finish("STOPPED" if not current() else "BLOCKED", wait["reason"])
                    previous_stamp = camera_floor_stamp = veto_reobserve_floor = dispatch_reobserve_floor = stamp
                    self._marvin_last_action_lidar_evidence = (session, rejection["acquisition_sequence"])
                    action_finished_monotonic_seconds = time.monotonic()
                    mark_stopped = getattr(behavior, "mark_strict_v2_action_stopped", None)
                    if callable(mark_stopped):
                        mark_stopped(stamp, action_finished_monotonic_seconds)
                    self._reset_marvin_alignment_consensus()
                    continue
                if proof_max_physical_actions is None and state == "AVOIDING":
                    veto = self._marvin_jit_veto_wait_evidence(result, stamp=stamp,
                        expected_session=session, planning_sequence=detour.get("acquisition_sequence"),
                        execution_guard=current)
                    if veto is not None:
                        frontier = Frontier(session, veto["snapshot"]["acquisition_sequence"], stamp)
                        with self._state_lock:
                            self._marvin_alignment_consumed_source_frame_stamps.add(stamp)
                        detour_context = detour_context.retire(frontier)
                        phase_plan = plan_phase_action(veto["snapshot"], veto["association"],
                            expected_session=session, allow_strafe=context["allow_strafe"],
                            committed_side=detour_context.committed_side,
                            lateral_progress=lateral_progress, remaining_avoidance_actions=None)
                        enter_phase(Phase(phase_plan["phase"]), frontier, side=phase_plan["committed_side"])
                        detour_context = replace(detour_context, watchdog=detour_context.watchdog.veto(
                            detour["action_type"], detour_context.committed_side, phase_plan["reason"]))
                        avoidance_history[-1].update(vetoed_before_transport=True,
                            execution_admitted=result.get("execution_authorized") is True, dispatched=False,
                            transport_attempted=False, delivery_uncertain=False,
                            jit_veto_lidar_sequence=frontier.acquisition_sequence,
                            phase_after_veto=detour_context.phase.value)
                        self._marvin_last_action_lidar_evidence = (session, frontier.acquisition_sequence)
                        previous_stamp = stamp
                        camera_floor_stamp = stamp
                        veto_reobserve_floor = stamp
                        if rejection is not None:
                            dispatch_reobserve_floor = stamp
                        action_finished_monotonic_seconds = time.monotonic()
                        mark_stopped = getattr(behavior, "mark_strict_v2_action_stopped", None)
                        if callable(mark_stopped):
                            mark_stopped(stamp, action_finished_monotonic_seconds)
                        self._reset_marvin_alignment_consensus()
                        if detour_context.phase == Phase.BLOCKED_WAIT:
                            blocked_wait["blocked_wait_reason"] = result["reason"]
                            waited = self._wait_for_marvin_blocked_route(
                                expected_session=session, lidar=veto["snapshot"], association=veto["association"],
                                execution_guard=current, diagnostics=blocked_wait,
                                history=blocked_wait_history, detour_context=detour_context,
                                camera_source_floor=stamp, camera_deadline=camera_deadline)
                            if waited["ok"] is not True:
                                return finish("STOPPED" if not current() else "BLOCKED", waited["reason"])
                            blocked_resume_context = {"camera_floor": waited["camera_floor"], "session": session,
                                "lidar_sequence": blocked_wait["blocked_wait_latest_lidar_sequence"],
                                "entry_route": waited["entry_route"]}
                        continue  # Fresh stopped LiDAR and strict observation, never veto stamp.
                forward = ((result.get("lateral_step") or {}).get("lateral_result") or
                    (result.get("approach_result") or {}).get("forward_result") or {})
                recoverable = (state in {"ADVANCING", "AVOIDING"} and result.get("interrupted") is True
                    and result.get("source_stamp_consumed") is True
                    and (forward.get("bounded_forward_invalidated") is True or
                         forward.get("bounded_lateral_invalidated") is True)
                    and forward.get("reason") in {"stale", "stale_lidar"}
                    and (forward.get("transport_result") or {}).get("ok") is True)
                if not recoverable:
                    return finish("BLOCKED", result.get("reason") or "find_marvin_guarded_action_failed")
                bridge = self._marvin_bridge_ready_and_stopped()
                if (forward.get("bounded_lateral_invalidated") is True
                        and result.get("bridge_stop_confirmed") is not True):
                    return finish("BLOCKED", "find_marvin_lidar_recovery_stop_unconfirmed")
                if (forward.get("interlock_stop_succeeded") is not True
                        or (result.get("stop_result") or {}).get("ok") is not True
                        or bridge.get("ok") is not True or bridge.get("status") != "READY"):
                    return finish("BLOCKED", "find_marvin_lidar_recovery_stop_unconfirmed")
                if not current():
                    return finish("STOPPED", "find_marvin_mission_preempted")
                consecutive_lidar_interruptions += 1
                consecutive_lidar_currentness_failures += 1
                recovery = {"source_frame_stamp_ns": stamp, "motion_executed": False,
                            "consecutive_interruptions": consecutive_lidar_interruptions}
                lidar_recovery_history.append(recovery)
                if (consecutive_lidar_interruptions >= self.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES
                        or consecutive_lidar_currentness_failures >= self.MAX_CONSECUTIVE_MARVIN_LIDAR_INTERRUPTION_FAILURES
                        or len(lidar_recovery_history) + len(stationary_lidar_recovery_history)
                            > self.MAX_MARVIN_REACQUISITION_EPISODES):
                    return finish("BLOCKED", "find_marvin_lidar_recovery_exhausted")
                action_finished_monotonic_seconds = time.monotonic()
                previous_stamp = stamp
                self._reset_marvin_alignment_consensus()
                retain("action_result", result, action_finished_monotonic_seconds)
                mark_stopped = getattr(behavior, "mark_strict_v2_action_stopped", None)
                if callable(mark_stopped):
                    mark_stopped(stamp, action_finished_monotonic_seconds)
                baseline = self._marvin_last_action_lidar_evidence
                invalidating = (forward.get("interlock_dispatch_outcome") or {}).get("invalidating_lidar_evidence") or {}
                expired_age = invalidating.get("effective_age_seconds")
                if (baseline is None or baseline[0] != session or type(baseline[1]) is not int
                        or invalidating.get("producer_session") != session
                        or type(invalidating.get("acquisition_sequence")) is not int
                        or invalidating["acquisition_sequence"] < baseline[1]
                        or type(expired_age) not in (int, float) or not math.isfinite(expired_age)
                        or expired_age <= MAXIMUM_EFFECTIVE_AGE_SECONDS):
                    return finish("BLOCKED", "find_marvin_lidar_recovery_evidence_invalid")
                # Neither the action's safety scan nor the scan that expired
                # can release recovery. Only a genuinely newer fresh scan can.
                self._marvin_last_action_lidar_evidence = (
                    session, max(baseline[1], invalidating["acquisition_sequence"]))
                self._publish_behavior_tracking({"behavior": "FIND_OBJECT", "target": "marvin",
                    "state": "WAITING_FOR_FRESH_LIDAR", "source_frame_stamp_ns": stamp})
                wait = self._wait_for_new_marvin_lidar_evidence(
                    expected_session=session, previous_sequence=self._marvin_last_action_lidar_evidence[1],
                    execution_guard=current, allow_transient_stale=True)
                recovery["wait"] = wait
                if isinstance(wait.get("snapshot"), dict):
                    retain("record_lidar", wait["snapshot"])
                if wait["ok"] is not True:
                    return finish("STOPPED" if not current() else "BLOCKED", wait["reason"])
                lidar_currentness_reobserve_pending = True
                # Do not replay/resume the command. The next cycle observes a
                # new camera frame, checks tracker/identity and replans with JIT.
                continue
            consecutive_lidar_interruptions = 0
            bridge = self._marvin_bridge_ready_and_stopped()
            if bridge.get("ok") is not True or bridge.get("status") != "READY":
                return finish("BLOCKED", "find_marvin_bridge_not_stopped_after_action")
            action_finished_monotonic_seconds = time.monotonic()
            retain("action_result", result, action_finished_monotonic_seconds)
            if getattr(self, "_marvin_navigation_shadow", None) is not None:
                raw = getattr(behavior, "_marvin_shadow_lidar_reference", None)
                evidence = self._marvin_last_action_lidar_evidence
                pair = self._marvin_navigation_shadow_geometry
                if (not isinstance(raw, dict) or evidence is None
                        or (raw.get("producer_session"), raw.get("acquisition_sequence")) != evidence):
                    raw = pair[0] if pair and evidence is not None and (
                        pair[0].get("producer_session"), pair[0].get("acquisition_sequence")) == evidence else None
                self._emit_marvin_navigation_shadow("ACTION_STOPPED", result=result,
                    primitive=detour["action_type"] if state == "AVOIDING" else decision,
                    source_frame_stamp_ns=stamp,
                    source_stamp_consumed=stamp in self._marvin_alignment_consumed_source_frame_stamps,
                    bridge=bridge, stopped_monotonic_seconds=action_finished_monotonic_seconds,
                    jit_pair=(raw, None) if raw else None,
                    jit_sequence=evidence[1] if evidence else None,
                    avoidance_count=avoidance["local_avoidance_actions"])
            previous_stamp = stamp
            mark_stopped = getattr(behavior, "mark_strict_v2_action_stopped", None)
            if callable(mark_stopped):
                mark_stopped(stamp, action_finished_monotonic_seconds,
                    **({"search_completed": True} if camera_only and state == "SEARCHING" else {}))
            if camera_only:
                if (getattr(behavior, "cooperative_camera_acquisition", False)
                        and result.get("full_step_completed") is True
                        and result.get("bridge_stop_confirmed") is True
                        and result.get("source_stamp_consumed") is True):
                    dispatch_reverify_count = 0
                if state == "SEARCHING":
                    search_turns += 1
                    native = (result.get("approach_result") or {}).get("forward_result") or {}
                    if (continuous_camera_search and result.get("action_type") == "SEARCH_LEFT"
                            and result.get("full_step_completed") is True
                            and result.get("bridge_stop_confirmed") is True
                            and native.get("evidence_valid") is True and native.get("ok") is True
                            and native.get("state") == "completed"
                            and native.get("completed_progress_credit") is True):
                        # Count the authorized duration, not ACK latency or observed yaw.
                        # Failed/interrupted actions never reach this credited boundary.
                        commanded_left_search_radians += result["angular_speed"] * result["duration"]
                        slow_search_latched |= commanded_left_search_radians >= math.tau
                    search_coverage.completed_turn(yaw_before, yaw_after, duration=planned_action_duration,
                        speed=result.get('angular_speed', 0.))
                elif state == "RELOCATING":
                    # Only certified completion and acknowledged zero reach here.
                    relocations += 1
                    search_locations.append(search_coverage.snapshot())
                    search_coverage = SearchCoverage()
                elif search_coverage.turns:
                    # Pursuit changes pose between search actions. Never join
                    # old yaw endpoints across an unobserved pursuit movement.
                    search_coverage.valid_chain = False
                continue
            # Retain the actual JIT authorization acquisition. Reading again
            # here would discard a usable N+1 and unnecessarily require N+2.
            baseline = self._marvin_last_action_lidar_evidence
            if (baseline is None or baseline[0] != session
                    or type(baseline[1]) is not int):
                return finish("BLOCKED", "find_marvin_action_lidar_evidence_invalid")
            completed_detour = (state == "AVOIDING" and (result.get("full_step_completed") is True
                or detour["action_type"].startswith("TURN") and result.get("ok") is True))
            detour_context = detour_context.completed(Frontier(session, baseline[1], stamp),
                traversal=completed_detour and not detour["action_type"].startswith("TURN"))
            if completed_detour:
                detour_context = replace(detour_context, watchdog=detour_context.watchdog.completed_traversal(
                    result.get("local_detour") or detour))
                if detour["action_type"].startswith("TURN"):
                    # Charge the existing phase attempt/stagnation budget,
                    # but an avoidance turn is not measured traversal progress.
                    detour_context = replace(detour_context, watchdog=replace(detour_context.watchdog,
                        pending_passage=None, pending_reassessment=False,
                        last_progress="avoidance_turn_no_traversal_credit"))
            if state == "SEARCHING":
                search_turns += 1
        return finish("STOPPED", "find_marvin_mission_preempted")

    @staticmethod
    def _marvin_search_exhaustion_is_safe(controller):
        """Recognize only a completed, stopped bounded search-plan result."""
        history = controller.get("history")
        if (
            controller.get("completed") is not False
            or controller.get("arrived_at_marvin") is not False
            or not isinstance(history, list)
            or not history
        ):
            return False
        terminal = history[-1]
        search_step = (
            terminal.get("search_step_result")
            if isinstance(terminal, dict) else None
        )
        planner = (
            search_step.get("planner")
            if isinstance(search_step, dict) else None
        )
        if not (
            terminal.get("route") == "search"
            and terminal.get("selected_action") == "search_complete"
            and isinstance(terminal.get("stop_result"), dict)
            and terminal["stop_result"].get("ok") is True
            and isinstance(search_step, dict)
            and search_step.get("ok") is True
            and search_step.get("decision") == "search_complete"
            and search_step.get("motion_executed") is False
            and isinstance(planner, dict)
            and planner.get("completed") is True
            and planner.get("selected_search_action") == "search_complete"
        ):
            return False
        for entry in history:
            if not isinstance(entry, dict):
                return False
            if entry.get("action_budget_consumed") is True:
                stop_result = entry.get("stop_result")
                if not (
                    isinstance(stop_result, dict)
                    and stop_result.get("ok") is True
                ):
                    return False
        return True

    @staticmethod
    def _marvin_clearance_timeout_is_safe(controller):
        """Accept only a stopped no-motion room-scan clearance timeout."""
        history = controller.get("history")
        if (
            controller.get("completed") is not True
            or controller.get("arrived_at_marvin") is not False
            or not isinstance(history, list)
            or not history
        ):
            return False
        terminal = history[-1]
        step = terminal.get("search_step_result") if isinstance(terminal, dict) else None
        wait = controller.get("clearance_wait")
        bridge = wait.get("bridge_status") if isinstance(wait, dict) else None
        motion = bridge.get("motion") if isinstance(bridge, dict) else None
        origin = wait.get("clearance_wait_origin") if isinstance(wait, dict) else None
        step_origin = step.get("clearance_wait_origin") if isinstance(step, dict) else None
        interrupted = step.get("interrupted_turn_detected") is True if isinstance(step, dict) else False
        action_budget_consumed = (
            terminal.get("action_budget_consumed") if isinstance(terminal, dict) else None
        )
        accounting_valid = (
            origin == step_origin == "pre_turn" and action_budget_consumed is False
        ) or (
            origin == step_origin == "active_turn_monitor"
            and interrupted
            and step.get("interrupted_turn_monitor_reason")
            == "rotational_protected_region_violated"
            and action_budget_consumed is True
        )
        return bool(
            isinstance(terminal, dict)
            and terminal.get("route") == "search"
            and accounting_valid
            and isinstance(terminal.get("stop_result"), dict)
            and terminal["stop_result"].get("ok") is True
            and isinstance(step, dict)
            and step.get("clearance_wait_timed_out") is True
            and step.get("motion_executed") is False
            and step.get("reason") == "find_marvin_clearance_wait_timeout"
            and isinstance(wait, dict)
            and terminal.get("pending_scan_turn_index") == wait.get("pending_scan_turn_index")
            and wait.get("decision") == "clearance_wait_timeout"
            and wait.get("clearance_wait_origin") in {
                "pre_turn", "active_turn_monitor",
            }
            and isinstance(bridge, dict)
            and bridge.get("ok") is True
            and bridge.get("ros_ready") is True
            and isinstance(motion, dict)
            and motion.get("linear_x") == 0
            and motion.get("linear_y", 0.0) == 0
            and motion.get("angular_z") == 0
            and motion.get("streaming") is False
        )

    def _marvin_mission_context_is_current(self, mission, control_generation):
        with self._state_lock:
            if isinstance(mission, _MarvinLiveProofOwner):
                return (control_generation == mission.generation
                        and self._marvin_live_proof_owner_is_current(mission))
            active = self.mission_manager.get_active_mission()
            return bool(
                self.running is True
                and control_generation == self._control_generation
                and self._is_normal_marvin_find_mission(mission)
                and active is not None
                and active.mission_id == getattr(mission, "mission_id", None)
            )

    @staticmethod
    def _marvin_episode_is_safe_action_limit(episode, controller):
        if (
            episode.get("ok") is not True
            or episode.get("execution_authorized") is not True
            or controller.get("ok") is not True
            or controller.get("completed") is not False
            or controller.get("arrived_at_marvin") is not False
            or controller.get("reason") != "find_marvin_action_limit_reached"
            or controller.get("actions_executed") != CognitiveRuntime.FIND_MARVIN_AUTONOMOUS_MAX_ACTIONS
        ):
            return False
        history = controller.get("history")
        if not isinstance(history, list) or not history:
            return False
        counted = 0
        for entry in history:
            if not isinstance(entry, dict):
                return False
            attempted = entry.get("action_budget_consumed") is True
            nested_count = entry.get("action_budget_count")
            if nested_count is not None:
                if (
                    not isinstance(nested_count, int)
                    or isinstance(nested_count, bool)
                    or not 0 <= nested_count <= CognitiveRuntime.MAX_REACTIVE_STEPS
                    or attempted != (nested_count > 0)
                ):
                    return False
                counted += nested_count
                if nested_count > 0:
                    step = entry.get("pursuit_step_result")
                    progress = (
                        step.get("local_progress_result")
                        if isinstance(step, dict) else None
                    )
                    if not isinstance(progress, dict) or progress.get("bridge_stopped") is not True:
                        return False
                    nested = progress.get("nested_result")
                    nested_history = (
                        nested.get("history") if isinstance(nested, dict) else None
                    )
                    if progress.get("mode") == "BOUNDED_AVOIDANCE":
                        if (
                            not isinstance(nested_history, list)
                            or sum(
                                1 for cycle in nested_history
                                if isinstance(cycle, dict)
                                and cycle.get("action_executed") is True
                            ) != nested_count
                            or any(
                                not isinstance(cycle, dict)
                                or cycle.get("bridge_stopped") is not True
                                for cycle in nested_history
                            )
                        ):
                            return False
                candidate_stop = entry.get("selected_action") == "confirm_arrival"
                if nested_count > 0 or candidate_stop:
                    stop = entry.get("stop_result")
                    if not isinstance(stop, dict) or stop.get("ok") is not True:
                        return False
                continue
            candidate_stop = entry.get("selected_action") == "confirm_arrival"
            if attempted:
                counted += 1
            if attempted or candidate_stop:
                stop = entry.get("stop_result")
                if not isinstance(stop, dict) or stop.get("ok") is not True:
                    return False
        return counted == CognitiveRuntime.FIND_MARVIN_AUTONOMOUS_MAX_ACTIONS

    def _marvin_bridge_ready_and_stopped(self, *, timeout=None, diagnostic_context=None, status_observations=None):
        status_reader = getattr(self.robot_client, "find_marvin_status", None)
        if not callable(status_reader):
            return {"ok": False, "reason": "bridge_status_unavailable",
                    "rejected_bridge_status": None, "controller_status_round_trip_seconds": None}
        verification_reader=None
        context=None
        if diagnostic_context is not None and getattr(self,'robot_id','mayday')=='mayday':
            try:
                active=self.mission_manager.get_active_mission()
                context=dict(diagnostic_context,mission_id=(getattr(self,'_lease_mission_id',None)
                    or getattr(active,'mission_id',None)))
                verification_reader=getattr(self.robot_client,'find_marvin_status',None)
            except Exception: pass
        requested_at = time.monotonic()
        try:
            if status_observations is not None:
                status = status_reader(timeout=timeout, observations=status_observations)
            elif callable(verification_reader) and context is not None:
                status=verification_reader(context=context,timeout=timeout)
            else:
                status = status_reader() if timeout is None else status_reader(timeout=timeout)
        except Exception as exc:
            return {"ok": False, "reason": "bridge_status_error", "error": str(exc),
                    "rejected_bridge_status": None,
                    "controller_status_round_trip_seconds": time.monotonic()-requested_at}
        if not isinstance(status, dict):
            return {"ok": False, "reason": "bridge_status_malformed",
                    "rejected_bridge_status": status,
                    "controller_status_round_trip_seconds": time.monotonic()-requested_at}
        motion = status.get("motion")
        if not isinstance(motion, dict):
            return {"ok": False, "reason": "bridge_motion_state_missing",
                    "rejected_bridge_status": status,
                    "controller_status_round_trip_seconds": time.monotonic()-requested_at}
        ready = (
            status.get("ok") is True
            and status.get("ros_ready") is True
            and motion.get("linear_x") == 0
            and motion.get("linear_y", 0.0) == 0
            and motion.get("angular_z") == 0
            and motion.get("streaming") is False
        )
        if ready and "guarded_controller" in status:
            status = dict(status, controller_status_round_trip_seconds=time.monotonic()-requested_at)
        return status if ready else {
            "ok": False,
            "reason": "bridge_not_ready_or_not_stopped",
            "status": status,
            "rejected_bridge_status": status,
            "controller_status_round_trip_seconds": time.monotonic()-requested_at,
        }

    @staticmethod
    def _active_localization_pose_is_trusted(status):
        """Require the same canonical Tony2 authority used by navigation."""
        if not isinstance(status, dict):
            return False
        navigation = status.get("navigation")
        telemetry = status.get("telemetry")
        pose = telemetry.get("pose") if isinstance(telemetry, dict) else None
        position = pose.get("position") if isinstance(pose, dict) else None
        values = (
            position.get("x") if isinstance(position, dict) else None,
            position.get("y") if isinstance(position, dict) else None,
            pose.get("yaw_radians") if isinstance(pose, dict) else None,
            telemetry.get("age_seconds") if isinstance(telemetry, dict) else None,
        )
        return bool(
            status.get("ok") is True
            and status.get("authoritative") is True
            and status.get("read_only") is True
            and status.get("source") == "tony2_navigation_amcl"
            and isinstance(navigation, dict)
            and navigation.get("localization_validated") is True
            and navigation.get("transform_ready") is True
            and isinstance(telemetry, dict)
            and telemetry.get("available") is True
            and isinstance(pose, dict)
            and pose.get("frame_id") == "map"
            and all(
                isinstance(value, (int, float))
                and not isinstance(value, bool)
                and math.isfinite(value)
                for value in values
            )
            and 0.0 <= float(values[-1]) < 3.0
        )

    @staticmethod
    def _active_localization_is_recoverable(status):
        navigation = status.get("navigation") if isinstance(status, dict) else None
        return bool(
            isinstance(navigation, dict)
            and navigation.get("localization_state")
            == "ACTIVE_LOCALIZATION_REQUIRED"
            and navigation.get("localization_validated") is False
            and navigation.get("goal_submission_enabled") is False
            and navigation.get("goal_active") is False
        )

    def _active_localization_lidar_is_current(self, *, include_noncurrent=False):
        worker = getattr(self, "lidar_worker", None)
        session = getattr(worker, "session", None)
        if (
            worker is None
            or worker.running is not True
            or not isinstance(session, str)
            or not session
        ):
            return None, None
        try:
            state = self.world_model.get_lidar_obstacles(
                expected_session=session,
            )
        except Exception:
            return session, None
        return (
            session,
            state if include_noncurrent or _marvin_alignment_lidar_is_current(state, session) else None,
        )

    def _active_localization_has_behavior_owner(self):
        """Do not overlap an active mission or another behavior execution."""
        with self._state_lock:
            active = self.mission_manager.get_active_mission()
            authorized_mission_id = getattr(
                getattr(self, "_find_object_progress_context", None),
                "mission_id",
                None,
            )
            authorized_find_object = bool(
                authorized_mission_id is not None
                and active is not None
                and getattr(active, "mission_id", None) == authorized_mission_id
                and getattr(active, "mission_type", None) == "FIND_OBJECT"
                and getattr(self, "_behavior_execution_generation", None)
                == getattr(self, "_control_generation", None)
                and getattr(self, "_behavior_execution_thread_id", None)
                == threading.get_ident()
            )
            marvin_context = getattr(
                self, "_find_marvin_progress_context", None,
            )
            marvin_mission_id = getattr(
                marvin_context, "mission_id", None,
            )
            authorized_find_marvin = bool(
                marvin_mission_id is not None
                and active is not None
                and self._is_normal_marvin_find_mission(active)
                and getattr(active, "mission_id", None) == marvin_mission_id
                and getattr(self, "_behavior_execution_generation", None)
                == getattr(self, "_control_generation", None)
                and getattr(self, "_behavior_execution_thread_id", None)
                == threading.get_ident()
            )
            if authorized_find_object or authorized_find_marvin:
                return False
            return (
                active is not None
                or self._behavior_execution_generation is not None
            )

    def _run_find_object_local_progress(self):
        """Route the active Find Object owner through the generic coordinator."""
        with self._state_lock:
            active = self.mission_manager.get_active_mission()
            authorized = bool(
                active is not None
                and getattr(active, "mission_type", None) == "FIND_OBJECT"
                and self._behavior_execution_generation == self._control_generation
                and self._behavior_execution_thread_id == threading.get_ident()
            )
            mission_id = getattr(active, "mission_id", None) if authorized else None
        if not authorized:
            return {
                "ok": False,
                "action": "local_progress_with_avoidance",
                "terminal_state": "LOCAL_PROGRESS_OWNERSHIP_REJECTED",
                "mode": None,
                "reason": "find_object_behavior_ownership_unavailable",
                "physical_actions": 0,
                "max_physical_actions": self.MAX_REACTIVE_STEPS,
                "bridge_stopped": None,
                "nested_result": None,
            }
        previous = getattr(self._find_object_progress_context, "mission_id", None)
        self._find_object_progress_context.mission_id = mission_id
        try:
            return self.run_local_progress_with_avoidance()
        finally:
            if previous is None:
                try:
                    del self._find_object_progress_context.mission_id
                except AttributeError:
                    pass
            else:
                self._find_object_progress_context.mission_id = previous

    def _run_find_marvin_local_progress(self, *, remaining_actions):
        """Authorize one handoff only for the active normal Find Marvin owner."""
        base = {
            "ok": False,
            "action": "local_progress_with_avoidance",
            "terminal_state": "LOCAL_PROGRESS_OWNERSHIP_REJECTED",
            "mode": None,
            "reason": "find_marvin_behavior_ownership_unavailable",
            "physical_actions": 0,
            "max_physical_actions": self.MAX_REACTIVE_STEPS,
            "bridge_stopped": None,
            "nested_result": None,
        }
        with self._state_lock:
            active = self.mission_manager.get_active_mission()
            authorized = bool(
                self._is_normal_marvin_find_mission(active)
                and getattr(self, "_behavior_execution_generation", None)
                == getattr(self, "_control_generation", None)
                and getattr(self, "_behavior_execution_thread_id", None)
                == threading.get_ident()
            )
            mission_id = getattr(active, "mission_id", None) if authorized else None
        if not authorized:
            return base
        if (
            not isinstance(remaining_actions, int)
            or isinstance(remaining_actions, bool)
            or remaining_actions < self.MAX_REACTIVE_STEPS
        ):
            return dict(
                base,
                terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                reason="marvin_local_progress_action_budget_insufficient",
            )
        context = self._find_marvin_progress_context
        previous_mission_id = getattr(context, "mission_id", None)
        previous_remaining_actions = getattr(
            context, "remaining_actions", None,
        )
        context.mission_id = mission_id
        context.remaining_actions = remaining_actions
        try:
            return self.run_local_progress_with_avoidance()
        finally:
            if previous_mission_id is None:
                try:
                    del context.mission_id
                except AttributeError:
                    pass
            else:
                context.mission_id = previous_mission_id
            if previous_remaining_actions is None:
                try:
                    del context.remaining_actions
                except AttributeError:
                    pass
            else:
                context.remaining_actions = previous_remaining_actions

    def _local_reactive_navigation_goal_active(self):
        """Read only the goal-active flag; localization itself is irrelevant.

        A local step does not require AMCL, a map, or a valid global pose, but
        it must not overlap a navigation goal controlled by Tony2.
        """
        facade = getattr(self, "localization_facade", None)
        reader = getattr(facade, "get_localization_status", None)
        if not callable(reader):
            return None
        try:
            status = reader()
        except Exception:
            return None
        navigation = status.get("navigation") if isinstance(status, dict) else None
        if not isinstance(navigation, dict):
            return None
        return navigation.get("goal_active") is True

    def _local_reactive_lidar_state(self):
        worker = getattr(self, "lidar_worker", None)
        session = getattr(worker, "session", None)
        if (
            worker is None
            or worker.running is not True
            or not isinstance(session, str)
            or not session
        ):
            return None, None
        reader = getattr(getattr(self, "world_model", None), "get_lidar_obstacles", None)
        if not callable(reader):
            return session, None
        try:
            return session, reader(expected_session=session)
        except Exception:
            return session, None

    def run_local_reactive_step(self):
        """Sense, decide, execute no more than one local guarded action, stop.

        This is intentionally not a loop.  The next action always requires a
        separate invocation and fresh local LiDAR state.
        """
        base = {
            "ok": False,
            "action": "local_reactive_step",
            "max_physical_actions": self.MAX_LOCAL_REACTIVE_ACTIONS_PER_STEP,
            "decision": None,
            "action_attempted": False,
            "action_executed": False,
            "reason": None,
            "decision_evidence": None,
            "executor_result": None,
            "stop_result": None,
            "bridge_stopped": False,
        }
        step_lock = getattr(self, "_local_reactive_step_lock", None)
        physical_lock = getattr(self, "_physical_action_lock", None)
        if step_lock is None or physical_lock is None:
            return dict(base, reason="local_reactive_locks_unavailable")
        if not step_lock.acquire(blocking=False):
            return dict(base, reason="local_reactive_step_already_running")
        physical_acquired = False
        try:
            if self.running is not True:
                return dict(base, reason="cognitive_runtime_not_running")
            if self._active_localization_has_behavior_owner():
                return dict(base, reason="physical_behavior_already_active")
            if not physical_lock.acquire(blocking=False):
                return dict(base, reason="physical_behavior_already_active")
            physical_acquired = True
            self._invalidate_marvin_live_proof("another_physical_behavior")
            if self._active_localization_lock.locked():
                return dict(base, reason="active_localization_already_running")
            navigation_goal_active = self._local_reactive_navigation_goal_active()
            if navigation_goal_active is None:
                return dict(base, reason="navigation_goal_state_unavailable")
            if navigation_goal_active:
                return dict(base, reason="navigation_goal_active")
            bridge_before = self._marvin_bridge_ready_and_stopped()
            if bridge_before.get("ok") is not True:
                return dict(base, reason="bridge_not_ready_or_not_stopped",
                            bridge_before=bridge_before)
            session, lidar = self._local_reactive_lidar_state()
            if session is None or lidar is None:
                return dict(base, reason="lidar_producer_session_or_state_unavailable")
            decision = decide_forward_reaction(
                lidar, expected_session=session,
                forward_linear_speed=FIND_MARVIN_FORWARD_SPEED_MPS,
            )
            if not isinstance(decision, dict):
                return dict(base, reason="local_reactive_decision_malformed")
            selected = decision.get("decision")
            result = dict(base, decision=selected, decision_evidence=decision)
            behavior = getattr(self, "behavior_manager", None)
            if selected == STOP_BLOCKED:
                return self._finish_local_reactive_step(
                    result, reason="local_reactive_stop_blocked",
                )
            if selected not in {FORWARD_CLEAR, TURN_LEFT, TURN_RIGHT}:
                return self._finish_local_reactive_step(
                    result, reason="local_reactive_decision_not_actionable",
                )
            if selected == FORWARD_CLEAR:
                executor = getattr(behavior, "execute_guarded_local_forward", None)
                if not callable(executor):
                    return self._finish_local_reactive_step(
                        result, reason="guarded_local_forward_unavailable",
                    )
                try:
                    execution = executor(expected_lidar_session=session)
                except Exception as exc:
                    execution = {"ok": False, "motion_executed": False,
                                 "reason": "guarded_local_forward_exception",
                                 "error": str(exc)}
                action_executed = bool(
                    isinstance(execution, dict)
                    and execution.get("motion_executed") is True
                )
            else:
                executor = getattr(behavior, "execute_guarded_turn", None)
                if not callable(executor):
                    return self._finish_local_reactive_step(
                        result, reason="guarded_turn_unavailable",
                    )
                direction = "LEFT" if selected == TURN_LEFT else "RIGHT"
                try:
                    execution = executor(
                        direction,
                        self.ACTIVE_LOCALIZATION_TURN_SPEED,
                        self.ACTIVE_LOCALIZATION_TURN_DURATION,
                        expected_lidar_session=session,
                        safety_mode="ROTATIONAL_SWEPT_FOOTPRINT",
                    )
                except Exception as exc:
                    execution = {"ok": False, "motion_executed": False,
                                 "reason": "guarded_turn_exception",
                                 "error": str(exc)}
                action_executed = bool(
                    isinstance(execution, dict)
                    and execution.get("ok") is True
                    and execution.get("permitted") is True
                    and execution.get("confirmed_forwarded") is True
                )
            result.update(
                action_attempted=True,
                action_executed=action_executed,
                executor_result=execution,
            )
            return self._finish_local_reactive_step(
                result,
                reason=(
                    "local_reactive_action_complete"
                    if action_executed else "local_reactive_executor_vetoed"
                ),
            )
        finally:
            if physical_acquired:
                physical_lock.release()
            step_lock.release()

    def _finish_local_reactive_step(self, result, *, reason):
        """Issue STOP and require the canonical Bridge-zero proof."""
        try:
            stop_result = self.robot_client.stop()
        except Exception as exc:
            stop_result = {"ok": False, "error": str(exc)}
        bridge_after = self._marvin_bridge_ready_and_stopped()
        bridge_stopped = bridge_after.get("ok") is True
        return dict(
            result,
            ok=bool(result.get("action_executed") is True
                    and isinstance(stop_result, dict)
                    and stop_result.get("ok") is True
                    and bridge_stopped),
            reason=(reason if bridge_stopped else "bridge_not_stopped_after_local_reactive_step"),
            stop_result=stop_result,
            bridge_stopped=bridge_stopped,
            bridge_after_stop=bridge_after,
        )

    def run_bounded_local_reactive_avoidance(self):
        """Run at most four fully stopped, LiDAR-re-sensed local reactions.

        This method deliberately owns no motion implementation.  Each cycle
        delegates to ``run_local_reactive_step()``, which remains responsible
        for sensing, deciding, guarded execution, STOP, and Bridge-zero
        verification.  The episode lock only prevents overlapping bounded
        episodes; it never holds the physical-action lock across cycles.
        """
        base = {
            "ok": False,
            "action": "bounded_local_reactive_avoidance",
            "terminal_state": None,
            "reason": None,
            "steps_attempted": 0,
            "physical_actions": 0,
            "max_steps": self.MAX_REACTIVE_STEPS,
            "turns_executed": 0,
            "forward_steps_executed": 0,
            "bridge_stopped": False,
            "history": [],
        }
        episode_lock = getattr(self, "_bounded_local_reactive_avoidance_lock", None)
        if episode_lock is None:
            return dict(base, terminal_state="EXECUTION_FAILED",
                        reason="bounded_reactive_episode_lock_unavailable")
        if not episode_lock.acquire(blocking=False):
            return dict(base, terminal_state="OWNERSHIP_REJECTED",
                        reason="bounded_reactive_avoidance_already_running")

        ownership_reasons = {
            "physical_behavior_already_active",
            "active_localization_already_running",
            "navigation_goal_active",
            "local_reactive_step_already_running",
        }
        try:
            if self.running is not True:
                return dict(base, terminal_state="OWNERSHIP_REJECTED",
                            reason="cognitive_runtime_not_running")

            for step_number in range(1, self.MAX_REACTIVE_STEPS + 1):
                step_result = self.run_local_reactive_step()
                if not isinstance(step_result, dict):
                    return dict(
                        base,
                        terminal_state="EXECUTION_FAILED",
                        reason="local_reactive_step_result_malformed",
                    )

                decision = step_result.get("decision")
                action_attempted = step_result.get("action_attempted") is True
                action_executed = step_result.get("action_executed") is True
                bridge_stopped = step_result.get("bridge_stopped") is True
                history_entry = {
                    "step": step_number,
                    "decision": decision,
                    "action_attempted": action_attempted,
                    "action_executed": action_executed,
                    "reason": step_result.get("reason"),
                    "bridge_stopped": bridge_stopped,
                }
                base["history"].append(history_entry)
                base["steps_attempted"] = step_number
                base["bridge_stopped"] = bridge_stopped

                # A pre-ownership rejection must not command STOP against the
                # legitimate current owner.  End this episode without a retry.
                if step_result.get("reason") in ownership_reasons:
                    return dict(base, terminal_state="OWNERSHIP_REJECTED",
                                reason=step_result.get("reason"))

                # Account for transport as soon as the single-step authority
                # reports it.  A later STOP/Bridge failure does not erase the
                # fact that this bounded physical action happened.
                if action_executed:
                    base["physical_actions"] += 1
                    if decision in {TURN_LEFT, TURN_RIGHT}:
                        base["turns_executed"] += 1
                    elif decision == FORWARD_CLEAR:
                        base["forward_steps_executed"] += 1

                # No next sense/action is permitted until the preceding
                # single-step owner has completed STOP and Bridge-zero proof.
                if not bridge_stopped:
                    return dict(base, terminal_state="EXECUTION_FAILED",
                                reason="bridge_not_stopped_after_reactive_cycle")

                if decision == STOP_BLOCKED:
                    return dict(base, ok=True, terminal_state="BLOCKED",
                                reason=step_result.get("reason"))

                if action_attempted and not action_executed:
                    terminal_state = (
                        "SAFETY_VETO"
                        if step_result.get("reason") == "local_reactive_executor_vetoed"
                        else "EXECUTION_FAILED"
                    )
                    return dict(base, terminal_state=terminal_state,
                                reason=step_result.get("reason"))

                if not action_executed:
                    return dict(base, terminal_state="EXECUTION_FAILED",
                                reason="local_reactive_action_not_executed")

                # A successful first forward action is sufficient.  Likewise,
                # after one or more avoidance turns, a fresh FORWARD_CLEAR
                # decision proves a newly clear local path and ends the episode.
                if decision == FORWARD_CLEAR:
                    return dict(base, ok=True, terminal_state="PATH_CLEAR",
                                reason="guarded_forward_completed")

            # Every successful single step already issued STOP and verified the
            # Bridge before this bounded budget can be exhausted.
            return dict(base, ok=True, terminal_state="MAX_STEPS_REACHED",
                        reason="reactive_step_budget_exhausted")
        finally:
            episode_lock.release()

    def run_local_progress_with_avoidance(self):
        """Attempt one local forward-progress unit without adding motion paths.

        The initial LiDAR decision is a routing decision only.  A clear path
        delegates once to the existing single-step coordinator; a turnable
        obstruction delegates once to the existing four-step bounded episode.
        Neither branch carries cached motion authorization into its delegate.
        """
        base = {
            "ok": False,
            "action": "local_progress_with_avoidance",
            "terminal_state": None,
            "mode": None,
            "reason": None,
            "initial_decision": None,
            "initial_decision_evidence": None,
            "physical_actions": 0,
            "max_physical_actions": self.MAX_REACTIVE_STEPS,
            "bridge_stopped": None,
            "nested_result": None,
        }
        handoff_lock = getattr(self, "_local_progress_with_avoidance_lock", None)
        if handoff_lock is None:
            return dict(base, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                        reason="local_progress_handoff_lock_unavailable")
        if not handoff_lock.acquire(blocking=False):
            return dict(base, terminal_state="LOCAL_PROGRESS_OWNERSHIP_REJECTED",
                        reason="local_progress_with_avoidance_already_running")

        ownership_reasons = {
            "physical_behavior_already_active",
            "active_localization_already_running",
            "navigation_goal_active",
            "local_reactive_step_already_running",
            "bounded_reactive_avoidance_already_running",
        }
        try:
            if self.running is not True:
                return dict(base, terminal_state="LOCAL_PROGRESS_OWNERSHIP_REJECTED",
                            reason="cognitive_runtime_not_running")

            producer_session, lidar_state = self._local_reactive_lidar_state()
            if producer_session is None or lidar_state is None:
                return dict(base, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                            reason="lidar_producer_session_or_state_unavailable")
            decision_result = decide_forward_reaction(
                lidar_state,
                expected_session=producer_session,
                forward_linear_speed=FIND_MARVIN_FORWARD_SPEED_MPS,
            )
            if not isinstance(decision_result, dict):
                return dict(base, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                            reason="local_progress_decision_malformed")

            decision = decision_result.get("decision")
            base.update(
                initial_decision=decision,
                initial_decision_evidence=decision_result,
            )
            if decision == STOP_BLOCKED:
                return dict(
                    base,
                    ok=True,
                    terminal_state="LOCAL_PROGRESS_BLOCKED",
                    mode="NO_MOTION",
                    reason=decision_result.get("reason", "local_progress_stop_blocked"),
                )

            if decision == FORWARD_CLEAR:
                step_result = self.run_local_reactive_step()
                if not isinstance(step_result, dict):
                    return dict(
                        base,
                        terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                        mode="DIRECT_FORWARD",
                        reason="local_reactive_step_result_malformed",
                    )
                executed = step_result.get("action_executed") is True
                bridge_stopped = step_result.get("bridge_stopped") is True
                direct = dict(
                    base,
                    mode="DIRECT_FORWARD",
                    nested_result=step_result,
                    physical_actions=1 if executed else 0,
                    bridge_stopped=bridge_stopped,
                )
                if step_result.get("reason") in ownership_reasons:
                    return dict(direct,
                                terminal_state="LOCAL_PROGRESS_OWNERSHIP_REJECTED",
                                reason=step_result.get("reason"))
                if not bridge_stopped:
                    return dict(direct,
                                terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                                reason="bridge_not_stopped_after_direct_local_progress")
                if step_result.get("decision") == STOP_BLOCKED:
                    return dict(direct, ok=True,
                                terminal_state="LOCAL_PROGRESS_BLOCKED",
                                reason=step_result.get("reason"))
                if step_result.get("action_attempted") is True and not executed:
                    terminal = (
                        "LOCAL_PROGRESS_SAFETY_VETO"
                        if step_result.get("reason") == "local_reactive_executor_vetoed"
                        else "LOCAL_PROGRESS_EXECUTION_FAILED"
                    )
                    return dict(direct, terminal_state=terminal,
                                reason=step_result.get("reason"))
                if executed and step_result.get("decision") == FORWARD_CLEAR:
                    return dict(direct, ok=True,
                                terminal_state="LOCAL_PROGRESS_COMPLETE",
                                reason="guarded_forward_completed")
                return dict(direct, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                            reason="direct_local_progress_not_completed")

            if decision not in {TURN_LEFT, TURN_RIGHT}:
                return dict(base, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                            reason="local_progress_decision_unknown")

            bounded_result = self.run_bounded_local_reactive_avoidance()
            if not isinstance(bounded_result, dict):
                return dict(base, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                            mode="BOUNDED_AVOIDANCE",
                            reason="bounded_reactive_result_malformed")
            physical_actions = bounded_result.get("physical_actions")
            if (not isinstance(physical_actions, int)
                    or isinstance(physical_actions, bool)
                    or not 0 <= physical_actions <= self.MAX_REACTIVE_STEPS):
                return dict(base, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                            mode="BOUNDED_AVOIDANCE",
                            nested_result=bounded_result,
                            reason="bounded_reactive_physical_action_count_invalid")
            bounded = dict(
                base,
                mode="BOUNDED_AVOIDANCE",
                nested_result=bounded_result,
                physical_actions=physical_actions,
                bridge_stopped=bounded_result.get("bridge_stopped") is True,
            )
            terminal_map = {
                "PATH_CLEAR": ("LOCAL_PROGRESS_COMPLETE", True),
                "BLOCKED": ("LOCAL_PROGRESS_BLOCKED", True),
                "SAFETY_VETO": ("LOCAL_PROGRESS_SAFETY_VETO", False),
                "MAX_STEPS_REACHED": ("LOCAL_PROGRESS_MAX_STEPS_REACHED", True),
                "OWNERSHIP_REJECTED": ("LOCAL_PROGRESS_OWNERSHIP_REJECTED", False),
                "EXECUTION_FAILED": ("LOCAL_PROGRESS_EXECUTION_FAILED", False),
            }
            mapped = terminal_map.get(bounded_result.get("terminal_state"))
            if mapped is None:
                return dict(bounded, terminal_state="LOCAL_PROGRESS_EXECUTION_FAILED",
                            reason="bounded_reactive_terminal_state_unknown")
            terminal_state, ok = mapped
            return dict(bounded, ok=ok, terminal_state=terminal_state,
                        reason=bounded_result.get("reason"))
        finally:
            handoff_lock.release()

    def run_bounded_active_localization(self):
        """Obtain LiDAR viewpoints through at most six guarded in-place turns.

        Tony2 remains the sole authority for AMCL lifecycle and canonical map
        pose validation.  This method owns only the bounded physical scan and
        never calls a Home seed or a navigation-goal API.
        """
        base = {
            "ok": False,
            "action": "bounded_active_localization",
            "turns_executed": 0,
            "turn_history": [],
            "last_turn_direction": None,
            "last_localization_result": None,
            "localized": False,
            "terminal_reason": None,
        }
        if not self._active_localization_lock.acquire(blocking=False):
            return dict(
                base,
                terminal_reason="ACTIVE_LOCALIZATION_TURN_BLOCKED",
                reason="active_localization_already_running",
            )
        physical_lock = getattr(self, "_physical_action_lock", None)
        if physical_lock is None:
            physical_lock = threading.Lock()
            self._physical_action_lock = physical_lock
        if not physical_lock.acquire(blocking=False):
            self._active_localization_lock.release()
            return dict(
                base,
                terminal_reason="ACTIVE_LOCALIZATION_TURN_BLOCKED",
                reason="physical_behavior_already_active",
            )
        try:
            if self.running is not True:
                return dict(
                    base,
                    terminal_reason="ACTIVE_LOCALIZATION_TURN_BLOCKED",
                    reason="cognitive_runtime_not_running",
                )
            if self._active_localization_has_behavior_owner():
                return dict(
                    base,
                    terminal_reason="ACTIVE_LOCALIZATION_TURN_BLOCKED",
                    reason="physical_behavior_already_active",
                )
            self._invalidate_marvin_live_proof("another_physical_behavior")
            status = self.localization_facade.get_localization_status()
            base["last_localization_result"] = status
            if self._active_localization_pose_is_trusted(status):
                return dict(base, ok=True, localized=True,
                            terminal_reason="ACTIVE_LOCALIZATION_SUCCESS",
                            reason="canonical_localization_already_validated")
            if not self._active_localization_is_recoverable(status):
                return dict(
                    base,
                    terminal_reason="ACTIVE_LOCALIZATION_HARD_FAILURE",
                    reason="localization_not_recoverable",
                )

            for turn_index in range(self.MAX_ACTIVE_LOCALIZATION_TURNS):
                status = self.localization_facade.get_localization_status()
                base["last_localization_result"] = status
                if self._active_localization_pose_is_trusted(status):
                    return dict(base, ok=True, localized=True,
                                terminal_reason="ACTIVE_LOCALIZATION_SUCCESS",
                                reason="canonical_localization_validated")
                if not self._active_localization_is_recoverable(status):
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_HARD_FAILURE",
                        reason="localization_not_recoverable",
                    )
                if self._active_localization_has_behavior_owner():
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_TURN_BLOCKED",
                        reason="physical_behavior_already_active",
                    )
                bridge_before = self._marvin_bridge_ready_and_stopped()
                if bridge_before.get("ok") is not True:
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_BRIDGE_NOT_STOPPED",
                        reason="bridge_not_ready_or_not_stopped",
                        bridge_status=bridge_before,
                    )
                session, lidar = self._active_localization_lidar_is_current()
                if lidar is None:
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_LIDAR_NOT_READY",
                        reason="lidar_not_fresh_or_geometry_invalid",
                    )

                direction = "LEFT" if turn_index % 2 == 0 else "RIGHT"
                base["last_turn_direction"] = direction
                try:
                    turn_result = self.behavior_manager.execute_guarded_turn(
                        direction,
                        self.ACTIVE_LOCALIZATION_TURN_SPEED,
                        self.ACTIVE_LOCALIZATION_TURN_DURATION,
                        expected_lidar_session=session,
                        safety_mode="ROTATIONAL_SWEPT_FOOTPRINT",
                    )
                except Exception as exc:
                    turn_result = {"ok": False, "error": str(exc)}
                base["turns_executed"] += 1
                turn_entry = {
                    "index": turn_index + 1,
                    "direction": direction,
                    "linear_x": 0.0,
                    "angular_speed": self.ACTIVE_LOCALIZATION_TURN_SPEED,
                    "duration": self.ACTIVE_LOCALIZATION_TURN_DURATION,
                    "turn_result": turn_result,
                }

                try:
                    stop_result = self.robot_client.stop()
                except Exception as exc:
                    stop_result = {"ok": False, "error": str(exc)}
                turn_entry["stop_result"] = stop_result
                base["turn_history"].append(turn_entry)
                if not isinstance(stop_result, dict) or stop_result.get("ok") is not True:
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_STOP_FAILED",
                        reason="stop_command_failed",
                    )
                bridge_after = self._marvin_bridge_ready_and_stopped()
                turn_entry["bridge_after_stop"] = bridge_after
                if bridge_after.get("ok") is not True:
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_STOP_FAILED",
                        reason="bridge_not_stopped_after_turn",
                    )
                if not (
                    isinstance(turn_result, dict)
                    and turn_result.get("ok") is True
                    and turn_result.get("permitted") is True
                    and turn_result.get("confirmed_forwarded") is True
                ):
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_TURN_BLOCKED",
                        reason="guarded_turn_failed",
                    )

                retry = self.localization_facade.retry_global_localization()
                base["last_localization_result"] = retry
                status = self.localization_facade.get_localization_status()
                base["last_localization_result"] = status
                if self._active_localization_pose_is_trusted(status):
                    return dict(base, ok=True, localized=True,
                                terminal_reason="ACTIVE_LOCALIZATION_SUCCESS",
                                reason="canonical_localization_validated",
                                localization_retry=retry)
                if not self._active_localization_is_recoverable(status):
                    return dict(
                        base,
                        terminal_reason="ACTIVE_LOCALIZATION_HARD_FAILURE",
                        reason="localization_retry_failed",
                        localization_retry=retry,
                    )

            return dict(
                base,
                terminal_reason="ACTIVE_LOCALIZATION_EXHAUSTED",
                reason="active_localization_turn_budget_exhausted",
            )
        finally:
            physical_lock.release()
            self._active_localization_lock.release()

    def execute_single_marvin_alignment(
        self, *, direction, angular_speed, duration, source_frame_stamp_ns,
        mission_execution_guard=None,
    ):
        return self._dispatch_marvin_observation_action(
            self._execute_single_marvin_alignment,
            direction=direction, angular_speed=angular_speed, duration=duration,
            source_frame_stamp_ns=source_frame_stamp_ns,
            mission_execution_guard=mission_execution_guard,
        )

    def _marvin_motion_owner_is_current(self):
        if getattr(self, "_marvin_live_proof_owner", None) is not None:
            return self._marvin_live_proof_owner_is_current()
        manager = getattr(self, "mission_manager", None)
        active = manager.get_active_mission() if manager is not None else None
        generation = getattr(self, "_behavior_execution_generation", None)
        if active is not None or generation is not None:
            return (active is not None and self._is_normal_marvin_find_mission(active)
                    and generation == getattr(self, "_control_generation", None)
                    and getattr(self, "_behavior_execution_thread_id", None) == threading.get_ident())
        return getattr(self, "_last_runtime_state", None) != "STOPPED"

    def _dispatch_marvin_observation_action(self, callback, *,
                                            search_received_monotonic_seconds=None,
                                            mission_execution_guard=None, **kwargs):
        rejected = {"ok": False, "execution_authorized": False,
                    "actions_executed": 0, "motion_executed": False,
                    "source_frame_stamp_ns": kwargs.get("source_frame_stamp_ns"),
                    "reason": "marvin_motion_ownership_conflict"}
        controller = getattr(self, "_marvin_controller_lock", None)
        physical = getattr(self, "_physical_action_lock", None)
        if controller is not None and not controller.acquire(blocking=False):
            return rejected
        physical_acquired = False
        try:
            if physical is not None:
                physical_acquired = physical.acquire(blocking=False)
                if not physical_acquired:
                    return rejected
            with self._state_lock:
                if not self._marvin_motion_owner_is_current():
                    return rejected
                proof_owner = getattr(self, "_marvin_live_proof_owner", None)
                if proof_owner is None:
                    self._invalidate_marvin_live_proof("another_physical_behavior")
                if proof_owner is not None:
                    if proof_owner.dispatch_opportunities >= 1:
                        return dict(rejected, reason="marvin_live_proof_action_limit_reached")
                    proof_owner.dispatch_opportunities += 1
                generation = getattr(self, "_control_generation", None)
                # Capture the receipt bound to the exact authorization before
                # one-shot consumption clears it. Callers cannot supply a
                # replacement receipt through the public motion API.
                observation = getattr(self, "_marvin_alignment_observation", None)
                receipt = None
                if (isinstance(observation, dict)
                        and observation.get("source_frame_stamp_ns") == kwargs["source_frame_stamp_ns"]):
                    tracker = observation.get("opencv_tracker")
                    if (isinstance(tracker, dict)
                            and tracker.get("source_frame_stamp_ns") == kwargs["source_frame_stamp_ns"]
                            and tracker.get("received_monotonic_seconds") == observation.get("received_monotonic_seconds")):
                        receipt = observation.get("received_monotonic_seconds")
                if (callback == self._guarded_marvin_v2_search_turn or
                        callback == self._execute_apriltag_motion and kwargs.get("search_observation") is not None):
                    receipt = search_received_monotonic_seconds

            def dispatch_guard():
                with self._state_lock:
                    now = time.monotonic()
                    d = dict(guard_stage="runtime_observation", evaluation_monotonic_seconds=now,
                        control_generation_current=generation == getattr(self, "_control_generation", None),
                        motion_owner_current=None, mission_context_current=None,
                        watchdog_not_exhausted=None, action_fits_deadline=None,
                        source_stamp=kwargs["source_frame_stamp_ns"],
                        source_receipt_monotonic_seconds=receipt,
                        source_age_seconds=(now-receipt if type(receipt) in (int, float)
                            and 0 <= receipt <= now and math.isfinite(receipt) else None),
                        source_fresh=None, reason=None)
                    if not d["control_generation_current"]:
                        d["reason"] = "CONTROL_GENERATION_CHANGED"
                    else:
                        d["motion_owner_current"] = self._marvin_motion_owner_is_current()
                        if not d["motion_owner_current"]:
                            d["reason"] = "MOTION_OWNER_LOST"
                        elif mission_execution_guard is not None:
                            admitted = mission_execution_guard()
                            decision = getattr(mission_execution_guard, "decision", {})
                            d.update({key: decision.get(key) for key in (
                                "mission_context_current", "watchdog_not_exhausted", "action_fits_deadline")})
                            if not admitted:
                                d["reason"] = decision.get("reason") or "UNKNOWN_FINAL_GUARD_FAILURE"
                        if d["reason"] is None:
                            d["source_fresh"] = self._marvin_motion_stamp_is_fresh(kwargs["source_frame_stamp_ns"], receipt)
                            freshness_now = time.monotonic()
                            d["evaluation_monotonic_seconds"] = freshness_now
                            if (type(receipt) in (int, float) and 0 <= receipt <= freshness_now
                                    and math.isfinite(receipt)):
                                d["source_age_seconds"] = freshness_now-receipt
                            if not d["source_fresh"]:
                                d["reason"] = "SOURCE_OBSERVATION_STALE"
                    dispatch_guard.decision = d
                    return d["reason"] is None

            return callback(**kwargs, dispatch_guard=dispatch_guard)
        finally:
            if physical_acquired:
                physical.release()
            if controller is not None:
                controller.release()

    @staticmethod
    def _marvin_post_stop_refresh_eligible(bridge, native, refusal):
        """Read-only eligibility, never authority: a verified completion timing miss."""
        if refusal.get("failed_predicate") not in {"status_observation.native_not_advancing", "status_observation.source_sample_expired"}:
            return False
        controller = bridge.get("guarded_controller") or {}
        motion = bridge.get("motion") or {}
        interlock = refusal.get("interlock_snapshot") or {}
        certificate = native.get("stop_certificate") or {}
        stop = refusal.get("stop_result") or {}
        if not all(isinstance(value, dict) for value in (
                controller, motion, interlock, certificate, stop)):
            return False
        if refusal.get("stop_evidence_availability") == "native_bounded_completion":
            # Resident Jackie reuses this command's scoped STOP, not POST /stop.
            # Revalidate the bounded response; this only permits a status GET.
            if bridge.get("robot_id") != "jackie" or stop != native:
                return False
            checked = completed_response(native.get("http_status"), native, {
                key: native.get(key) for key in ("linear_x", "linear_y", "angular_z", "duration")})
            scoped = checked.get("stop_certificate") or {}
            native_stop_ok = (checked.get("ok") is True and bool(scoped)
                and scoped["last_request_issued_ns"] >= checked["deadline_ns"]
                and (checked.get("lidar_safety") or {}).get("mode") in ("display_only", "navigation"))
        else:
            native_stop = stop.get("stop_result") or {}
            native_stop_ok = (isinstance(native_stop, dict) and native_stop.get("ok") is True
                and native_stop.get("controller_gait_zero") is True
                and native_stop.get("delivery_uncertain") in (None, False))
        if (native.get("ok") is not True or native.get("evidence_valid") is not True
                or native.get("state") != "completed" or native.get("completed_progress_credit") is not True
                or native.get("transport_attempted") is not True or native.get("delivery_uncertain") is not False
                or native.get("controller_gait_zero") is not True or stop.get("ok") is not True
                or stop.get("delivery_uncertain") not in (None, False)
                or not native_stop_ok
                or certificate.get("last_request_accepted") is not True
                or certificate.get("active") is not False or certificate.get("gait_zero") is not True):
            return False
        if (bridge.get("ok") is not True or bridge.get("status") != "READY" or bridge.get("ros_ready") is not True
                or controller.get("available") is not True or type(controller.get("protocol_version")) is not int
                or controller["protocol_version"] != 1 or controller.get("active") is not False
                or controller.get("gait_zero") is not True or controller.get("command_pending") is not False
                or controller.get("admission_quarantined") is not False
                or controller.get("last_request_accepted") is not True
                or controller.get("last_operation") not in (3, 4) or motion.get("streaming") is not False):
            return False
        for key in ("controller_session", "bridge_epoch"):
            if not isinstance(controller.get(key), str) or not controller[key]:
                return False
        for key in ("controller_session", "bridge_epoch", "generation"):
            if controller.get(key) != native.get(key) or certificate.get(key) != native.get(key):
                return False
        for key in ("generation", "sequence", "last_operation", "last_request_generation",
                    "last_request_sequence", "last_request_issued_ns", "evaluated_ns"):
            if type(controller.get(key)) is not int or controller[key] < 0:
                return False
        if (type(certificate.get("evaluated_ns")) is not int
                or not 0 <= certificate["evaluated_ns"] <= controller["evaluated_ns"]):
            return False
        for state in (controller, motion, certificate):
            if any(type(state.get(key)) not in (int, float) or state[key] != 0
                    for key in ("linear_x", "linear_y", "angular_z")):
                return False
        return (all(interlock.get(key) is False for key in ("active_forward", "pending_forward", "stop_pending"))
                and interlock.get("last_stop_error") is None)

    def _refresh_marvin_post_stop_status(self, bridge, native, refusal, *, pre_dispatch=False):
        """One bounded GET after acknowledged zero; never retry a movement/STOP."""
        timeout = self.robot_client.timeout
        candidate = self._marvin_bridge_ready_and_stopped(timeout=timeout)
        previous = bridge["guarded_controller"]["evaluated_ns"]
        current_controller = candidate.get("guarded_controller")
        current = current_controller.get("evaluated_ns") if isinstance(current_controller, dict) else None
        validation = dict(stage="pre_dispatch_refresh" if pre_dispatch else "post_stop_refresh",
                          action_type=refusal.get("action_type") if pre_dispatch else refusal.get("action_type", "SEARCH_LEFT"),
                          stop_result=refusal["stop_result"],
                          native_stop_certificate=native.get("stop_certificate"),
                          stop_evidence_availability=("fresh_native_status" if pre_dispatch
                              else "existing_acknowledged_stop"))
        if type(current) is not int or current <= previous:
            accepted = self._record_marvin_stationary_refusal(
                "controller.newer_post_stop_sample", candidate, native, None, validation)
        else:
            # Full, unchanged stationary guard on a genuinely advancing sample.
            accepted = self._marvin_interruption_stationary(candidate, native, diagnostics=validation)
        evidence = dict(read_only=True, status_requests=1, request_timeout_seconds=timeout,
                        initial_refusal=copy.deepcopy(refusal), refreshed_status=candidate,
                        sample_strictly_newer=type(current) is int and current > previous,
                        accepted=accepted, validation=validation, movement_retried=False)
        return (candidate if accepted else bridge), accepted, evidence

    def _refresh_marvin_pre_dispatch_status(self, bridge, refusal, current):
        """One existing GET refresh for an idle, owned Jackie demo timing miss."""
        owner = bridge.get("guarded_controller") or {}
        if (getattr(self, "robot_id", None) != "jackie"
                or getattr(self, "_marvin_native_collision_protected", True) is not False
                or not getattr(self.robot_client, "_jackie_commissioning_token", None)
                or refusal.get("failed_predicate") not in {"status_observation.native_not_advancing", "status_observation.source_sample_expired"}
                or owner.get("last_request_accepted") is not True
                or owner.get("last_operation") not in (3, 4)
                or type(owner.get("evaluated_ns")) is not int):
            return bridge, False, None
        # A timing miss must not conceal active motion, pending STOP or a fault.
        for state in (owner, bridge.get("motion") or {}):
            if any(type(state.get(k)) not in (int, float) or state[k] != 0
                    for k in ("linear_x", "linear_y", "angular_z")):
                return bridge, False, None
        if (owner.get("active") is not False or owner.get("gait_zero") is not True
                or owner.get("command_pending") is not False
                or owner.get("admission_quarantined") is not False
                or bridge.get("motion", {}).get("streaming") is not False):
            return bridge, False, None

        def admitted(status):
            lease = status.get("commissioning_admission") or {}
            binding = status.get("ownership_admission") or {}
            remaining = lease.get("remaining_seconds")
            return (status.get("robot_id") == "jackie" and status.get("motion_admission") == "ENABLED"
                and lease.get("resident") is True and lease.get("active") is True
                and lease.get("state") == "ACTIVE" and bool(lease.get("attempt_id"))
                and type(lease.get("generation")) is int
                and type(remaining) in (int, float) and math.isfinite(remaining) and remaining > 0
                and binding.get("robot_id") == "jackie" and binding.get("state") == "ACTIVE"
                and type(binding.get("generation")) is int
                and binding.get("generation") == lease.get("generation")
                and all(isinstance(binding.get(k), str) and binding[k] for k in ("boot_id", "instance_id"))
                and all(binding.get(k) == owner.get(k) for k in ("bridge_epoch", "controller_session")))

        if not current() or not admitted(bridge):
            return bridge, False, None
        after, accepted, evidence = self._refresh_marvin_post_stop_status(
            bridge, owner, refusal, pre_dispatch=True)
        if accepted:
            same_lease = all((after.get("commissioning_admission") or {}).get(k)
                == bridge["commissioning_admission"].get(k) for k in ("attempt_id", "generation"))
            same_binding = all((after.get("ownership_admission") or {}).get(k)
                == bridge["ownership_admission"].get(k) for k in (
                    "robot_id", "boot_id", "instance_id", "generation", "bridge_epoch", "controller_session"))
            accepted = bool(same_lease and same_binding and admitted(after)
                and after["commissioning_admission"]["remaining_seconds"]
                    <= bridge["commissioning_admission"]["remaining_seconds"] and current())
            evidence.update(accepted=accepted, authority_current=accepted)
        return (after if accepted else bridge), accepted, evidence

    def _marvin_search_yaw_sample(self):
        """Read the bounded gyro cache only; never query AMCL or wait for ROS."""
        try:
            return self.marvin_search_yaw.snapshot()
        except Exception:
            return None

    def _marvin_resident_step_stop_result(self, native, expected):
        """Reuse this owned Jackie's native scoped STOP, never grant a new lease."""
        cooperative = getattr(self, '_marvin_cooperative_step_stop', None)
        if callable(cooperative):
            return cooperative(native, expected)
        if (getattr(self, "robot_id", None) != "jackie"
                or getattr(self, "_marvin_native_collision_protected", True) is not False
                or not getattr(self.robot_client, "_jackie_commissioning_token", None)
                or not self._marvin_motion_owner_is_current()
                or not isinstance(native, dict) or native.get("evidence_valid") is not True):
            return None
        # Reuse the existing command/identity/deadline decoder. An incomplete,
        # refused or uncertain result must still take the public STOP path.
        checked = completed_response(native.get("http_status"), native, expected)
        certificate = checked.get("stop_certificate") or {}
        if (checked.get("ok") is not True or not certificate
                or certificate["last_request_issued_ns"] < checked["deadline_ns"]
                or (checked.get("lidar_safety") or {}).get("mode") != "display_only"):
            return None
        # This is the actual bounded response with its acknowledged scoped STOP,
        # not a fabricated response from POST /stop. Fresh zero is checked below.
        return native

    def _execute_apriltag_motion(self, *, kind, source_frame_stamp_ns, dispatch_guard,
                                 duration=None, search_observation=None, relocation_evidence=None,
                                 search_speed=None):
        """One camera-owned action through the existing native command/STOP fence."""
        base = dict(ok=False, execution_authorized=False, motion_executed=False,
            actions_executed=0, source_stamp_consumed=False, full_step_completed=False,
            source_frame_stamp_ns=source_frame_stamp_ns, motion_safety_authority="robot_bridge",
            lidar_mode="display_only")
        steering = (self._marvin_alignment_observation or {}).get('leader_steering') if kind == 'FORWARD' else None
        protected = getattr(self, "_marvin_native_collision_protected", False) is True or steering is not None
        navigation_lidar = bool(callable(getattr(self, '_both_marvin_lidar_navigation', None))
            and self._both_marvin_lidar_navigation())
        if protected:
            base["lidar_mode"] = "collision_protected"
        if navigation_lidar:
            base["lidar_mode"] = "navigation"
        client = self.robot_client
        fence = getattr(client, "forward_interlock", None)
        if (not isinstance(client, RobotBridgeClient) or fence is None
                or fence.bridge_guarded_bounded is not True):
            return dict(base, reason="native_bounded_collision_guard_unavailable")
        search = kind in {"SEARCH_LEFT", "SEARCH_RIGHT"}
        relocation = kind in {"STRAFE_LEFT", "STRAFE_RIGHT"}
        negative_camera_action = search or relocation
        if kind not in {"FORWARD", "TURN_LEFT", "TURN_RIGHT", "SEARCH_LEFT", "SEARCH_RIGHT", "STRAFE_LEFT", "STRAFE_RIGHT"}:
            return dict(base, reason="apriltag_action_invalid")
        if search_speed is not None and (kind != "SEARCH_LEFT"
                or type(search_speed) not in (int, float) or search_speed not in (.80, .60)):
            return dict(base, reason="apriltag_search_speed_invalid")
        if relocation and not FULL_SEARCH_MOTION_ENABLED:
            return dict(base, reason="apriltag_relocation_not_enabled_measurement_only")
        if relocation:
            duration = RELOCATION_SECONDS
            base["lidar_mode"] = "collision_protected"
        elif search:
            duration = 1. if duration is None else duration
        elif kind != "FORWARD":
            duration = .50
        if (not _bounded_alignment_number(duration, maximum=1.5 if steering else FIND_MARVIN_FORWARD_MAX_SECONDS)
                or duration <= 0 or steering is not None and duration != steering.get('duration')):
            return dict(base, reason="apriltag_action_duration_invalid")
        observation = search_observation if negative_camera_action else self._marvin_alignment_observation
        def camera_current():
            if not dispatch_guard() or not isinstance(observation, dict):
                return False
            if observation.get("source_frame_stamp_ns") != source_frame_stamp_ns:
                return False
            if relocation:
                session, scan = self._active_localization_lidar_is_current()
                fresh = select_relocation(scan, session)
                direction = kind.removeprefix("STRAFE_")
                if (not isinstance(relocation_evidence, dict)
                        or relocation_evidence.get("producer_session") != session
                        or relocation_evidence.get("direction") != direction
                        or not fresh["available"] or fresh.get("direction") != direction
                        or type(relocation_evidence.get("acquisition_sequence")) is not int
                        or fresh["acquisition_sequence"] < relocation_evidence["acquisition_sequence"]):
                    return False
            if not negative_camera_action:
                if not tag_identity_valid(observation):
                    return False
                tag = observation["apriltag"]
                error = tag["center_x"] - tag["image_width"] / 2
                band = self._marvin_visible_center_tolerance(tag["image_width"], observation.get("target_mode"))
                expected = "TURN_LEFT" if error < -band else "TURN_RIGHT" if error > band else "FORWARD"
                if steering is not None:
                    from guided_walking import bounded_leader_yaw
                    run = self.cooperative_run() if callable(getattr(self, 'cooperative_run', None)) else None
                    yaw = 0. if steering.get('near_target') else bounded_leader_yaw(tag)
                    return (kind == 'FORWARD' and run is not None and run.leader == self.robot_id
                        and run.phase == 'LEADER_APPROACHING' and yaw is not None
                        and self._marvin_motion_stamp_is_fresh(source_frame_stamp_ns,
                            observation.get('received_monotonic_seconds'))
                        and yaw == steering.get('angular_z')
                        and steering['evidence'].get('source_stamp_ns') == source_frame_stamp_ns
                        and (not steering.get('near_target') or expected == 'FORWARD'))
                return kind == expected
            support = observation.get("apriltag_support") or []
            return (observation.get("target_absence_confirmed") is True
                and observation.get("identity_confirmed") is False and len(support) == 2
                and type(support[0].get("source_frame_stamp_ns")) is int
                and support[0]["source_frame_stamp_ns"] < support[1].get("source_frame_stamp_ns", -1) == source_frame_stamp_ns
                and all(t.get("decode_completed") is True and t.get("reason") == "apriltag_id0_absent"
                    and t.get("valid") is False and 0 not in t.get("detected_ids", [])
                    and self._marvin_motion_stamp_is_fresh(t.get("source_frame_stamp_ns"),
                        t.get("received_monotonic_seconds"))
                    and tag_frame_current(t) for t in support))
        def camera_refusal(*, never_transmitted=False):
            rejected=dict(base,reason="apriltag_motion_observation_unverified")
            receipt=observation.get('received_monotonic_seconds')if isinstance(observation,dict)else None
            now=time.monotonic()
            decision=dict(getattr(dispatch_guard,'decision',{}))
            # Classify only a once-valid, now-expired cooperative observation.
            # This is permission for a stopped re-observation, NEVER movement.
            tag = (observation.get('apriltag') or {}) if isinstance(observation, dict) else {}
            support = observation.get('apriltag_support') or [] if isinstance(observation, dict) else []
            source_expired = (tag.get('source_freshness_required') is True
                and (not tag_frame_current(tag, now=now)
                    or any(not tag_frame_current(t, now=now) for t in support)))
            # Every required member must remain current, including Jackie's
            # receipt-bound older image and qualified-absence search pairs.
            pair_expired = (len(support) == 2
                and any(not tag_frame_current(t, now=now) for t in support))
            was_current = (tag_identity_valid(observation, now=receipt) if not negative_camera_action
                else len(support) == 2 and observation.get('target_absence_confirmed') is True
                    and type(support[0].get('source_frame_stamp_ns')) is int
                    and support[0]['source_frame_stamp_ns'] < support[1].get('source_frame_stamp_ns', -1) == source_frame_stamp_ns
                    and all(t.get('decode_completed') is True and t.get('reason') == 'apriltag_id0_absent'
                        and t.get('valid') is False and 0 not in t.get('detected_ids', [])
                        and tag_frame_current(t, now=receipt) for t in support)) if isinstance(observation, dict) and type(receipt) in (int, float) else False
            expired=(getattr(self.behavior_manager,'cooperative_camera_acquisition',False)is True
                and (not negative_camera_action or source_expired or pair_expired) and isinstance(observation,dict)
                and observation.get('source_frame_stamp_ns')==source_frame_stamp_ns
                and (negative_camera_action or observation.get('controller_decision')==kind)
                and (never_transmitted or source_frame_stamp_ns not in self._marvin_alignment_consumed_source_frame_stamps)
                and type(receipt)in(int,float)and math.isfinite(receipt)
                and (now-receipt>self.MARVIN_MOTION_OBSERVATION_MAX_AGE_SECONDS or source_expired or pair_expired)
                and was_current
                and decision.get('reason')in(None,'SOURCE_OBSERVATION_STALE')
                and all(decision.get(k)is True for k in('control_generation_current','motion_owner_current',
                    'mission_context_current','watchdog_not_exhausted','action_fits_deadline')))
            if expired:
                rejected.update(transport_attempted=False,delivery_uncertain=False,forwarded=False,
                    camera_reacquisition_required=True,camera_expiry=dict(
                        source_frame_stamp_ns=source_frame_stamp_ns,received_monotonic_seconds=receipt,
                        evaluated_monotonic_seconds=now,source_age_seconds=now-receipt
                            + ((observation.get('apriltag') or {}).get('source_age_at_receipt_bound_seconds',0.)
                               if (observation.get('apriltag') or {}).get('source_freshness_required') is True else 0.),
                        dispatch_guard=decision))
            return rejected
        if not camera_current():
            return camera_refusal()
        before = self._marvin_bridge_ready_and_stopped()
        stationary = dict(stage="pre_dispatch", action_type=kind, stop_result=None,
                          native_stop_certificate=None,
                          stop_evidence_availability="not_provided_at_pre_dispatch")
        pre_dispatch_refresh = None
        if not self._marvin_interruption_stationary(before, before.get("guarded_controller") or {},
                                                    diagnostics=stationary):
            before, accepted, pre_dispatch_refresh = self._refresh_marvin_pre_dispatch_status(
                before, stationary, camera_current)
            if not accepted:
                return dict(base, reason="find_marvin_interruption_stationary_unverified",
                            stationary_refusal=stationary,
                            **({"pre_dispatch_status_refresh": pre_dispatch_refresh}
                                if pre_dispatch_refresh is not None else {}))
        with self._state_lock:
            if source_frame_stamp_ns in self._marvin_alignment_consumed_source_frame_stamps:
                return dict(base, reason="apriltag_observation_already_consumed")
            if not camera_current():
                return camera_refusal()
            self._marvin_alignment_consumed_source_frame_stamps.add(source_frame_stamp_ns)
        if not negative_camera_action and self.behavior_manager.mark_strict_v2_action_dispatched(
                source_frame_stamp_ns, "forward" if kind == "FORWARD" else "turn") is not True:
            return dict(base, source_stamp_consumed=True, reason="apriltag_tracker_episode_not_current")
        axes = (FIND_MARVIN_FORWARD_SPEED_MPS, 0.) if kind == "FORWARD" else (
            0., (1 if kind.endswith("LEFT") else -1) * (
                (self.behavior_manager.MARVIN_APRILTAG_SEARCH_TURN_SPEED
                    if search_speed is None else search_speed) if search else
                self.behavior_manager.MARVIN_APRILTAG_ALIGNMENT_TURN_SPEED))
        if steering is not None:
            axes = (FIND_MARVIN_FORWARD_SPEED_MPS, steering['angular_z'])
        if relocation:
            axes = (0., 0.)
        raw = None
        try:
            raw = client.motion(linear_x=axes[0], angular_z=axes[1], duration=duration,
                linear_y=(1 if kind.endswith("LEFT") else -1)*RELOCATION_SPEED if relocation else 0.,
                dispatch_guard=camera_current, native_collision_authority=True,
                supervised_apriltag_demo=not (relocation or protected),
                supervised_apriltag_search=search and not protected,
                supervised_apriltag_alignment=kind in {"TURN_LEFT", "TURN_RIGHT"} and not protected,
                **(dict(supervised_leader_steering=True, steering_evidence=steering['evidence'])
                    if steering is not None else {}))
        except Exception as exc:
            raw = dict(ok=False, delivery_uncertain=True, reason="find_marvin_action_delivery_uncertain", error=str(exc))
        finally:
            try:
                stop = self._marvin_resident_step_stop_result(raw, dict(
                    linear_x=axes[0], angular_z=axes[1], duration=duration,
                    linear_y=(1 if kind.endswith("LEFT") else -1)*RELOCATION_SPEED if relocation else 0.))
            except Exception:
                stop = None  # Unverified completion always falls back to STOP.
            try:
                if stop is None:
                    stop = client.stop()
            except Exception as exc:
                stop = dict(ok=False, error=str(exc))
        if not isinstance(raw, dict):
            raw = dict(ok=False, delivery_uncertain=True, reason="find_marvin_action_delivery_uncertain")
        if not isinstance(stop, dict):
            stop = dict(ok=False, reason="stop_response_unverified")
        after = self._marvin_bridge_ready_and_stopped(diagnostic_context=dict(
            phase='post_stop',action_type=kind))
        owner = raw if raw.get("generation") is not None else before.get("guarded_controller") or {}
        stationary = dict(stage="post_stop", action_type=kind, stop_result=stop,
                          native_stop_certificate=raw.get("stop_certificate"),
                          stop_evidence_availability=("native_bounded_completion" if stop is raw
                              else "returned_stop_result"))
        def stop_check(predicate, accepted):
            if not accepted:
                self._record_marvin_stationary_refusal(predicate, after, owner, None, stationary)
            return accepted
        zero = (stop_check("stop.ok", stop.get("ok") is True)
            and stop_check("stop.delivery_certain", stop.get("delivery_uncertain") in (None, False))
            and stop_check("stop.native_ok", (stop.get("stop_result") or {}).get("ok") in (None, True))
            and stop_check("stop.native_delivery_certain",
                (stop.get("stop_result") or {}).get("delivery_uncertain") in (None, False))
            and self._marvin_interruption_stationary(after, owner, diagnostics=stationary))
        status_refresh = None
        if (not zero and (kind == "SEARCH_LEFT"
                or (kind in {"TURN_LEFT", "TURN_RIGHT"} and stop is raw))
                and self._marvin_post_stop_refresh_eligible(after, raw, stationary)):
            after, zero, status_refresh = self._refresh_marvin_post_stop_status(after, raw, stationary)
        lidar_safety = raw.get("lidar_safety") or {}
        from robot_bridge.http_response import navigation_lidar_context
        context_verified = (lidar_safety.get("permitted") is True and
            (navigation_lidar_context(raw)
                if navigation_lidar else lidar_safety.get("mode") == "display_only" if not (relocation or protected) else
                lidar_safety.get("mode") != "display_only" and isinstance(raw.get("last_verified_lidar"), dict)))
        complete = (raw.get("evidence_valid") is True and raw.get("ok") is True
            and raw.get("state") == "completed" and raw.get("completed_progress_credit") is True
            and raw.get("transport_attempted") is True and raw.get("delivery_uncertain") is False
            and raw.get("controller_gait_zero") is True and zero
            and context_verified)
        # The final client guard can expire a support frame after reservation
        # but before POST. Keep that image retired; a proven unsent request with
        # current native STOP uses the existing bounded fresh-camera path.
        rejection = raw.get('dispatch_guard_rejection') or {}
        if (zero and raw.get('ok') is False and raw.get('error') == 'motion_dispatch_preempted'
                and raw.get('http_status') is None
                and all(raw.get(k) is False for k in ('forwarded', 'transport_attempted', 'delivery_uncertain'))
                and rejection.get('version') == 1
                and rejection.get('transport_boundary') == 'before_POST_motion'
                and all(rejection.get(k) is False for k in ('transport_attempted', 'delivery_uncertain'))):
            refused = camera_refusal(never_transmitted=True)
            if refused.get('camera_reacquisition_required') is True:
                return dict(refused, source_stamp_consumed=True,
                    camera_expired_before_transport=True, stop_result=stop,
                    bridge_after_stop=after, bridge_stop_confirmed=True)
        context_refusal = "native_collision_evidence_unverified" if protected else "apriltag_demo_context_unverified"
        if (protected or navigation_lidar) and raw.get("state") in ("refused", "interrupted"):
            context_refusal = raw.get("reason") or raw.get("error") or context_refusal
        # Interrupted motion earns no completion credit; any continuation must
        # independently verify STOP and obtain a new observation and decision.
        interrupted = raw.get("state") == "interrupted"
        return dict(base, ok=complete, execution_authorized=True, motion_executed=complete,
            full_step_completed=complete, actions_executed=int(complete), source_stamp_consumed=True,
            completion_outcome=('NORMAL_COMPLETION' if complete else 'INTERRUPTED_SAFE_STOP'
                if zero and stop.get('completion_outcome') == 'INTERRUPTED_SAFE_STOP'
                and certified_active_lidar_interruption(raw) is not None else 'UNSAFE_OR_UNVERIFIED'),
            interrupted=interrupted, interruption_reason=raw.get("reason") if interrupted else None,
            delivery_uncertain=raw.get("delivery_uncertain") is True, stop_result=stop, bridge_after_stop=after,
            bridge_stop_confirmed=zero,
            **({"pre_dispatch_status_refresh": pre_dispatch_refresh}
                if pre_dispatch_refresh is not None else {}),
            **({"stationary_refusal": stationary} if not zero else {}),
            **({"post_stop_status_refresh": status_refresh} if status_refresh is not None else {}),
            duration=duration, linear_speed=axes[0], angular_speed=axes[1],
            action_type=kind,
            lateral_speed=(1 if kind.endswith("LEFT") else -1)*RELOCATION_SPEED if relocation else 0.,
            approach_result={"forward_result": raw},
            reason="apriltag_bounded_action_complete" if complete else
                (context_refusal if not context_verified else raw.get("reason") or raw.get("error")) if zero
                else "find_marvin_interruption_stationary_unverified")

    def _execute_marvin_v2_search_turn(self, stamp, receipt, *, direction=SCAN_DIRECTION):
        return self._dispatch_marvin_observation_action(
            self._guarded_marvin_v2_search_turn, source_frame_stamp_ns=stamp,
            search_received_monotonic_seconds=receipt,
            direction=direction,
        )

    def _guarded_marvin_v2_search_turn(self, *, source_frame_stamp_ns, dispatch_guard, direction=SCAN_DIRECTION):
        base = {"ok": False, "actions_executed": 0, "motion_executed": False}
        if direction not in {"LEFT", "RIGHT"}:
            return dict(base, reason="find_marvin_search_direction_invalid")
        session, lidar = self._active_localization_lidar_is_current()
        if lidar is None:
            return dict(base, reason="find_marvin_search_lidar_not_current")
        with self._state_lock:
            if source_frame_stamp_ns in self._marvin_alignment_consumed_source_frame_stamps:
                return dict(base, reason="marvin_search_observation_already_consumed")
            if not dispatch_guard():
                return dict(base, reason="marvin_motion_observation_stale_or_preempted")
            self._marvin_alignment_consumed_source_frame_stamps.add(source_frame_stamp_ns)
            self._reset_marvin_alignment_consensus()
        try:
            turn = self.behavior_manager._execute_target_directed_turn(
                direction, self.behavior_manager.MARVIN_SEARCH_TURN_SPEED,
                self.behavior_manager.MARVIN_SEARCH_TURN_SECONDS,
                expected_lidar_session=session, safety_mode=ROTATIONAL_SWEPT_FOOTPRINT,
                dispatch_guard=dispatch_guard,
            )
        finally:
            self.robot_client.stop()
        moved = (isinstance(turn, dict) and turn.get("ok") is True
                 and turn.get("permitted") is True and turn.get("confirmed_forwarded") is True)
        if moved:
            evidence = turn.get("action_lidar_evidence", lidar)
            if not isinstance(evidence, dict):
                evidence = {}
            self._marvin_last_action_lidar_evidence = (
                evidence.get("producer_session"), evidence.get("acquisition_sequence"))
        return dict(base, ok=moved, actions_executed=1, motion_executed=moved,
                    turn_result=turn, reason="find_marvin_search_turn_complete" if moved
                    else "find_marvin_search_guarded_turn_vetoed")

    @staticmethod
    def _select_marvin_detour_for_context(lidar, association, context, **kwargs):
        if context.get("phase_owned") is True:
            return plan_phase_action(lidar, association,
                committed_side=context.get("committed_side"),
                entering_detour=context.get("entering_detour", False),
                lateral_progress=context.get("lateral_progress"), **kwargs)
        return select_marvin_escape_action(lidar, association,
            previous_selection=context.get("previous_selection"), **kwargs)

    def _execute_single_marvin_strafe(self, *, source_frame_stamp_ns,
                                      local_detour_context, dispatch_guard):
        """Private mission-owned executor: new identity frame, one lateral step."""
        base = {"ok": False, "action": "single_marvin_local_strafe",
            "execution_authorized": False, "motion_executed": False, "actions_executed": 0,
            "source_stamp_consumed": False, "full_step_completed": False,
            "source_frame_stamp_ns": source_frame_stamp_ns,
            "requested_duration": LOCAL_AVOIDANCE_STRAFE_MAX_SECONDS,
            "actual_confirmed_run_duration_seconds": None}
        kind = local_detour_context.get("selected_action_type")
        if kind not in {"STRAFE_LEFT", "STRAFE_RIGHT"}:
            return dict(base, reason="marvin_lateral_parameters_invalid")
        session, lidar = self._active_localization_lidar_is_current()
        if lidar is None or not self.running or not dispatch_guard():
            return dict(base, reason="marvin_lateral_lidar_or_execution_not_current")
        zero = self._marvin_bridge_ready_and_stopped()
        if (zero.get("ok") is not True or zero.get("status") != "READY"
                or (zero.get("motion_capabilities") or {}).get("linear_y") is not True
                or (zero.get("motion") or {}).get("linear_y") != 0):
            return dict(base, reason="bridge_lateral_support_unavailable")
        with self._state_lock:
            consumed = self._marvin_alignment_consumed_source_frame_stamps
            if source_frame_stamp_ns in consumed:
                return dict(base, reason="marvin_lateral_observation_already_consumed")
            observation = self._marvin_alignment_observation
            if (not isinstance(observation, dict) or observation.get("source_frame_stamp_ns") != source_frame_stamp_ns
                    or not self._marvin_detour_owner_is_current()):
                return dict(base, reason="marvin_lateral_ownership_or_observation_invalid")
            tracker = observation.get("opencv_tracker") or {}
            strict = self._marvin_v2_action_observation(dict(observation,
                arrival=observation.get("target_standoff")), tracker,
                observation.get("controller_state"), observation.get("controller_decision"))
            if strict is None or not dispatch_guard():
                return dict(base, reason="marvin_lateral_observation_not_authorized")

            duration = None

            def validate_selection(sample):
                association = self._marvin_v2_motion_clearance(tracker, sample, current_action_jit=True)
                if association.get("ok") is not True or association.get("arrived_at_marvin"):
                    return {"accepted": False}
                selection = self._select_marvin_detour_for_context(sample, association, local_detour_context, expected_session=session,
                    allow_strafe=True,
                    strafe_duration_limit=duration if duration is not None else LOCAL_AVOIDANCE_STRAFE_MAX_SECONDS,
                    remaining_avoidance_actions=local_detour_context.get("remaining_avoidance_actions", self.MAX_LOCAL_AVOIDANCE_ACTIONS))
                candidate_duration = (selection.get("options", {}).get(kind) or {}).get("requested_duration")
                accepted = (selection.get("action_type") == kind
                    and (duration is None or candidate_duration == duration))
                if accepted:
                    self._marvin_last_action_lidar_evidence = (session, sample["acquisition_sequence"])
                return dict(selection, accepted=accepted, target_association=association)

            selection = validate_selection(lidar)
            if not selection.get("accepted"):
                return dict(base, reason="marvin_local_detour_jit_veto", local_detour=selection,
                    pre_transport_jit_veto=pre_transport_jit_veto_evidence(lidar, selection.get("target_association")))
            duration = selection["options"][kind]["requested_duration"]
            base["requested_duration"] = duration
            # Permanently consume before any transport. Diagnostics never seed this set.
            consumed.add(source_frame_stamp_ns)
            self._marvin_alignment_consensus = []
            self._marvin_alignment_geometry_history = []
        base.update(execution_authorized=True, source_stamp_consumed=True,
            action_type=kind, direction=kind.split("_")[1])
        if self.behavior_manager.mark_strict_v2_action_dispatched(source_frame_stamp_ns, "strafe") is not True:
            return dict(base, reason="marvin_lateral_tracker_episode_not_current")
        signed_speed = LOCAL_AVOIDANCE_STRAFE_SPEED_MPS * (1 if kind == "STRAFE_LEFT" else -1)
        try:
            step = self.behavior_manager.execute_guarded_marvin_lateral_step(
                expected_lidar_session=session, linear_y=signed_speed,
                duration=duration, dispatch_guard=dispatch_guard,
                selection_validator=validate_selection,
                planning_lidar_sequence=local_detour_context.get("planning_lidar_sequence", lidar["acquisition_sequence"]))
        except Exception as exc:
            step = {"ok": False, "motion_executed": False, "reason": "marvin_lateral_step_exception", "error": str(exc)}
        try:
            stopped = self.robot_client.stop()
        except Exception as exc:
            stopped = {"ok": False, "error": str(exc)}
        zero = self._marvin_bridge_ready_and_stopped()
        stop_ok = (isinstance(stopped, dict) and stopped.get("ok") is True
            and zero.get("ok") is True and zero.get("status") == "READY"
            and (zero.get("motion") or {}).get("linear_y") == 0)
        transport = step.get("lateral_result") or {}
        moved = step.get("ok") is True and step.get("motion_executed") is True
        interrupted = (transport.get("bounded_lateral_invalidated") is True
            or self._marvin_bridge_lidar_interruption(transport) is not None)
        return dict(base, ok=moved and stop_ok, motion_executed=moved,
            full_step_completed=moved and stop_ok, actions_executed=int(moved), interrupted=interrupted,
            interruption_reason=transport.get("reason") if interrupted else None,
            lateral_step=step, stop_result=stopped, bridge_after_stop=zero,
            bridge_stop_confirmed=stop_ok,
            local_detour=step.get("local_detour") or selection,
            **({"dispatch_guard_rejection": step["dispatch_guard_rejection"]}
                if "dispatch_guard_rejection" in step else {}),
            **({"pre_transport_jit_veto": step["pre_transport_jit_veto"]} if "pre_transport_jit_veto" in step else {}),
            reason="marvin_lateral_step_complete" if moved and stop_ok else
                step.get("reason") if not moved else "marvin_lateral_stop_unconfirmed")

    def _execute_single_marvin_alignment(
        self, *, direction, angular_speed, duration, source_frame_stamp_ns, dispatch_guard,
        local_detour_context=None,
    ):
        """Execute one capped, guarded Marvin alignment turn and then stop.

        This is intentionally not a controller, mission, or general motion
        interface.  It delegates one angular-only request to the active
        BehaviorManager so its in-memory LiDAR producer session is preserved.
        """
        base = {
            "ok": False,
            "action": "single_marvin_alignment_turn",
            "execution_authorized": False,
            "motion_executed": False,
            "actions_executed": 0,
            "direction": None,
            "angular_speed": None,
            "duration": None,
            "source_frame_stamp_ns": None,
            "producer_session": None,
            "turn_result": None,
            "stop_result": None,
            "reason": None,
        }
        normalized_direction = (
            direction.strip().upper() if isinstance(direction, str) else None
        )
        if normalized_direction not in {"LEFT", "RIGHT"}:
            return dict(base, reason="marvin_alignment_direction_invalid")
        if not _bounded_alignment_number(angular_speed, maximum=0.25):
            return dict(base, reason="marvin_alignment_angular_speed_invalid")
        if not _bounded_alignment_number(duration, maximum=0.50):
            return dict(base, reason="marvin_alignment_duration_invalid")
        if (
            not isinstance(source_frame_stamp_ns, int)
            or isinstance(source_frame_stamp_ns, bool)
            or source_frame_stamp_ns < 0
        ):
            return dict(base, reason="marvin_alignment_source_frame_stamp_invalid")
        base.update(
            direction=normalized_direction,
            angular_speed=float(angular_speed),
            duration=float(duration),
            source_frame_stamp_ns=source_frame_stamp_ns,
        )
        if self.running is not True:
            return dict(base, reason="marvin_alignment_runtime_not_running")
        behavior = getattr(self, "behavior_manager", None)
        execute_turn = getattr(behavior, "_execute_target_directed_turn", None)
        robot = getattr(behavior, "robot", None)
        stop = getattr(robot, "stop", None)
        if not callable(execute_turn) or not callable(stop):
            return dict(base, reason="marvin_alignment_guarded_turn_unavailable")
        worker = getattr(self, "lidar_worker", None)
        session = getattr(worker, "session", None)
        if worker is None or worker.running is not True or not isinstance(session, str) or not session:
            return dict(base, reason="marvin_alignment_lidar_session_unavailable")
        base["producer_session"] = session
        world_model = getattr(self, "world_model", None)
        get_lidar = getattr(world_model, "get_lidar_obstacles", None)
        if not callable(get_lidar):
            return dict(base, reason="marvin_alignment_lidar_read_unavailable")
        try:
            lidar = get_lidar(expected_session=session)
        except Exception as exc:
            return dict(base, reason="marvin_alignment_lidar_read_failed", error=str(exc))
        if not _marvin_alignment_lidar_is_current(lidar, session):
            with self._state_lock:
                consumed = source_frame_stamp_ns in self._marvin_alignment_consumed_source_frame_stamps
            sample = lidar if isinstance(lidar, dict) else {}
            return dict(base, reason="marvin_alignment_lidar_not_current", lidar=lidar,
                transport_attempted=False, delivery_resolved=True, source_stamp_consumed=consumed,
                initial_currentness_refusal={"stage": "INITIAL_ALIGNMENT_CURRENTNESS",
                    "source_frame_stamp_ns": source_frame_stamp_ns,
                    "source_stamp_consumed": consumed, "transport_attempted": False,
                    "delivery_resolved": True, "producer_session": session,
                    "acquisition_sequence": sample.get("acquisition_sequence") if type(sample.get("acquisition_sequence")) is int else None,
                    "lidar_reason": sample.get("reason")[:128] if isinstance(sample.get("reason"), str) else None})

        with self._state_lock:
            consumed = self._marvin_alignment_consumed_source_frame_stamps
            if source_frame_stamp_ns in consumed:
                return dict(base, reason="marvin_alignment_observation_already_consumed")
            observation = self._marvin_alignment_observation
            if not isinstance(observation, dict) or (
                observation.get("source_frame_stamp_ns") != source_frame_stamp_ns
            ):
                return dict(base, reason="marvin_alignment_observation_not_current")
            tracker = observation.get("opencv_tracker")
            detour_mode = local_detour_context is not None
            if detour_mode and (not isinstance(local_detour_context, dict)
                    or not self._marvin_detour_owner_is_current()):
                return dict(base, reason="marvin_local_detour_ownership_conflict")
            expected_direction = normalized_direction if detour_mode else (
                "LEFT" if observation.get("controller_decision") == "TURN_LEFT"
                else "RIGHT" if observation.get("controller_decision") == "TURN_RIGHT"
                else None
            )
            strict_observation = bool(
                observation.get("identity_confirmed") is True
                and (
                    observation.get("identity_source")
                    in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                    and (observation.get("identity_source") != TAG_SOURCE or tag_identity_valid(observation))
                    or (
                        observation.get("identity_source")
                        == "marvin_locked_tracker_continuity"
                        and BehaviorManager._marvin_v2_locked_tracker_source_is_valid(observation, tracker)
                    )
                )
                and observation.get("controller_state") == (
                    VISUAL_READY_TO_APPROACH if detour_mode else VISUAL_READY_TO_ALIGN)
                and (not detour_mode or observation.get("controller_decision") in {"FORWARD", "AVOID"})
                and expected_direction == normalized_direction
                and isinstance(tracker, dict)
                and tracker.get("active") is True
                and tracker.get("matched") is True
                and isinstance(tracker.get("quality"), (int, float))
                and not isinstance(tracker.get("quality"), bool)
                and isinstance(tracker.get("threshold"), (int, float))
                and not isinstance(tracker.get("threshold"), bool)
                and math.isfinite(tracker["quality"])
                and math.isfinite(tracker["threshold"])
                and tracker.get("quality") >= max(.80, tracker.get("threshold"))
                and tracker.get("source_frame_stamp_ns") == source_frame_stamp_ns
                and isinstance(tracker.get("bbox"), dict)
            )
            if not strict_observation:
                return dict(base, reason="marvin_alignment_observation_not_authorized")
            if not dispatch_guard():
                self._reset_marvin_alignment_consensus()
                return dict(base, reason="marvin_motion_observation_stale_or_preempted")
            # Match the configured Bridge rotation footprint.
            # This is a pure geometry check, not an interruption certificate.
            if not self._marvin_interrupted_envelope_clear(lidar,
                    {"axes":(0.,0.,float(angular_speed)),"duration":float(duration)}):
                collision = self._marvin_v2_motion_clearance(tracker,lidar)
                collision["blocked_turn"] = normalized_direction
                return dict(base, reason="marvin_alignment_collision_jit_veto",
                    source_stamp_consumed=False,full_step_completed=False,
                    pre_transport_jit_veto=pre_transport_jit_veto_evidence(lidar,collision))
            if detour_mode:
                # An advisory decision cannot authorize a turn. Revalidate
                # collision geometry and the selected side from JIT LiDAR.
                standoff = self._marvin_v2_motion_clearance(tracker, lidar)
                if standoff.get("ok") is not True or standoff.get("arrived_at_marvin") is not False:
                    return dict(base, reason="marvin_local_detour_collision_geometry_veto")
                effective_duration = .50
                if local_detour_context.get("four_primitives"):
                    detour = self._select_marvin_detour_for_context(lidar, standoff, local_detour_context, expected_session=session,
                        allow_strafe=local_detour_context["allow_strafe"],
                        remaining_avoidance_actions=local_detour_context.get("remaining_avoidance_actions", self.MAX_LOCAL_AVOIDANCE_ACTIONS))
                    if detour.get("action_type") != local_detour_context["selected_action_type"]:
                        return dict(base, reason="marvin_local_detour_jit_veto", local_detour=detour,
                            pre_transport_jit_veto=pre_transport_jit_veto_evidence(lidar, standoff))
                else:
                    detour = select_marvin_detour(lidar, expected_session=session,
                        forward_speed=FIND_MARVIN_FORWARD_SPEED_MPS, forward_duration=effective_duration,
                        previous_direction=local_detour_context.get("previous_direction"),
                        previous_clearances=local_detour_context.get("previous_clearances"))
                if detour["direction"] != normalized_direction:
                    return dict(base, reason="marvin_local_detour_jit_veto", local_detour=detour,
                        pre_transport_jit_veto=pre_transport_jit_veto_evidence(lidar, standoff))
                base.update(action="single_marvin_local_detour_turn", local_detour=detour)
            # Consume before guarded dispatch: any later transport ambiguity or
            # JIT veto requires a genuinely new strict observation, preventing
            # an HTTP retry from duplicating a possible physical action.
            consumed.add(source_frame_stamp_ns)
            self._marvin_alignment_geometry_history = []
            self._marvin_alignment_consensus = []

            if type(lidar.get("acquisition_sequence")) is int:
                self._marvin_last_action_lidar_evidence = (session, lidar["acquisition_sequence"])

        mark_action = getattr(behavior, "mark_strict_v2_action_dispatched", None)
        if callable(mark_action) and mark_action(source_frame_stamp_ns, "turn") is not True:
            return dict(base, reason="marvin_alignment_tracker_episode_not_current")

        base["execution_authorized"] = True
        try:
            turn = execute_turn(
                normalized_direction,
                float(angular_speed),
                float(duration),
                expected_lidar_session=session,
                safety_mode=ROTATIONAL_SWEPT_FOOTPRINT,
                dispatch_guard=dispatch_guard,
            )
        except Exception as exc:
            try:
                stop_result = stop()
            except Exception as stop_exc:
                stop_result = {"ok": False, "error": str(stop_exc)}
            return dict(
                base, actions_executed=1, turn_result=None,
                stop_result=stop_result, reason="marvin_alignment_turn_exception",
                error=str(exc), error_type=type(exc).__name__,
            )
        try:
            stop_result = stop()
        except Exception as exc:
            stop_result = {"ok": False, "error": str(exc), "error_type": type(exc).__name__}
        motion_executed = bool(
            isinstance(turn, dict)
            and turn.get("ok") is True
            and turn.get("permitted") is True
            and turn.get("confirmed_forwarded") is True
        )
        stop_ok = isinstance(stop_result, dict) and stop_result.get("ok") is True
        if motion_executed and isinstance(turn.get("action_lidar_evidence"), dict):
            evidence = turn["action_lidar_evidence"]
            self._marvin_last_action_lidar_evidence = (
                evidence.get("producer_session"), evidence.get("acquisition_sequence"))
        return dict(
            base,
            ok=motion_executed and stop_ok,
            motion_executed=motion_executed,
            actions_executed=1,
            turn_result=turn,
            stop_result=stop_result,
            interrupted=self._marvin_bridge_lidar_interruption(turn) is not None,
            source_stamp_consumed=source_frame_stamp_ns in consumed,
            full_step_completed=motion_executed and stop_ok,
            reason=(
                "marvin_alignment_turn_complete" if motion_executed and stop_ok
                else turn["reason"] if stop_ok and (turn.get("pre_dispatch_refusal") is not None
                    or turn.get("bridge_pre_start_refusal") is not None)
                    and turn.get("transport_attempted") is False and turn.get("delivery_uncertain") is False
                else "marvin_alignment_turn_or_stop_failed"
            ),
        )

    def execute_single_marvin_approach(
        self, *, linear_speed, duration, source_frame_stamp_ns,
    ):
        return self._dispatch_marvin_observation_action(
            self._execute_single_marvin_approach, linear_speed=linear_speed,
            duration=duration, source_frame_stamp_ns=source_frame_stamp_ns,
        )

    def _execute_single_marvin_approach(self, *, linear_speed, duration, source_frame_stamp_ns,
                                       dispatch_guard, local_detour_context=None):
        """Execute one current-observation-bound guarded Marvin forward step."""
        base = {"ok": False, "action": "single_marvin_approach_step",
                "execution_authorized": False, "motion_executed": False,
                "actions_executed": 0, "linear_speed": None, "duration": None,
                "source_frame_stamp_ns": None, "producer_session": None, "approach_result": None,
                "stop_result": None, "reason": None}
        if not _bounded_alignment_number(linear_speed, maximum=FIND_MARVIN_FORWARD_SPEED_MPS):
            return dict(base, reason="marvin_approach_linear_speed_invalid")
        if not _bounded_alignment_number(duration, maximum=FIND_MARVIN_FORWARD_MAX_SECONDS):
            return dict(base, reason="marvin_approach_duration_invalid")
        if float(linear_speed) != FIND_MARVIN_FORWARD_SPEED_MPS or not 0 < float(duration) <= FIND_MARVIN_FORWARD_MAX_SECONDS:
            return dict(base, reason="marvin_approach_parameters_not_calibrated")
        if (
            not isinstance(source_frame_stamp_ns, int)
            or isinstance(source_frame_stamp_ns, bool)
            or source_frame_stamp_ns < 0
        ):
            return dict(base, reason="marvin_approach_source_frame_stamp_invalid")
        base.update(
            linear_speed=float(linear_speed), duration=float(duration),
            source_frame_stamp_ns=source_frame_stamp_ns,
        )
        bypass_mode = local_detour_context is not None
        if bypass_mode and (not isinstance(local_detour_context, dict)
                or local_detour_context.get("selected_action_type") != "BYPASS_FORWARD"
                or not self._marvin_detour_owner_is_current()):
            return dict(base, reason="marvin_local_bypass_ownership_invalid")
        if self.running is not True:
            return dict(base, reason="marvin_approach_runtime_not_running")
        if bypass_mode:
            zero = self._marvin_bridge_ready_and_stopped()
            if zero.get("ok") is not True or zero.get("status") != "READY":
                return dict(base, reason="marvin_local_bypass_bridge_not_stopped")
        behavior = getattr(self, "behavior_manager", None)
        approach = getattr(behavior, "execute_single_marvin_approach_step", None)
        robot = getattr(behavior, "robot", None)
        stop = getattr(robot, "stop", None)
        if not callable(approach) or not callable(stop):
            return dict(base, reason="marvin_approach_primitive_unavailable")
        worker = getattr(self, "lidar_worker", None)
        session = getattr(worker, "session", None)
        if worker is None or worker.running is not True or not isinstance(session, str) or not session:
            return dict(base, reason="marvin_approach_lidar_session_unavailable")
        base["producer_session"] = session
        get_lidar = getattr(getattr(self, "world_model", None), "get_lidar_obstacles", None)
        if not callable(get_lidar):
            return dict(base, reason="marvin_approach_lidar_read_unavailable")
        try:
            lidar = get_lidar(expected_session=session)
        except Exception as exc:
            return dict(base, reason="marvin_approach_lidar_read_failed", error=str(exc))
        def refuse_currentness(sample, stage, **extra):
            # Negative provenance only; no primitive, client or stamp consumption.
            original = sample
            sample = sample if isinstance(sample, dict) else {}
            with self._state_lock:
                consumed = source_frame_stamp_ns in self._marvin_alignment_consumed_source_frame_stamps
            return dict(base, reason="marvin_approach_lidar_not_current", lidar=original,
                transport_attempted=False, delivery_resolved=True, source_stamp_consumed=consumed,
                initial_currentness_refusal={"stage": stage,
                    "source_frame_stamp_ns": source_frame_stamp_ns,
                    "source_stamp_consumed": consumed, "transport_attempted": False,
                    "delivery_resolved": True, "producer_session": session,
                    "acquisition_sequence": sample.get("acquisition_sequence") if type(sample.get("acquisition_sequence")) is int else None,
                    "lidar_reason": sample.get("reason")[:128] if isinstance(sample.get("reason"), str) else None}, **extra)
        if not _marvin_alignment_lidar_is_current(lidar, session):
            return refuse_currentness(lidar, "INITIAL_APPROACH_CURRENTNESS")
        with self._state_lock:
            consumed = self._marvin_alignment_consumed_source_frame_stamps
            if source_frame_stamp_ns in consumed:
                return dict(base, reason="marvin_approach_observation_already_consumed")
            observation = self._marvin_alignment_observation
            tracker = (
                observation.get("opencv_tracker")
                if isinstance(observation, dict) else None
            )
            strict_observation = bool(
                isinstance(observation, dict)
                and observation.get("source_frame_stamp_ns") == source_frame_stamp_ns
                and observation.get("identity_confirmed") is True
                and (
                    observation.get("identity_source")
                    in {"gemini_marvin_candidate_selection", TAG_SOURCE}
                    and (observation.get("identity_source") != TAG_SOURCE or tag_identity_valid(observation))
                    or (
                        observation.get("identity_source")
                        == "marvin_locked_tracker_continuity"
                        and BehaviorManager._marvin_v2_locked_tracker_source_is_valid(observation, tracker)
                    )
                )
                and observation.get("controller_state") == VISUAL_READY_TO_APPROACH
                and observation.get("controller_decision") == ("AVOID" if bypass_mode else "FORWARD")
                and isinstance(tracker, dict)
                and tracker.get("active") is True
                and tracker.get("matched") is True
                and isinstance(tracker.get("quality"), (int, float))
                and not isinstance(tracker.get("quality"), bool)
                and isinstance(tracker.get("threshold"), (int, float))
                and not isinstance(tracker.get("threshold"), bool)
                and math.isfinite(tracker["quality"])
                and math.isfinite(tracker["threshold"])
                and tracker.get("quality") >= max(.80, tracker.get("threshold"))
                and tracker.get("source_frame_stamp_ns") == source_frame_stamp_ns
                and isinstance(tracker.get("bbox"), dict)
            )
            if not strict_observation:
                return dict(base, reason="marvin_approach_observation_not_authorized")
            if not dispatch_guard():
                self._reset_marvin_alignment_consensus()
                return dict(base, reason="marvin_motion_observation_stale_or_preempted")
            observed_standoff = observation.get("target_standoff")
            if (not isinstance(observed_standoff, dict)
                    or observed_standoff.get("ok") is not True
                    or observed_standoff.get("authority") != "visual_tracking"
                    or observed_standoff.get("arrived_at_marvin") is not False):
                return dict(base, reason="marvin_approach_visual_observation_not_authorized")
            # Recompute independent collision geometry on the current scan.
            clearance_evidence = {}
            standoff = self._marvin_v2_motion_clearance(tracker, lidar, maximum_duration=duration, refusal_evidence=clearance_evidence)
            if standoff.get("ok") is not True or standoff.get("arrived_at_marvin") is True:
                if (standoff.get("reason") in {"stale", "find_marvin_lidar_not_current"}
                        and clearance_evidence.get("reason") == "stale"):
                    clearance_evidence["gate"] = "marvin_clearance.approach_wrapper." + clearance_evidence["gate"].rsplit(".", 1)[-1]
                    expired = copy.deepcopy(lidar)
                    expired.update(available=False, valid=False, reason="stale",
                        effective_age_seconds=clearance_evidence["effective_age_seconds"])
                    return refuse_currentness(expired, "APPROACH_CLEARANCE_CURRENTNESS",
                        forwarded=False, pre_dispatch_refusal=copy.deepcopy(clearance_evidence), target_standoff=standoff)
                return dict(base, reason="marvin_approach_collision_geometry_veto", target_standoff=standoff)
            if not bypass_mode and (standoff.get("direct_path_blocked") is True
                    or standoff.get("route_to_marvin_obstructed") is True):
                return dict(base, reason="marvin_approach_collision_jit_veto",
                    source_stamp_consumed=False,full_step_completed=False,
                    pre_transport_jit_veto=pre_transport_jit_veto_evidence(lidar,standoff))
            selection = None

            def validate_bypass(sample):
                with self._state_lock:
                    current_observation = self._marvin_alignment_observation or {}
                    current_tracker = current_observation.get("opencv_tracker") or {}
                    if (not dispatch_guard()
                            or current_observation.get("source_frame_stamp_ns") != source_frame_stamp_ns
                            or current_observation.get("identity_confirmed") is not True
                            or current_tracker.get("active") is not True
                            or current_tracker.get("matched") is not True
                            or current_tracker.get("source_frame_stamp_ns") != source_frame_stamp_ns
                            or type(current_tracker.get("quality")) not in (int, float)
                            or type(current_tracker.get("threshold")) not in (int, float)
                            or not math.isfinite(current_tracker["quality"])
                            or not math.isfinite(current_tracker["threshold"])
                            or current_tracker["quality"] < max(.80, current_tracker["threshold"])):
                        return {"accepted": False}
                association = self._marvin_v2_motion_clearance(tracker, sample, current_action_jit=True, maximum_duration=effective_duration)
                if association.get("ok") is not True or association.get("arrived_at_marvin"):
                    return {"accepted": False}
                selected = self._select_marvin_detour_for_context(sample, association, local_detour_context, expected_session=session,
                    allow_strafe=local_detour_context["allow_strafe"],
                    remaining_avoidance_actions=local_detour_context.get("remaining_avoidance_actions", self.MAX_LOCAL_AVOIDANCE_ACTIONS))
                accepted = (selected.get("action_type") == "BYPASS_FORWARD"
                    and selected.get("direction") == local_detour_context["selected_direction"]
                    and (selected.get("local_bypass") or {}).get("bypass_forward_permitted") is True)
                if accepted:
                    self._marvin_last_action_lidar_evidence = (session, sample["acquisition_sequence"])
                return dict(selected, accepted=accepted, target_association=association)

            if bypass_mode:
                selection = validate_bypass(lidar)
                if not selection.get("accepted"):
                    return dict(base, reason="marvin_local_bypass_jit_veto", local_detour=selection,
                        pre_transport_jit_veto=pre_transport_jit_veto_evidence(lidar, selection.get("target_association")))
                effective_duration = min(float(duration), standoff.get("forward_duration", float(duration)))
                base.update(action_type="BYPASS_FORWARD", direction=selection["direction"], local_detour=selection)
            else:
                effective_duration = min(float(duration), standoff.get("forward_duration", float(duration)))
            base.update(requested_duration=float(duration), duration=effective_duration,
                        target_standoff=standoff)
            # As with a turn, consume immediately before the guarded dispatch.
            # An HTTP retry must never duplicate a possible forward movement.
            consumed.add(source_frame_stamp_ns)
            self._marvin_alignment_geometry_history = []
            self._marvin_alignment_consensus = []
            self._marvin_last_action_lidar_evidence = (session, standoff["acquisition_sequence"])
        mark_action = getattr(behavior, "mark_strict_v2_action_dispatched", None)
        if callable(mark_action) and mark_action(source_frame_stamp_ns, "forward") is not True:
            return dict(base, reason="marvin_approach_tracker_episode_not_current")
        base["execution_authorized"] = True
        try:
            approach_result = approach(expected_lidar_session=session,
                                       linear_speed=float(linear_speed), duration=effective_duration,
                                       target_tracker=None,
                                       **({"local_selection_validator": validate_bypass,
                                           "planning_lidar_sequence": local_detour_context.get(
                                               "planning_lidar_sequence", lidar["acquisition_sequence"]),
                                           "requested_direction": local_detour_context["selected_direction"]}
                                           if bypass_mode else {}),
                                       dispatch_guard=dispatch_guard)
        except Exception as exc:
            approach_result = {"ok": False, "motion_executed": False, "error": str(exc)}
        try:
            stop_result = stop()
        except Exception as exc:
            stop_result = {"ok": False, "error": str(exc), "error_type": type(exc).__name__}
        moved = bool(isinstance(approach_result, dict) and approach_result.get("motion_executed") is True)
        evidence = (approach_result or {}).get("action_lidar_evidence") or {}
        if moved and evidence.get("producer_session") == session and type(evidence.get("acquisition_sequence")) is int:
            self._marvin_last_action_lidar_evidence = (session, evidence["acquisition_sequence"])
        if isinstance(approach_result, dict):
            latest_standoff = approach_result.get("target_standoff")
            if isinstance(latest_standoff, dict) and latest_standoff.get("ok") is True:
                with self._state_lock:
                    self._marvin_last_action_lidar_evidence = (session, latest_standoff["acquisition_sequence"])
        stop_ok = isinstance(stop_result, dict) and stop_result.get("ok") is True
        if bypass_mode:
            zero = self._marvin_bridge_ready_and_stopped()
            stop_ok = stop_ok and zero.get("ok") is True and zero.get("status") == "READY"
            base.update(bridge_after_stop=zero, bridge_stop_confirmed=stop_ok,
                local_detour=approach_result.get("local_detour") or selection)
        forward = (approach_result or {}).get("forward_result") or {}
        interrupted = (forward.get("bounded_forward_invalidated") is True
            or self._marvin_bridge_lidar_interruption(forward) is not None)
        return dict(base, ok=moved and stop_ok, motion_executed=moved, actions_executed=int(moved),
                    interrupted=interrupted, interruption_reason=forward.get("reason") if interrupted else None,
                    source_stamp_consumed=source_frame_stamp_ns in consumed,
                    full_step_completed=moved and stop_ok,
                    actual_confirmed_run_duration_seconds=None,
                    approach_result=approach_result, stop_result=stop_result,
                    **({"dispatch_guard_rejection": approach_result["dispatch_guard_rejection"]}
                        if "dispatch_guard_rejection" in approach_result else {}),
                    **({"pre_transport_jit_veto": approach_result["pre_transport_jit_veto"]}
                        if "pre_transport_jit_veto" in approach_result else {}),
                    reason=("marvin_approach_step_complete" if moved and stop_ok else
                            (approach_result.get("reason", "marvin_approach_step_failed")
                             if isinstance(approach_result, dict) else "marvin_approach_step_failed")))

    def confirm_find_marvin_identity(self, *, confirm=False):
        """Explicitly confirm one fresh Marvin Preview without motion."""
        if confirm is not True:
            return {
                "ok": False,
                "confirmed": False,
                "reason": "explicit_identity_confirmation_required",
                "motion_executed": False,
            }
        confirmer = getattr(
            self.behavior_manager,
            "confirm_marvin_identity_from_preview",
            None,
        )
        if not callable(confirmer):
            return {
                "ok": False,
                "confirmed": False,
                "reason": "marvin_identity_confirmation_unavailable",
                "motion_executed": False,
            }
        try:
            result = confirmer()
        except Exception as exc:
            return {
                "ok": False,
                "confirmed": False,
                "reason": "marvin_identity_confirmation_exception",
                "error": str(exc),
                "error_type": type(exc).__name__,
                "motion_executed": False,
            }
        if not isinstance(result, dict):
            return {
                "ok": False,
                "confirmed": False,
                "reason": "marvin_identity_confirmation_result_malformed",
                "motion_executed": False,
            }
        if result.get("motion_executed") is not False:
            return {
                "ok": False,
                "confirmed": False,
                "reason": "identity_confirmation_motion_invariant_failed",
                "motion_executed": False,
            }
        return result

    def _stop_lidar(self):
        with self._lidar_lifecycle_lock:
            if self._lidar_stopped:
                return
            self._lidar_stopped = True
            if self.lidar_worker is not None:
                try:
                    self.lidar_worker.stop()
                except Exception as exc:
                    self._lidar_error = str(exc)

    def _lidar_status(self):
        worker = self.lidar_worker
        session = worker.session if worker is not None else None
        state = self.world_model.get_lidar_obstacles(expected_session=session)
        running = bool(worker is not None and worker.running)
        if self._lidar_error or not running:
            state.update(available=False, valid=False)
            if state.get("reason") == "fresh":
                state["reason"] = "worker_not_running"
        geometry = state.get("local_motion_geometry")
        geometry_sectors = (
            geometry.get("sectors") if isinstance(geometry, dict) else None
        )
        required_sectors_valid = bool(
            isinstance(geometry, dict)
            and geometry.get("valid") is True
            and isinstance(geometry_sectors, dict)
            and all(
                isinstance(geometry_sectors.get(name), dict)
                and geometry_sectors[name].get("valid_sample_count", 0)
                >= MINIMUM_VALID_SAMPLES_PER_REQUIRED_SECTOR
                for name, _, _ in OCTANT_SECTORS
            )
        )
        return {
            "running": running,
            "producer_session": session,
            "session_matches": bool(
                session and state.get("producer_session") == session
            ),
            "acquisition_sequence": worker.sequence if worker is not None else 0,
            "available": state.get("available", False),
            "valid": state.get("valid", False),
            "reason": state.get("reason"),
            "effective_age_seconds": state.get("effective_age_seconds"),
            "local_motion_geometry_valid": bool(
                isinstance(geometry, dict) and geometry.get("valid") is True
            ),
            "required_sectors_valid": required_sectors_valid,
            "front_state": (
                state.get("sectors", {}).get("front", {}).get("state", "UNKNOWN")
                if state.get("valid") else "UNKNOWN"
            ),
            "last_error": self._lidar_error or (worker.last_error if worker is not None else None),
        }

    def get_find_marvin_admission_snapshot(self, *, refresh_lidar=False, timeout=None):
        """Return one read-only, coherent safety/status view for Find Marvin.

        The forward-interlock health portion is evaluated against the exact
        LiDAR state copied for this snapshot. Its cached monitor result is
        included separately for diagnostics, but is not substituted for the
        current sample.
        """
        refresh_pool = None
        refresh_work = None
        if refresh_lidar and self.lidar_worker is not None:
            # Independent GET-only observations: do not age a newly acquired
            # scan while waiting to start the native status request. A refresh
            # joins an existing intake instead of queuing a duplicate behind it.
            refresh_pool = ThreadPoolExecutor(max_workers=1)
            refresh_work = refresh_pool.submit(self.lidar_worker.run_once, coalesce=True)
        bridge_status = None
        bridge_error = None
        requested_at = time.monotonic()
        bridge_status_reader = getattr(self.robot_client, "find_marvin_status", None)
        if callable(bridge_status_reader):
            try:
                bridge_status = bridge_status_reader() if timeout is None else bridge_status_reader(timeout=timeout)
                if isinstance(bridge_status, dict):
                    bridge_status = dict(bridge_status,
                        controller_status_round_trip_seconds=time.monotonic()-requested_at)
            except Exception as exc:
                bridge_error = f"{type(exc).__name__}: {exc}"
        else:
            bridge_error = "robot_bridge_status_unavailable"

        if refresh_work is not None:
            try:
                refresh_work.result()
            finally:
                refresh_pool.shutdown(wait=True)
        # Preserve the measured status GET RTT. Native sample residence is
        # evaluated separately after any concurrent LiDAR wait.
        with self._state_lock:
            worker = self.lidar_worker
            expected_session = worker.session if worker is not None else None
            try:
                lidar_state = self.world_model.get_lidar_obstacles(
                    expected_session=expected_session,
                )
            except Exception as exc:
                lidar_state = unavailable_state(
                    "world_model_read_error", expected_session,
                    getattr(worker, "sequence", 0),
                )
                lidar_state["worker_error"] = f"{type(exc).__name__}: {exc}"

            worker_running = bool(worker is not None and worker.running)
            worker_error = (
                self._lidar_error
                or getattr(worker, "last_error", None)
                or lidar_state.get("worker_error")
            )
            if worker_error or not worker_running:
                lidar_state.update(available=False, valid=False)
                if lidar_state.get("reason") == "fresh":
                    lidar_state["reason"] = "worker_not_running"

            geometry = lidar_state.get("local_motion_geometry")
            geometry_sectors = (
                geometry.get("sectors") if isinstance(geometry, dict) else None
            )
            required_sectors_valid = bool(
                isinstance(geometry, dict)
                and geometry.get("valid") is True
                and isinstance(geometry_sectors, dict)
                and all(
                    isinstance(geometry_sectors.get(name), dict)
                    and geometry_sectors[name].get("valid_sample_count", 0)
                    >= MINIMUM_VALID_SAMPLES_PER_REQUIRED_SECTOR
                    for name, _, _ in OCTANT_SECTORS
                )
            )
            sectors = lidar_state.get("sectors")
            front = sectors.get("front") if isinstance(sectors, dict) else None
            front_state = (
                front.get("state", "UNKNOWN")
                if lidar_state.get("valid") is True and isinstance(front, dict)
                else "UNKNOWN"
            )
            lidar = {
                "running": worker_running,
                "available": lidar_state.get("available", False),
                "valid": lidar_state.get("valid", False),
                "reason": lidar_state.get("reason"),
                "age_seconds": lidar_state.get("effective_age_seconds"),
                "acquisition_sequence": lidar_state.get(
                    "acquisition_sequence", getattr(worker, "sequence", None),
                ),
                "producer_session": lidar_state.get("producer_session"),
                "expected_session": expected_session,
                "session_matches": bool(
                    expected_session
                    and lidar_state.get("producer_session") == expected_session
                ),
                "worker_error": worker_error,
                "front_state": front_state,
                "local_motion_geometry_valid": bool(
                    isinstance(geometry, dict) and geometry.get("valid") is True
                ),
                "required_sectors_valid": required_sectors_valid,
                "bridge_scan_identity": copy.deepcopy(lidar_state.get("bridge_scan_identity")),
                "request_latency_seconds": lidar_state.get("request_latency_seconds"),
                "source_stamp_seconds": (lidar_state.get("source") or {}).get("stamp_seconds"),
            }

            cached_interlock = (
                self.forward_interlock.status()
                if self.forward_interlock is not None
                else {"configured": False, "reason": "not_configured"}
            )
            interlock_session = cached_interlock.get("producer_session")
            interlock_session_matches = bool(
                expected_session
                and interlock_session == expected_session
                and lidar.get("session_matches") is True
            )
            lidar_allows_forward = False
            lidar_interlock_reason = "missing_lidar_state"
            if expected_session:
                lidar_allows_forward, lidar_interlock_reason = evaluate_lidar_state(
                    lidar_state, expected_session,
                )
            interlock_operational = bool(
                cached_interlock.get("configured") is True
                and cached_interlock.get("monitor_running") is True
                and interlock_session_matches
            )
            forward_permitted = interlock_operational and lidar_allows_forward
            if cached_interlock.get("configured") is not True:
                interlock_reason = "not_configured"
            elif cached_interlock.get("monitor_running") is not True:
                interlock_reason = "monitor_not_running"
            elif not interlock_session_matches:
                interlock_reason = "producer_session_mismatch"
            else:
                interlock_reason = lidar_interlock_reason
            interlock = {
                "configured": cached_interlock.get("configured") is True,
                "monitor_running": cached_interlock.get("monitor_running") is True,
                "age_seconds": lidar.get("age_seconds"),
                "reason": interlock_reason,
                "front_state": front_state,
                "forward_permitted": forward_permitted,
                "producer_session": interlock_session,
                "session_matches": interlock_session_matches,
                "active_forward": cached_interlock.get("active_forward"),
                "pending_forward": cached_interlock.get("pending_forward"),
                "monitor_reported_reason": cached_interlock.get("reason"),
                "monitor_reported_age_seconds": cached_interlock.get(
                    "effective_age_seconds"
                ),
                "monitor_reported_forward_permitted": cached_interlock.get(
                    "forward_permitted"
                ),
                "monitor_inhibited": cached_interlock.get("inhibited"),
                "last_stop_error": cached_interlock.get("last_stop_error"),
            }

            manager = self.mission_manager
            active = manager.get_active_mission()
            active_mission = active.to_dict() if active is not None else None
            queue = manager.get_queue()
            runtime_snapshot = {
                "running": self.running is True,
                "state": self.world_model.robot_state.get(
                    "runtime_state", "UNKNOWN",
                ),
                "last_error": self.last_error,
                "active_mission": active_mission,
                "queue": queue,
                "queue_count": len(queue),
            }
            bridge = bridge_status if isinstance(bridge_status, dict) else {}
            motion_value = bridge.get("motion")
            motion = motion_value if isinstance(motion_value, dict) else {}
            bridge_snapshot = {
                "connected": bridge.get("ok") is True,
                "status": bridge.get("status"),
                "ros_ready": bridge.get("ros_ready"),
                "linear_x": motion.get("linear_x"),
                "angular_z": motion.get("angular_z"),
                "streaming": motion.get("streaming"),
                "error": bridge_error or bridge.get("ros_error") or bridge.get("error"),
            }
            snapshot = {
                "ok": True,
                "evaluation_timestamp": datetime.now(timezone.utc).isoformat(),
                "runtime": runtime_snapshot,
                "lidar": lidar,
                "forward_interlock": interlock,
                "bridge": bridge_snapshot,
            }
            snapshot["robot_binding_status"] = {key: bridge.get(key) for key in
                ("robot_id", "motion_admission")}
            snapshot["reasons"] = self._find_marvin_admission_reasons(snapshot)
            snapshot["admission_ready"] = not snapshot["reasons"]
            # AprilTag admission retains command/STOP readiness. Local HTTP
            # LiDAR diagnostics are not an additional native collision gate.
            camera_reasons = self._find_marvin_admission_reasons(snapshot, camera_only=True)
            if cached_interlock.get("bounded_active_lidar_owner") != "robot_bridge":
                camera_reasons.append("native bounded collision guard unavailable")
            native_evaluation = dict(bridge)
            stationary_diagnostics = {}
            stationary = self._marvin_interruption_stationary(native_evaluation, bridge.get("guarded_controller") or {},
                    interlock_status=cached_interlock, diagnostics=stationary_diagnostics)
            snapshot["native_stationary"] = dict(ok=bool(stationary),
                status_observation=copy.deepcopy(bridge.get("_find_marvin_status_observation")),
                observed_status=copy.deepcopy(bridge),
                guarded_controller=copy.deepcopy(bridge.get("guarded_controller") or {}),
                controller_status_round_trip_seconds=native_evaluation.get("controller_status_round_trip_seconds"),
                diagnostics=stationary_diagnostics)
            if not stationary:
                camera_reasons.append("native stationary ownership unverified")
            snapshot["apriltag_admission"] = {"admission_ready": not camera_reasons, "reasons": camera_reasons}
            return snapshot

    @staticmethod
    def _find_marvin_admission_reasons(snapshot, *, camera_only=False):
        """Fail-closed Find Marvin admission rules over one snapshot."""
        runtime = snapshot.get("runtime", {})
        lidar = snapshot.get("lidar", {})
        interlock = snapshot.get("forward_interlock", {})
        bridge = snapshot.get("bridge", {})
        reasons = []

        def stopped_number(value):
            return bool(
                isinstance(value, (int, float))
                and not isinstance(value, bool)
                and math.isfinite(value)
                and value == 0
            )

        requirements = (
            (runtime.get("running") is True, "runtime is not running"),
            (runtime.get("state") == "IDLE", "runtime is not IDLE"),
            (runtime.get("active_mission") is None, "another mission is active"),
            (runtime.get("queue_count") == 0, "mission queue is not empty"),
            (runtime.get("last_error") is None, "runtime reports an error"),
        ) + (() if camera_only else (
            (lidar.get("running") is True, "LiDAR worker is not running"),
            (lidar.get("available") is True, "LiDAR is unavailable"),
            (lidar.get("valid") is True, "LiDAR is invalid"),
            (lidar.get("reason") == "fresh", "LiDAR is not fresh"),
            (lidar.get("front_state") in {"CLEAR", "CAUTION", "BLOCKED"}, "LiDAR front sector is unavailable"),
            (lidar.get("session_matches") is True, "LiDAR producer session does not match"),
            (lidar.get("local_motion_geometry_valid") is True, "LiDAR local geometry is invalid"),
            (lidar.get("required_sectors_valid") is True, "LiDAR required sectors are incomplete"),
        )) + (
            (interlock.get("configured") is True, "forward interlock is not configured"),
            (interlock.get("monitor_running") is True, "forward interlock monitor is not running"),
        ) + (() if camera_only else (
            (interlock.get("forward_permitted") is True, "forward motion is not permitted"),
            (interlock.get("reason") == "fresh_clear", "forward interlock is not fresh_clear"),
            (interlock.get("session_matches") is True, "forward interlock LiDAR session does not match"),
        )) + (
            (interlock.get("active_forward") is False, "forward motion is active"),
            (interlock.get("pending_forward") is False, "forward motion is pending"),
            (interlock.get("last_stop_error") is None, "forward interlock STOP failed"),
            (bridge.get("connected") is True, "Robot Bridge status unavailable"),
            (bridge.get("status") == "READY", "Robot Bridge is not READY"),
            (bridge.get("ros_ready") is True, "Robot Bridge ROS is not ready"),
            (stopped_number(bridge.get("linear_x")), "Robot Bridge linear motion is not zero"),
            (stopped_number(bridge.get("angular_z")), "Robot Bridge angular motion is not zero"),
            (bridge.get("streaming") is False, "Robot Bridge streaming motion is active"),
        )
        reasons.extend(reason for passed, reason in requirements if not passed)
        return reasons

    def find_marvin_fleet(self):
        with self._state_lock:
            if self._find_marvin_fleet is None:
                from cooperative_find_marvin import FindMarvinFleet
                self._find_marvin_fleet = FindMarvinFleet(self)
            return self._find_marvin_fleet

    def submit_text(self, user_text: str):
        """
        Convert natural-language text into an intent and submit its mission.

        This method preserves the existing provider-based cognitive pipeline.
        """
        command = str(user_text or "").strip()

        if not command:
            raise ValueError("Command text cannot be empty.")

        intent = self.provider.get_intent(command)
        mission = self.submit_intent(intent)

        return {
            "command": command,
            "intent": intent,
            "mission": mission.to_dict(),
        }

    def submit_intent(self, intent: Dict[str, Any]):
        """
        Submit a parsed intent to the persistent MissionManager.

        STOP is handled as an immediate runtime-level preemption. It cancels
        the active mission, clears queued missions, commands the Robot Bridge
        to stop, and prevents an in-flight behavior cycle from restoring the
        previous mission state.
        """
        if not isinstance(intent, dict):
            raise TypeError("Intent must be a dictionary.")

        intent_name = str(
            intent.get("intent", "UNKNOWN")
        ).strip().upper()

        with self._state_lock:
            fleet = getattr(self, "_find_marvin_fleet", None)
            if intent_name != "STOP" and fleet is not None and any(fleet.stop_pending.values()):
                raise ValueError("native_stop_acknowledgment_pending")
            if intent_name != "STOP" and getattr(self, "_marvin_live_proof_owner", None) is not None:
                raise ValueError("marvin_live_proof_owns_runtime")
            self._invalidate_marvin_live_proof("stop_intent" if intent_name == "STOP" else "normal_mission_submission")
            if intent_name == "STOP":
                affected=self.mission_manager.get_active_mission()
                scope=getattr(affected,'robot_id',None)or 'mayday'
                self._stationary_recovery_pending=getattr(self,'_stationary_recovery_pending',set())|set(
                    ('mayday','jackie')if scope=='both'else(scope,))
                self._control_generation += 1
                fleet = getattr(self, "_find_marvin_fleet", None)
                if fleet is not None:
                    fleet.invalidate()
                    active_scope = self.mission_manager.get_active_mission()
                    if getattr(active_scope, "mission_type", None) == "FIND_MARVIN_FLEET":
                        fleet.dispatch_stop(active_scope.robot_id)
                self._reset_marvin_alignment_consensus()

                mission = self.mission_manager.handle_intent(
                    intent
                )

                try:
                    robot_result = self.robot_client.stop()

                    stop_ok = bool(
                        robot_result.get("ok")
                    )

                    stop_error = None

                except Exception as exc:
                    robot_result = {
                        "ok": False,
                        "error": str(exc),
                    }

                    stop_ok = False
                    stop_error = str(exc)

                self.last_result = {
                    "ok": stop_ok,
                    "executed": True,
                    "completed": True,
                    "behavior": "STOP",
                    "state": "STOPPED",
                    "reason": (
                        "Robot stop command sent and all "
                        "missions were cancelled."
                    ),
                    "robot_result": robot_result,
                }

                self.last_error = stop_error
                self._recoverable_stop_error_generation=self._control_generation if stop_error else None
                self.tracking_state = empty_tracking_state(
                    state="STOPPED",
                )
                self._last_runtime_state = "STOPPED"

                self.world_model.update_robot_state(
                    runtime_state="STOPPED",
                    mission=None,
                    mission_queue=[],
                    last_behavior_result=self.last_result,
                    last_cancelled_mission=mission.to_dict(),
                )

                return mission

            admitted_at = time.monotonic()
            mission = self.mission_manager.handle_intent(
                intent
            )
            if (self._is_normal_marvin_find_mission(mission)
                    and getattr(mission, "marvin_target_mode", "gemini") == "apriltag"
                    and not hasattr(mission, "_marvin_apriltag_admitted_monotonic_seconds")):
                # Runtime-only anchor: not supplied by a request or wall clock.
                mission._marvin_apriltag_admitted_monotonic_seconds = admitted_at

            self.world_model.update_robot_state(
                runtime_state="MISSION_ACCEPTED",
                mission=mission.to_dict(),
                mission_queue=self.mission_manager.get_queue(),
            )

            return mission

    def stationary_recovery_permit(self, scope):
        import re
        if (not isinstance(scope,dict) or set(scope)!={'robot_id','controller_session','bridge_epoch','request_id'}
                or scope['robot_id'] not in ('mayday','jackie')
                or not all(isinstance(scope[k],str) and re.fullmatch(r'[A-Za-z0-9_-]{1,64}',scope[k])
                    for k in ('controller_session','bridge_epoch'))
                or not isinstance(scope['request_id'],str) or not re.fullmatch(r'[a-f0-9]{32}',scope['request_id'])):
            return dict(ok=False,reason='recovery_scope_invalid')
        with self._state_lock:
            fleet=getattr(self,'_find_marvin_fleet',None)
            run = getattr(fleet, 'job', None)
            ticket = getattr(run, 'bounded_failure_recovery', None)
            if ticket is not None and scope['robot_id'] == ticket['robot_id']:
                completion = ticket['completion']
                certificate = completion.stopped_heartbeat_failure()
                if (certificate == ticket['certificate'] and run.pause_requested is not None
                        and run.follower == scope['robot_id'] and run.current(scope['robot_id'], 'join')
                        and run.children.get((scope['robot_id'], 'join')) is completion.mission
                        and fleet.cooperative_authorization_current(run.parent) and run.ownership_confirmed()
                        and all(scope[k] == certificate[k] for k in ('controller_session', 'bridge_epoch'))):
                    return dict(ok=True, service='mini_pupper_cognitive_runtime', scope=scope,
                        runtime_idle=False, motion_authority_created=False, mission_authority_created=False,
                        cooperative_stop_recovery=dict(parent_mission_id=run.parent.mission_id,
                            child_mission_id=completion.mission.mission_id,
                            attempt_id=fleet.commissioning.attempt['attempt_id']),
                        reason='paused_cooperative_stopped_action')
            idle=(self.running and self.mission_manager.get_active_mission()is None
                and not self.mission_manager.get_queue() and self._behavior_execution_generation is None
                and self.world_model.robot_state.get('runtime_state')=='IDLE'
                and getattr(self,'_marvin_live_proof_owner',None)is None)
            if fleet is not None:
                idle=idle and fleet.job is None and not any(fleet.stop_pending.values())
                with fleet.commissioning.lock:
                    attempt=fleet.commissioning.attempt or {}
                    idle=idle and attempt.get('status')not in ('RESERVED','RUNNING')
                    remote=getattr(fleet.commissioning,'remote',None)
                    if remote is not None:
                        idle=idle and remote.closed.is_set() and not any(
                            worker is not None and worker.is_alive() for worker in
                            (getattr(remote,'worker',None),getattr(remote,'reader',None)))
            return dict(ok=bool(idle),service='mini_pupper_cognitive_runtime',scope=scope,
                runtime_idle=bool(idle),motion_authority_created=False,mission_authority_created=False,
                reason='terminated_mission_idle' if idle else 'runtime_or_previous_mission_not_idle')

    def _recover_idle_failures(self):
        # Existing scheduler: at most one bounded attempt per affected robot per
        # second. No mission retry, new lease, motion or background executor.
        pending=getattr(self,'_stationary_recovery_pending',set())
        # Keep the existing bounded idle sweep after its first success: either
        # robot may reboot while Runtime stays running. Healthy Bridges need
        # no operation; inhibited starts still require their real SYNC/scoped STOP
        # and Runtime-idle permit. Pending failure evidence is retired below.
        if time.monotonic()<getattr(self,'_next_stationary_recovery',0):return
        with self._state_lock:
            if (not self.running or self.mission_manager.get_active_mission()is not None
                    or self.mission_manager.get_queue() or self._behavior_execution_generation is not None
                    or self.world_model.robot_state.get('runtime_state')!='IDLE'):return
            generation=self._control_generation
            robots=tuple(pending | {'mayday','jackie'})
        self._next_stationary_recovery=time.monotonic()+1.
        fleet=self.find_marvin_fleet()
        for robot in robots:
            context=self if robot=='mayday' else fleet.context(robot)
            client=context.robot_client
            try:
                if robot not in pending:
                    # Discover a later normal boot using the existing idle
                    # scheduler. Other quarantines retain their existing
                    # explicit pending/recovery contract.
                    from robot_bridge.status_observation import SOURCE_SAMPLE_SECONDS, number
                    status=client._request('GET','/status',timeout=1.)
                    native=status.get('guarded_controller')or{}
                    motion=status.get('motion')or{}
                    age=native.get('effective_age_seconds')
                    if not (status.get('ok')is True and status.get('ros_ready')is True
                            and status.get('status')=='MOTION_INHIBITED'
                            and native.get('available')is True and native.get('protocol_version')==1
                            and isinstance(native.get('controller_session'),str)and native['controller_session']
                            and native.get('bridge_epoch')=='' and native.get('generation')==0
                            and native.get('sequence')==0 and native.get('last_operation')==0
                            and native.get('admission_quarantined')is True and native.get('first_failure')is None
                            and number(age)and 0<=age<SOURCE_SAMPLE_SECONDS
                            and native.get('gait_zero')is True
                            and native.get('active')is False and native.get('command_pending')is False
                            and all(native.get(k)==0 and motion.get(k)==0
                                for k in ('linear_x','linear_y','angular_z'))
                            and motion.get('streaming')is False):continue
                    with self._state_lock:
                        if (generation!=self._control_generation or self.mission_manager.get_active_mission()is not None
                                or self.mission_manager.get_queue()):continue
                        pending.add(robot)
                interlock=context.forward_interlock
                fence=interlock.recovery_fence()
                started=time.monotonic()
                response=client._request('POST','/safety/recover',{'robot_id':robot,
                    'verify_stop':interlock.status().get('last_stop_error')is not None},timeout=1.)
                received=time.monotonic()
                with self._state_lock:
                    if (generation!=self._control_generation or self.mission_manager.get_active_mission()is not None
                            or self.mission_manager.get_queue()):continue
                    if response.get('ok')is True and response.get('recovered')is False and interlock.status().get('last_stop_error')is None:
                        pending.discard(robot)
                    elif interlock.accept_stationary_recovery(response,robot=robot,expected_generation=fence,
                            request_seconds=received-started,received_monotonic=received):
                        pending.discard(robot)
                    if (not pending and getattr(self,'_recoverable_stop_error_generation',None)==generation):
                        self.last_error=None
                        self._recoverable_stop_error_generation=None
            except Exception:
                pass  # Keep inhibition/pending evidence; never authorize work.

    def run_once(self):
        """
        Execute one active mission, if available.

        Returns None while idle. Otherwise returns the BehaviorManager result.
        """
        self._recover_idle_failures()
        with self._state_lock:
            if getattr(self, "_marvin_live_proof_owner", None) is not None:
                return None
            mission = self.mission_manager.get_active_mission()
            fleet = getattr(self, "_find_marvin_fleet", None)
            if mission is None and fleet is not None and any(fleet.stop_pending.values()):
                # STOP dispatch/acknowledgment precedes idle-state persistence.
                return None

            if mission is None:
                mission = self.mission_manager.start_next_mission()

            if mission is None:
                self._set_runtime_state("IDLE")
                return None

            mission_id = mission.mission_id
            self._invalidate_marvin_live_proof("normal_mission_execution")
            control_generation = self._control_generation
            self._behavior_execution_generation = control_generation
            self._behavior_execution_thread_id = threading.get_ident()

            self.world_model.update_robot_state(
                runtime_state="EXECUTING",
                mission=mission.to_dict(),
                mission_queue=self.mission_manager.get_queue(),
            )

        execution_error = None

        try:
            if mission.mission_type == "FIND_MARVIN_FLEET":
                result = self.find_marvin_fleet().execute(mission, control_generation)
            elif self._is_normal_marvin_find_mission(mission):
                if getattr(mission, "robot_id", None) == "jackie":
                    result = self.find_marvin_fleet().execute_normal(mission, control_generation)
                elif getattr(mission, "robot_id", None) in (None, "mayday"):
                    result = self._execute_normal_marvin_find_mission(
                        mission,
                        control_generation=control_generation,
                    )
                else:
                    raise ValueError("unknown_robot_mission_binding")
            else:
                result = self.behavior_manager.execute(mission)

            if not isinstance(result, dict):
                raise TypeError(
                    "BehaviorManager.execute() must return a dictionary."
                )

        except Exception as exc:
            result = {
                "ok": False,
                "executed": False,
                "behavior": mission.mission_type,
                "reason": str(exc),
            }

            execution_error = str(exc)

            try:
                if getattr(mission, "robot_id", None) == "jackie":
                    self.find_marvin_fleet().stop_robot("jackie")
                elif (getattr(mission, "robot_id", None) in (None, "mayday")
                        or mission.mission_type == "FIND_MARVIN_FLEET"):
                    self.robot_client.stop()
            except Exception:
                pass

        with self._state_lock:
            if control_generation != self._control_generation:
                # STOP arrived while this bounded behavior was executing.
                # submit_intent(STOP) already cancelled all missions, stopped
                # the robot, and persisted the authoritative stopped state.
                if self._behavior_execution_generation == control_generation:
                    self._behavior_execution_generation = None
                    self._behavior_execution_thread_id = None
                return self.last_result

            if result.get('ok')is not True and (mission.mission_type=='FIND_MARVIN_FLEET' or self._is_normal_marvin_find_mission(mission)):
                affected=('mayday','jackie') if getattr(mission,'robot_id',None)=='both' else (getattr(mission,'robot_id',None) or 'mayday',)
                self._stationary_recovery_pending=getattr(self,'_stationary_recovery_pending',set())|set(affected)
            self.last_result = result
            self.last_error = execution_error
            self._behavior_execution_generation = None
            self._behavior_execution_thread_id = None
            self.tracking_state = build_tracking_state(
                result,
                previous=self.tracking_state,
            )

            if self._is_normal_marvin_find_mission(mission) and result.get("completed") is True:
                # Preserve terminal diagnostics, but the V2 episode is over.
                self.tracking_state["active"] = False

            active = self.mission_manager.get_active_mission()

            if active and active.mission_id == mission_id:
                behavior_completed = result.get("completed")

                # Backward compatibility:
                # Existing bounded behaviors may not include a completed
                # field. Those behaviors still complete after one execution.
                if behavior_completed is None:
                    behavior_completed = True

                if result.get("ok") and behavior_completed:
                    finished_mission = (
                        self.mission_manager.complete_active_mission()
                    )
                    # The mission result/history retain the terminal
                    # outcome; runtime_state describes lifecycle readiness.
                    runtime_state = "MISSION_ACTIVE"

                elif result.get("ok"):
                    # The behavior completed one safe bounded step, but the
                    # mission itself remains active. The persistent runtime
                    # will invoke it again during the next loop cycle.
                    finished_mission = None
                    runtime_state = "MISSION_ACTIVE"

                else:
                    finished_mission = (
                        self.mission_manager.cancel_active_mission(
                            speech=result.get(
                                "reason",
                                "Mission execution failed.",
                            )
                        )
                    )
                    runtime_state = "MISSION_FAILED"
            else:
                finished_mission = mission
                runtime_state = "MISSION_INTERRUPTED"

            next_mission = self.mission_manager.get_active_mission()

            if (
                next_mission is None
                and not self.mission_manager.get_queue()
                and execution_error is None
            ):
                runtime_state = "IDLE"
            elif next_mission is None and self.mission_manager.get_queue():
                # Queued work remains available; do not expose a transient
                # idle window before the existing scheduler starts it.
                runtime_state = "MISSION_ACCEPTED"

            world_updates = {
                "runtime_state": runtime_state,
                "mission": (
                    next_mission.to_dict()
                    if next_mission is not None
                    else None
                ),
                "mission_queue": self.mission_manager.get_queue(),
                "last_behavior_result": result,
                "tracking": self.tracking_state,
            }

            if finished_mission is not None:
                world_updates["last_completed_mission"] = (
                    finished_mission.to_dict()
                )

            self.world_model.update_robot_state(
                **world_updates
            )

        return result

    def run_forever(self):
        """
        Run the persistent mission-processing loop until shutdown.
        """
        self.running = True
        self.started_at = time.time()

        try:
            self.world_model.update_robot_state(
                runtime_state="STARTING",
                cognitive_runtime_running=True,
                mission=self._active_mission_dict(),
                mission_queue=self.mission_manager.get_queue(),
            )

            print("============================================")
            print(" Mini Pupper 2 Cognitive Runtime")
            print("============================================")
            print("State:   RUNNING")
            print("Mode:    Persistent mission processing")
            print("Stop:    Ctrl+C")
            print()

            self._start_lidar()
            self._retain_marvin_diagnostic("start")
            self.marvin_search_yaw.start()
            if self.forward_interlock is not None:
                self.forward_interlock.start()
            while self.running:
                self.run_once()
                time.sleep(self.loop_interval)

        finally:
            self.running = False

            try:
                self.robot_client.stop()
            except Exception:
                pass

            self._stop_lidar()
            self._retain_marvin_diagnostic("stop")
            if self.forward_interlock is not None:
                self.forward_interlock.stop()
            self.marvin_search_yaw.stop()

            self.world_model.update_robot_state(
                runtime_state="STOPPED",
                cognitive_runtime_running=False,
                mission=self._active_mission_dict(),
                mission_queue=self.mission_manager.get_queue(),
            )

            print()
            print("Cognitive runtime stopped.")
            if getattr(self, "_marvin_navigation_shadow_service", None) is not None:
                # Safety/STOP cleanup above remains first; bounded daemon join.
                self._stop_marvin_navigation_shadow(join=True)

    def stop(self):
        """
        Request a clean runtime shutdown.
        """
        self.running = False
        fleet = getattr(self, "_find_marvin_fleet", None)
        if fleet is not None:
            fleet.shutdown()
        self._invalidate_marvin_live_proof("runtime_shutdown")
        self._retain_marvin_diagnostic("stop")
        self._stop_lidar()
        if self.forward_interlock is not None:
            self.forward_interlock.stop()
        self.marvin_search_yaw.stop()

        if getattr(self, "_marvin_navigation_shadow_service", None) is not None:
            self._stop_marvin_navigation_shadow()  # Request only, never join a STOP path.

    def get_status_summary(self):
        """Dashboard view without copying retained history or diagnostics.

        Reporting is read-only. Admission and motion continue to use their
        existing independent evidence paths.
        """
        from runtime_reporting import status_summary, terminal_mission_summary

        with self._state_lock:
            active = self.mission_manager.get_active_mission()
            queue = self.mission_manager.mission_queue
            return status_summary({
                "ok": True,
                "service": "mini_pupper_cognitive_runtime",
                "running": self.running,
                "runtime_state": self.world_model.robot_state.get("runtime_state", "UNKNOWN"),
                "uptime_seconds": max(0.0, time.time() - self.started_at) if self.started_at is not None else None,
                "active_mission": active.to_dict() if active is not None else None,
                "queue": [mission.to_dict() for mission in queue[:20]],
                "queue_count": len(queue),
                "history_count": len(self.mission_manager.mission_history),
                "last_result": self.last_result,
                "last_mission_result": terminal_mission_summary(self.world_model),
                "tracking": self.tracking_state,
                "last_error": self.last_error,
                "navigation_shadow": self._marvin_navigation_shadow_health(),
                "lidar_perception": self._lidar_status(),
                "forward_interlock": self.forward_interlock.status() if self.forward_interlock is not None else {
                    "configured": False, "reason": "not_configured"},
            })

    def get_status(self):
        """
        Return a serializable runtime status snapshot.
        """
        with self._state_lock:
            uptime_seconds = None

            if self.started_at is not None:
                uptime_seconds = max(
                    0.0,
                    time.time() - self.started_at,
                )

            active = self.mission_manager.get_active_mission()

            return {
                "ok": True,
                "service": "mini_pupper_cognitive_runtime",
                "running": self.running,
                "runtime_state": self.world_model.robot_state.get(
                    "runtime_state",
                    "UNKNOWN",
                ),
                "uptime_seconds": uptime_seconds,
                "active_mission": (
                    active.to_dict()
                    if active is not None
                    else None
                ),
                "queue": self.mission_manager.get_queue(),
                "history_count": len(
                    self.mission_manager.mission_history
                ),
                "last_result": self.last_result,
                "marvin_progress_diagnostics": self._retain_marvin_diagnostic("snapshot"),
                "marvin_odometry_diagnostics": self._retain_marvin_diagnostic("odometry_snapshot"),
                "marvin_search_yaw_diagnostics": self._marvin_search_yaw_sample(),
                "tracking": dict(self.tracking_state),
                "last_error": self.last_error,
                "navigation_shadow": self._marvin_navigation_shadow_health(),
                "lidar_perception": self._lidar_status(),
                "forward_interlock": (
                    self.forward_interlock.status()
                    if self.forward_interlock is not None
                    else {"configured": False, "reason": "not_configured"}
                ),
            }

    def _active_mission_dict(self):
        active = self.mission_manager.get_active_mission()

        if active is None:
            return None

        return active.to_dict()

    def _set_runtime_state(self, runtime_state: str):
        """
        Persist runtime state only when it changes.

        This prevents the idle loop from rewriting the World Model four times
        per second.
        """
        if runtime_state == self._last_runtime_state:
            return

        self._last_runtime_state = runtime_state

        self.world_model.update_robot_state(
            runtime_state=runtime_state,
            cognitive_runtime_running=self.running,
            mission=self._active_mission_dict(),
            mission_queue=self.mission_manager.get_queue(),
        )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Run the persistent Mini Pupper 2 cognitive mission runtime."
        )
    )

    parser.add_argument(
        "--once",
        action="store_true",
        help="Process one available mission cycle and exit.",
    )

    parser.add_argument(
        "--status",
        action="store_true",
        help="Print the initial runtime status and exit.",
    )

    args = parser.parse_args()

    runtime = CognitiveRuntime()

    def handle_shutdown(signum, frame):
        del signum
        del frame
        runtime.stop()

    signal.signal(signal.SIGINT, handle_shutdown)
    signal.signal(signal.SIGTERM, handle_shutdown)

    if args.status:
        print(json.dumps(runtime.get_status(), indent=2))
        return

    if args.once:
        result = runtime.run_once()
        print(json.dumps(result, indent=2))
        return

    runtime.run_forever()


if __name__ == "__main__":
    main()
