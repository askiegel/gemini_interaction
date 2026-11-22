"""Identity-bound dashboard facade over existing STOP, voice and mission gates.

No ROS publisher, motion/admission-enable endpoint or mission executor lives here.
Robot-specific missions are routed only through the existing Runtime fleet branch.
"""
import copy
import math
import threading
import time
from concurrent.futures import ThreadPoolExecutor

IDS = ("mayday", "jackie")
NATIVE_EVIDENCE_MAX_AGE_SECONDS = .5  # Application observation; no native deadline changes.


def targets(target):
    if target == "both":
        return IDS
    if target not in IDS:
        raise ValueError("unknown_robot")
    return (target,)


def native_zero(data):
    g = data.get("guarded_controller") or {}
    age = g.get("effective_age_seconds")
    return bool(data.get("ok") is True and g.get("available") is True
        and type(age) in (int, float) and math.isfinite(age) and 0 <= age < NATIVE_EVIDENCE_MAX_AGE_SECONDS
        and g.get("active") is False and g.get("gait_zero") is True
        and g.get("command_pending") is False
        and all(type(g.get(k)) in (int, float) and g[k] == 0
                for k in ("linear_x", "linear_y", "angular_z")))


class DualRobotControls:
    def __init__(self, request, sources, runtime_url, voice_factory, *, clock=time.time):
        self.request, self.sources, self.runtime_url = request, sources, runtime_url
        self.voice_factory, self.clock = voice_factory, clock
        self._lock = threading.RLock()
        self._listen_batch = threading.Lock()
        self.voices, self.last_stop, self.last_listen = {}, {}, {}
        self._voice_creation = {robot: threading.Lock() for robot in IDS}
        self._cancel_generation = {robot: 0 for robot in IDS}

    def _request(self, method, url, payload=None, timeout=3):
        try:
            return self.request(method, url, payload=payload, timeout=timeout)
        except Exception as exc:
            return dict(ok=False, data=None, error_type=type(exc).__name__)

    def voice(self, robot):
        targets(robot)
        with self._voice_creation[robot]:
            with self._lock:
                voice = self.voices.get(robot)
            if voice is None:
                voice = self.voice_factory(robot)  # Never hold the STOP-state lock here.
                with self._lock:
                    self.voices[robot] = voice
            return voice

    def cancel_voice(self, robot):
        with self._lock:
            self._cancel_generation[robot] += 1
            voice = self.voices.get(robot)
        return voice.cancel() if voice is not None else dict(ok=True, no_active_listener=True)

    def _stop_one(self, robot, mayday_stop, shared_runtime_work=None):
        # Cancellation and native STOP dispatch cannot wait for audio or a peer.
        with ThreadPoolExecutor(max_workers=2) as pool:
            native_work = pool.submit(self._request, "POST", self.sources[robot]["bridge_url"] + "/stop", {}, 5)
            runtime_work = shared_runtime_work or pool.submit(self._request, "POST",
                self.runtime_url + "/find-marvin/robots/" + robot + "/stop", {}, 20)
            try:
                audio = self.cancel_voice(robot)
            except Exception as exc:
                audio = dict(ok=False, error_type=type(exc).__name__)
            bridge, runtime = native_work.result(), runtime_work.result()
        response = bridge.get("data") or {}
        proof = response.get("stop_result") or {}
        status_response = self._request("GET", self.sources[robot]["bridge_url"] + "/status")
        status = status_response.get("data") or {}
        g = status.get("guarded_controller") or {}
        identity = status.get("robot_id", robot if robot == "mayday" else None)
        ack = bool(bridge.get("ok") is True and response.get("ok") is True
                   and proof.get("ok") is True and proof.get("controller_gait_zero") is True
                   and g.get("last_request_accepted") is True and g.get("last_operation") == 4)
        zero = status_response.get("ok") is True and native_zero(status) and identity == robot
        # Cancellation acceptance and the Runtime's separate native-proof
        # outcome are distinct. Our own native ACK/fresh zero are still required.
        runtime_ok = (runtime.get("data") or {}).get("accepted") is True
        result = dict(ok=bool(ack and zero and runtime_ok), robot_id=robot,
            action="stop", native_acknowledged=ack, controller_zero=bool(zero),
            runtime_cancelled=runtime_ok, runtime_stop_verified=(runtime.get("data") or {}).get("ok") is True,
            guarded_controller=g,
            motion_admission=status.get("motion_admission", "NOT_REPORTED"),
            robot_bridge=bridge, runtime=runtime, audio_stop=audio, observed_at=self.clock())
        with self._lock:
            self.last_stop[robot] = copy.deepcopy(result)
        return result

    def stop(self, target, mayday_stop):
        selected = targets(target)
        with ThreadPoolExecutor(max_workers=len(selected) + 1) as pool:
            parent = (pool.submit(self._request, "POST",
                self.runtime_url + "/find-marvin/robots/both/stop", {}, 20)
                if target == "both" else None)
            work = {robot: pool.submit(self._stop_one, robot, mayday_stop, parent) for robot in selected}
            result = {}
            for robot, future in work.items():
                try:
                    result[robot] = future.result()
                except Exception as exc:
                    result[robot] = dict(ok=False, robot_id=robot, native_acknowledged=False,
                        controller_zero=False, error_type=type(exc).__name__)
            if parent is not None:
                reply = parent.result()
                if (reply.get("data") or {}).get("accepted") is not True:
                    for item in result.values():
                        item.update(ok=False, runtime_cancelled=False)
        with self._lock:
            self.last_stop.update(copy.deepcopy(result))
        return dict(ok=all(x["ok"] for x in result.values()), action="stop", robots=result)

    def readiness(self):
        # Fleet admission already reads each native controller coherently. Do
        # not repeat two Bridge GETs plus another Mayday admission GET here.
        urls = dict(runtime=self.runtime_url + "/status",
                    fleet=self.runtime_url + "/find-marvin/robots/both/readiness")
        with ThreadPoolExecutor(max_workers=2) as pool:
            work = {key: pool.submit(self._request, "GET", url, None, 6) for key, url in urls.items()}
            replies = {key: future.result() for key, future in work.items()}
        runtime = replies["runtime"].get("data") or {}
        fleet = replies["fleet"].get("data") or {}
        robots = {}
        for robot in IDS:
            entry = (fleet.get("robots") or {}).get(robot) or {}
            snapshot = entry.get("admission_snapshot") or {}
            certificate = snapshot.get("native_stationary") or {}
            bridge = snapshot.get("bridge") or {}
            binding = snapshot.get("robot_binding_status") or {}
            apriltag = snapshot.get("apriltag_admission") or {}
            status = dict(ok=bridge.get("connected") is True, guarded_controller=certificate.get("guarded_controller") or {}, **binding)
            g = status["guarded_controller"]
            online = status["ok"] and bridge.get("ros_ready") is True
            if robot == "jackie":
                online = online and status.get("robot_id") == robot
            reasons = []
            if not online:
                reasons.append("Robot Bridge unavailable or identity unverified")
            if certificate.get("ok") is not True or not native_zero(status):
                reasons.append("Fresh native stationary state is not verified")
            if robot == "mayday" and status.get("motion_admission") == "DISABLED":
                reasons.append("Mayday guarded motion admission is DISABLED")
            if g.get("admission_quarantined") is True:
                reasons.append("Native admission quarantine is active")
            native_reasons = list(reasons)
            if robot == "mayday":
                if runtime.get("running") is not True:
                    reasons.append("Existing Cognitive Runtime unavailable")
                elif runtime.get("active_mission") or runtime.get("queue_count") != 0:
                    reasons.append("Runtime is busy or queued")
                if snapshot.get("ok") is not True or apriltag.get("admission_ready") is not True:
                    reasons.extend(apriltag.get("reasons") or ["AprilTag admission unavailable"])
            else:
                entry = (fleet.get("robots") or {}).get(robot) or {}
                reasons.extend(entry.get("reasons") or ([] if entry.get("available") is True else
                    ["Existing Runtime robot-specific readiness unavailable"]))
            fleet_robot = (fleet.get("robots") or {}).get(robot) or {}
            commissioning = fleet_robot.get('commissioning') if robot == 'jackie' else None
            # Commissioning eligibility is separate from normal certified readiness.
            if commissioning is not None and commissioning.get('state') != 'COMMISSIONED':
                reasons = native_reasons + list(commissioning.get('reasons') or [])
                if commissioning.get('eligible') is not True and not reasons:
                    reasons = ['First supervised commissioning is not eligible']
            if not fleet_robot.get("control_token"):
                reasons.append("Runtime robot-specific cancellation token unavailable")
            active = runtime.get("active_mission") or {}
            scope = active.get("robot_id") or "mayday"
            owns_mission = bool(active and scope in (robot, "both"))
            robots[robot] = dict(robot_id=robot, online=online,
                native_zero=certificate.get("ok") is True and native_zero(status), guarded_controller=g,
                motion_admission=status.get("motion_admission", "NOT_REPORTED"),
                find_marvin=dict(available=not reasons, reasons=reasons, target_mode="apriltag", tag_id=0,
                    control_token=((fleet.get("robots") or {}).get(robot) or {}).get("control_token"),
                    commissioning=copy.deepcopy(commissioning)),
                listening=dict(available=online, reason="Bounded reSpeaker/Gemini listening; explicit robot name required" if online else "Robot offline"),
                mission_state=active.get("status", "IDLE") if owns_mission else "IDLE",
                mission_id=active.get("mission_id") if owns_mission else None)
        with self._lock:
            for robot in IDS:
                robots[robot].update(last_stop=copy.deepcopy(self.last_stop.get(robot)),
                                     last_listen=copy.deepcopy(self.last_listen.get(robot)))
        cooperative = fleet.get("state") or {}
        if cooperative.get("parent_mission_id") == (runtime.get("active_mission") or {}).get("mission_id"):
            for robot in IDS:
                scoped = (cooperative.get("robots") or {}).get(robot)
                if scoped:
                    robots[robot]["mission_state"] = scoped
        both_reasons = fleet.get("reasons")
        if fleet.get("ok") is not True or not isinstance(both_reasons, list):
            both_reasons = ["Cooperative Runtime readiness unavailable"]
        return dict(ok=True, robots=robots, both=dict(find_marvin=dict(
            available=fleet.get("available") is True and not both_reasons, reasons=both_reasons,
            control_token=fleet.get("control_token")),
            mission=fleet.get("state"),
            listening=dict(available=all(robots[r]["listening"]["available"] for r in IDS))),
            observed_at=self.clock(), mission_submitted=False)

    def listen(self, target, mayday_stop):
        selected = targets(target)
        if not self._listen_batch.acquire(blocking=False):
            return dict(ok=False, error="A listening batch is already active", mission_submitted=False)
        try:
            with self._lock:
                origin = {robot: self._cancel_generation[robot] for robot in selected}
            def one(robot):
                try:
                    voice = self.voice(robot)
                    with self._lock:
                        if origin[robot] != self._cancel_generation[robot]:
                            return dict(ok=False, cancelled=True, receiving_robot=robot, mission_submitted=False)
                        generation = voice.generation
                    result = voice.listen(lambda: self.stop(robot, mayday_stop)["robots"][robot],
                                          expected_generation=generation)
                    result = dict(result, receiving_robot=robot)
                except Exception as exc:
                    result = dict(ok=False, receiving_robot=robot, error_type=type(exc).__name__, mission_submitted=False)
                with self._lock:
                    # Only compact recognition/routing, never audio or credentials in polling output.
                    self.last_listen[robot] = {k: result.get(k) for k in
                        ("ok", "text", "action", "receiving_robot", "addressing", "ignored", "cancelled", "reply", "error")}
                return result
            with ThreadPoolExecutor(max_workers=len(selected)) as pool:
                work = {robot: pool.submit(one, robot) for robot in selected}
                result = {robot: future.result() for robot, future in work.items()}
            return dict(ok=all(v.get("ok") is True for v in result.values()), robots=result, mission_submitted=False)
        finally:
            self._listen_batch.release()

    def consume_find(self, robot, receipt):
        with self._lock:
            voice = self.voices.get(robot)
        return bool(voice is not None and voice.consume_find(receipt))
