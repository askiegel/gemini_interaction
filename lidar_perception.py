"""Background GET-only LiDAR acquisition; no motion authorization or actions.

The owner starts/stops this component explicitly. Import/construction performs
no network I/O. Readers must know the current producer session independently;
copying a session ID out of an old persisted snapshot does not establish trust.
"""

import copy
from collections import deque
import threading
import time
import uuid

from robot_bridge.client import RobotBridgeClient
from local_motion_safety_envelope import build_local_motion_lidar_geometry
from voice_relay.lidar_sectors import finite_number, lidar_sector_payload


ACQUISITION_INTERVAL_SECONDS = 0.08
MAXIMUM_EFFECTIVE_AGE_SECONDS = 0.30
REQUEST_TIMEOUT_SECONDS = 0.25


def unavailable_state(reason, session=None, sequence=0):
    payload = lidar_sector_payload({})
    return {
        "available": False, "valid": False, "reason": reason,
        "sectors": payload["sectors"],
        "classification_thresholds": payload["classification_thresholds"],
        "source": payload["source"],
        "read_only": True, "distance_reference": "sensor_origin",
        "producer_session": session, "acquisition_sequence": sequence,
        "request_latency_seconds": None,
        "acquisition_started_at": None, "completed_at": None,
        "received_monotonic_seconds": None,
        "age_at_receipt_seconds": None, "effective_age_seconds": None,
        "maximum_effective_age_seconds": MAXIMUM_EFFECTIVE_AGE_SECONDS,
        "freshness_threshold_provisional": True,
        "freshness_note": "Measurement-based; not a physical stopping guarantee.",
    }


def read_lidar_state(state, *, expected_session, now=None, decision_evidence=None):
    """Return a copy with freshness evaluated, using the host monotonic clock.

    Exactly 0.30 seconds is fresh; greater ages are stale. A missing/mismatched
    owner session never trusts persisted state, including across host restarts.
    """
    result = copy.deepcopy(state) if isinstance(state, dict) else unavailable_state("missing")
    reason = None
    if not expected_session or result.get("producer_session") != expected_session:
        reason = "producer_session_mismatch"
    elif result.get("valid") is not True or result.get("available") is not True:
        reason = result.get("reason") or "unavailable"
    else:
        now = time.monotonic() if now is None else now
        received = result.get("received_monotonic_seconds")
        age = result.get("age_at_receipt_seconds")
        if (not all(finite_number(x) for x in (now, received, age))
                or age < 0 or now < received):
            reason = "invalid_freshness"
        else:
            effective = age + (now - received)
            result["effective_age_seconds"] = effective
            if effective > MAXIMUM_EFFECTIVE_AGE_SECONDS:
                reason = "stale"
    if reason:
        result.update(available=False, valid=False, reason=reason)
    if decision_evidence is not None:
        # Optional diagnostic sink: use the original evaluation and its clock
        # sample. Never reread sensing or take a second freshness timestamp.
        source = result.get("source") or {}
        native = result.get("bridge_scan_identity") or {}
        source = source if isinstance(source, dict) else {}
        native = native if isinstance(native, dict) else {}
        decision_evidence.clear()
        decision_evidence.update(
            expected_producer_session=expected_session,
            observed_producer_session=result.get("producer_session"),
            acquisition_sequence=result.get("acquisition_sequence"),
            source_timestamp_seconds=source.get("stamp_seconds"),
            source_timestamp_ns=native.get("source_stamp_ns"),
            native_producer_session=native.get("producer_session"),
            native_acquisition_sequence=native.get("acquisition_sequence"),
            received_monotonic_seconds=result.get("received_monotonic_seconds"),
            received_at=source.get("received_at"),
            age_at_receipt_seconds=result.get("age_at_receipt_seconds"),
            effective_age_seconds=result.get("effective_age_seconds"),
            evaluated_monotonic_seconds=now,
            reason=result.get("reason"),
        )
    return result


class LidarPerceptionWorker:
    """One explicit producer, with injectable acquisition and clocks for tests."""

    def __init__(self, world_model, *, fetch=None, base_url=None,
                 monotonic=time.monotonic, wall_clock=time.time, source_verifier=None, source_robot='jackie'):
        self.world_model = world_model
        self._fetch = fetch
        self._source_verifier = source_verifier
        self._source_robot = source_robot
        self._native_source = None
        self._pending_source = None
        self._retired_sources = deque(maxlen=4)
        self._source_verification = None
        self._native_sequence = None
        self._native_stamp_ns = None
        self._diagnostic_scans = deque(maxlen=4)
        self._base_url = base_url
        self._monotonic = monotonic
        self._wall_clock = wall_clock
        self._publication_lock = threading.RLock()
        self._acquisition_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self._stamp = None
        self._receipt = None
        self._age = None
        self._arrival_scan = None
        self._arrival_history = deque(maxlen=4)
        self.last_error = None
        self.diagnostic_sample_callback = None
        self.world_model.publish_lidar_obstacles(unavailable_state("starting", self.session))

    def arrival_observation(self, *, expected_session, now=None):
        """One bounded private raw observation; never authority or a new fetch."""
        with self._publication_lock:
            value = copy.deepcopy(self._arrival_scan)
        now = self._monotonic() if now is None else now
        if (self._stop.is_set() or expected_session != self.session or value is None
                or now < value['received_monotonic_seconds']
                or value['age_at_receipt_seconds'] + now-value['received_monotonic_seconds'] > MAXIMUM_EFFECTIVE_AGE_SECONDS):
            return None
        return value

    def arrival_observation_for_frame(self, frame, *, expected_session, now=None, not_before_monotonic=None):
        """Closest same-robot source sample from bounded existing intake history.

        No new HTTP or renewed timestamp. Source-time difference is used ONLY
        between the robot camera and scan stamps; PC monotonic receipts govern
        residence/transfer age. The caller still verifies robot/source bindings.
        """
        now=self._monotonic() if now is None else now
        if self._stop.is_set() or expected_session!=self.session:return None
        try:
            stamp=frame['source_frame_stamp_ns'];received=frame['received_monotonic_seconds']
            age=frame['source_age_at_receipt_bound_seconds']
            if (type(stamp)is not int or not frame.get('source_session') or not frame.get('publisher_gid')
                    or not all(finite_number(v)for v in(now,received,age))
                    or not 0<=age+now-received<.5 or now<received):return None
            with self._publication_lock:
                history=tuple(self._arrival_history)
            options=[]
            for sample in history:
                receipt=sample['received_monotonic_seconds'];source_age=sample['age_at_receipt_seconds']
                period=sample['scan']['scan_time'];delta=abs(stamp-sample['native']['source_stamp_ns'])/1e9
                if not_before_monotonic is not None and (not finite_number(not_before_monotonic)
                        or receipt-source_age<=not_before_monotonic):continue
                if (sample['producer_session']!=self.session or not 0<period<=.5
                        or now<receipt or not 0<=source_age+now-receipt<=MAXIMUM_EFFECTIVE_AGE_SECONDS
                        or delta>period):continue
                options.append((delta,-sample['native']['source_stamp_ns'],sample))
            if not options:return None
            result=copy.deepcopy(min(options,key=lambda value:value[:2])[2])
            return None if self._stop.is_set() else result
        except (KeyError,TypeError,ValueError):return None

    def arrival_diagnostic_observations(self, *, expected_session):
        """Nonblocking references for the existing asynchronous evidence writer.

        Private intake samples are never mutated after publication. These are
        UNQUALIFIED diagnostic candidates, never a fallback for the selector.
        No copy, clock renewal, new request or wait behind an intake lock.
        """
        if self._stop.is_set() or expected_session != self.session:return ()
        if not self._publication_lock.acquire(blocking=False):return ()
        try:return tuple(self._diagnostic_scans if self._source_verifier is not None else self._arrival_history)
        finally:self._publication_lock.release()

    def _accept_native_source(self, native, age, latency, received):
        """Advance within a verified source; a changed name alone grants nothing.

        The first fresh sample plus a positive stationary identity read establishes
        a candidate. Only a second genuinely advancing sample can replace the
        epoch watermark. No source/receipt timestamp is rewritten.
        """
        if self._source_verifier is None:
            return
        if not native:
            raise ValueError('scan_source_identity_unavailable')
        producer = native['producer_session']
        sequence, stamp = native['acquisition_sequence'], native['source_stamp_ns']
        if producer in self._retired_sources:
            raise ValueError('scan_retired_source')
        if not 0 <= age + latency <= MAXIMUM_EFFECTIVE_AGE_SECONDS:
            raise ValueError('stale')
        if producer != self._native_source:
            candidate = self._pending_source
            if candidate is None or candidate['producer'] != producer:
                proof = self._source_verifier()
                if (not isinstance(proof, dict) or proof.get('robot_id') != self._source_robot
                        or self._source_robot not in ('mayday','jackie')
                        or proof.get('domain_id') != (42 if self._source_robot=='mayday'else 43)
                        or any(type(proof.get(k)) is not str or not proof[k]
                            for k in ('controller_session', 'bridge_epoch'))
                        or not finite_number(proof.get('verified_monotonic'))):
                    raise ValueError('scan_source_identity_unverified')
                self._pending_source = dict(producer=producer, sequence=sequence,
                    stamp_ns=stamp, proof=proof)
                raise ValueError('scan_source_verification_pending')
            if stamp < candidate['stamp_ns'] or sequence < candidate['sequence']:
                raise ValueError('scan_stamp_regressed')
            if stamp == candidate['stamp_ns'] or sequence == candidate['sequence']:
                raise ValueError('scan_not_advancing')
            proof = candidate['proof']
            if not 0 <= received - proof['verified_monotonic'] < .5:
                self._pending_source = None
                raise ValueError('scan_source_verification_expired')
            if self._native_source is not None:
                self._retired_sources.append(self._native_source)
            self._native_source = producer
            self._source_verification = dict(proof, producer_session=producer)
            self._pending_source = None
            self._native_sequence = self._native_stamp_ns = None
            self._stamp = self._receipt = self._age = None
        if self._native_stamp_ns is not None:
            if stamp < self._native_stamp_ns or sequence < self._native_sequence:
                raise ValueError('scan_stamp_regressed')
            if stamp == self._native_stamp_ns or sequence == self._native_sequence:
                raise ValueError('scan_not_advancing')
        # Commit progression only after source/timing validation in run_once.

    def _get_telemetry(self):
        if self._fetch is not None:
            return self._fetch()
        # Reuse the existing transport, with a fixed GET path and bounded timeout.
        client = RobotBridgeClient(base_url=self._base_url, timeout=REQUEST_TIMEOUT_SECONDS)
        return client._request("GET", "/telemetry/lidar")

    def run_once(self, *, coalesce=False):
        """Acquire outside World Model locks; refresh may join in-flight intake."""
        inflight = self._acquisition_lock.locked()
        requested_sequence = self.sequence
        with self._acquisition_lock:
            if self._stop.is_set():
                return unavailable_state("stopped", self.session, self.sequence)
            if coalesce and (inflight or self.sequence != requested_sequence):
                # The existing producer completed while this refresh waited.
                # Read its original receipt/source clocks; never republish or
                # rejuvenate it. The caller still evaluates the normal age limit.
                return self.world_model.get_lidar_obstacles(
                    expected_session=self.session, now=self._monotonic())
            self.sequence += 1
            state = unavailable_state("acquisition_error", self.session, self.sequence)
            started = self._monotonic()
            state["acquisition_started_at"] = self._wall_clock()
            source = {}
            stamp = None
            previous_stamp = self._stamp
            try:
                raw = self._get_telemetry()
                received = self._monotonic()
                latency = received - started
                payload = lidar_sector_payload(raw)
                scan = raw.get("telemetry", {}).get("scan", {}) if isinstance(raw, dict) else {}
                local_motion_geometry = build_local_motion_lidar_geometry(scan)
                source = payload["source"]
                age = source.get("age_seconds")
                stamp = source.get("stamp_seconds")
                if not payload["ok"]:
                    raise ValueError(payload.get("error", "invalid_payload"))
                if not all(finite_number(x) and x >= 0 for x in (age, stamp, latency)):
                    raise ValueError("invalid_source_timing")
                native = raw.get("telemetry", {})
                identity = None
                if (isinstance(native, dict) and type(native.get("producer_session")) is str
                        and 1 <= len(native["producer_session"]) <= 64
                        and type(native.get("acquisition_sequence")) is int
                        and 0 < native["acquisition_sequence"] < 2**64
                        and type(native.get("source_stamp_ns")) is int
                        and 0 <= native["source_stamp_ns"] < 2**64):
                    identity = {k: native[k] for k in ('producer_session', 'acquisition_sequence', 'source_stamp_ns')}
                    state['bridge_scan_identity'] = identity
                if self._source_verifier is not None and identity is not None:
                    import math
                    if abs(stamp - identity['source_stamp_ns']/1e9) > math.ulp(stamp):
                        raise ValueError('scan_source_stamp_mismatch')
                self._accept_native_source(identity, age, latency, received)
                if self._stamp is not None and stamp < self._stamp:
                    raise ValueError("scan_stamp_regressed")
                if self._source_verifier is not None:
                    self._native_sequence = identity['acquisition_sequence']
                    self._native_stamp_ns = identity['source_stamp_ns']
                    state['source_verification'] = copy.deepcopy(self._source_verification)
                conservative_age = age + latency
                if stamp == self._stamp:
                    # Never rejuvenate a frozen scan, even if the source age resets.
                    conservative_age = max(
                        conservative_age, self._age + (received - self._receipt)
                    )
                self._stamp, self._receipt, self._age = stamp, received, conservative_age
                state.update(
                    available=True, valid=True, reason="fresh",
                    sectors=payload["sectors"], source=source,
                    local_motion_geometry=local_motion_geometry,
                    request_latency_seconds=latency,
                    received_monotonic_seconds=received,
                    age_at_receipt_seconds=conservative_age,
                )
                state = read_lidar_state(state, expected_session=self.session, now=received)
            except Exception as error:
                state.update(available=False, valid=False, reason=str(error))
                if str(error) == "scan_stamp_regressed":
                    received_stamp = stamp if finite_number(stamp) else None
                    previous = (
                        previous_stamp
                        if finite_number(previous_stamp)
                        else None
                    )
                    state.update(
                        scan_stamp_previous_seconds=previous,
                        scan_stamp_received_seconds=received_stamp,
                        scan_stamp_delta_seconds=(
                            received_stamp - previous
                            if received_stamp is not None and previous is not None
                            else None
                        ),
                        source_received_at=(
                            source.get("received_at")
                            if isinstance(source, dict)
                            else None
                        ),
                        source_frame_id=(
                            source.get("frame_id")
                            if isinstance(source, dict)
                            else None
                        ),
                    )
            state["completed_at"] = self._wall_clock()
            with self._publication_lock:
                if self._stop.is_set():
                    return unavailable_state("stopped", self.session, self.sequence)
                self._arrival_scan = None
                if (state.get('valid') is True and state.get('available') is True
                        and isinstance(scan.get('ranges'), list) and len(scan['ranges']) <= 2048
                        and state.get('bridge_scan_identity')):
                    self._arrival_scan = dict(scan=copy.deepcopy(scan),
                        native=copy.deepcopy(state['bridge_scan_identity']),
                        producer_session=self.session,
                        received_monotonic_seconds=state['received_monotonic_seconds'],
                        age_at_receipt_seconds=state['age_at_receipt_seconds'],
                        **({'source_verification': copy.deepcopy(state['source_verification'])}
                            if state.get('source_verification') else {}))
                if self._source_verifier is not None and state.get('bridge_scan_identity') and isinstance(scan.get('ranges'), list) and len(scan['ranges']) <= 2048:
                    self._diagnostic_scans.append(dict(scan=copy.deepcopy(scan),
                        native=copy.deepcopy(state['bridge_scan_identity']), producer_session=self.session,
                        received_monotonic_seconds=received, age_at_receipt_seconds=age+latency,
                        intake_valid=state.get('valid') is True, intake_reason=state['reason'],
                        source_verification=copy.deepcopy(state.get('source_verification'))))
                if self._arrival_scan is None:
                    # A duplicate GET is not a new observation. Keep original
                    # matching samples only while their real ages still pass;
                    # never retimestamp them or discard a fresh sibling scan.
                    if not(self._source_verifier is not None and state['reason']=='scan_not_advancing'):
                        self._arrival_history.clear()
                else:
                    sample=self._arrival_scan;previous=self._arrival_history[-1]if self._arrival_history else None
                    if previous and previous['native']['producer_session']!=sample['native']['producer_session']:
                        self._arrival_history.clear();previous=None
                    if previous and (sample['native']['source_stamp_ns']<previous['native']['source_stamp_ns']
                            or sample['native']['acquisition_sequence']<previous['native']['acquisition_sequence']):
                        self._arrival_history.clear()
                    elif previous is None or (sample['native']['source_stamp_ns']>previous['native']['source_stamp_ns']
                            and sample['native']['acquisition_sequence']>previous['native']['acquisition_sequence']):
                        self._arrival_history.append(sample)
                # Duplicate intake earns no new source proof. Preserve the
                # existing perception snapshot with its ORIGINAL receipt/age;
                # generic interlocks still age that snapshot normally. Rejecting
                # a duplicate arrival sample must not introduce a new motion veto.
                if not(self._source_verifier is not None and state['reason']=='scan_not_advancing'):
                    self.world_model.publish_lidar_obstacles(state)
            # Retention is separate from publication and never affects validity.
            if callable(self.diagnostic_sample_callback):
                try:
                    self.diagnostic_sample_callback(state)
                except Exception:
                    pass
            return state

    def _run(self):
        try:
            while not self._stop.is_set():
                started = self._monotonic()
                self.run_once()
                self._stop.wait(max(0, ACQUISITION_INTERVAL_SECONDS - (self._monotonic() - started)))
        except Exception as error:
            # Persistence failures cannot be hidden; the last snapshot expires.
            self.last_error = str(error)
        finally:
            self.stop()

    @property
    def running(self):
        return bool(self._thread and self._thread.is_alive() and not self._stop.is_set())

    def start(self):
        with self._publication_lock:
            if self._stop.is_set():
                raise RuntimeError("Stopped workers cannot restart; create a new producer session.")
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="lidar-perception", daemon=True)
                self._thread.start()

    def stop(self):
        # In-flight HTTP completion cannot overwrite this invalidation.
        with self._publication_lock:
            self._stop.set()
            self._arrival_history.clear()
            self._arrival_scan=None
            try:
                self.world_model.publish_lidar_obstacles(
                    unavailable_state("stopped", self.session, self.sequence)
                )
            except Exception as error:
                self.last_error = str(error)
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=REQUEST_TIMEOUT_SECONDS + ACQUISITION_INTERVAL_SECONDS)
