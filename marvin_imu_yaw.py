"""Read-only relative gyro yaw. No motion admission and no orientation inference.

The deployed IMU has no orientation estimate and publishes unknown covariance.
A usable stream and a physically validated integration error bound are different
facts. Default construction reports measurements but cannot verify coverage.
"""
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import copy
import math
import os
from pathlib import Path
import subprocess
import threading
import time
import uuid

MAX_AGE_SECONDS = .30
MAX_GAP_SECONDS = .30
MAX_DIAGNOSTIC_RATE_RAD_S = 10.
CLOCK_MAX_RTT_SECONDS = .05
PASSIVE_CLOCK_MAX_RTT_SECONDS = .25  # Existing telemetry request timeout, not an IMU age limit.
CLOCK_MAX_AGE_SECONDS = 2.
CLOCK_SLEW_BOUND = .005  # Freshness policy (s/s), not a physical yaw error bound.
CLOCK_STABLE_PROBES = 3
SOURCE_STABLE_SAMPLES = 3


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


class HostClockOffset:
    """Bound robot-wall minus receiver-wall using an independent server response.

    Runtime passively reuses its existing telemetry GET. The default status
    qualification remains available for offline comparisons, without a poller.
    The server creates its timestamp inside the request/response bracket. No
    symmetric-network assumption, IMU-derived offset, or historical constant.
    All bounds expire; discontinuity requires a new run of stable probes.
    """
    def __init__(self, *, passive_telemetry=False):
        self.passive_telemetry = passive_telemetry
        self.max_rtt = PASSIVE_CLOCK_MAX_RTT_SECONDS if passive_telemetry else CLOCK_MAX_RTT_SECONDS
        self.lock = threading.RLock()
        self.last = None
        self.stable = self.rejected = 0
        self.reason = 'clock_waiting_for_probes'

    def reject(self, reason):
        with self.lock:
            self.last = None
            self.stable = 0
            self.rejected += 1
            self.reason = reason

    def failed_transport(self, *, endpoint, worker_session, sent_wall_ns,
                         received_wall_ns, sent_monotonic, received_monotonic):
        """No new server time: retain evidence, but still detect local/source faults."""
        with self.lock:
            valid = (isinstance(endpoint, str) and endpoint.endswith('/telemetry/lidar')
                and isinstance(worker_session, str) and bool(worker_session)
                and all(type(v) is int and v > 0 for v in (sent_wall_ns, received_wall_ns))
                and all(finite(v) for v in (sent_monotonic, received_monotonic)))
            if valid:
                dt = received_monotonic-sent_monotonic
                valid = dt >= 0 and abs((received_wall_ns-sent_wall_ns)/1e9-dt) <= .002
            if valid and self.last is not None:
                elapsed = received_monotonic-self.last['measured_monotonic_seconds']
                wall_elapsed = (received_wall_ns-self.last['received_wall_ns'])/1e9
                valid = (endpoint == self.last['source'][0]
                    and worker_session == self.last['source'][2] and elapsed > 0
                    and abs(wall_elapsed-elapsed) <= .002+CLOCK_SLEW_BOUND*elapsed)
            if not valid:
                self.reject('clock_failed_transport_local_or_source_fault')
                return
            self.rejected += 1
            self.reason = 'clock_transport_failure_ignored'
            # Deliberately leave last, stable, its bounds and expiry untouched.

    def record(self, *, server_wall_ns, sent_wall_ns, received_wall_ns,
               sent_monotonic, received_monotonic, source):
        with self.lock:
            if (any(type(v) is not int or v <= 0 for v in
                    (server_wall_ns, sent_wall_ns, received_wall_ns))
                    or not all(finite(v) for v in (sent_monotonic, received_monotonic))
                    or not isinstance(source, (list, tuple)) or len(source) != 3
                    or not all(isinstance(v, str) and v for v in source)):
                self.reject('clock_probe_untrusted'); return
            rtt = received_monotonic-sent_monotonic
            wall_dt = (received_wall_ns-sent_wall_ns)/1e9
            # Include possible relative slew DURING the request as well as
            # after it; ISO serialization has microsecond precision.
            probe_margin = 1e-6+CLOCK_SLEW_BOUND*max(0., rtt)
            lo = (server_wall_ns-received_wall_ns)/1e9-probe_margin
            hi = (server_wall_ns-sent_wall_ns)/1e9+probe_margin
            if rtt < 0 or abs(wall_dt-rtt) > .002 or lo > hi:
                self.reject('clock_probe_invalid_or_local_clock_step'); return
            if max(abs(lo), abs(hi)) > .5:
                self.reject('clock_offset_out_of_policy'); return
            if self.last is not None:
                elapsed = received_monotonic-self.last['measured_monotonic_seconds']
                wall_elapsed = (received_wall_ns-self.last['received_wall_ns'])/1e9
                margin = CLOCK_SLEW_BOUND*max(0., elapsed)
                if (tuple(source) != self.last['source'] or elapsed <= 0
                        or elapsed > CLOCK_MAX_AGE_SECONDS and rtt <= self.max_rtt
                        or abs(wall_elapsed-elapsed) > .002+CLOCK_SLEW_BOUND*max(0., elapsed)
                        or lo > self.last['upper']+margin or hi < self.last['lower']-margin):
                    self.reject('clock_source_or_offset_discontinuous'); return
                lo = max(lo, self.last['lower']-margin)
                hi = min(hi, self.last['upper']+margin)
            if rtt > self.max_rtt:
                # Reject this probe, not still-current independent evidence.
                # Do not replace last, refresh its timestamp, or narrow bounds.
                self.rejected += 1
                self.reason = 'clock_slow_probe_ignored'
                return
            self.last = dict(lower=lo, upper=hi, measured_monotonic_seconds=received_monotonic,
                received_wall_ns=received_wall_ns, source=tuple(source), round_trip_seconds=rtt)
            self.stable = min(CLOCK_STABLE_PROBES, self.stable+1)
            self.reason = 'clock_bounded' if self.stable == CLOCK_STABLE_PROBES else 'clock_waiting_for_stability'

    def snapshot(self, now):
        with self.lock:
            age = now-self.last['measured_monotonic_seconds'] if self.last and finite(now) else None
            ready = bool(self.stable == CLOCK_STABLE_PROBES and finite(age) and 0 <= age <= CLOCK_MAX_AGE_SECONDS)
            margin = CLOCK_SLEW_BOUND*max(0., age) if finite(age) else 0.
            return dict(basis='existing_bridge_telemetry_response' if self.passive_telemetry else 'bridge_status_response',
                ready=ready, reason=self.reason if ready or not self.last else 'clock_not_current_or_stable',
                source=self.last['source'] if self.last else None,
                measured_monotonic_seconds=self.last['measured_monotonic_seconds'] if self.last else None,
                evaluated_monotonic_seconds=now, estimate_age_seconds=age,
                offset_lower_seconds=self.last['lower']-margin if self.last else None,
                offset_upper_seconds=self.last['upper']+margin if self.last else None,
                round_trip_seconds=self.last['round_trip_seconds'] if self.last else None,
                stable_probes=self.stable, rejected_probes=self.rejected)


@dataclass(frozen=True)
class YawErrorBound:
    """Only externally validated bounds; published zero covariance is not one.

    No production model or environment override is supplied. Synthetic tests
    explicitly construct models. Dynamic and timestamp terms cover interpolation
    between samples and acquisition/publication timing, respectively.
    """
    reference: str
    bias_rad_s: float
    rate_error_rad_s: float
    acceleration_rad_s2: float
    timestamp_error_seconds: float
    maximum_physical_rate_rad_s: float

    def __post_init__(self):
        values = (self.bias_rad_s, self.rate_error_rad_s, self.acceleration_rad_s2,
                  self.timestamp_error_seconds, self.maximum_physical_rate_rad_s)
        if (not isinstance(self.reference, str) or not self.reference.strip()
                or not all(finite(v) for v in values)
                or any(v < 0 for v in values[1:])
                or not 0 < self.maximum_physical_rate_rad_s <= MAX_DIAGNOSTIC_RATE_RAD_S):
            raise ValueError('invalid_external_yaw_error_bound')


class ImuYawIntegrator:
    """Trapezoidal integration on integer source stamps, with sticky faults.

    A bad interval is NOT filled using the requested turn speed. Later good
    segments may still be retained as partial diagnostics; they never repair a
    broken measurement epoch. New instances create new, explicitly separate
    epochs. No automatic drift/bias subtraction at STOP is performed.
    """
    def __init__(self, *, error_bound=None, known_stationary=False, epoch=None, cross_host=False):
        if error_bound is not None and not isinstance(error_bound, YawErrorBound):
            raise ValueError('invalid_yaw_error_bound_type')
        self.model = error_bound
        if type(known_stationary) is not bool:
            raise ValueError('stationary_reference_must_be_explicit_boolean')
        self.known_stationary = known_stationary
        self.epoch = epoch or uuid.uuid4().hex
        self.last = None
        self.source = None
        self.angle = self.raw_angle = self.low = self.high = self.elapsed = 0.
        self.error = 0.
        self.max_gap = self.max_age = 0.
        self.samples = self.intervals = self.rejected = 0
        self.faults = []
        self.covariance_unknown = True
        self.history = deque(maxlen=2048)
        # Direct pure-integrator callers supply same-host source age. Runtime
        # always requires independent clock evidence and authoritative discovery.
        self.cross_host = cross_host
        self.clock_evidence = None
        self.clock_source = None
        self.raw_age = self.age_lower = None
        self.startup_wait_samples = 0
        self.startup_wait_reason = None
        self.discovery_source = self.discovery_last = None
        self.discovery_samples = 0

    def _wait(self, reason):
        self.startup_wait_samples += 1
        self.startup_wait_reason = reason

    def _cross_host_age(self, sample):
        """Conservative age interval; integration still uses native dt only."""
        clock = sample.get('clock_evidence')
        self.clock_evidence = copy.deepcopy(clock)
        if not isinstance(clock, dict) or clock.get('ready') is not True:
            if self.last is None:
                self._wait('imu_waiting_for_bounded_clock')
            else:
                self._fault('imu_clock_untrusted_or_expired')
            return None
        receipt = sample['received_monotonic_seconds']
        lo, hi = clock.get('offset_lower_seconds'), clock.get('offset_upper_seconds')
        measured, evaluated = clock.get('measured_monotonic_seconds'), clock.get('evaluated_monotonic_seconds')
        source = clock.get('source')
        wall = sample.get('received_wall_ns')
        passive = clock.get('basis') == 'existing_bridge_telemetry_response'
        max_rtt = PASSIVE_CLOCK_MAX_RTT_SECONDS if passive else CLOCK_MAX_RTT_SECONDS
        if (not all(finite(v) for v in (lo, hi, measured, evaluated))
                or not 0 <= receipt-measured <= CLOCK_MAX_AGE_SECONDS
                or abs(receipt-evaluated) > .002 or not lo <= hi
                or hi-lo > max_rtt+2*CLOCK_SLEW_BOUND*(CLOCK_MAX_AGE_SECONDS+max_rtt)+2e-6
                or max(abs(lo), abs(hi)) > .52
                or type(wall) is not int or wall <= 0
                or abs((wall-sample['source_stamp_ns'])/1e9-sample['source_age_seconds']) > .002
                or sample.get('receiver_clock_matches_wall') is not True
                or type(clock.get('stable_probes')) is not int or clock['stable_probes'] < CLOCK_STABLE_PROBES
                or not finite(clock.get('round_trip_seconds')) or not 0 <= clock['round_trip_seconds'] <= max_rtt
                or not isinstance(source, (list, tuple)) or len(source) != 3
                or not all(isinstance(v, str) and v for v in source)):
            self._fault('imu_clock_evidence_invalid'); return None
        source = tuple(source)
        if self.clock_source is not None and source != self.clock_source:
            self._fault('imu_clock_source_changed'); return None
        self.clock_source = source
        self.raw_age = sample['source_age_seconds']
        self.age_lower = self.raw_age+lo
        # The upper age rejects stale data conservatively. A future date is
        # accounted for only inside this independently measured interval.
        return self.raw_age+hi

    def _fault(self, reason):
        self.rejected += 1
        if reason not in self.faults:
            self.faults = (self.faults + [reason])[-16:]

    def record(self, sample):
        if not isinstance(sample, dict):
            self._fault('imu_sample_invalid'); return
        stamp = sample.get('source_stamp_ns')
        receipt = sample.get('received_monotonic_seconds')
        age = sample.get('source_age_seconds')
        rates = sample.get('angular_velocity')
        covariance = sample.get('angular_velocity_covariance')
        producer = sample.get('producer')
        if (type(stamp) is not int or not 0 < stamp < 2**63 or not finite(receipt) or receipt < 0
                or not finite(age) or not isinstance(rates, (list, tuple)) or len(rates) != 3
                or not all(finite(v) for v in rates)):
            self._fault('imu_sample_invalid'); return
        valid_producer = isinstance(producer, str) and producer.startswith('/imu_interface:') and bool(producer.removeprefix('/imu_interface:'))
        if self.cross_host and self.last is None:
            unknown = producer is None or (isinstance(producer, str) and '_NODE_NAME_UNKNOWN_' in producer)
            if sample.get('frame_id') == 'imu_link' and type(sample.get('publisher_count')) is int and (
                    sample['publisher_count'] == 0 or sample['publisher_count'] == 1 and unknown):
                self.discovery_source = self.discovery_last = None
                self.discovery_samples = 0
                self._wait('imu_waiting_for_authoritative_publisher'); return
        if (sample.get('frame_id') != 'imu_link' or type(sample.get('publisher_count')) is not int or sample.get('publisher_count') != 1
                or not valid_producer):
            self._fault('imu_source_or_frame_unverified'); return
        if (not isinstance(covariance, (list, tuple)) or len(covariance) != 9
                or not all(finite(v) for v in covariance)
                or any(covariance[i] < 0 for i in (0, 4, 8))):
            self._fault('imu_gyro_covariance_invalid'); return
        rate_limit = self.model.maximum_physical_rate_rad_s if self.model else MAX_DIAGNOSTIC_RATE_RAD_S
        if any(abs(v) > rate_limit for v in rates):
            self._fault('imu_rate_out_of_range'); return
        if self.cross_host:
            if self.last is None:
                if producer != self.discovery_source:
                    self.discovery_source, self.discovery_last, self.discovery_samples = producer, None, 0
                if self.discovery_last and (stamp <= self.discovery_last[0] or receipt < self.discovery_last[1]):
                    self._fault('imu_timestamp_not_advancing'); return
                self.discovery_last = (stamp, receipt)
                self.discovery_samples = min(SOURCE_STABLE_SAMPLES, self.discovery_samples+1)
                if self.discovery_samples < SOURCE_STABLE_SAMPLES:
                    self._wait('imu_waiting_for_stable_publisher'); return
            age = self._cross_host_age(sample)
            if age is None:
                return
        self.max_age = max(self.max_age, age)
        if age < 0 or age > MAX_AGE_SECONDS:
            self._fault('imu_source_stale_or_future'); return
        self.startup_wait_reason = None
        source = (self.epoch, '/imu/data', producer, 'imu_link')
        if self.source is not None and source != self.source:
            self._fault('imu_producer_changed'); return
        self.source = source
        current = dict(source_stamp_ns=stamp, received_monotonic_seconds=receipt,
            source_age_seconds=age, rate_z=rates[2], angular_velocity=list(rates), source=source)
        if self.cross_host:
            current['received_wall_ns'] = sample['received_wall_ns']
        if self.last is not None:
            dt = (stamp-self.last['source_stamp_ns']) / 1e9
            receipt_dt = receipt-self.last['received_monotonic_seconds']
            if dt <= 0 or receipt_dt < 0:
                self._fault('imu_timestamp_not_advancing'); return
            if self.cross_host and abs((current['received_wall_ns']-self.last['received_wall_ns'])/1e9-receipt_dt) > .002+CLOCK_SLEW_BOUND*receipt_dt:
                self._fault('imu_receiver_wall_clock_step'); return
            self.max_gap = max(self.max_gap, dt)
            # ROS/source time must track receiver monotonic time. This also
            # rejects a ROS clock jump that is hidden by new publication stamps.
            if dt > MAX_GAP_SECONDS or abs(dt-receipt_dt) > MAX_GAP_SECONDS:
                self._fault('imu_timestamp_gap_or_clock_jump')
            else:
                raw_delta = .5*(rates[2]+self.last['rate_z'])*dt
                self.raw_angle += raw_delta
                bias = self.model.bias_rad_s if self.model else 0.
                self.angle += raw_delta - bias*dt
                self.low, self.high = min(self.low, self.angle), max(self.high, self.angle)
                self.elapsed += dt
                self.intervals += 1
                if self.model:
                    self.error += (self.model.rate_error_rad_s*dt + .5*self.model.acceleration_rad_s2*dt*dt
                        + self.model.acceleration_rad_s2*self.model.timestamp_error_seconds*dt)
        self.last = current
        self.samples += 1
        self.covariance_unknown = all(v == 0 for v in covariance)
        self.history.append(self.snapshot(now=receipt))

    def snapshot(self, *, now=None):
        now = time.monotonic() if now is None else now
        last = self.last or {}
        receipt = last.get('received_monotonic_seconds')
        age = (last.get('source_age_seconds', 0.) + now-receipt
            if finite(now) and finite(receipt) else None)
        fresh = finite(age) and 0 <= age <= MAX_AGE_SECONDS
        clock = self.clock_evidence if isinstance(self.clock_evidence, dict) else {}
        measured = clock.get('measured_monotonic_seconds')
        clock_age = now-measured if finite(now) and finite(measured) else None
        clock_current = (not self.cross_host or bool(clock.get('ready') is True
            and finite(clock_age) and 0 <= clock_age <= CLOCK_MAX_AGE_SECONDS))
        valid = bool(self.intervals and not self.faults and fresh and clock_current)
        uncertainty = (self.error + 2*self.model.maximum_physical_rate_rad_s*self.model.timestamp_error_seconds
            if self.model is not None else None)
        eligible = bool(valid and self.model is not None)
        return dict(measurement_kind='imu_gyro_integral', topic='/imu/data',
            source=self.source, source_stamp_ns=last.get('source_stamp_ns'),
            source_stamp_ns_decimal=str(last['source_stamp_ns']) if last.get('source_stamp_ns') is not None else None,
            angular_velocity=list(last['angular_velocity']) if last.get('angular_velocity') is not None else None,
            received_monotonic_seconds=receipt, source_age_seconds=age, fresh=fresh,
            raw_cross_host_age_seconds=self.raw_age,
            age_lower_at_receipt_seconds=self.age_lower,
            freshness_basis='bounded_bridge_wall_clock' if self.cross_host else 'caller_same_host',
            clock_evidence=copy.deepcopy(self.clock_evidence),
            clock_evidence_current=clock_current, clock_effective_age_seconds=clock_age,
            startup_wait_samples=self.startup_wait_samples, startup_wait_reason=self.startup_wait_reason,
            stable_publisher_samples=self.discovery_samples,
            integration_valid=valid, physical_error_bound_validated=self.model is not None,
            coverage_eligible=eligible, signed_rotation_rad=self.angle,
            raw_signed_rotation_rad=self.raw_angle, angular_extent_rad=self.high-self.low,
            wrapped_yaw_rad=math.atan2(math.sin(self.angle), math.cos(self.angle)),
            uncertainty_bound_rad=uncertainty,
            coverage_lower_bound_rad=(max(0., self.high-self.low-2*uncertainty) if eligible else None),
            error_bound_reference=self.model.reference if self.model else None,
            maximum_physical_rate_rad_s=self.model.maximum_physical_rate_rad_s if self.model else None,
            integrated_seconds=self.elapsed, samples=self.samples, intervals=self.intervals,
            rejected_samples=self.rejected, fault_reasons=list(self.faults),
            max_source_gap_seconds=self.max_gap, max_source_age_at_receipt_seconds=self.max_age,
            gyro_covariance_unknown=self.covariance_unknown,
            observed_mean_raw_rate_rad_s=self.raw_angle/self.elapsed if self.elapsed else None,
            observed_stationary_drift_rad=self.raw_angle if self.known_stationary else None,
            reason=(self.faults[0] if self.faults else self.startup_wait_reason if self.startup_wait_reason else
                'imu_clock_untrusted_or_expired' if not clock_current else 'imu_sample_not_current' if not fresh
                else 'imu_physical_error_bound_unvalidated' if self.model is None else 'imu_yaw_available'))


def turn_evidence(before, after, *, commanded_angle_rad, stopped_monotonic_seconds):
    """Keep measured sample brackets separate from native action completion."""
    same = (isinstance(before, dict) and isinstance(after, dict)
        and before.get('source') is not None and before.get('source') == after.get('source'))
    advancing = same and type(before.get('source_stamp_ns')) is int and type(after.get('source_stamp_ns')) is int and after['source_stamp_ns'] > before['source_stamp_ns']
    post_stop = bool(after and finite(after.get('received_monotonic_seconds'))
        and after['received_monotonic_seconds'] > stopped_monotonic_seconds)
    valid = bool(advancing and before.get('integration_valid') and after.get('integration_valid'))
    return dict(commanded_angle_rad=commanded_angle_rad,
        measured_signed_angle_rad=(after['signed_rotation_rad']-before['signed_rotation_rad'] if advancing else None),
        interval_valid=valid, coverage_eligible=bool(valid and before.get('coverage_eligible') and after.get('coverage_eligible') and post_stop),
        post_stop_sample_pending=not post_stop, post_stop_bracket_basis='local_receipt_not_hardware_acquisition',
        before=copy.deepcopy(before), after=copy.deepcopy(after),
        stopped_monotonic_seconds=stopped_monotonic_seconds,
        interval_semantics='sensor_sample_brackets_including_delivery_latency_not_exact_native_deadlines')


class ImuYawObserver:
    """Default-off read-only ROS helper, matching existing diagnostic isolation.

    No ROS imports, subprocesses or I/O in construction or snapshot. Runtime
    never supplies a validated model: measurements cannot authorize full search.
    """
    def __init__(self):
        self.lock = threading.RLock()
        self.integrator = ImuYawIntegrator(epoch='runtime-imu', cross_host=True)
        self.clock = HostClockOffset(passive_telemetry=True)
        self.clock_history = deque(maxlen=64)
        self.closed_segments = deque(maxlen=16)
        self.discontinuity_count = 0
        self._next_segment = None
        self._segment_boundary = None
        self._thread = self._process = None
        self._stop = threading.Event()
        self.status = 'imu_subscriber_not_enabled'

    def record_telemetry_clock(self, payload, *, endpoint, worker_session,
                               sent_wall_ns, received_wall_ns,
                               sent_monotonic, received_monotonic):
        """Observe the existing GET response; never fetch, schedule, or inspect ranges.

        Use the outer server timestamp created INSIDE this request, not cached
        scan time or scan receipt time. The entire asymmetric network bracket
        is uncertainty. Slow requests cannot extend evidence expiration.
        """
        with self.lock:
            try:
                transport_failure = (isinstance(payload, dict) and payload.get('ok') is False
                    and type(payload.get('http_response_received')) is bool
                    and (payload.get('http_status') is None and not payload['http_response_received']
                        or type(payload.get('http_status')) is int
                        and 100 <= payload['http_status'] <= 599 and payload['http_response_received'])
                    and (payload.get('response_origin') in ('transport_uncertain', 'connection_failure')
                        and payload.get('error') in ('bridge_response_timeout', 'bridge_connection_failed',
                                                     'bridge_delivery_uncertain')
                        or payload.get('response_origin') == 'server_error'
                        and type(payload.get('http_status')) is int and payload['http_status'] >= 400
                        and payload.get('error') == f"HTTP {payload['http_status']}")
                    and not any(k in payload for k in ('timestamp', 'service', 'topic', 'telemetry')))
                if transport_failure:
                    self.clock.failed_transport(endpoint=endpoint, worker_session=worker_session,
                        sent_wall_ns=sent_wall_ns, received_wall_ns=received_wall_ns,
                        sent_monotonic=sent_monotonic, received_monotonic=received_monotonic)
                    return
                telemetry = payload.get('telemetry') or {}
                if (payload.get('ok') is not True
                        or payload.get('service') != 'mini_pupper_robot_bridge'
                        or payload.get('topic') != '/scan'
                        or not isinstance(endpoint, str) or not endpoint.endswith('/telemetry/lidar')
                        or not isinstance(worker_session, str) or not worker_session
                        or not isinstance(telemetry.get('producer_session'), str)
                        or not telemetry['producer_session']):
                    raise ValueError('untrusted_telemetry_clock_source')
                stamp = datetime.fromisoformat(payload['timestamp'])
                if stamp.tzinfo is None:
                    raise ValueError('clock_timestamp_without_timezone')
                delta = stamp.astimezone(timezone.utc)-datetime(1970, 1, 1, tzinfo=timezone.utc)
                server_ns = (delta.days*86400+delta.seconds)*10**9+delta.microseconds*1000
                self.clock.record(server_wall_ns=server_ns, sent_wall_ns=sent_wall_ns,
                    received_wall_ns=received_wall_ns, sent_monotonic=sent_monotonic,
                    received_monotonic=received_monotonic,
                    source=(endpoint, telemetry['producer_session'], worker_session))
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
                self.clock.reject('clock_telemetry_untrusted')
            finally:
                if self.clock.last is None:
                    self.clock_history.clear()  # Never hide a clock/source fault behind older bounds.
                    self._next_segment = None
                    if self.integrator.last is not None:
                        self.integrator._fault('imu_clock_untrusted_or_expired')
                else:
                    proof = self.clock.snapshot(received_monotonic)
                    if proof['ready'] and (not self.clock_history or
                            proof['measured_monotonic_seconds'] != self.clock_history[-1]['measured_monotonic_seconds']):
                        self.clock_history.append(proof)

    def record_transport_sample(self, sample, *, now=None):
        """Freshness of both the ROS receipt and helper-to-Runtime delivery.

        Native source stamps alone determine gyro integration intervals. A
        recent local receipt never replaces independent source-age evidence.
        Choose only a clock bracket that already existed at sensor receipt.
        """
        now = time.monotonic() if now is None else now
        with self.lock:
            if not isinstance(sample, dict):
                self._next_segment = None
                self.integrator.record(None)
                return
            sample = dict(sample)
            receipt = sample.get('received_monotonic_seconds')
            if not finite(receipt) or not finite(now) or not 0 <= now-receipt <= MAX_AGE_SECONDS:
                self._next_segment = None
                self.integrator._fault('imu_helper_receipt_stale_or_future')
                return
            proof = next((p for p in reversed(self.clock_history)
                if p['measured_monotonic_seconds'] <= receipt), None)
            sample['clock_evidence'] = dict(ready=False)
            # Current independent evidence must still exist; no resurrection of
            # a previously good proof after a source change or discontinuity.
            if proof is not None and self.clock.snapshot(now)['ready']:
                proof = copy.deepcopy(proof)
                elapsed = receipt-proof['evaluated_monotonic_seconds']
                proof['offset_lower_seconds'] -= CLOCK_SLEW_BOUND*elapsed
                proof['offset_upper_seconds'] += CLOCK_SLEW_BOUND*elapsed
                proof['evaluated_monotonic_seconds'] = receipt
                proof['estimate_age_seconds'] = receipt-proof['measured_monotonic_seconds']
                proof['ready'] = 0 <= proof['estimate_age_seconds'] <= CLOCK_MAX_AGE_SECONDS
                sample['clock_evidence'] = proof
            self._record_segment(sample)

    def _record_segment(self, sample):
        """A missing interval closes a segment; only a new verified epoch can resume."""
        if self._stop.is_set():
            self.integrator._fault('imu_subscriber_stopped')
            self._next_segment = None
            return
        target = self._next_segment or self.integrator
        pending = self._next_segment is not None
        if self._next_segment is not None:
            # Discovery may wait at startup, but must never hide a midstream
            # publisher/clock change while confirming the next segment.
            clock = sample.get('clock_evidence') or {}
            if (sample.get('producer') != self.integrator.source[2]
                    or sample.get('publisher_count') != 1 or sample.get('frame_id') != 'imu_link'
                    or sample.get('receiver_clock_matches_wall') is not True
                    or clock.get('ready') is not True
                    or tuple(clock.get('source') or ()) != self.integrator.clock_source):
                self.integrator.record(sample)
                self._next_segment = None
                return
            # Discarded stale samples and publisher discovery are still ordered
            # observations. Never hide a clock jump or replay behind a restart.
            if not self._segment_observation_advances(sample, self._segment_boundary):
                self._next_segment = None
                return
            if (sample['source_stamp_ns']-self._segment_boundary['source_stamp_ns'])/1e9 > MAX_GAP_SECONDS:
                # Still no certified segment: restart discovery after another gap.
                target = self._next_segment = ImuYawIntegrator(error_bound=target.model,
                    known_stationary=target.known_stationary, cross_host=True)
        previous = target.last
        before = target.snapshot(now=previous['received_monotonic_seconds']) if previous else None
        was_faulted = bool(target.faults)
        target.record(sample)
        if target is self._next_segment and target.last is None and not target.faults:
            # Publisher discovery normally defers source-age validation until
            # sample three. During revalidation, all observations must be fresh.
            age = target._cross_host_age(sample)
            if age is not None and age > MAX_AGE_SECONDS:
                target._fault('imu_source_stale_or_future')
            elif age is None or age < 0:
                target._fault('imu_segment_observation_unavailable')
        stale = (not was_faulted and target.faults == ['imu_source_stale_or_future']
            and target.raw_age is not None and target.clock_evidence is not None
            and target.raw_age+target.clock_evidence['offset_upper_seconds'] > MAX_AGE_SECONDS)
        if stale and (pending or previous is not None):
            # The integrator deliberately latches faults within an epoch. Only
            # independently validated staleness may close it and start discovery
            # again; future dates, provenance and clock faults remain latched.
            if (sample.get('producer') != self.integrator.source[2]
                    or not self._segment_observation_advances(sample,
                        self._segment_boundary if pending else previous)):
                self.integrator._fault('imu_stale_observation_not_recoverable')
                self._next_segment = None
                return
            if not pending:
                self.discontinuity_count += 1
                self.closed_segments.append(dict(last_valid_measurement=before,
                    discontinuity=dict(reason='imu_source_stale', interval_valid=False,
                        previous_source_stamp_ns=previous['source_stamp_ns'],
                        source_stamp_ns=sample['source_stamp_ns'],
                        source_gap_seconds=(sample['source_stamp_ns']-previous['source_stamp_ns'])/1e9,
                        receipt_gap_seconds=sample['received_monotonic_seconds']-previous['received_monotonic_seconds'],
                        missing_rotation_rad=None)))
            event = self.closed_segments[-1]['discontinuity']
            event['rejected_stale_observations'] = event.get('rejected_stale_observations', 0)+1
            event['latest_rejected_source_stamp_ns'] = sample['source_stamp_ns']
            event['max_rejected_age_seconds'] = max(event.get('max_rejected_age_seconds', 0.),
                target.raw_age+target.clock_evidence['offset_upper_seconds'])
            self._segment_boundary = dict(sample)
            self._next_segment = ImuYawIntegrator(error_bound=target.model,
                known_stationary=target.known_stationary, cross_host=True)
            return  # Never seed a new epoch with the rejected stale sample.
        if (not was_faulted and target.faults == ['imu_timestamp_gap_or_clock_jump']
                and previous is not None and target.last is not previous):
            dt = (target.last['source_stamp_ns']-previous['source_stamp_ns'])/1e9
            receipt_dt = target.last['received_monotonic_seconds']-previous['received_monotonic_seconds']
            if dt > MAX_GAP_SECONDS and abs(dt-receipt_dt) <= MAX_GAP_SECONDS:
                self.discontinuity_count += 1
                self.closed_segments.append(dict(last_valid_measurement=before,
                    discontinuity=dict(reason='imu_sample_gap', interval_valid=False,
                        previous_source_stamp_ns=previous['source_stamp_ns'],
                        source_stamp_ns=target.last['source_stamp_ns'],
                        source_gap_seconds=dt, receipt_gap_seconds=receipt_dt,
                        missing_rotation_rad=None)))
                self._next_segment = ImuYawIntegrator(error_bound=target.model,
                    known_stationary=target.known_stationary, cross_host=True)
                self._segment_boundary = dict(sample)
                self._next_segment.record(sample)  # Discovery only; never integrate the gap.
                return
        if self._next_segment is not None:
            if target.faults:
                for reason in target.faults:
                    self.integrator._fault(reason)
                self._next_segment = None
            elif target.snapshot(now=sample['received_monotonic_seconds'])['integration_valid']:
                # Preserve the existing bounded sample ledger across epochs,
                # while each epoch's integral/extent starts afresh at zero.
                target.history = deque((*self.integrator.history, *target.history), maxlen=2048)
                self.integrator = target
                self._next_segment = None
            else:
                self._segment_boundary = dict(sample)

    def _segment_observation_advances(self, sample, previous):
        """Check ordering even for observations excluded from integration."""
        stamp, receipt, wall = (sample.get(k) for k in
            ('source_stamp_ns', 'received_monotonic_seconds', 'received_wall_ns'))
        if (previous is None or type(stamp) is not int or not finite(receipt)
                or type(wall) is not int):
            self.integrator._fault('imu_sample_invalid'); return False
        dt = (stamp-previous['source_stamp_ns'])/1e9
        receipt_dt = receipt-previous['received_monotonic_seconds']
        if dt <= 0 or receipt_dt < 0:
            self.integrator._fault('imu_timestamp_not_advancing'); return False
        if abs((wall-previous['received_wall_ns'])/1e9-receipt_dt) > .002+CLOCK_SLEW_BOUND*receipt_dt:
            self.integrator._fault('imu_receiver_wall_clock_step'); return False
        if abs(dt-receipt_dt) > MAX_GAP_SECONDS:
            self.integrator._fault('imu_timestamp_gap_or_clock_jump'); return False
        return True

    def record(self, sample):
        with self.lock:
            self._next_segment = None
            self.integrator.record(sample)

    def snapshot(self):
        with self.lock:
            out = self.integrator.snapshot()
            out['observer_status'] = self.status
            out['segment_id'] = self.integrator.epoch
            out['coverage_scope'] = 'current_segment_only'
            out['continuous_since_observer_start'] = self.discontinuity_count == 0
            out['discontinuity_count'] = self.discontinuity_count
            out['closed_segments'] = copy.deepcopy(list(self.closed_segments))
            out['closed_segment_summaries_dropped'] = max(0, self.discontinuity_count-len(self.closed_segments))
            out['segment_revalidation_pending'] = self._next_segment is not None
            return out

    def first_after(self, receipt):
        with self.lock:
            return copy.deepcopy(next((s for s in self.integrator.history
                if s['received_monotonic_seconds'] > receipt), None))

    def measure_turn(self, before, after, **kwargs):
        result = turn_evidence(before,after,**kwargs)
        lo = (before or {}).get('source_stamp_ns')
        hi = (after or {}).get('source_stamp_ns')
        with self.lock:
            rows = [s for s in self.integrator.history
                if type(lo) is int and type(hi) is int and lo <= s['source_stamp_ns'] <= hi]
            result['samples_dropped_from_turn_evidence'] = max(0,len(rows)-256)
            result['discontinuities'] = [copy.deepcopy(s['discontinuity']) for s in self.closed_segments
                if type(lo) is int and type(hi) is int
                and lo < s['discontinuity']['source_stamp_ns'] <= hi]
            result['gyro_samples'] = [{k:copy.deepcopy(s[k]) for k in (
                'source','source_stamp_ns','source_stamp_ns_decimal','received_monotonic_seconds',
                'source_age_seconds','angular_velocity','signed_rotation_rad',
                'uncertainty_bound_rad','integration_valid','raw_cross_host_age_seconds',
                'age_lower_at_receipt_seconds','clock_evidence')} for s in rows[:256]]
        return result

    def start(self):
        if os.getenv('MARVIN_IMU_SEARCH_DIAGNOSTICS_ENABLED') != '1' or self._thread is not None:
            return
        self._thread = threading.Thread(target=self._read_ros, name='marvin-imu-yaw', daemon=True)
        self._thread.start()

    def _read_ros(self):
        import json
        helper = Path(__file__).parent/'scripts'/'marvin_imu_yaw_observer.py'
        env = os.environ.copy()
        for key in ('ZENOH_CONFIG_OVERRIDE','CYCLONEDDS_URI','ROS_DISCOVERY_SERVER','ROS_SUPER_CLIENT',
                    'FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE','FASTDDS_BUILTIN_TRANSPORTS'):
            env.pop(key, None)
        env.update(ROS_DOMAIN_ID='42', ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
        try:
            self.status = 'imu_subscriber_starting'
            self._process = subprocess.Popen(['/bin/bash','-c',
                'source /opt/ros/humble/setup.bash; exec /usr/bin/python3 -u "$1"',
                'marvin-imu-yaw',str(helper)], env=env, stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL, text=True)
            if self._stop.is_set():
                self._process.terminate()
            for line in self._process.stdout:
                try:
                    self.record_transport_sample(json.loads(line))
                    self.status = 'imu_subscriber_running'
                except (ValueError, TypeError):
                    self.record(None)
            self._process.wait()
            self.status = 'imu_subscriber_exited'
        except Exception:
            self.status = 'imu_subscriber_unavailable'
        finally:
            with self.lock:
                self.integrator._fault(self.status)

    def stop(self):
        self._stop.set()
        with self.lock:
            self._next_segment = None
            self.integrator._fault('imu_subscriber_stopped')
        if self._process is not None:
            try:
                self._process.terminate()  # No wait/join on the STOP path.
            except OSError:
                pass
