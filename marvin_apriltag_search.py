"""Bounded AprilTag search accounting. Commanded angles are never yaw evidence."""
from dataclasses import dataclass
import math

from local_motion_safety_envelope import (evaluate_local_motion_safety,
    _distance_to_segment, LOCAL_LIDAR_PROTECTED_RADIUS_M)

from marvin_local_obstacle_avoidance import LOCAL_AVOIDANCE_STRAFE_SPEED_MPS

SEARCH_SPEED = .50
SEARCH_TURN_SECONDS = 1.0
SEARCH_COVERAGE = math.tau
MAX_TURNS_PER_LOCATION = 64
MAX_RELOCATIONS = 1
RELOCATION_SPEED = LOCAL_AVOIDANCE_STRAFE_SPEED_MPS
RELOCATION_SECONDS = .50


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


# Fixed review hold: no environment/UI switch enables faster search/relocation.
# This measurement candidate preserves the deployed 26 x .25rad/s x 1s search.
FULL_SEARCH_MOTION_ENABLED = False


@dataclass
class SearchCoverage:
    turns: int = 0
    commanded_radians: float = 0.
    measured_radians: float = 0.
    position: float = 0.
    low: float = 0.
    high: float = 0.
    endpoint_margin: float = 0.
    last: object = None
    source: object = None
    valid_chain: bool = True

    @property
    def verified(self):
        return self.valid_chain and self.source is not None

    @property
    def complete(self):
        return self.verified and self.measured_radians >= SEARCH_COVERAGE

    def next_duration(self):
        if self.complete or self.turns >= MAX_TURNS_PER_LOCATION:
            return None
        progress = self.measured_radians if self.verified else self.commanded_radians
        remaining = SEARCH_COVERAGE-progress
        if remaining <= 1e-9:
            return None
        # Adapt only from verified progress. Keep every turn <= existing 1s.
        rate = (self.measured_radians / self.commanded_radians * SEARCH_SPEED
            if self.verified and self.commanded_radians > 0 else SEARCH_SPEED)
        return min(SEARCH_TURN_SECONDS, max(.10, remaining/max(.05, rate)))

    def completed_turn(self, before, after, *, duration, speed=SEARCH_SPEED):
        self.turns += 1
        self.commanded_radians += abs(speed) * duration
        required = ('measurement_kind', 'integration_valid', 'source', 'source_stamp_ns',
                    'signed_rotation_rad', 'coverage_eligible', 'uncertainty_bound_rad')
        if (not isinstance(before, dict) or not isinstance(after, dict)
                or any(k not in before or k not in after for k in required)
                or before['measurement_kind'] != 'imu_gyro_integral'
                or after['measurement_kind'] != 'imu_gyro_integral'
                or before['integration_valid'] is not True or after['integration_valid'] is not True
                or before['coverage_eligible'] is not True or after['coverage_eligible'] is not True
                or not all(finite(s.get(k)) and s[k] >= 0 for s in (before,after)
                    for k in ('uncertainty_bound_rad',))
                or not all(finite(s['signed_rotation_rad']) for s in (before,after))
                or type(before['source_stamp_ns']) is not int or type(after['source_stamp_ns']) is not int
                or after['source_stamp_ns'] <= before['source_stamp_ns']
                or before['source'] is None or before['source'] != after['source']
                or self.source not in (None, before['source'])):
            self.valid_chain = False
            return
        bound = after.get('maximum_physical_rate_rad_s')
        if (not finite(bound) or bound <= 0 or abs(after['signed_rotation_rad']-before['signed_rotation_rad'])
                > bound*(after['source_stamp_ns']-before['source_stamp_ns'])/1e9
                    + before['uncertainty_bound_rad']+after['uncertainty_bound_rad']):
            self.valid_chain = False
            return
        if self.last is not None and (before['source_stamp_ns'] < self.last['source_stamp_ns']
                or abs(before['signed_rotation_rad']-self.last['signed_rotation_rad']) > .10
                or before['source_stamp_ns'] == self.last['source_stamp_ns']
                    and before['signed_rotation_rad'] != self.last['signed_rotation_rad']):
            self.valid_chain = False
            return
        if self.source is None:
            self.source = before['source']
            self.origin = before['signed_rotation_rad']
        # Integrated yaw is unbounded. Never modulo-reduce a measured turn or
        # sum absolute increments, including between bounded command actions.
        for sample in (before,after):
            self.position = sample['signed_rotation_rad']-self.origin
            self.low, self.high = min(self.low,self.position), max(self.high,self.position)
        self.endpoint_margin = max(self.endpoint_margin,
            before['uncertainty_bound_rad']+after['uncertainty_bound_rad'])
        self.measured_radians = max(0.,self.high-self.low-self.endpoint_margin)
        self.last = after

    def snapshot(self):
        return dict(turns=self.turns, commanded_radians=self.commanded_radians,
            measured_radians=self.measured_radians, coverage_verified=self.verified,
            full_circle_verified=self.complete, yaw_source=self.source,
            integrated_signed_rotation_rad=self.position, integrated_endpoint_extent_rad=self.high-self.low,
            uncertainty_bound_rad=self.endpoint_margin if self.verified else None,
            target_radians=SEARCH_COVERAGE)


def select_relocation(state, session, *, now=None):
    """Choose only a currently verified full swept capsule, including standing.

    This is an explicit collision-protected relocation; pursuit/search retain
    their display-only context. Empty/partial scans are never clearance.
    """
    options = {}
    sequence = (state or {}).get('acquisition_sequence')
    if (not isinstance(session, str) or not session or type(sequence) is not int or sequence < 1):
        return dict(available=False, direction=None, options={}, reason='relocation_clearance_unavailable')
    for direction, sign in (('LEFT', 1), ('RIGHT', -1)):
        safety = evaluate_local_motion_safety(state, expected_session=session,
            linear_y=sign*RELOCATION_SPEED, duration=RELOCATION_SECONDS,
            lateral_swept_footprint=True, now=now)
        option = dict(permitted=safety['permitted'], reason=safety['reason'])
        if safety['permitted']:
            option['clearance_m'] = min(_distance_to_segment(p['x_m'], p['y_m'],
                0., sign*RELOCATION_SPEED*RELOCATION_SECONDS)
                for p in safety['geometry']['points']) - LOCAL_LIDAR_PROTECTED_RADIUS_M
        options[direction] = option
    usable = [d for d in options if options[d]['permitted']]
    direction = max(usable, key=lambda d: options[d]['clearance_m']) if usable else None
    return dict(available=direction is not None, direction=direction, options=options,
        producer_session=session, acquisition_sequence=(state or {}).get('acquisition_sequence'),
        duration_seconds=RELOCATION_SECONDS, speed_mps=RELOCATION_SPEED,
        commanded_distance_bound_m=RELOCATION_SPEED*RELOCATION_SECONDS,
        reason='verified_clear_lateral_capsule' if direction else 'relocation_clearance_unavailable')
