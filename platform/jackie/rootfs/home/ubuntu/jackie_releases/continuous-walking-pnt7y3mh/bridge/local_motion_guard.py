import math

FORWARD_SPEED = 0.10
MAX_DURATION_SECONDS = 0.50
PUBLISH_HZ = 20.0
SECTOR_HALF_ANGLE = math.radians(30.0)
MAX_SCAN_AGE_SECONDS = 0.30
START_CLEARANCE_M = 0.45
STOP_CLEARANCE_M = 0.35
MIN_VALID_SAMPLES = 5
LIDAR_FRAME = "lidar_link"
ROTATION_TO_ROBOT_RADIANS = math.pi / 2.0
MAYDAY_SELF_BEARING_MIN_DEG = -15.0
MAYDAY_SELF_BEARING_MAX_DEG = -2.0
MAYDAY_SELF_MAX_RANGE_M = 0.15


def normalize_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def is_mayday_self_return(bearing, distance):
    degrees = math.degrees(bearing)
    return MAYDAY_SELF_BEARING_MIN_DEG <= degrees < MAYDAY_SELF_BEARING_MAX_DEG and distance <= MAYDAY_SELF_MAX_RANGE_M


# Operator-identified chassis reflector: existing 20mm cylinder, fixed mount.
# Centre uses robot-oriented axes relative to the LiDAR origin (metres).
CHASSIS_REFLECTOR_CENTER_SENSOR_XY_M = (-0.0768298991869554, 0.028593339831384564)
CHASSIS_REFLECTOR_RADIUS_M = .010
# Retained fixed-cylinder residual <=3.94mm, plus one observed 1mm range bin.
CHASSIS_REFLECTOR_MEASUREMENT_ENVELOPE_M = .005


def is_chassis_reflector_return(bearing, distance):
    """Only the near-facing surface of the known attached cylinder.

    No automatic mount fitting, broad near-range mask or raw scan mutation.
    Any nearer/farther/off-surface point remains an obstacle candidate.
    """
    if (type(bearing) not in (int, float) or type(distance) not in (int, float)
            or not math.isfinite(bearing) or not math.isfinite(distance) or distance <= 0):
        return False
    cx, cy = CHASSIS_REFLECTOR_CENTER_SENSOR_XY_M
    x, y = distance * math.cos(bearing), distance * math.sin(bearing)
    along = cx * math.cos(bearing) + cy * math.sin(bearing)
    radial = math.hypot(x - cx, y - cy)
    return (0 < distance <= along
        and abs(radial - CHASSIS_REFLECTOR_RADIUS_M) <= CHASSIS_REFLECTOR_MEASUREMENT_ENVELOPE_M)


def forward_clearance(snapshot):
    if not snapshot.get('available'):
        return {'ok': False, 'reason': 'lidar_unavailable', 'age_seconds': snapshot.get('age_seconds'), 'sample_count': 0, 'clearance_m': None}
    age = snapshot.get('age_seconds')
    if age is None or age > MAX_SCAN_AGE_SECONDS:
        return {'ok': False, 'reason': 'lidar_stale', 'age_seconds': age, 'sample_count': 0, 'clearance_m': None}
    scan = snapshot.get('scan') or {}
    frame_id = scan.get('frame_id')
    if frame_id != LIDAR_FRAME:
        return {'ok': False, 'reason': 'unsupported_lidar_frame', 'frame_id': frame_id, 'age_seconds': age, 'sample_count': 0, 'self_return_filtered_count': 0, 'clearance_m': None}
    valid=[]
    filtered=0
    for index, value in enumerate(scan.get('ranges') or []):
        if value is None or not math.isfinite(value) or value < scan.get('range_min', 0.0) or value > scan.get('range_max', 0.0):
            continue
        raw_angle=scan.get('angle_min', 0.0)+index*scan.get('angle_increment', 0.0)
        bearing=normalize_angle(raw_angle + ROTATION_TO_ROBOT_RADIANS)
        if is_mayday_self_return(bearing, value):
            filtered += 1
            continue
        if abs(bearing) <= SECTOR_HALF_ANGLE:
            valid.append(value)
    if len(valid) < MIN_VALID_SAMPLES:
        return {'ok': False, 'reason': 'insufficient_forward_samples', 'frame_id': frame_id, 'rotation_to_robot_radians': ROTATION_TO_ROBOT_RADIANS, 'age_seconds': age, 'sample_count': len(valid), 'self_return_filtered_count': filtered, 'clearance_m': None}
    return {'ok': True, 'reason': None, 'frame_id': frame_id, 'rotation_to_robot_radians': ROTATION_TO_ROBOT_RADIANS, 'age_seconds': age, 'sample_count': len(valid), 'self_return_filtered_count': filtered, 'clearance_m': min(valid)}


def start_allowed(gate):
    return gate['ok'] and gate['clearance_m'] >= START_CLEARANCE_M


def continue_allowed(gate):
    return gate['ok'] and gate['clearance_m'] > STOP_CLEARANCE_M


# Same calibrated base_link transform and total radius as Cognitive's
# local_motion_safety_envelope. This gate is additive: it does not replace JIT.
BASE_X_M = -0.078701
BASE_Y_M = 0.000495
PROTECTED_RADIUS_M = 0.30
MAX_SCAN_SAMPLES = 8192


def _forward_arc_point_distance(x, y, speed, yaw, seconds):
    """Exact point-to-centreline distance for a forward constant-twist arc.

    The swept disk radius is applied by protected_sweep, including endpoints.
    Scaled circle algebra avoids cancellation as yaw tends to zero.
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


def protected_sweep(points, sector_counts, axes, remaining_seconds):
    """Current-frame capsule, rotation disk or bounded forward-arc swept disk.

    Unlike the legacy directional probe, no starting-circle or side return is
    exempt. Rotation retains the circular envelope, not only the inner 0.22 m
    footprint. Remaining command travel bounds a sweep; it is not displacement.
    Full-circle coverage is required because the starting footprint is protected.
    """
    result = dict(permitted=False, reason='active_lidar_geometry_invalid',
                  protected_radius_m=PROTECTED_RADIUS_M)
    arc = (len(axes) == 3 and all(type(v) in (int, float) and math.isfinite(v) for v in axes)
        and axes[0] == .15 and axes[1] == 0.0 and 0 < abs(axes[2]) <= .20)
    if (len(axes) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) for v in axes)
            or (sum(v != 0 for v in axes) != 1 and not arc)
            or type(remaining_seconds) not in (int, float)
            or not math.isfinite(remaining_seconds) or not 0 <= remaining_seconds <= 2):
        return result
    if (len(sector_counts) != 8 or any(type(n) is not int or n < MIN_VALID_SAMPLES
                                     for n in sector_counts)):
        return dict(result, reason='active_lidar_coverage_missing')
    ex, ey = axes[0] * remaining_seconds, axes[1] * remaining_seconds
    length2 = ex * ex + ey * ey
    nearest = None
    for x, y in points:
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in (x, y)):
            return result
        t = max(0., min(1., (x * ex + y * ey) / length2)) if length2 else 0.
        gap = (_forward_arc_point_distance(x, y, axes[0], axes[2], remaining_seconds)
            if arc else math.hypot(x - t * ex, y - t * ey))
        if nearest is None or gap < nearest[0]:
            nearest = gap, x, y
    if nearest is None:
        return result
    result.update(minimum_swept_clearance_m=nearest[0], nearest_x_m=nearest[1],
                  nearest_y_m=nearest[2], remaining_seconds=remaining_seconds)
    return dict(result, permitted=nearest[0] > PROTECTED_RADIUS_M,
                reason='active_lidar_clear' if nearest[0] > PROTECTED_RADIUS_M
                       else 'active_lidar_intrusion')


def bounded_command_clearance(snapshot, axes, remaining_seconds, *, forward_limit=False):
    """Pure cached scan adapter. No acquisition, raw output, or motion writer."""
    result = dict(permitted=False, reason='active_lidar_unavailable')
    if not isinstance(snapshot, dict) or snapshot.get('available') is not True:
        if isinstance(snapshot, dict) and snapshot.get('status') == 'CACHE_BUSY':
            result['reason'] = 'active_lidar_cache_busy'
        return result
    if snapshot.get('currentness_fault'):
        return dict(result, reason=snapshot['currentness_fault'])
    age = snapshot.get('age_seconds')
    if type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= MAX_SCAN_AGE_SECONDS:
        return dict(result, reason='active_lidar_stale')
    scan = snapshot.get('scan')
    if not isinstance(scan, dict) or scan.get('frame_id') != LIDAR_FRAME:
        return dict(result, reason='active_lidar_frame_invalid')
    metadata = [scan.get(k) for k in ('angle_min', 'angle_increment', 'range_min', 'range_max')]
    ranges = scan.get('ranges')
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in metadata)
            or metadata[1] == 0 or metadata[2] < 0 or metadata[3] <= metadata[2]
            or not isinstance(ranges, list) or not 1 <= len(ranges) <= MAX_SCAN_SAMPLES):
        return dict(result, reason='active_lidar_geometry_invalid')
    points, counts = [], [0] * 8
    for i, distance in enumerate(ranges):
        if type(distance) not in (int, float) or not math.isfinite(distance) or not metadata[2] <= distance <= metadata[3]:
            continue
        bearing = normalize_angle(metadata[0] + i * metadata[1] + ROTATION_TO_ROBOT_RADIANS)
        if (is_mayday_self_return(bearing, distance)
                or is_chassis_reflector_return(bearing, distance)):
            continue
        x = BASE_X_M + distance * math.cos(bearing)
        y = BASE_Y_M + distance * math.sin(bearing)
        points.append((x, y))
        # Octants in base-frame bearing, including wrapped rear.
        counts[int(((math.atan2(y, x) + math.pi / 8) % (2 * math.pi)) / (math.pi / 4)) % 8] += 1
    decision=protected_sweep(points, counts, axes, remaining_seconds)
    if forward_limit and tuple(axes)==(.15,0.,0.):
        safe_seconds=0.
        if protected_sweep(points,counts,axes,0.)['permitted']:
            travel=axes[0]*remaining_seconds
            for x,y in points:
                if x>0 and abs(y)<=PROTECTED_RADIUS_M:
                    travel=min(travel,x-math.sqrt(max(0.,PROTECTED_RADIUS_M**2-y*y)))
            # Strict >radius admission: one existing native nanosecond inside
            # the analytical limit, not a new physical/timing margin.
            ns=max(0,min(int(remaining_seconds*1e9),math.ceil(travel/axes[0]*1e9)-1))
            if ns>0 and protected_sweep(points,counts,axes,ns/1e9)['permitted']:
                safe_seconds=ns/1e9
        decision['maximum_forward_seconds']=safe_seconds
    return decision
