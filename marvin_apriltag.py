"""AprilTag camera observations for the existing Find Marvin controller.

No robot, Gemini, YOLO, World Model or motion transports. The marker side is
nominal CAD geometry. Arrival uses an operator-positioned stationary image
reference. Optional metric pose additionally requires complete verified camera
intrinsics, distortion, base transform and an explicit uncertainty bound.
"""
import json
import math
import os
from requests.exceptions import Timeout as RequestsTimeout, ConnectionError as RequestsConnectionError
from urllib3.exceptions import ReadTimeoutError as StreamReadTimeoutError
import time
from functools import lru_cache
from pathlib import Path
from datetime import datetime, timezone

import cv2
import numpy as np

def camera_read_timed_out(exc):
    # Requests wraps streamed-body urllib3 read timeouts in ConnectionError.
    # Other connection/HTTP/decoder failures are not timeout retries.
    return (isinstance(exc, (TimeoutError, RequestsTimeout))
        or isinstance(exc, RequestsConnectionError) and bool(exc.args)
        and isinstance(exc.args[0], StreamReadTimeoutError))


TAG_SOURCE = 'apriltag_36h11_id0'
TAG_FAMILY = '36h11'
TAG_ID = 0
MARKER_LENGTH_M = .080
ARRIVAL_GOAL_M = .305
MAX_FRAME_AGE_SECONDS = 1.0
# Existing cooperative source-currentness requirement, distinct from legacy receipt age.
MAX_SOURCE_AGE_SECONDS = .75


class MaydayAprilTagCamera:
    """Use the existing provenance-checked raw reader, not display substitutions."""
    def __init__(self, *, opener=None, clock=None, wall_ns=None, clock_evidence=None, timeout_seconds=1.):
        from cooperative_leader_vision import LeaderCamera
        self.clock, self.wall_ns = clock or time.monotonic, wall_ns or time.time_ns
        self.clock_evidence, self.timeout_seconds = clock_evidence, timeout_seconds
        self.reader = LeaderCamera('mayday', opener=opener, clock=self.clock)

    def fetch_frame(self):
        from dataclasses import replace
        from cooperative_leader_vision import LeaderCameraEvidenceError
        from semantic_vision import StaleCameraFrame
        started, wall_started = self.clock(), self.wall_ns()
        try:
            value = self.reader.read(timeout_seconds=self.timeout_seconds)  # Original Mayday socket allowance; .75 s source bound.
        except LeaderCameraEvidenceError as exc:
            if str(exc) in ('leader_camera_stale', 'leader_camera_upstream_unavailable',
                            'leader_camera_upstream_jpeg_body_timeout'):
                raise StaleCameraFrame('mayday_apriltag_source_unavailable:' + str(exc)) from exc
            raise
        except ValueError as exc:
            if str(exc) == 'leader_camera_age_invalid':
                raise StaleCameraFrame('mayday_apriltag_source_timing_unavailable') from exc
            raise
        from marvin_imu_yaw import CLOCK_MAX_AGE_SECONDS, CLOCK_SLEW_BOUND, CLOCK_STABLE_PROBES, PASSIVE_CLOCK_MAX_RTT_SECONDS
        try:
            proof = self.clock_evidence() if callable(self.clock_evidence) else {}
            now, wall = self.clock(), self.wall_ns()
            lower, upper = proof.get('offset_lower_seconds'), proof.get('offset_upper_seconds')
            measured, evaluated = proof.get('measured_monotonic_seconds'), proof.get('evaluated_monotonic_seconds')
            if (proof.get('ready') is not True or proof.get('robot_id') != 'mayday' or proof.get('domain_id') != 42
                    or not all(number(x) for x in (lower, upper, measured, evaluated)) or lower > upper
                    or max(abs(lower), abs(upper)) > .5 + CLOCK_SLEW_BOUND * CLOCK_MAX_AGE_SECONDS
                    or not 0 <= now - measured <= CLOCK_MAX_AGE_SECONDS
                    or not 0 <= now - evaluated <= CLOCK_MAX_AGE_SECONDS
                    or proof.get('stable_probes', 0) < CLOCK_STABLE_PROBES
                    or not number(proof.get('round_trip_seconds'))
                    or not 0 <= proof['round_trip_seconds'] <= PASSIVE_CLOCK_MAX_RTT_SECONDS
                    or type(wall) is not int or type(wall_started) is not int
                    or abs((wall - wall_started) / 1e9 - (now - started)) > .002):
                raise ValueError('source_clock_unverified')
            # Offset is independently bounded robot-wall minus PC-wall. Never
            # subtract the unsynchronized source and PC stamps without it.
            source_age = ((wall - value['source_frame_stamp_ns']) / 1e9 + upper
                + CLOCK_SLEW_BOUND * (now - evaluated))
            if source_age < 0:
                raise ValueError('source_clock_future')
            current_bound = max(source_age,
                value['source_age_at_receipt_bound_seconds'] + now - value['received_monotonic_seconds'])
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError) as exc:
            raise StaleCameraFrame('mayday_apriltag_source_clock_unavailable') from exc
        if not 0 <= current_bound < MAX_SOURCE_AGE_SECONDS:
            raise StaleCameraFrame('mayday_apriltag_source_stale')
        prior = value.get('_apriltag_frame')
        if prior is not None:
            if not 0 <= prior.source_age_at_receipt_bound_seconds + now - prior.received_monotonic_seconds < MAX_SOURCE_AGE_SECONDS:
                raise StaleCameraFrame('mayday_apriltag_source_stale')
            return prior  # No new origin/clock credit for an old cached source.
        evidence = dict(robot_id='mayday', hostname='minipupperv2', domain_id=42,
            source_session=value['source_session'], publisher_gid=value['publisher_gid'],
            source_frame_stamp_ns=value['source_frame_stamp_ns'], source_clock=proof)
        frame = replace(value['frame'],
            source_age_at_receipt_bound_seconds=current_bound - (now - value['received_monotonic_seconds']),
            source_provenance=evidence)
        value['_apriltag_frame'] = frame
        sink = getattr(self, 'diagnostic_observer', None)
        if callable(sink):
            try:
                sink('camera_source_age', dict(self.reader.last_evidence, source_provenance=evidence))
            except Exception:
                pass
        return frame


def tag_frame_current(tag, *, now=None):
    """Keep receipt and source age separate through processing and dispatch."""
    now = time.monotonic() if now is None else now
    receipt = tag.get('received_monotonic_seconds')
    if not number(receipt) or not 0 <= now - receipt <= MAX_FRAME_AGE_SECONDS:
        return False
    if (tag.get('source_freshness_required') is True or 'source_provenance' in tag
            or 'source_age_at_receipt_bound_seconds' in tag):
        age, source = tag.get('source_age_at_receipt_bound_seconds'), tag.get('source_provenance') or {}
        if not isinstance(source, dict):
            return False
        return bool(number(age) and 0 <= age and age + now - receipt < MAX_SOURCE_AGE_SECONDS
            and source.get('robot_id') == 'mayday' and source.get('hostname') == 'minipupperv2'
            and source.get('domain_id') == 42 and isinstance(source.get('source_clock'), dict)
            and source['source_clock'].get('ready') is True and source.get('source_session')
            and source.get('publisher_gid') and source.get('source_frame_stamp_ns') == tag.get('source_frame_stamp_ns'))
    return True  # Existing Jackie/legacy receipt policy; Mayday boundary always supplies source proof.


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def load_calibration():
    path = os.getenv('MARVIN_APRILTAG_CALIBRATION_FILE')
    if not path:
        return {}
    try:
        with open(path) as f:
            value = json.load(f)
            return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def calibration_valid(c, width, height):
    if not isinstance(c, dict) or type(width) is not int or type(height) is not int or min(width, height) <= 0:
        return False
    try:
        k = np.asarray(c['camera_matrix'], dtype=float)
        d = np.asarray(c['distortion_coefficients'], dtype=float)
        t = np.asarray(c['base_from_camera'], dtype=float)
        return bool(c.get('verified') is True and isinstance(c.get('reference'), str) and c['reference'].strip()
            and c.get('marker_length_m') == MARKER_LENGTH_M
            and c.get('marker_size_definition') == 'outer_black_border'
            and c.get('image_width') == width and c.get('image_height') == height
            and k.shape == (3, 3) and np.isfinite(k).all()
            and k[0, 0] > 0 and k[1, 1] > 0
            and 0 < k[0, 2] < width and 0 < k[1, 2] < height
            and np.allclose([k[0, 1], k[1, 0]], [0, 0])
            and np.allclose(k[2], [0, 0, 1])
            and d.size in (4, 5, 8, 12, 14) and np.isfinite(d).all()
            and t.shape == (4, 4) and np.isfinite(t).all()
            and np.allclose(t[3], [0, 0, 0, 1])
            and np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5)
            and np.isclose(np.linalg.det(t[:3, :3]), 1.)
            and number(c['max_reprojection_error_px']) and c['max_reprojection_error_px'] > 0
            and number(c['distance_uncertainty_m']) and c['distance_uncertainty_m'] > 0)
    except (KeyError, TypeError, ValueError):
        return False


def operator_reference_valid(value):
    """Operator's actual decoded still; no metric camera calibration implied."""
    try:
        image=value['reference_image'];width,height=image['width'],image['height']
        corners=np.asarray(image['corners'],dtype=float)
        area=marker_measurements(corners)[2]
        return bool(type(value.get('schema'))is int and value['schema']==1
            and value.get('policy')=='operator_reference_apriltag_area'
            and value.get('family')==TAG_FAMILY and type(value.get('marker_id'))is int and value['marker_id']==TAG_ID
            and value.get('scope')=='cooperative_find_marvin_leader_only'
            and type(value.get('confirmation_observations'))is int and value['confirmation_observations']==2
            and value.get('metric_distance_required')is False
            and type(width)is int and type(height)is int and min(width,height)>2
            and type(image.get('sha256'))is str and len(image['sha256'])==64
            and all(x in '0123456789abcdef'for x in image['sha256'])
            and corners.shape==(4,2) and np.isfinite(corners).all()
            and cv2.isContourConvex(corners.astype(np.float32))
            and (corners[:,0]>0).all()and(corners[:,0]<width-1).all()
            and (corners[:,1]>0).all()and(corners[:,1]<height-1).all()
            and number(value.get('minimum_normalized_area'))and 0<value['minimum_normalized_area']<1
            and math.isclose(value['minimum_normalized_area'],area/(width*height),rel_tol=1e-10,abs_tol=1e-12))
    except(KeyError,TypeError,ValueError,cv2.error,IndexError):return False


@lru_cache(maxsize=1)
def load_operator_arrival_reference():
    value=json.loads((Path(__file__).parent/'config/cooperative_arrival.json').read_text())
    if not operator_reference_valid(value):raise ValueError('operator_arrival_reference_invalid')
    return value


def required_arrival_observations(evidence):
    if evidence.get('arrival_basis')!='operator_reference_apriltag_area':return 3
    profile=(evidence.get('arrival_reference')or{}).get('operator_arrival_reference')
    if (not operator_reference_valid(profile) or profile!=load_operator_arrival_reference()
            or evidence.get('required_observations')!=2):return None
    return 2


def visual_reference_valid(c, width, height):
    """Operator-positioned image reference; no metric pose is implied."""
    if isinstance(c,dict)and 'operator_arrival_reference'in c:
        return bool(type(width)is int and type(height)is int and min(width,height)>2
                    and operator_reference_valid(c['operator_arrival_reference']))
    return bool(isinstance(c, dict) and c.get('verified') is True
        and c.get('arrival_method') == 'stationary_apparent_size'
        and isinstance(c.get('reference'), str) and c['reference'].strip()
        and c.get('marker_length_m') == MARKER_LENGTH_M
        and c.get('marker_size_definition') == 'outer_black_border'
        and c.get('reference_camera_distance_m') == ARRIVAL_GOAL_M
        and type(width) is int and type(height) is int and min(width, height) > 2
        and c.get('image_width') == width and c.get('image_height') == height
        and type(c.get('valid_reference_detections')) is int and c['valid_reference_detections'] >= 10
        and number(c.get('minimum_width_pixels')) and 0 < c['minimum_width_pixels'] < width - 2
        and number(c.get('minimum_height_pixels')) and 0 < c['minimum_height_pixels'] < height - 2
        and number(c.get('minimum_area_pixels_squared'))
        and 0 < c['minimum_area_pixels_squared'] < (width - 2) * (height - 2))


def marker_measurements(q):
    q = np.asarray(q, dtype=float)
    sides = np.linalg.norm(np.roll(q, -1, axis=0) - q, axis=1)
    area = abs(float(np.sum(q[:,0] * np.roll(q[:,1], -1) - q[:,1] * np.roll(q[:,0], -1)))) / 2
    return float((sides[0] + sides[2]) / 2), float((sides[1] + sides[3]) / 2), area


class AprilTagDetector:
    def __init__(self, calibration=None):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        params = cv2.aruco.DetectorParameters()
        params.errorCorrectionRate = 0.0  # Require the uncorrected dictionary code.
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        # The close 80 mm marker spans ~165 px. The default 23 px threshold
        # window misses its low-contrast border in retained native images.
        params.adaptiveThreshWinSizeMax = 103
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)
        self.calibration = load_calibration() if calibration is None else calibration

    def detect(self, frame):
        stamp, receipt = frame.source_frame_stamp_ns, frame.received_monotonic_seconds
        result = dict(family=TAG_FAMILY, marker_id=None, valid=False,
            source_frame_stamp_ns=stamp, received_monotonic_seconds=receipt,
            source_timestamp=(datetime.fromtimestamp(stamp // 1_000_000_000, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S")
                + f".{stamp % 1_000_000_000:09d}Z") if type(stamp) is int and stamp >= 0 else None,
            receipt_timestamp=frame.received_at, marker_length_m=MARKER_LENGTH_M,
            arrival_reference=dict(self.calibration) if visual_reference_valid(self.calibration, frame.width, frame.height) else None,
            marker_size_basis='operator_confirmed_CAD_outer_black_border',
            image_width=frame.width, image_height=frame.height,
            pose=dict(valid=False, reason='apriltag_metric_calibration_unverified'))
        age = getattr(frame, 'source_age_at_receipt_bound_seconds', None)
        source = getattr(frame, 'source_provenance', None)
        if age is not None or source is not None:
            result.update(source_freshness_required=True,
                source_age_at_receipt_bound_seconds=age, source_provenance=source)
        if type(stamp) is not int or stamp < 0 or not tag_frame_current(result):
            return dict(result, reason='apriltag_camera_frame_stale_or_unidentified')
        image = cv2.imdecode(np.frombuffer(frame.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is None or image.shape != (frame.height, frame.width):
            return dict(result, reason='apriltag_camera_decode_invalid')
        corners, ids, rejected = self.detector.detectMarkers(image)
        ids = [] if ids is None else ids.ravel().tolist()
        result.update(detected_ids=ids, rejected_quads=len(rejected), decode_completed=True)
        chosen = [c.reshape(4, 2) for c, i in zip(corners, ids) if i == TAG_ID]
        if not chosen:
            return dict(result, reason='apriltag_id0_absent')
        if len(chosen) != 1:
            return dict(result, reason='apriltag_id0_ambiguous')
        q = chosen[0].astype(np.float64)
        if (not np.isfinite(q).all() or not cv2.isContourConvex(q.astype(np.float32))
                or np.min(q[:, 0]) <= 0 or np.max(q[:, 0]) >= frame.width - 1
                or np.min(q[:, 1]) <= 0 or np.max(q[:, 1]) >= frame.height - 1):
            return dict(result, reason='apriltag_corners_invalid_or_clipped')
        sides = np.linalg.norm(np.roll(q, -1, axis=0) - q, axis=1)
        if min(sides) < 8:  # A 6-bit payload plus two border cells needs 8 pixels.
            return dict(result, reason='apriltag_corners_degenerate')
        homography = cv2.getPerspectiveTransform(np.float32([[0,0],[1,0],[1,1],[0,1]]), q.astype(np.float32))
        center = cv2.perspectiveTransform(np.float32([[[.5,.5]]]), homography)[0, 0]
        result.update(valid=True, marker_id=TAG_ID, reason='apriltag_id0_decoded',
            corners=q.tolist(), center_x=float(center[0]), center_y=float(center[1]),
            width_pixels=float((sides[0] + sides[2]) / 2),
            height_pixels=float((sides[1] + sides[3]) / 2),
            apparent_area_pixels_squared=marker_measurements(q)[2],
            bbox=dict(x1=float(q[:,0].min()), y1=float(q[:,1].min()),
                      x2=float(q[:,0].max()), y2=float(q[:,1].max())),
            quality=dict(decoded=True, error_correction_rate=0., corner_refinement='SUBPIX'))
        result['pose'] = self.pose(q, frame.width, frame.height)
        return result

    def pose(self, q, width, height):
        c = self.calibration
        if not calibration_valid(c, width, height):
            return dict(valid=False, reason='apriltag_metric_calibration_unverified')
        s = MARKER_LENGTH_M / 2
        points = np.array([[-s,s,0],[s,s,0],[s,-s,0],[-s,-s,0]], np.float64)
        k = np.array(c['camera_matrix'], np.float64)
        d = np.array(c['distortion_coefficients'], np.float64)
        try:
            ok, rotations, translations, _ = cv2.solvePnPGeneric(points, q, k, d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            solutions = []
            for r, t in zip(rotations, translations):
                projected, _ = cv2.projectPoints(points, r, t, k, d)
                error = float(np.sqrt(np.mean(np.sum((projected.reshape(4,2) - q)**2, axis=1))))
                base = np.array(c['base_from_camera']) @ np.r_[t.ravel(), 1.]
                distance = float(np.linalg.norm(base[:2]))
                rotation, _ = cv2.Rodrigues(r)
                depths = (rotation @ points.T + t)[2]
                if np.all(depths > 0) and t[2,0] > 0 and base[0] > 0 and error <= c['max_reprojection_error_px']:
                    solutions.append(dict(camera_translation_m=t.ravel().tolist(),
                        base_translation_m=base[:3].tolist(), base_horizontal_range_m=distance,
                        camera_range_m=float(np.linalg.norm(t)), reprojection_error_px=error))
            if not ok or not solutions:
                return dict(valid=False, reason='apriltag_pose_unverified')
            # Planar ambiguity must not make arrival appear closer. Retain every
            # admissible solution and use the conservative range plus uncertainty.
            best = min(solutions, key=lambda p:p['reprojection_error_px'])
            return dict(best, valid=True, reason='apriltag_calibrated_pose',
                arrival_range_upper_m=max(p['base_horizontal_range_m'] for p in solutions) + c['distance_uncertainty_m'],
                distance_uncertainty_m=c['distance_uncertainty_m'], calibration_reference=c['reference'],
                admissible_solutions=solutions)
        except (ValueError, cv2.error):
            return dict(valid=False, reason='apriltag_pose_unverified')


def tag_identity_valid(value, *, now=None):
    if not isinstance(value, dict) or value.get('identity_source') != TAG_SOURCE or value.get('target_mode') != 'apriltag':
        return False
    tag = value.get('apriltag') or (value.get('opencv_tracker') or {}).get('apriltag') or {}
    t = value.get('opencv_tracker') or {}
    stamp = value.get('source_frame_stamp_ns')
    receipt = tag.get('received_monotonic_seconds')
    now = time.monotonic() if now is None else now
    try:
        q = np.asarray(tag.get('corners'), dtype=float)
        support = value.get('apriltag_support')
        if q.shape != (4, 2) or not np.isfinite(q).all():
            return False
        h = cv2.getPerspectiveTransform(np.float32([[0,0],[1,0],[1,1],[0,1]]), q.astype(np.float32))
        center = cv2.perspectiveTransform(np.float32([[[.5,.5]]]), h)[0,0]
        if (q.shape != (4, 2) or not np.isfinite(q).all()
                or not cv2.isContourConvex(q.astype(np.float32))
                or not isinstance(support, list) or len(support) != 2
                or [x.get('source_frame_stamp_ns') for x in support] != [value.get('identity_source_frame_stamp_ns'), stamp]
                or not all(x.get('valid') is True and type(x.get('marker_id')) is int and x['marker_id'] == TAG_ID
                    and tag_frame_current(x, now=now) for x in support)
                or tag.get('source_freshness_required') is True and (
                    not all(x.get('source_freshness_required') is True for x in support)
                    or len({tuple((x.get('source_provenance') or {}).get(k) for k in
                        ('robot_id', 'hostname', 'domain_id', 'source_session', 'publisher_gid'))
                        for x in support}) != 1)
                or tag.get('decode_completed') is not True
                or (tag.get('quality') or {}).get('error_correction_rate') != 0.
                or not all(number(tag.get(k)) for k in ('center_x', 'center_y', 'width_pixels', 'height_pixels'))
                or not np.allclose(center, [tag['center_x'], tag['center_y']])
                or not np.allclose(center, [t.get('center_x'), t.get('center_y')])
                or not (0 < q[:,0].min() < q[:,0].max() < tag['image_width'] - 1
                    and 0 < q[:,1].min() < q[:,1].max() < tag['image_height'] - 1)
                or not all(np.isclose(tag['bbox'][key], actual) for key, actual in zip(
                    ('x1','y1','x2','y2'), (q[:,0].min(),q[:,1].min(),q[:,0].max(),q[:,1].max())))):
            return False
    except (TypeError, ValueError, KeyError, cv2.error):
        return False
    return bool(value.get('identity_confirmed') is True and value.get('target_found') is True
        and tag.get('family') == TAG_FAMILY and type(tag.get('marker_id')) is int and tag['marker_id'] == TAG_ID
        and tag.get('valid') is True and tag.get('source_frame_stamp_ns') == stamp
        and type(stamp) is int and type(value.get('identity_source_frame_stamp_ns')) is int
        and value['identity_source_frame_stamp_ns'] < stamp
        and t.get('source_frame_stamp_ns') == stamp and t.get('active') is True and t.get('matched') is True
        and tag_frame_current(tag, now=now)
        and tag.get('bbox') == t.get('bbox') and len(tag.get('corners') or []) == 4)


def evaluate_tag_found(value, *, now_monotonic=None):
    """Identity/reporting evidence only; never arrival or motion authority.

    Reaching one existing size test is a near-target cue for the explicitly
    incomplete demo result. Calibrated approach still needs every size test.
    """
    result = dict(identified=False, near_target=False, motion_authorized=False)
    now = time.monotonic() if now_monotonic is None else now_monotonic
    if not tag_identity_valid(value, now=now):
        return result
    support = value['apriltag_support']
    if not all(number(t.get('received_monotonic_seconds'))
            and 0 <= now-t['received_monotonic_seconds'] <= MAX_FRAME_AGE_SECONDS
            for t in support):
        return result
    result['identified'] = True
    reference = value['apriltag'].get('arrival_reference')
    if not visual_reference_valid(reference, value['apriltag']['image_width'], value['apriltag']['image_height']):
        return result
    if 'operator_arrival_reference'in reference:
        arrival=evaluate_tag_arrival(value,now_monotonic=now_monotonic)
        return dict(result,near_target=arrival.get('candidate')is True,
                    near_target_basis='operator_reference_decoded_tag_area')
    minimum = [reference[k] for k in ('minimum_width_pixels', 'minimum_height_pixels',
                                     'minimum_area_pixels_squared')]
    try:
        centered = all(
            t.get('arrival_reference') == reference
            and abs((t['center_x']-t['image_width']/2)/t['image_width']) <= .30
            for t in support)
        result['near_target'] = centered and any(actual >= limit for actual, limit in
            zip(marker_measurements(value['apriltag']['corners']), minimum))
    except (KeyError, TypeError, ValueError):
        return result
    result['near_target_basis'] = 'latest_fresh_centered_observation_reaches_an_existing_size_test'
    return result


def evaluate_tag_arrival(value, *, now_monotonic=None):
    base = dict(ok=False, candidate=False, arrived_at_marvin=False, calibration_verified=False,
        arrival_basis='apriltag_stationary_camera_reference', reason='apriltag_identity_unverified',
        reference_camera_distance_m=ARRIVAL_GOAL_M, distance_reference='camera_to_marker_plane',
        metric_pose_required=False)
    if not tag_identity_valid(value, now=now_monotonic):
        return base
    tag = value.get('apriltag') or value['opencv_tracker']['apriltag']
    reference = tag.get('arrival_reference')
    if not visual_reference_valid(reference, tag['image_width'], tag['image_height']):
        return dict(base, reason='apriltag_visual_reference_unverified')
    if 'operator_arrival_reference'in reference:
        profile=reference['operator_arrival_reference']
        base.update(arrival_basis='operator_reference_apriltag_area',reference_camera_distance_m=None,
                    distance_reference=None,arrival_reference=reference,required_observations=2,
                    minimum_normalized_area=profile['minimum_normalized_area'])
        for previous in value['apriltag_support']:
            now=time.monotonic()if now_monotonic is None else now_monotonic
            try:
                width,height=previous['image_width'],previous['image_height']
                q=np.asarray(previous['corners'],dtype=float)
                valid=(previous.get('valid')is True and previous.get('family')==TAG_FAMILY
                    and type(previous.get('marker_id'))is int and previous['marker_id']==TAG_ID
                    and previous.get('decode_completed')is True
                    and (previous.get('quality')or{}).get('error_correction_rate')==0.
                    and previous.get('arrival_reference')==reference
                    and width==tag['image_width']and height==tag['image_height']
                    and number(previous.get('received_monotonic_seconds'))
                    and 0<=now-previous['received_monotonic_seconds']<=MAX_FRAME_AGE_SECONDS
                    and q.shape==(4,2)and np.isfinite(q).all()and cv2.isContourConvex(q.astype(np.float32))
                    and(q[:,0]>0).all()and(q[:,0]<width-1).all()
                    and(q[:,1]>0).all()and(q[:,1]<height-1).all())
                if not valid:return dict(base,reason='operator_arrival_source_unverified')
                measured_width,measured_height,area=marker_measurements(q)
                fraction=area/(width*height)
                if fraction<profile['minimum_normalized_area']and not math.isclose(
                        fraction,profile['minimum_normalized_area'],rel_tol=1e-10,abs_tol=1e-12):
                    return dict(base,ok=True,calibration_verified=True,reason='apriltag_arrival_goal_not_reached')
            except(KeyError,TypeError,ValueError,cv2.error):return dict(base,reason='operator_arrival_geometry_invalid')
        return dict(base,ok=True,candidate=True,calibration_verified=True,reason='apriltag_arrival_candidate',
                    measured_normalized_area=marker_measurements(tag['corners'])[2]/(tag['image_width']*tag['image_height']),
                    measured_normalized_width=tag['width_pixels']/tag['image_width'],
                    measured_normalized_height=tag['height_pixels']/tag['image_height'])
    for previous in value['apriltag_support']:
        receipt = previous.get('received_monotonic_seconds')
        now = time.monotonic() if now_monotonic is None else now_monotonic
        if (previous.get('valid') is not True or previous.get('family') != TAG_FAMILY
                or previous.get('marker_id') != TAG_ID or not number(receipt)
                or not 0 <= now - receipt <= MAX_FRAME_AGE_SECONDS
                or previous.get('arrival_reference') != reference
                or abs((previous['center_x'] - previous['image_width'] / 2) / previous['image_width']) > .30):
            return dict(base, reason='apriltag_arrival_support_unverified')
        # Measure the actual decoded corner quad, never a padded tracking box.
        width, height, area = marker_measurements(previous['corners'])
        if (width < reference['minimum_width_pixels'] or height < reference['minimum_height_pixels']
                or area < reference['minimum_area_pixels_squared']):
            return dict(base, ok=True, calibration_verified=True, reason='apriltag_arrival_goal_not_reached')
    return dict(base, ok=True, candidate=True, calibration_verified=True,
        reason='apriltag_arrival_candidate', arrival_reference=reference,
        measured_width_pixels=tag['width_pixels'], measured_height_pixels=tag['height_pixels'],
        measured_area_pixels_squared=marker_measurements(tag['corners'])[2])


class AprilTagObserver:
    """Two advancing decoded camera frames, using the existing bounded wait."""
    def __init__(self, fetch_frame, *, calibration=None, timeout_seconds=3., poll_seconds=.02):
        self.fetch_frame = fetch_frame
        self.detector = AprilTagDetector(calibration)
        self.timeout_seconds, self.poll_seconds = timeout_seconds, poll_seconds
        self.last_stamp = -1

    def _diagnostic(self, kind, metadata):
        sink = getattr(self, 'diagnostic_observer', None)
        if callable(sink):
            try:
                sink(kind, metadata)
            except Exception:
                pass

    def observe(self, *, minimum_stamp=None, guard=None, deadline=None,
                wait_before_search=False, initial_frame=None, absence_after=None, timeout_handler=None,
                timeout_seconds=None):
        if timeout_seconds is not None and (not number(timeout_seconds) or timeout_seconds <= 0):
            raise ValueError('apriltag_observation_timeout_invalid')
        local_deadline = time.monotonic() + (self.timeout_seconds if timeout_seconds is None else timeout_seconds)
        if deadline is not None and not number(deadline):
            raise ValueError('apriltag_observation_deadline_invalid')
        if absence_after is not None and (not wait_before_search
                or not number(absence_after) or absence_after < 0):
            raise ValueError('apriltag_search_observation_bound_invalid')
        deadline = min(local_deadline, deadline) if deadline is not None else local_deadline
        self._diagnostic('camera_window', dict(phase='apriltag_pair',
            acquisition_deadline_monotonic_seconds=deadline))
        floor = max(self.last_stamp, minimum_stamp if type(minimum_stamp) is int else -1)
        observations = []
        waiting_for_valid_pair = False
        early_absence = False
        timeout_attempts = 0
        def pair_is_fresh():
            now = time.monotonic()
            return len(observations) == 2 and all(tag_frame_current(x, now=now) for x in observations)
        while time.monotonic() < deadline:
            if guard is not None:
                guard()
            seeded = initial_frame is not None
            try:
                frame = initial_frame if seeded else self.fetch_frame()
            except (TimeoutError, RequestsTimeout, RequestsConnectionError) as exc:
                if timeout_handler is None or not camera_read_timed_out(exc):
                    raise
                timeout_attempts += 1
                timeout_handler(exc, deadline, timeout_attempts)
                continue  # Same window/floor; only genuinely new fresh frames count.
            initial_frame = None
            if guard is not None:
                guard()
            if type(frame.source_frame_stamp_ns) is int and frame.source_frame_stamp_ns > floor:
                tag = self.detector.detect(frame)
                self._diagnostic('apriltag_detector', dict(source_frame_stamp_ns=frame.source_frame_stamp_ns,
                    received_monotonic_seconds=frame.received_monotonic_seconds,
                    minimum_source_stamp_ns=floor, source_advanced=True, seeded=seeded,
                    family=tag.get('family'), marker_id=tag.get('marker_id'), valid=tag.get('valid'),
                    decode_completed=tag.get('decode_completed'), reason=tag.get('reason'),
                    acquisition_deadline_monotonic_seconds=deadline))
                floor = frame.source_frame_stamp_ns
                # The caller has established this source after verified STOP.
                # An invalid seed is only a source floor: retain the ordinary
                # two-new-frame observation/reacquisition behavior.
                if seeded and tag.get('valid') is not True:
                    continue
                observations = (observations + [tag])[-2:]
                if pair_is_fresh():
                    if all(x.get('valid') is True for x in observations):
                        break
                    if all(x.get('reason') == 'apriltag_id0_absent' for x in observations):
                        # Initial acquisition is unchanged. Only completed
                        # SEARCH may end its window early on current negatives.
                        early_absence = (wait_before_search and absence_after is not None
                            and time.monotonic() >= absence_after)
                        if early_absence or not wait_before_search and not waiting_for_valid_pair:
                            break
                if len(observations) == 2:
                    waiting_for_valid_pair = True
                # A newly decoded source is progress: acquire the next frame
                # promptly, including after a miss during pursuit reacquisition.
                # Cached sources still reach the original bounded poll sleep.
                if tag.get('valid') is True or tag.get('decode_completed') is True:
                    continue
            else:
                self._diagnostic('apriltag_source_check', dict(source_frame_stamp_ns=frame.source_frame_stamp_ns,
                    minimum_source_stamp_ns=floor, source_advanced=False,
                    predicate='integer_source_stamp_strictly_advances',
                    acquisition_deadline_monotonic_seconds=deadline))
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(self.poll_seconds, remaining))
        if len(observations) != 2:
            self._diagnostic('camera_timeout', dict(predicate='decoded_observation_count_equals_two',
                error='apriltag_new_camera_frame_timeout', decoded_observation_count=len(observations),
                last_source_stamp_ns=floor, acquisition_deadline_monotonic_seconds=deadline))
            raise ValueError('apriltag_new_camera_frame_timeout')
        first, tag = observations
        self.last_stamp = tag['source_frame_stamp_ns']
        expired = time.monotonic() >= deadline
        fresh_pair = pair_is_fresh()
        current = not expired and fresh_pair
        found = current and first['valid'] and tag['valid']
        # Pursuit reacquisition keeps its full window; completed SEARCH may
        # return current negatives at its scoped early bound. Frozen camera
        # evidence or a mixed pair cannot become absence on timeout.
        absent = fresh_pair and (
            wait_before_search and expired
            or current and (not waiting_for_valid_pair or early_absence)) and all(
            x.get('reason') == 'apriltag_id0_absent' for x in observations)
        self._diagnostic('apriltag_pair_result', dict(source_frame_stamp_ns=tag['source_frame_stamp_ns'],
            identity_source_frame_stamp_ns=first['source_frame_stamp_ns'], expired=expired,
            fresh_pair=fresh_pair, target_found=found, target_absence_confirmed=absent,
            acquisition_deadline_monotonic_seconds=deadline))
        tracker = dict(active=found, matched=found, quality=1. if found else 0., threshold=1.,
            quality_kind='dictionary_decode_acceptance_not_probability',
            bbox=tag.get('bbox') if found else None, target_bbox=tag.get('bbox') if found else None,
            target_extent_verified=found, image_width=tag['image_width'], image_height=tag['image_height'],
            center_x=tag.get('center_x'), center_y=tag.get('center_y'),
            source_frame_stamp_ns=tag['source_frame_stamp_ns'], received_monotonic_seconds=tag['received_monotonic_seconds'],
            apriltag=tag)
        return dict(ok=True, preview=True, read_only=True, authoritative=False, executed=False,
            target='marvin', target_mode='apriltag', source='marvin_apriltag',
            target_found=found, identity_confirmed=found, identity_source=TAG_SOURCE,
            identity_source_frame_stamp_ns=first['source_frame_stamp_ns'],
            source_frame_stamp_ns=tag['source_frame_stamp_ns'], received_monotonic_seconds=tag['received_monotonic_seconds'],
            source_timestamp=tag['source_timestamp'], bbox=tracker['bbox'], image_width=tag['image_width'], image_height=tag['image_height'],
            apriltag=tag, apriltag_support=observations, opencv_tracker=tracker, target_absence_confirmed=absent,
            apriltag_pair_reacquired=waiting_for_valid_pair,
            camera_acquisition_failure=('apriltag_acquisition_window_expired'
                if expired and not absent else None),
            motion_authorized_marvin_candidate=found,
            reason='marvin_identity_not_confirmed' if absent else 'apriltag_id0_decoded' if found else 'apriltag_detection_unverified')
