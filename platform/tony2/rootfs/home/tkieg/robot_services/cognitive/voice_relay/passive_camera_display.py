"""Bounded read-only display adapter over existing JPEGs and AprilTag decoder.

No Runtime/mission/authorization client. No additional camera or YOLO inference.
One process-wide worker, no queue, 350 ms per-robot cadence, 100 ms request budget.
Slow inference is discarded; the ordinary camera response remains available.
"""
import base64
import concurrent.futures
import importlib.util
import io
import json
import math
import os
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import urllib.request

from voice_relay.robot_sensors import SOURCES

MAX_AGE = .5
BUDGET = .1
CADENCE = .35


def load_detector():
    # Reuse the deployed mission's decoder implementation, without importing its
    # Runtime, behavior manager or transports. Pixel boxes need no metric pose.
    path = Path(os.environ.get('MARVIN_DISPLAY_DETECTOR_FILE',
        '/home/tkieg/robot_services/cognitive_deployed/marvin_apriltag.py'))
    spec = importlib.util.spec_from_file_location('_display_apriltag_decoder', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.AprilTagDetector(calibration={})


def yolo_snapshot(url):
    # Existing inference results only. Never call /detect or load a model.
    request = urllib.request.Request(url, headers={'Cache-Control': 'no-cache'}, method='GET')
    with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(request, timeout=.05) as response:
        if response.headers.get_content_type() != 'application/json':
            raise ValueError('yolo_snapshot_content_type')
        body = response.read(3 * 1024 * 1024 + 1)
        if len(body) > 3 * 1024 * 1024:
            raise ValueError('yolo_snapshot_oversized')
        return json.loads(body)


def identity(headers):
    return dict(robot_id=headers.get('x-robot-id'), domain_id=headers.get('x-ros-domain-id'),
        camera_session=headers.get('x-camera-session'), publisher_gid=headers.get('x-camera-publisher-gid'))


def stamp(headers):
    sec, ns = headers['x-mayday-source-stamp-sec'], headers['x-mayday-source-stamp-nanosec']
    if not sec.isdigit() or not ns.isdigit() or not 0 <= int(ns) < 1_000_000_000:
        raise ValueError('invalid_source_stamp')
    return str(int(sec) * 1_000_000_000 + int(ns))


class PassiveCameraDisplay:
    def __init__(self, *, detector_factory=load_detector, snapshot_get=yolo_snapshot, clock=time.monotonic):
        self.clock, self.detector_factory, self.snapshot_get = clock, detector_factory, snapshot_get
        self.worker = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera-display')
        self.slot = threading.Lock()
        self.last = {}
        self.detectors = {}
        self.saved = {}  # At most one matched JPEG response per robot; never a tracker.

    def attach(self, robot, body, headers, *, started, yolo_url=None):
        """Optional UI request only. Return original bytes on busy/expired/error."""
        fallback = dict(mode='passive', robot_id=robot, reason='passive_observation_unavailable')
        now = self.clock()
        if now - self.last.get(robot, -math.inf) < CADENCE or not self.slot.acquire(blocking=False):
            fallback['reason'] = 'passive_observation_busy_or_rate_limited'
            return self._fallback(robot, body, headers, fallback, started)
        self.last[robot] = now
        future = self.worker.submit(self._run, robot, body, dict(headers), started, yolo_url)
        # Release only when native inference REALLY finishes, not on timeout.
        future.add_done_callback(lambda _: self.slot.release())
        try:
            return future.result(timeout=BUDGET)
        except concurrent.futures.TimeoutError:
            fallback['reason'] = 'passive_observation_budget_exceeded'
        except Exception as exc:
            fallback['reason'] = 'passive_observation_failed'
            fallback['error_type'] = type(exc).__name__  # No payloads/credentials.
        return self._fallback(robot, body, headers, fallback, started)

    def _fallback(self, robot, body, headers, reason, started):
        saved = self.saved.get(robot)
        if saved:
            jpeg, original, metadata, source_at = saved
            age = self.clock() - source_at
            if (identity(original) == identity(headers) and 0 <= age < MAX_AGE
                    and int(stamp(original)) >= int(stamp(headers))):
                # Retain the genuinely matched image between bounded decodes.
                # Display evidence must not replace a newer native camera frame.
                # Repeated source stamps never refresh the browser's lifetime.
                paired_headers = dict(original)
                paired_headers.update({'x-frame-age-seconds': str(age),
                    'x-frame-proxy-preselect-seconds': str(self.clock() - started)})
                return jpeg, paired_headers, metadata
            self.saved.pop(robot, None)
        return body, headers, reason

    def _run(self, robot, body, headers, started, yolo_url):
        from PIL import Image
        source = SOURCES[robot]
        origin = identity(headers)
        if origin['robot_id'] != robot or origin['domain_id'] != str(source['domain_id']) or not all(origin.values()):
            raise ValueError('passive_source_identity_invalid')
        yolo, yolo_reason = [], 'no_robot_scoped_yolo_source'
        # Existing YOLO is commissioned to Mayday only. Jackie never reads it.
        if robot == 'mayday' and yolo_url:
            before = self.clock()
            try:
                snapshot = self.snapshot_get(yolo_url)
                f = snapshot.get('frame')
                paired_identity = {k.lower(): v for k, v in f['identity'].items()} if isinstance(f, dict) else {}
                age = f['age_seconds'] + self.clock() - before if f else math.inf
                expected_url = source['camera_url'].rstrip('/') + '/camera/latest.jpg'
                if (snapshot.get('camera_url') == expected_url and identity(paired_identity) == origin
                        and type(age) in (int, float) and 0 <= age < MAX_AGE
                        and isinstance(f.get('source_frame_stamp_ns'), str) and f['source_frame_stamp_ns'].isdigit()
                        and int(f['source_frame_stamp_ns']) >= int(stamp(headers))):
                    # An older inference snapshot is not a replacement for the
                    # current camera JPEG, even while both are individually fresh.
                    candidate = base64.b64decode(f['jpeg_base64'], validate=True)
                    with Image.open(io.BytesIO(candidate)) as image:
                        dimensions = image.size
                    if not candidate or len(candidate) > 2 * 1024 * 1024 or dimensions != (f['image_width'], f['image_height']):
                        raise ValueError('yolo_frame_geometry_invalid')
                    body = candidate
                    sec, ns = divmod(int(f['source_frame_stamp_ns']), 1_000_000_000)
                    headers.update({'x-mayday-source-stamp-sec': str(sec), 'x-mayday-source-stamp-nanosec': str(ns),
                        'x-frame-age-seconds': str(f['age_seconds'] + self.clock() - before), 'x-frame-proxy-preselect-seconds': str(self.clock() - started)})
                    yolo = [{k: item.get(k) for k in ('label', 'confidence', 'x1', 'y1', 'x2', 'y2', 'image_width', 'image_height')}
                            for item in snapshot.get('detections', [])[:24] if isinstance(item, dict)]
                    yolo_reason = 'matched_existing_inference'
                else:
                    yolo_reason = 'yolo_frame_missing_expired_or_mismatched'
            except Exception as exc:
                yolo_reason = 'yolo_snapshot_unavailable_' + type(exc).__name__
        with Image.open(io.BytesIO(body)) as image:
            width, height = image.size
        # Bound native source age using monotonic intervals, not ROS wall time.
        source_at = started + float(headers.get('x-frame-proxy-preselect-seconds', 0)) - float(headers['x-frame-age-seconds'])
        if not 0 <= self.clock() - source_at < MAX_AGE:
            return body, headers, dict(mode='passive', robot_id=robot, reason='source_frame_expired')
        detector = self.detectors.get(robot)
        if detector is None:
            detector = self.detectors[robot] = self.detector_factory()
        frame = SimpleNamespace(data=body, width=width, height=height, source_frame_stamp_ns=int(stamp(headers)),
            received_monotonic_seconds=source_at, received_at=None)
        result = detector.detect(frame)
        if (result.get('source_frame_stamp_ns') != frame.source_frame_stamp_ns
                or result.get('image_width') != width or result.get('image_height') != height):
            raise ValueError('detector_frame_provenance_mismatch')
        metadata = dict(mode='passive', **origin, source_frame_stamp_ns=stamp(headers),
            image_width=width, image_height=height, reason='observed', yolo_reason=yolo_reason, yolo=yolo,
            apriltag={key: result.get(key) for key in ('valid', 'reason', 'decode_completed', 'family', 'marker_id',
                'bbox', 'corners', 'quality')})
        if not 0 <= self.clock() - source_at < MAX_AGE:
            metadata.update(reason='source_frame_expired', apriltag=None, yolo=[])
        # Bound the header; do not let unexpectedly large inference data fail JPEG delivery.
        if len(json.dumps(metadata, ensure_ascii=True)) > 12000:
            metadata.update(yolo=[], yolo_reason='display_metadata_oversized')
        if metadata['reason'] == 'observed' and (result.get('valid') is True or yolo):
            self.saved[robot] = (body, dict(headers), metadata, source_at)
        else:
            self.saved.pop(robot, None)
        return body, headers, metadata
