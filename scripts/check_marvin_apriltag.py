#!/usr/bin/env python3
"""Stationary camera-only check. No Runtime, robot client, ROS, STOP or missions."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from marvin_apriltag import AprilTagObserver, tag_identity_valid
from semantic_vision import SemanticVisionClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default=os.getenv('VISION_CAMERA_URL'))
    parser.add_argument('--samples', type=int, default=3)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not args.url or not 1 <= args.samples <= 10:
        parser.error('Camera URL required; samples must be between 1 and 10')
    args.output.mkdir(parents=True, exist_ok=False)
    camera = SemanticVisionClient(client=None, model=None, camera_url=args.url, timeout_seconds=1.)
    captured = []
    def fetch():
        frame = camera.fetch_frame()
        name = 'frame-%03d.jpg' % len(captured)
        (args.output / name).write_bytes(frame.data)
        captured.append(dict(file=name, source_frame_stamp_ns=frame.source_frame_stamp_ns,
            receipt_timestamp=frame.received_at, received_monotonic_seconds=frame.received_monotonic_seconds))
        return frame
    # Initialize decoder/subpixel machinery completely before acquiring evidence.
    observer = AprilTagObserver(fetch)
    observations, error = [], None
    try:
        for _ in range(args.samples):
            observation = observer.observe()
            observation['evaluation_monotonic_seconds'] = time.monotonic()
            observation['local_receipt_age_seconds_at_evaluation'] = (
                observation['evaluation_monotonic_seconds'] - observation['received_monotonic_seconds'])
            observations.append(observation)
            if not tag_identity_valid(observation):
                error = 'apriltag_id0_not_verified'
                break
    except Exception as exc:
        error = type(exc).__name__ + ': ' + str(exc)
    finally:
        # No background worker, publisher, ROS node or transport persists.
        result = dict(captured_at=datetime.now(timezone.utc).isoformat(), camera_only=True,
            observations=observations, frames=captured, error=error,
            recognition_passed=error is None and len(observations)==args.samples,
            metric_pose_verified=bool(observations) and all(o['apriltag']['pose']['valid'] for o in observations),
            movement_commanded=False)
        (args.output / 'observations.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('observations','frames')}))
    return 0 if result['recognition_passed'] else 1

if __name__ == '__main__':
    raise SystemExit(main())
