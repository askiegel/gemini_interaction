"""Retained successful mission geometry; synthetic stationary frames and timing.

All command/STOP transports are fakes. No physical improvement is inferred from
this replay: the mission did not retain the discarded baseline JPEG or its timing.
"""
import copy
import json
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from marvin_apriltag import AprilTagObserver
from test_find_marvin_closed_loop import motions
from test_marvin_apriltag import offline, tag_mission_bundle
from test_marvin_apriltag_visual_reference import reference

RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/apriltag/post-stop-reuse-mission.json').read_text())


def replay(tmp_path, monkeypatch, *, fetch_seconds=.05, stop_during_seed=False):
    rt, b, robot, events, clock = tag_mission_bundle(tmp_path, monkeypatch)
    config = reference()
    (tmp_path/'tag-calibration.json').write_text(json.dumps(config))
    calls, motion_timing, decoded = [], [], []
    original_request = rt.robot_client._request
    def transport(method, path, payload=None):
        if path == '/motion':
            start = time.monotonic()
            out = original_request(method, path, payload)
            motion_timing.append(dict(start=start, end=time.monotonic(), payload=payload.copy()))
            return out
        return original_request(method, path, payload)
    rt.robot_client._request = transport
    original_select = b.set_marvin_target_mode
    def select(mode):
        original_select(mode)
        if mode != 'apriltag':
            return
        def fetch():
            stage = len(motions(events))
            clock[0] += round(fetch_seconds*1e9)
            calls.append(dict(stage=stage, receipt=time.monotonic()))
            # New captures of a stationary geometry are hypothetical. Retain
            # actual decoded corners/identity for the corresponding mission step.
            original = (RETAINED['actions'][stage]['tag'] if stage < len(RETAINED['actions'])
                else RETAINED['arrival_tags'][(len(calls)-1) % 3])
            tag = copy.deepcopy(original)
            stamp = 1_000_000_000+len(calls)*50_000_000
            tag.update(source_frame_stamp_ns=stamp, received_monotonic_seconds=time.monotonic(),
                arrival_reference=copy.deepcopy(config))
            return SimpleNamespace(source_frame_stamp_ns=stamp,
                received_monotonic_seconds=tag['received_monotonic_seconds'], tag=tag)
        observer = AprilTagObserver(fetch, calibration=config)
        def detect(frame):
            decoded.append(dict(stage=len(motions(events)), stamp=frame.source_frame_stamp_ns))
            if stop_during_seed and len(motions(events)) == 1:
                rt.submit_intent(dict(intent='STOP'))
            return copy.deepcopy(frame.tag)
        observer.detector.detect = detect
        b._marvin_apriltag_observer = observer
    b.set_marvin_target_mode = select
    started = time.monotonic()
    rt.submit_intent(dict(intent='FIND_OBJECT', target='marvin', marvin_target_mode='apriltag'))
    result = rt.run_once()
    gaps = [motion_timing[i]['start']-motion_timing[i-1]['end']
        for i in range(1, len(motion_timing))]
    first_pairs = []
    for action in result.get('progress_diagnostics', {}).get('actions', []):
        camera = action.get('first_new_post_action_camera') or {}
        stopped = action.get('stopped_monotonic_seconds')
        if stopped is not None and camera.get('received_monotonic_seconds') is not None:
            first_pairs.append(camera['received_monotonic_seconds']-stopped)
    metrics = dict(fetch_seconds=fetch_seconds, camera_fetches=len(calls),
        first_post_action_identity_waits_s=first_pairs,
        first_post_action_identity_wait_sum_s=sum(first_pairs),
        intercommand_verified_zero_gaps_s=gaps, intercommand_verified_zero_sum_s=sum(gaps),
        elapsed_s=time.monotonic()-started, motions=motions(events),
        final_state=result['state'], reported_found=result.get('marvin_found'),
        arrival_observations=len((result.get('safe_approach_evidence') or {}).get('visual_frames', [])),
        stop_calls=events.count('stop'), calls=calls, decoded=decoded)
    if stop_during_seed:
        status = rt.get_status()
        assert status['runtime_state'] == 'STOPPED' and status['active_mission'] is None
        assert not status['queue'] and status['last_result']['behavior'] == 'STOP'
    return result, metrics


@pytest.mark.parametrize('fetch_seconds', [.02, .05, .10])
def test_retained_mission_preserves_actions_and_arrival(tmp_path, monkeypatch, fetch_seconds):
    result, metrics = replay(tmp_path, monkeypatch, fetch_seconds=fetch_seconds)
    expected = [('forward', a['linear_x'], a['duration']) if a['linear_x'] else
        ('turn', 'RIGHT' if a['yaw'] < 0 else 'LEFT', .40, a['duration'])
        for a in RETAINED['actions']]
    assert metrics['motions'] == expected
    assert result['state'] == 'SAFE_APPROACH_COMPLETE'
    assert result['completed_forward_actions'] == 10 and result['actions_executed'] == 20
    assert result['marvin_found'] and result['safe_approach_complete']
    assert metrics['arrival_observations'] == 3
    assert metrics['first_post_action_identity_wait_sum_s'] == pytest.approx(20*3*fetch_seconds)
    assert metrics['intercommand_verified_zero_sum_s'] == pytest.approx(19*3*fetch_seconds)
    for stage in range(1, 20):
        assert len([c for c in metrics['calls'] if c['stage'] == stage]) == 3
    evidence = result['safe_approach_evidence']
    assert len({p['source_frame_stamp_ns'] for p in evidence['visual_frames']}) == 3
    assert result['stop_result']['ok'] and evidence['safe_approach_complete']


def test_stop_during_seed_decode_prevents_next_movement(tmp_path, monkeypatch):
    result, metrics = replay(tmp_path, monkeypatch, stop_during_seed=True)
    assert len(metrics['motions']) == 1
    assert result['state'] == 'STOPPED' and result['behavior'] == 'STOP'
    assert metrics['stop_calls'] >= 2
