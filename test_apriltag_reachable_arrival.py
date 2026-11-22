"""Real retained corner measurements; generated suffixes never imply history."""
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
from marvin_apriltag import AprilTagObserver, evaluate_tag_arrival, marker_measurements
from test_marvin_apriltag import offline, arrival_runtime, observe, image
from test_marvin_apriltag_visual_reference import reference
from test_marvin_apriltag_arrival_tolerance import collision_mission
from test_find_marvin_closed_loop import motions

RETAINED = json.loads((Path(__file__).parent /
    'test_fixtures/apriltag/reachable-stopping-observations.json').read_text())


def under_policy(value, config):
    out = copy.deepcopy(value)
    def visit(x):
        if isinstance(x, dict):
            if x.get('family') == '36h11': x['arrival_reference'] = copy.deepcopy(config)
            for v in list(x.values()):
                if isinstance(v, (dict, list)): visit(v)
        elif isinstance(x, list):
            for v in x: visit(v)
    visit(out)
    return out


def retained_pair(monkeypatch, pair, config):
    tags = under_policy(pair, config)
    clock = [tags[0]['received_monotonic_seconds']]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    monkeypatch.setattr('time.sleep', lambda s: clock.__setitem__(0, clock[0]+s))
    def fetch():
        t = tags.pop(0); clock[0] = t['received_monotonic_seconds']
        return SimpleNamespace(source_frame_stamp_ns=t['source_frame_stamp_ns'], tag=t)
    observer = AprilTagObserver(fetch, calibration=config)
    observer.detector.detect = lambda f: f.tag
    return observer.observe(), clock


def test_thresholds_follow_measured_lower_envelope_without_claiming_new_metric_distance():
    measured = [marker_measurements(t['corners']) for r in RETAINED['runs'] for t in r['pair']]
    minima = [min(row[i] for row in measured) for i in range(3)]
    assert [math.floor(x/step)*step for x, step in zip(minima, [5, 5, 500])] == [135, 130, 17500]
    c = reference()
    assert [c[k] for k in ['minimum_width_pixels', 'minimum_height_pixels',
        'minimum_area_pixels_squared']] == [135., 130., 17500.]
    assert len(c['threshold_evidence_missions']) == 4
    assert 'not independently measured' in c['threshold_basis']
    assert 'nominal_earliest_camera_distance_m' not in c


@pytest.mark.parametrize('index', range(4))
def test_actual_refusal_pair_is_a_new_size_candidate_but_not_three_observation_proof(monkeypatch, index):
    run = RETAINED['runs'][index]
    current = reference()
    old = dict(current, **current['previous_arrival_policy'])
    p, clock = retained_pair(monkeypatch, run['pair'], old)
    assert not evaluate_tag_arrival(p)['candidate']
    revised = under_policy(p, current)
    assert evaluate_tag_arrival(revised)['candidate']
    assert len(revised['apriltag_support']) == 2
    # Refusal was before START; all original motion/accounting evidence stays known.
    assert run['refusal']['http_status'] == 409
    assert run['refusal']['reason'] == 'active_lidar_intrusion'
    assert not run['refusal']['transport_attempted'] and not run['refusal']['completed_progress_credit']
    rt, _ = arrival_runtime(); b = rt.behavior_manager; b.preview = revised
    b.reacquire_find_marvin_v2 = lambda **kw: dict(preview_result=copy.deepcopy(revised))
    out = rt._confirm_marvin_visual_arrival(rt.observe_find_marvin_v2(), lambda: True)
    assert not out['ok']  # Never duplicate two historical frames into success.


def test_actual_successful_three_frame_sequence_still_completes(monkeypatch):
    frames = under_policy(RETAINED['successful_three_observations'], reference())
    clock = [frames[0]['received_monotonic_seconds']]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    monkeypatch.setattr('time.sleep', lambda s: clock.__setitem__(0, clock[0]+s))
    rt, _ = arrival_runtime(); b = rt.behavior_manager; b.preview = frames[0]
    tail = iter(frames[1:])
    def fresh(**kw):
        p = next(tail); clock[0] = p['received_monotonic_seconds']
        return dict(preview_result=p)
    b.reacquire_find_marvin_v2 = fresh
    out = rt._confirm_marvin_visual_arrival(rt.observe_find_marvin_v2(), lambda: True)
    assert out['ok'] and len(out['visual_frames']) == 3
    assert [p['source_frame_stamp_ns'] for p in out['visual_frames']] == [p['source_frame_stamp_ns'] for p in frames]


def test_nearer_but_still_farther_native_pair_remains_below_arrival_goal(monkeypatch):
    p = under_policy(RETAINED['farther_preceding_observation'], reference())
    monkeypatch.setattr('time.monotonic', lambda: p['received_monotonic_seconds'])
    assert not evaluate_tag_arrival(p)['candidate']


@pytest.mark.parametrize('fault', ['far', 'wrong_id', 'missing', 'stale', 'uncentered'])
def test_invalid_or_far_target_cannot_arrive(fault):
    p = observe(cal=reference(), size=140)
    if fault == 'far': p = observe(cal=reference(), size=100)
    elif fault == 'wrong_id': p['apriltag']['marker_id'] = 1
    elif fault == 'missing': p['identity_confirmed'] = False
    elif fault == 'stale': p['apriltag']['received_monotonic_seconds'] -= 2
    else: p = observe(cal=reference(), size=140, center=560)
    assert not evaluate_tag_arrival(p)['candidate']


@pytest.mark.parametrize('fault', ['far', 'wrong_id', 'camera_stale', 'stop', 'owner', 'delivery', 'cancel'])
def test_unrelated_obstacle_or_uncertain_command_still_blocks_completion(tmp_path, monkeypatch, fault):
    result, state, events = collision_mission(tmp_path, monkeypatch, fault)
    assert result['state'] != 'SAFE_APPROACH_COMPLETE'
    assert state['attempts'] == 2 and len(motions(events)) == 1


def test_generated_reachable_size_completes_on_visual_criterion_without_lidar_refusal(tmp_path, monkeypatch):
    from test_apriltag_display_only_mission import demo_bundle
    rt,b,robot,events,clock = demo_bundle(tmp_path,monkeypatch)
    select=b.set_marvin_target_mode
    def smaller(mode):
        select(mode)
        if mode=='apriltag':
            from test_marvin_apriltag import frame
            def fetch():
                clock[0]+=50_000_000
                return frame(image(size=140 if motions(events) else 60),stamp=clock[0])
            b._marvin_apriltag_observer.fetch_frame=fetch
    b.set_marvin_target_mode=smaller
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    assert len(motions(events))==result['completed_forward_actions']==1
    assert len(result['safe_approach_evidence']['visual_frames'])==3
    assert not result['blocked_wait_history']
