"""Retained command sequence only. Fake HTTP/ROS, real non-actuating C++ guard."""
import json
from collections import Counter
from pathlib import Path
import pytest
pytest.importorskip('champ_heartbeat',reason='requires isolated offline Bridge fixtures')
from test_bridge_active_lidar_ownership import connected
from test_champ_heartbeat import gate,rig
from champ_heartbeat import START


def test_retained_success_command_sequence_at_080_has_no_duplicate_native_actions(rig,monkeypatch,tmp_path):
    data=json.loads((Path(__file__).parent/'test_fixtures/apriltag/search080-retained-action-sequence.json').read_text())
    assert data['source_mission_id']=='mission-0bd8fd97'
    assert Counter(a['action_type'] for a in data['actions'])=={'SEARCH_LEFT':37,'TURN_LEFT':5,'FORWARD':6}
    g,node,adapter,manager=rig
    client,fence,current,requests=connected(rig,monkeypatch)
    manager.lidar_reader=manager.lidar_admission_reader=lambda:pytest.fail('Existing scoped demo consulted LiDAR')
    results=[]
    for a in data['actions']:
        search=a['action_type']=='SEARCH_LEFT'
        alignment=a['action_type'] in ('TURN_LEFT','TURN_RIGHT')
        yaw=.80 if search else (.40 if a['angular_z']>0 else -.40) if alignment else a['angular_z']
        out=client.motion(linear_x=a['linear_x'],angular_z=yaw,duration=a['duration'],
            dispatch_guard=lambda:True,native_collision_authority=True,
            supervised_apriltag_demo=True,supervised_apriltag_search=search,
            supervised_apriltag_alignment=alignment)
        assert out['ok'] and out['evidence_valid'] and out['completed_progress_credit']
        assert out['state']=='completed' and out['controller_gait_zero']
        assert out['stop_certificate']['last_request_accepted']
        assert not g.last['active'] and g.last['gait_zero']
        assert client.stop()['ok']
        results.append(dict(action_type=a['action_type'],angular_z=yaw,duration=a['duration'],result=out))
    starts=[p for p in node.messages if p['operation']==START]
    assert len(starts)==len({p['generation'] for p in starts})==48
    assert all(p['angular_z'] in (0.,.40,.80) for p in starts)
    assert all(p['deadline_ns']-p['start_ns'] in (500_000_000,1_000_000_000) for p in starts)
    assert not g.last['active'] and g.last['gait_zero']
    (tmp_path/'retained-command-contract-replay.json').write_text(json.dumps(dict(
        basis=data['basis'],source_mission_id=data['source_mission_id'],
        native_STARTs=len(starts),results=results),indent=2))
