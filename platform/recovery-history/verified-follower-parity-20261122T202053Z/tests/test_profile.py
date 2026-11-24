"""Pure profile/STOP counterexamples; no Runtime, transport or hardware constructed."""
import json,copy,time
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
import cooperative_leader_vision as lv
D=Path(__file__).resolve().parents[1]
def scope(follower):
 leader=next(r for r in lv.IDS if r!=follower)
 parent=NS(robot_id='both',mission_type='FIND_MARVIN_FLEET',target='marvin',mission_id='offline-parent')
 child=NS(robot_id=follower,parent_mission_id=parent.mission_id,mission_id='offline-child',cooperative_target_kind='leader_homing',cooperative_orientation_only=False)
 run=NS(parent=parent,follower=follower,leader=leader,phase='FOLLOWER_HOMING',children={(follower,'join'):child},acoustic_result={'beacon_playback_verified':True})
 ctx=NS(robot_id=follower,behavior_manager=NS(MARVIN_APRILTAG_SEARCH_TURN_SPEED=.80))
 return ctx,child,run
@pytest.mark.parametrize('follower',lv.IDS)
def test_one_motion_profile(follower):
 ctx,child,run=scope(follower);p=lv.homing_profile(follower,run.leader,primary_arrival=True)
 assert p['visual_approach']['forward_linear_x']==.15
 assert p['visual_approach']['forward_seconds']==1.
 assert p['primary_arrival']=='CAMERA_CONFIRMED_LIDAR_PROXIMITY'
 assert 'stop_reference_scale_ratio'not in p['visual_approach']
@pytest.mark.parametrize('follower',lv.IDS)
def test_equal_speeds_and_action_limits(follower):
 ctx,child,run=scope(follower)
 assert lv.homing_movement_limits(run,child)==(64,64)
 assert lv.homing_turn_speed(ctx,child,run)==.40
 assert lv.homing_search_turn_speed(ctx,child,run)==.80
 assert lv.FOLLOWER_VISUAL_SEARCH_MAX_TURNS==25
@pytest.mark.parametrize('follower',lv.IDS)
def test_same_genuine_STOP_scope_is_eligible_for_camera_recovery(follower):
 ctx,child,run=scope(follower)
 a=json.loads(Path('/home/tkieg/mayday_acceptance_runs/read-only-d1eb355c-20261122T193836Z/cooperative.json').read_text())
 cert=a['acquisition']['follower_stop_handoff']['final_verification']['stop_certificate']
 proof=dict(ok=True,native_operation='STOP',robot_id=follower,child_mission_id=child.mission_id,parent_mission_id=run.parent.mission_id,stop_certificate=cert)
 assert lv.camera_reacquisition_stop_current(ctx,child,run,proof,cert)
 bad=copy.deepcopy(cert);bad['generation']+=1
 assert not lv.camera_reacquisition_stop_current(ctx,child,run,proof,bad)
 proof['ok']=False
 assert not lv.camera_reacquisition_stop_current(ctx,child,run,proof,cert)
