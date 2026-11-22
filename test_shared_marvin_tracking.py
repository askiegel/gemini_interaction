"""Shared read-only accessor, actual HTTP callers and frozen before/after contract."""
import copy,json,os,pathlib,threading
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import pytest
from runtime import CognitiveRuntime
from mission_manager import MissionManager
from mission_types import create_mission
from tracking_state import build_tracking_state
from runtime_api import RuntimeAPIHandler
from marvin_tracking_display import get_marvin_tracking,jackie_display_snapshot
from voice_relay import server
from test_jackie_matched_overlay import replay

E=pathlib.Path(os.environ['SHARED_TRACKING_EVIDENCE'])if os.environ.get('SHARED_TRACKING_EVIDENCE')else None
CONTRACT=json.loads((pathlib.Path(__file__).parent/'test_fixtures/marvin_tracking/shared_accessor_contract.json').read_text())

def mayday(monkeypatch):
 rt=CognitiveRuntime.__new__(CognitiveRuntime);rt._state_lock=threading.RLock();rt.running=True;rt._control_generation=0
 rt.mission_manager=MissionManager();rt.world_model=NS(robot_state={'runtime_state':'EXECUTING'})
 rt.started_at=None;rt.last_result=None;rt.last_error=None;rt.forward_interlock=None
 rt._lidar_status=lambda:{};rt._marvin_navigation_shadow_health=lambda:{}
 mission=create_mission('FIND_OBJECT',target='marvin',marvin_target_mode='apriltag');mission.robot_id='mayday';rt.mission_manager.submit_mission(mission)
 stamp=1792189147522410545
 tracker=dict(active=True,matched=True,quality=1.,threshold=1.,source_frame_stamp_ns=stamp,received_monotonic_seconds=100.,
  image_width=640,image_height=480,bbox=dict(x1=160,y1=180,x2=240,y2=260),apriltag=dict(valid=True,family='36h11',marker_id=0,
  corners=[[160,180],[240,180],[240,260],[160,260]],center_x=200.,center_y=220.))
 rt.tracking_state=build_tracking_state(dict(behavior='FIND_OBJECT',target='marvin',state='ADVANCING',source_frame_stamp_ns=stamp,opencv_tracker=tracker))
 monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:100.1)
 return rt,mission

def runtime_get(rt,robot):
 h=object.__new__(RuntimeAPIHandler);h.path='/find-marvin/robots/'+robot+'/tracking';h.server=NS(runtime=rt);h.send_json=Mock();h.do_GET()
 return h.send_json.call_args.args

def relay(rt,robot):
 h=object.__new__(server.VoiceRelayHandler);h.path='/dashboard/marvin-tracking'if robot=='mayday'else'/dashboard/robots/jackie/marvin-tracking';h.send_json=Mock()
 def transport(method,url,**kw):
  assert method=='GET'and url=='http://127.0.0.1:8770/find-marvin/robots/'+robot+'/tracking'and kw=={'timeout':.5}
  code,data=runtime_get(rt,robot);return dict(ok=code==200,status_code=code,data=json.loads(json.dumps(data)))
 with patch.object(server,'request_json',side_effect=transport)as calls:h.do_GET()
 assert calls.call_count==1 and h.send_json.call_args.args[0]==200
 return h.send_json.call_args.args[1]

@pytest.mark.parametrize('case',['active','legacy_robot_none','legacy_robot_empty','jackie_active','both_active','not_running',
 'idle','completed','other_type','other_target','expired','inactive_tracking','missing_tracker'])
def test_mayday_public_response_matches_deployed_baseline_exactly(monkeypatch,case):
 rt,m=mayday(monkeypatch)
 if case=='legacy_robot_none':m.robot_id=None
 elif case=='legacy_robot_empty':m.robot_id=''
 elif case=='jackie_active':m.robot_id='jackie'
 elif case=='both_active':m.robot_id='both'
 elif case=='not_running':rt.running=False
 elif case=='idle':rt.mission_manager.active_mission=None
 elif case=='completed':m.status='COMPLETED'
 elif case=='other_type':m.mission_type='OTHER'
 elif case=='other_target':m.target='other'
 elif case=='expired':monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:100.5)
 elif case=='inactive_tracking':rt.tracking_state['active']=False
 elif case=='missing_tracker':rt.tracking_state['marvin_tracker']=None
 before=CONTRACT['legacy_mayday_cases'][case];after=relay(rt,'mayday')
 assert set(after)=={'tracker'}and json.dumps(before,sort_keys=True)==json.dumps(after,sort_keys=True)
 if case=='active':
  assert after['tracker']['marker_id']==0 and after['tracker']['source_frame_stamp_ns']=='1792189147522410545'
  if E is not None:(E/'mayday-before-after.json').write_text(json.dumps(dict(before=before,after=after),indent=2))

@pytest.mark.parametrize('robot',['mayday','jackie'])
def test_both_runtime_and_dashboard_routes_use_the_single_accessor(monkeypatch,replay,robot):
 rt=mayday(monkeypatch)[0]if robot=='mayday'else replay()[0]
 with patch('marvin_tracking_display.get_marvin_tracking',wraps=get_marvin_tracking)as accessor:
  output=relay(rt,robot)
 accessor.assert_called_once_with(rt,robot,diagnostics=robot=='jackie')
 assert output['tracker']['marker_id']==0


def test_jackie_shared_result_matches_existing_scoped_projection_including_jpeg(replay):
 rt,camera,o,record,mission,context=replay();before=copy.deepcopy(context.tracking_state)
 actual=get_marvin_tracking(rt,'jackie',diagnostics=True)
 assert actual==jackie_display_snapshot(rt,diagnostics=True)
 assert actual['mission_id']==mission.mission_id and actual['tracker']['robot_id']=='jackie'
 assert actual['frame']['source_frame_stamp_ns']==str(o['source_frame_stamp_ns'])
 assert actual['frame']['camera_session']==actual['tracker']['camera_session']
 assert actual['frame']['publisher_gid']==actual['tracker']['publisher_gid']
 assert context.tracking_state==before
 wire=relay(rt,'jackie');wire.pop('overlay_request_id');assert wire==actual
 if E is not None:(E/'jackie-shared-wire.json').write_text(json.dumps(actual))

@pytest.mark.parametrize('owner',['mayday','jackie'])
def test_simultaneous_cached_robot_contexts_never_exchange_observations(monkeypatch,replay,owner):
 scoped,camera,obs,record,jmission,jcontext=replay();rt,mm=mayday(monkeypatch)
 # Keep the recorded Jackie receipt in the same isolated clock domain.
 rt.tracking_state['marvin_tracker']['received_monotonic_seconds']=obs['opencv_tracker']['received_monotonic_seconds']
 monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:obs['opencv_tracker']['received_monotonic_seconds']+.1)
 rt._find_marvin_fleet=NS(contexts={'jackie':jcontext,'mayday':NS(tracking_state={'marvin_tracker':'unused scoped Mayday sentinel'})})
 rt.mission_manager.active_mission=jmission if owner=='jackie'else mm
 mout=get_marvin_tracking(rt,'mayday');jout=get_marvin_tracking(rt,'jackie',diagnostics=True)
 if owner=='mayday':
  assert mout['tracker']['marker_id']==0 and mout['mission_id']==mm.mission_id
  assert jout['tracker']is None and jout['overlay_diagnostics']['reason']=='no_active_jackie_mission'
 else:
  assert mout['tracker']is None and jout['tracker']['robot_id']=='jackie'
  assert jout['mission_id']==jmission.mission_id and jout['frame']['source_frame_stamp_ns']==str(obs['source_frame_stamp_ns'])

@pytest.mark.parametrize('fault,reason',[('idle','no_active_jackie_mission'),('stale','tracking_expired'),('publisher','frame_provenance_unverified')])
def test_shared_accessor_keeps_jackie_idle_freshness_and_provenance_rules(replay,monkeypatch,fault,reason):
 rt,camera,o,record,m,c=replay()
 if fault=='idle':m.status='COMPLETED'
 elif fault=='stale':monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:o['opencv_tracker']['received_monotonic_seconds']+.5)
 else:record['publisher_gid']='mayday-publisher'
 data=relay(rt,'jackie');assert data['tracker']is None and'frame'not in data
 assert data['overlay_diagnostics']['reason']==reason

def test_active_mission_identity_and_read_only_access(monkeypatch):
 rt,m=mayday(monkeypatch);rt._find_marvin_fleet=Mock();before=copy.deepcopy(rt.tracking_state)
 data=get_marvin_tracking(rt,'mayday');assert data['mission_id']==m.mission_id
 assert rt.tracking_state==before and not rt._find_marvin_fleet.mock_calls
 data['tracker']['bbox']['x1']=0;assert rt.tracking_state==before

@pytest.mark.parametrize('robot',['unknown','both',''])
def test_unknown_robot_never_falls_back_to_parent_tracking(monkeypatch,robot):
 rt,_=mayday(monkeypatch)
 with pytest.raises(ValueError,match='unknown_robot'):get_marvin_tracking(rt,robot)
 if robot:
  code,data=runtime_get(rt,robot);assert code==404 and data['error']=='unknown_robot'

@pytest.mark.parametrize('response',[{'ok':False,'data':None},{'ok':True,'data':{'robot_id':'jackie','tracker':{'marker_id':0}}}])
def test_mayday_delivery_loss_or_wrong_robot_preserves_empty_contract(response):
 h=object.__new__(server.VoiceRelayHandler);h.path='/dashboard/marvin-tracking';h.send_json=Mock()
 with patch.object(server,'request_json',return_value=response):h.do_GET()
 h.send_json.assert_called_once_with(200,{'tracker':None})
