"""Read-only overlay association using recorded mission observations and fake camera."""
import base64,copy,json,pathlib,threading
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import pytest
from marvin_tracking_display import jackie_display_snapshot,negative_apriltag_snapshot
from tracking_state import build_tracking_state
from jackie_fresh_camera import JackieFreshCamera
from semantic_vision import JpegFrame
from voice_relay import server
REC=json.loads((pathlib.Path(__file__).parent/'test_fixtures/jackie/06dfe0cf_overlay.json').read_text())
JPEG=b'isolated-jpeg-fixture-not-live-evidence'

@pytest.fixture
def replay(monkeypatch):
 def make(index=0):
  observation=copy.deepcopy(REC[index]);stamp=observation['source_frame_stamp_ns'];receipt=observation['opencv_tracker']['received_monotonic_seconds']
  reader=JackieFreshCamera(open_request=lambda *_:pytest.fail('No network acquisition'),clock=lambda:receipt+.1)
  reader.identity=dict(robot_id='jackie',hostname='jackie',domain_id=43,session='recorded-session')
  reader.graph=dict(domain_id=43,camera_publishers=['recorded-publisher'])
  record=dict(source_frame_stamp_ns=str(stamp),source_session='recorded-session',publisher_gid='recorded-publisher',
   received_monotonic_seconds=receipt,source_age_at_receipt_bound_seconds=.02,
   _display_jpeg=JPEG,_display_width=640,_display_height=480)
  reader.frames[stamp]=record
  context=NS(robot_id='jackie',_state_lock=threading.RLock(),_lease_mission_id='mission-06dfe0cf',
   _behavior_execution_generation=0,_control_generation=0,tracking_state=build_tracking_state(observation),
   behavior_manager=NS(marvin_camera_frame_fetch=reader.fetch_frame))
  mission=NS(robot_id='jackie',mission_type='FIND_OBJECT',target='marvin',status='ACTIVE',mission_id='mission-06dfe0cf')
  runtime=NS(_state_lock=threading.RLock(),running=True,_control_generation=0,
   mission_manager=NS(get_active_mission=lambda:mission),_find_marvin_fleet=NS(contexts={'jackie':context}))
  monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:receipt+.1)
  return runtime,reader,observation,record,mission,context
 return make

@pytest.mark.parametrize('index',[i for i,x in enumerate(REC)if x['state'] in ['ADVANCING','ALIGNING']])
def test_recorded_positive_returns_exact_captured_jpeg_and_original_identity(replay,index):
 rt,reader,o,record,*_=replay(index);original=copy.deepcopy(record);data=jackie_display_snapshot(rt)
 assert data['tracker']['marker_id']==0 and data['tracker']['family']=='36h11'
 assert data['tracker']['bbox']==o['opencv_tracker']['bbox']
 assert data['frame']['source_frame_stamp_ns']==str(o['source_frame_stamp_ns'])
 assert data['frame']['source_frame_stamp_ns']==data['tracker']['source_frame_stamp_ns']
 assert data['frame']['camera_session']==data['tracker']['camera_session']=='recorded-session'
 assert data['frame']['publisher_gid']==data['tracker']['publisher_gid']=='recorded-publisher'
 assert data['frame']['age_ms']==pytest.approx(120)
 assert base64.b64decode(data['frame']['jpeg_base64'])==JPEG and record==original

@pytest.mark.parametrize('index',[9,12])
def test_recorded_explicit_negative_is_distinct_from_missing_telemetry(replay,index):
 rt,reader,o,*_=replay(index);data=jackie_display_snapshot(rt)
 assert data['tracker']is None and data['detection']['status']=='not_detected'
 assert data['detection']['marker_id']==0 and data['detection']['family']=='36h11'
 assert data['frame']['source_frame_stamp_ns']==data['detection']['source_frame_stamp_ns']
 assert base64.b64decode(data['frame']['jpeg_base64'])==JPEG

@pytest.mark.parametrize('fault',['expired','wrong_session','wrong_publisher','missing_record','wrong_robot','ended','retired_generation','source_stale'])
def test_invalid_and_expired_record_never_returns_image_or_box(replay,monkeypatch,fault):
 rt,reader,o,record,m,c=replay();receipt=o['opencv_tracker']['received_monotonic_seconds']
 if fault=='expired':monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:receipt+.5)
 elif fault=='wrong_session':record['source_session']='other'
 elif fault=='wrong_publisher':record['publisher_gid']='other'
 elif fault=='missing_record':reader.frames={}
 elif fault=='wrong_robot':reader.identity['robot_id']='mayday'
 elif fault=='ended':m.status='COMPLETED'
 elif fault=='retired_generation':c._control_generation=1
 elif fault=='source_stale':record['source_age_at_receipt_bound_seconds']=.41
 assert jackie_display_snapshot(rt)=={'robot_id':'jackie','tracker':None}

@pytest.mark.parametrize('fault',['missing_jpeg','wrong_width','wrong_height'])
def test_never_pairs_unavailable_or_wrong_geometry_bytes(replay,fault):
 rt,r,o,record,*_=replay()
 if fault=='missing_jpeg':record.pop('_display_jpeg')
 elif fault=='wrong_width':record['_display_width']=1280
 else:record['_display_height']=720
 data=jackie_display_snapshot(rt);assert data['tracker']['marker_id']==0 and 'frame'not in data

@pytest.mark.parametrize('fault',['not_decoded','not_absent','unknown_ids','positive_id','wrong_stamp','wrong_receipt'])
def test_missing_invalid_decode_is_not_claimed_as_negative(fault):
 observation=copy.deepcopy(REC[9]);tag=observation['opencv_tracker']['apriltag']
 if fault=='not_decoded':tag['decode_completed']=False
 elif fault=='not_absent':tag['reason']='unverified'
 elif fault=='unknown_ids':tag['detected_ids']=None
 elif fault=='positive_id':tag['detected_ids']=[0]
 elif fault=='wrong_stamp':tag['source_frame_stamp_ns']+=1
 else:tag['received_monotonic_seconds']+=1
 assert negative_apriltag_snapshot(observation)is None

def test_display_bytes_do_not_change_camera_admission_evidence(replay):
 _,reader,o,record,*_=replay();first=copy.deepcopy(record);first['source_frame_stamp_ns']=str(o['source_frame_stamp_ns']-1)
 reader.frames[o['source_frame_stamp_ns']-1]=first
 o=dict(o,identity_source_frame_stamp_ns=o['source_frame_stamp_ns']-1)
 latest=reader.latest_evidence(o);pair=reader.pair_evidence(o)
 assert latest['valid'] and pair['valid'] and '_display_jpeg'not in json.dumps([latest,pair])
 assert set(record)-set(latest)=={'_display_jpeg','_display_width','_display_height'}

def test_existing_scoped_route_preserves_paired_jpeg_without_any_sensor_fetch(replay):
 rt,*_=replay();data=jackie_display_snapshot(rt)
 h=object.__new__(server.VoiceRelayHandler);h.path='/dashboard/robots/jackie/marvin-tracking';h.send_json=Mock()
 with patch.object(server,'request_json',return_value={'ok':True,'data':data})as get:h.do_GET()
 assert h.send_json.call_args.args[0]==200 and {k:v for k,v in h.send_json.call_args.args[1].items() if k!='overlay_request_id'}==data;get.assert_called_once_with('GET','http://127.0.0.1:8770/find-marvin/robots/jackie/tracking',timeout=.5)

def test_original_camera_delivery_and_existing_bound_cache_preserved(monkeypatch):
 from email.message import Message
 headers={'content-type':'image/jpeg','x-robot-id':'jackie','x-ros-domain-id':'43','x-robot-hostname':'jackie',
  'x-camera-session':'session','x-camera-publisher-gid':'publisher','x-camera-lidar-publishers-count':'1',
  'x-camera-lidar-publisher-gid':'lidar','x-frame-age-seconds':'.01','x-frame-proxy-preselect-seconds':'0',
  'x-mayday-source-stamp-sec':'1793663633','x-mayday-source-stamp-nanosec':'780035302'}
 response=NS(status=200,headers=headers,read=lambda _:JPEG)
 class Open:
  def __enter__(self):return response
  def __exit__(self,*_):pass
 clock=[100.]
 def tick():clock[0]+=.001;return clock[0]
 reader=JackieFreshCamera(open_request=lambda *a,**k:Open(),clock=tick)
 monkeypatch.setattr('jackie_fresh_camera._jpeg_dimensions',lambda _:(640,480))
 frame=reader.fetch_frame();assert isinstance(frame,JpegFrame) and frame.data==JPEG
 stamp=frame.source_frame_stamp_ns;original=copy.deepcopy(reader.frames[stamp]);reader.fetch_frame()
 assert reader.frames[stamp]==original
 for i in range(17):
  headers['x-mayday-source-stamp-nanosec']=str(780035303+i);reader.fetch_frame()
 assert len(reader.frames)==16 and stamp not in reader.frames


@pytest.mark.parametrize('tracker',[[], 'invalid', {'apriltag': []}, {'apriltag': 'invalid'}])
def test_malformed_observation_never_changes_tracking_contract(tracker):
 observation=dict(behavior='FIND_OBJECT',target='marvin',state='SEARCHING',opencv_tracker=tracker)
 assert negative_apriltag_snapshot(observation)is None
