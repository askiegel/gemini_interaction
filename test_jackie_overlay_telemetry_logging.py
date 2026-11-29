"""Focused read-only telemetry and proxy boundaries; every transport is fake."""
import copy,io,json,logging,pathlib,threading,urllib.error
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import pytest
from marvin_tracking_display import jackie_display_snapshot
from tracking_state import build_tracking_state
from runtime_api import RuntimeAPIHandler
from voice_relay import server
from voice_relay.robot_sensors import RobotSensors,SensorUnavailable,camera_failure_record,_diagnostic_text

STAMP=1793660805925622395
ROOT=pathlib.Path(__file__).parent/'test_fixtures/jackie/22c00efb_overlay.json'
OBS=json.loads(ROOT.read_text())

class Reader:
    def __init__(self):
        self.identity=dict(robot_id='jackie',hostname='jackie',domain_id=43,session='jackie-session')
        self.graph=dict(domain_id=43,camera_publishers=['jackie-publisher'])
        self.frames={STAMP:dict(source_frame_stamp_ns=str(STAMP),source_session='jackie-session',publisher_gid='jackie-publisher',
            received_monotonic_seconds=OBS['received_monotonic_seconds'],source_age_at_receipt_bound_seconds=.01)}
    def fetch_frame(self):raise AssertionError('Telemetry must not acquire a frame')

@pytest.fixture
def scoped(monkeypatch):
    monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:OBS['received_monotonic_seconds']+.05)
    reader=Reader();tracking=build_tracking_state(dict(OBS,behavior='FIND_OBJECT',target='marvin',state='ADVANCING'))
    c=NS(robot_id='jackie',_state_lock=threading.RLock(),_lease_mission_id='mission-jackie',
        _behavior_execution_generation=7,_control_generation=7,tracking_state=tracking,
        behavior_manager=NS(marvin_camera_frame_fetch=reader.fetch_frame))
    mission=NS(robot_id='jackie',mission_type='FIND_OBJECT',target='marvin',status='ACTIVE',mission_id='mission-jackie')
    rt=NS(_state_lock=threading.RLock(),running=True,_control_generation=9,
        mission_manager=NS(get_active_mission=lambda:mission),_find_marvin_fleet=NS(contexts={'jackie':c}),
        tracking_state={'marvin_tracker':{'source':'MAYDAY_GLOBAL_MUST_NOT_BE_USED'}})
    return rt,c,reader,mission


def test_existing_jackie_detection_is_projected_without_mutation_or_capture(scoped):
    rt,c,reader,mission=scoped;before=copy.deepcopy(c.tracking_state)
    out=jackie_display_snapshot(rt);t=out['tracker']
    assert out['robot_id']=='jackie' and out['mission_id']=='mission-jackie'
    assert t['source_frame_stamp_ns']==str(STAMP) and t['bbox']==OBS['opencv_tracker']['bbox']
    assert t['marker_id']==0 and t['family']=='36h11' and t['robot_id']=='jackie' and t['domain_id']==43
    assert t['camera_session']=='jackie-session' and t['publisher_gid']=='jackie-publisher'
    assert t['quality']==1 and t['quality_kind']=='dictionary_decode_acceptance_not_probability'
    assert t['age_ms']==pytest.approx(60) and c.tracking_state==before
    assert 'received_monotonic_seconds'not in t

@pytest.mark.parametrize('fault',['no_context','global_only','wrong_robot','wrong_mission','inactive_mission','wrong_target',
    'runtime_stopped','unowned_context','retired_execution','missing_tracker','expired_tracker','wrong_source',
    'missing_frame','wrong_frame_session','wrong_publisher','wrong_domain','wrong_reader','stale_source','invalid_source_age'])
def test_telemetry_never_uses_global_or_missing_expired_unbound_data(scoped,monkeypatch,fault):
    rt,c,r,m=scoped
    if fault in ['no_context','global_only']:rt._find_marvin_fleet.contexts={}
    elif fault=='wrong_robot':m.robot_id='mayday'
    elif fault=='wrong_mission':c._lease_mission_id='another-mission'
    elif fault=='inactive_mission':m.status='COMPLETED'
    elif fault=='wrong_target':m.target='another-target'
    elif fault=='runtime_stopped':rt.running=False
    elif fault=='unowned_context':c._behavior_execution_generation=None
    elif fault=='retired_execution':c._control_generation+=1
    elif fault=='missing_tracker':c.tracking_state['marvin_tracker']=None
    elif fault=='expired_tracker':c.tracking_state['marvin_tracker']['received_monotonic_seconds']-=.5
    elif fault=='wrong_source':c.tracking_state['marvin_tracker']['source']='runtime_opencv_marvin'
    elif fault=='missing_frame':r.frames={}
    elif fault=='wrong_frame_session':r.frames[STAMP]['source_session']='foreign-session'
    elif fault=='wrong_publisher':r.frames[STAMP]['publisher_gid']='mayday-publisher'
    elif fault=='wrong_domain':r.identity['domain_id']=42
    elif fault=='wrong_reader':r.identity['robot_id']='mayday'
    elif fault=='stale_source':r.frames[STAMP]['source_age_at_receipt_bound_seconds']=.5
    elif fault=='invalid_source_age':r.frames[STAMP]['source_age_at_receipt_bound_seconds']=float('nan')
    assert jackie_display_snapshot(rt)=={'robot_id':'jackie','tracker':None}


def test_runtime_endpoint_reads_only_existing_context(scoped):
    rt,*_=scoped;h=object.__new__(RuntimeAPIHandler);h.path='/find-marvin/robots/jackie/tracking';h.server=NS(runtime=rt);h.send_json=Mock()
    h.do_GET();code,data=h.send_json.call_args.args;assert code==200 and data['tracker']['robot_id']=='jackie'


def handler(path):
    h=object.__new__(server.VoiceRelayHandler);h.path=path;h.send_json=Mock();h.send_response=Mock();h.send_header=Mock();h.end_headers=Mock();h.wfile=io.BytesIO();return h


def test_dashboard_jackie_endpoint_uses_only_scoped_runtime_url(scoped):
    h=handler('/dashboard/robots/jackie/marvin-tracking');out=jackie_display_snapshot(scoped[0])
    with patch.object(server,'request_json',return_value={'ok':True,'data':out})as get:
        h.do_GET()
    get.assert_called_once_with('GET','http://127.0.0.1:8770/find-marvin/robots/jackie/tracking',timeout=.5)
    assert h.send_json.call_args.args[0]==200
    assert {k:v for k,v in h.send_json.call_args.args[1].items() if k!='overlay_request_id'}==out
    assert len(h.send_json.call_args.args[1]['overlay_request_id'])==32

@pytest.mark.parametrize('reply',[{'ok':False,'data':None},{'ok':True,'data':{'robot_id':'mayday','tracker':{'robot_id':'mayday'}}},
    {'ok':True,'data':{'robot_id':'jackie','tracker':{'robot_id':'mayday'}}}])
def test_dashboard_never_falls_back_to_mayday_on_loss(reply):
    h=handler('/dashboard/robots/jackie/marvin-tracking')
    with patch.object(server,'request_json',return_value=reply):h.do_GET()
    assert h.send_json.call_count==1
    assert h.send_json.call_args.args[0]==200 and h.send_json.call_args.args[1]['robot_id']=='jackie' and h.send_json.call_args.args[1]['tracker']is None
    assert h.send_json.call_args.args[1]['overlay_diagnostics']['reason']in['runtime_transport_failed','runtime_payload_rejected']


def sensor_fixture():
    sources={'jackie':dict(hostname='jackie',domain_id=43,camera_url='http://jackie-camera:8091')}
    status=dict(identity=dict(robot_id='jackie',hostname='jackie',domain_id=43,session='session'),
        ros_ready=True,graph=dict(fresh=True,domain_id=43,camera_publishers=['publisher'],lidar_publishers=['lidar']))
    headers={'x-robot-id':'jackie','x-ros-domain-id':'43','x-camera-session':'session','x-camera-publisher-gid':'publisher','x-frame-age-seconds':'.01'}
    return sources,status,headers

@pytest.mark.parametrize('fault,operation,classification,client_error',[
    ('status_timeout','camera_status_get','transport','sensor_unavailable'),
    ('jpeg_timeout','camera_jpeg_get','transport','sensor_unavailable'),
    ('status_http','camera_status_get','upstream_http_error','sensor_unavailable'),
    ('jpeg_http','camera_jpeg_get','upstream_http_error','sensor_unavailable'),
    ('provenance','camera_provenance_validation','provenance_validation','source_isolation_unverified'),
    ('identity','camera_frame_validation','frame_validation','camera_identity_mismatch'),
    ('stale','camera_frame_validation','frame_validation','camera_stale'),
    ('empty','camera_frame_validation','frame_validation','invalid_payload_size'),
])
def test_camera_503_logs_original_cause_and_preserves_client_response(caplog,fault,operation,classification,client_error):
    sources,status,headers=sensor_fixture()
    def fail():
        if 'http'in fault:raise urllib.error.HTTPError('REPLACE_FROM_ENCRYPTED_RECOVERYjackie-camera:8091/status?token=secret',503,'Service Unavailable',{},io.BytesIO(b'{"reason":"busy","token":"private-token","authorization":"Bearer private-auth"}'))
        raise TimeoutError('upstream read timed out')
    def get_status(url):
        if fault in ['status_timeout','status_http']:fail()
        if fault=='provenance':status['graph']['fresh']=False
        return status
    def get_image(url):
        if fault in ['jpeg_timeout','jpeg_http']:fail()
        if fault=='identity':headers['x-camera-session']='wrong-session'
        if fault=='stale':headers['x-frame-age-seconds']='2'
        return (b''if fault=='empty'else b'jpeg'),headers
    sensors=RobotSensors(sources,get_status,get_image)
    h=handler('/dashboard/robots/jackie/camera-frame')
    with patch.object(server,'_ROBOT_SENSORS',sensors),caplog.at_level(logging.WARNING):h.do_GET()
    h.send_json.assert_called_once_with(503,{'robot_id':'jackie','status':'OFFLINE','ok':False,'error':client_error})
    record=json.loads(next(x.message.split('camera_proxy_failure ',1)[1]for x in caplog.records if x.message.startswith('camera_proxy_failure ')))
    assert record['robot_id']=='jackie' and len(record['request_id'])==32
    assert record['request_path']=='/dashboard/robots/jackie/camera-frame'
    assert record['operation']==operation and record['classification']==classification
    assert record['exception_message'] and record['exception_type']
    if 'http'in fault:
        assert record['upstream_http_status']==503 and record['upstream_error_body']['reason']=='busy'
    text=json.dumps(record)
    for secret in ['private-token','private-auth','user:pass','token=secret']:assert secret not in text


def test_error_body_and_exception_sanitization_do_not_log_authentication_material():
    exc=urllib.error.HTTPError('REPLACE_FROM_ENCRYPTED_RECOVERYcamera/status?api_key=SECRET',502,
        'fetch REPLACE_FROM_ENCRYPTED_RECOVERYcamera/status?token=SECRET Authorization: Bearer SECRET',{},
        io.BytesIO(b'{"error":"temporarily unavailable","detail":{"password":"SECRET","cookie":"SECRET"},"private_data":"SECRET"}'))
    record=camera_failure_record(exc,'jackie',{'operation':'camera_jpeg_get','upstream_url':exc.url},'correlation')
    text=json.dumps(record);assert 'SECRET'not in text and 'user:password'not in text and 'private_data'not in text
    assert record['exception_type']=='HTTPError' and record['upstream_http_status']==502
    assert record['upstream_error_body']['error']=='temporarily unavailable'
    html=urllib.error.HTTPError('http://camera',503,'Unavailable',{},io.BytesIO(b'<html>Authorization: SECRET</html>'))
    assert camera_failure_record(html,'jackie',{},'id')['upstream_error_body']=='[non-JSON error body omitted]'


def test_logging_failure_never_changes_existing_503(caplog):
    h=handler('/dashboard/robots/jackie/camera-frame');sensors=Mock();sensors.camera.side_effect=TimeoutError('timeout')
    with patch.object(server,'_ROBOT_SENSORS',sensors),patch.object(server,'camera_failure_record',side_effect=ValueError('malformed diagnostic')),caplog.at_level(logging.WARNING):h.do_GET()
    assert h.send_json.call_args.args[0]==503 and h.send_json.call_args.args[1]['error']=='sensor_unavailable'
    assert any('diagnostic_unavailable'in x.message for x in caplog.records)


def test_successful_camera_does_not_change_bytes_headers_or_emit_failure(caplog):
    sources,status,headers=sensor_fixture();sensors=RobotSensors(sources,lambda _:status,lambda _:(b'original-jpeg',headers))
    h=handler('/dashboard/robots/jackie/camera-frame')
    with patch.object(server,'_ROBOT_SENSORS',sensors),caplog.at_level(logging.WARNING):h.do_GET()
    assert h.wfile.getvalue()==b'original-jpeg';h.send_response.assert_called_once_with(200);h.send_json.assert_not_called()
    assert not caplog.records


@pytest.mark.parametrize('fault',['status_json','jpeg_content_type','jpeg_http'])
def test_default_http_path_preserves_upstream_status_and_operation(caplog,fault):
    from email.message import Message
    sources,status,headers=sensor_fixture()
    def response(body,kind):
        h=Message();h['Content-Type']=kind
        r=Mock(status=200,headers=h);r.read.return_value=body
        r.__enter__=Mock(return_value=r);r.__exit__=Mock(return_value=False);return r
    calls=[]
    def open_request(req,timeout):
        calls.append(req.full_url);assert timeout==1.0
        assert set(k.lower()for k in req.headers)=={'cache-control'}
        if req.full_url.endswith('/status'):
            return response(b'bad-json'if fault=='status_json'else json.dumps(status).encode(),'application/json')
        if fault=='jpeg_http':raise urllib.error.HTTPError(req.full_url,503,'Unavailable',{},io.BytesIO(b'{"error":"camera_frame_unavailable"}'))
        return response(b'not-jpeg','text/plain')
    sensors=RobotSensors(sources)
    h=handler('/dashboard/robots/jackie/camera-frame')
    with patch('voice_relay.robot_sensors.source_http_opener',return_value=NS(open=open_request)),patch.object(server,'_ROBOT_SENSORS',sensors),caplog.at_level(logging.WARNING):h.do_GET()
    assert h.send_json.call_args.args[0]==503
    record=json.loads(next(x.message.split('camera_proxy_failure ',1)[1]for x in caplog.records if x.message.startswith('camera_proxy_failure ')))
    assert record['upstream_http_status']==(503 if fault=='jpeg_http'else 200)
    assert record['operation']==('camera_status_get'if fault=='status_json'else'camera_jpeg_get')
    assert record['classification']==('upstream_http_error'if fault=='jpeg_http'else'response_validation')
    assert len(calls)==(1 if fault=='status_json'else 2)  # No retries.
