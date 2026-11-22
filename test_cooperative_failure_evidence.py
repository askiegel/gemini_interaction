"""Retained receipts + isolated transports only. No robot or service access."""
import ast,copy,json,socket,threading,time,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import requests
import semantic_vision as sv
import cooperative_find_marvin as fleet_module
import marvin_robot_context as context_module
from marvin_robot_context import _CooperativeCompletion,FindMarvinExecutionContext
from cooperative_find_marvin import FindMarvinFleet,CooperativeRun
from marvin_progress_diagnostics import MarvinProgressDiagnostics
from marvin_apriltag import AprilTagObserver
from behavior_manager import BehaviorManager
from jackie_fresh_camera import JackieFreshCamera
ROOT=Path(__file__).resolve().parent
DATA=json.loads((ROOT/'test_fixtures/cooperative_719dafb0_evidence.json').read_text())
CFG=json.loads((ROOT/'config/find_marvin_robots.json').read_text())
JPEG=b'\xff\xd8\xff\xc0\x00\x11\x08\x01\xe0\x02\x80'+b'\x00'*10+b'\xff\xd9'

class Clock:
 def __init__(self):self.now=100.
 def monotonic(self):return self.now
 def sleep(self,s):self.now+=s

class Response:
 def __init__(self,clock,status=200):
  self.status_code=self.status=status;self.clock=clock
  self.headers={'Content-Type':'image/jpeg','X-Mayday-Source-Stamp-Sec':'1793918142','X-Mayday-Source-Stamp-Nanosec':'341384928','X-Robot-Id':'mayday','X-Camera-Session':'camera-session','X-Camera-Publisher-Gid':'camera-gid','Authorization':'TOP-SECRET','Set-Cookie':'TOP-SECRET'}
 def __enter__(self):return self
 def __exit__(self,*a):return False
 def raise_for_status(self):
  if self.status!=200:raise requests.HTTPError('fixture',response=self)
 def iter_content(self,chunk_size):self.clock.now+=.02;yield JPEG
 def read(self,*a):self.clock.now+=.02;return JPEG

class EvidenceTests(unittest.TestCase):
 def setUp(self):
  p=patch.object(socket.socket,'connect',side_effect=AssertionError('network forbidden'));p.start();self.addCleanup(p.stop)
 def diag(self):
  d=MarvinProgressDiagnostics();d.begin(DATA['mayday_mission_id']);return d
 def comp(self,status=None,response=None):
  d=self.diag();ctx=FindMarvinExecutionContext.__new__(FindMarvinExecutionContext);ctx.robot_id='mayday';ctx.robot_config=CFG['mayday'];ctx.robot_client=NS(base_url=CFG['mayday']['bridge_url'],timeout=3.)
  ctx._cooperative_binding={k:DATA['last_bounded_response'][k]for k in ('controller_session','bridge_epoch')};ctx.forward_interlock=NS(status=lambda:dict(active_forward=False,pending_forward=False,stop_pending=False,last_stop_error=None));ctx.marvin_progress_diagnostics=d
  supplied=DATA['later_status']if status is None else status;ctx._marvin_bridge_ready_and_stopped=lambda:copy.deepcopy(supplied)
  f=FindMarvinFleet.__new__(FindMarvinFleet);f.config=CFG;f.contexts={'mayday':ctx};f.lock=threading.RLock();f.runtime=NS(running=True);f.job=NS(native_bindings={'mayday':ctx._cooperative_binding,'jackie':{}});ctx.parent=NS(_find_marvin_fleet=f)
  c=_CooperativeCompletion(ctx,NS(mission_id=DATA['mayday_mission_id'],parent_mission_id=DATA['parent_mission_id']),lambda:True);c.response=copy.deepcopy(DATA['last_bounded_response']if response is None else response);c.transported=True
  return c,d
 def sink(self,d):return lambda kind,meta:d.record_evidence(kind,dict(meta,mission_id=DATA['mayday_mission_id']))
 def test_actual_first_status_and_receipt_retained_before_cleanup(self):
  s=copy.deepcopy(DATA['later_status']);s['guarded_controller']['generation']=19;c,d=self.comp(s);p=c.stop_proof();self.assertFalse(p['ok']);e=d.snapshot()['first_cooperative_stop_failure']['metadata'];self.assertEqual(e['failed_predicate'],'stationary.controller.generation_matches_owner');self.assertEqual(e['actual_verification_status']['guarded_controller']['generation'],19);self.assertEqual(e['original_native_stop_certificate']['generation'],18)
  s['guarded_controller']['generation']=777;c.context._marvin_bridge_ready_and_stopped=lambda:s;c.stop_proof();self.assertEqual(d.snapshot()['first_cooperative_stop_failure']['metadata'],e)
 def test_actual_rtt_failure_has_precise_predicate(self):
  s=copy.deepcopy(DATA['later_status']);s['controller_status_round_trip_seconds']=.3;c,d=self.comp(s);self.assertFalse(c.stop_proof()['ok']);e=d.snapshot()['first_cooperative_stop_failure']['metadata'];self.assertEqual(e['failed_predicate'],'identity.native.age_plus_rtt_under_250ms');self.assertEqual(e['actual_verification_status']['controller_status_round_trip_seconds'],.3)
 def test_valid_stop_proof_unchanged_and_recorded(self):
  c,d=self.comp();p=c.stop_proof();self.assertTrue(p['ok']);e=d.snapshot()['evidence_events'][-1]['metadata'];self.assertTrue(e['accepted']);self.assertEqual(e['original_native_stop_certificate'],DATA['last_bounded_response']['stop_certificate']);self.assertEqual(e['child_mission_id'],DATA['mayday_mission_id'])
 def test_absent_status_is_unknown_not_fabricated(self):
  c,d=self.comp({});self.assertFalse(c.stop_proof()['ok']);e=d.snapshot()['first_cooperative_stop_failure']['metadata'];self.assertIsNone(e['actual_verification_status']['guarded_controller']);self.assertIsNone(e['actual_verification_status']['controller_status_round_trip_seconds'])
 def test_malformed_stop_response_retains_unknown_certificate(self):
  c,d=self.comp(response='malformed');self.assertFalse(c.stop_proof()['ok']);e=d.snapshot()['first_cooperative_stop_failure']['metadata'];self.assertIsNone(e['original_native_stop_certificate']);self.assertIsNone(e['actual_verification_status'])
 def test_missing_http_evidence_recorded_as_unknown(self):
  d=self.diag();sv._retain_camera_request(self.sink(d),time.monotonic(),None,OSError('not logged'));e=d.snapshot()['evidence_events'][0]['metadata'];self.assertIsNone(e['http_status']);self.assertEqual(e['provenance'],{});self.assertIsNone(e['source_stamp_sec'])
 def test_storage_bounds_and_pinned_failure(self):
  d=self.diag();sink=self.sink(d);sink('camera_timeout',dict(predicate='first'))
  for i in range(2000):sink('camera_request',dict(index=i,provenance={'x-camera-session':'x'*1000},junk=b'not retained'))
  s=d.snapshot();self.assertLessEqual(len(s['evidence_events']),256);self.assertLessEqual(s['evidence_bytes'],256*1024);self.assertGreater(s['evidence_dropped'],0);self.assertEqual(s['first_camera_timeout']['metadata']['predicate'],'first');self.assertNotIn('not retained',json.dumps(s))
 def test_robot_mission_isolation(self):
  d=self.diag();d.record_evidence('camera_request',dict(mission_id='other',robot_id='jackie'));self.assertEqual(d.snapshot()['evidence_events'],[])
 def test_diagnostic_sink_failure_never_changes_stop_result(self):
  c,d=self.comp();c.context._retain_marvin_diagnostic=lambda *a,**kw:(_ for _ in ()).throw(RuntimeError('diagnostic'));self.assertTrue(c.stop_proof()['ok'])
 def test_exact_http_metadata_without_credentials_or_jpeg(self):
  d=self.diag();clock=Clock();client=sv.SemanticVisionClient(client=None,model=None,camera_url='http://fixture',timeout_seconds=1.);client.diagnostic_observer=self.sink(d)
  with patch.object(sv.requests,'get',return_value=Response(clock)),patch('time.monotonic',clock.monotonic):frame=client.fetch_frame()
  e=d.snapshot()['evidence_events'][0]['metadata'];self.assertEqual(frame.source_frame_stamp_ns,1793918142341384928);self.assertEqual(e['http_status'],200);self.assertAlmostEqual(e['elapsed_seconds'],.02);self.assertNotIn('TOP-SECRET',json.dumps(e));self.assertEqual(e['source_stamp_nanosec'],'341384928')
 def test_http_503_unchanged_and_recorded(self):
  d=self.diag();clock=Clock();client=sv.SemanticVisionClient(client=None,model=None,camera_url='http://fixture');client.diagnostic_observer=self.sink(d)
  with patch.object(sv.requests,'get',return_value=Response(clock,503)),patch('time.monotonic',clock.monotonic):
   with self.assertRaises(requests.HTTPError):client.fetch_frame()
  self.assertEqual(d.snapshot()['evidence_events'][0]['metadata']['http_status'],503)
 def test_transport_error_unchanged_and_unknown_http(self):
  d=self.diag();client=sv.SemanticVisionClient(client=None,model=None,camera_url='http://fixture');client.diagnostic_observer=self.sink(d);exc=requests.Timeout('TOP-SECRET')
  with patch.object(sv.requests,'get',side_effect=exc):
   with self.assertRaises(requests.Timeout)as caught:client.fetch_frame()
  self.assertIs(caught.exception,exc);e=d.snapshot()['evidence_events'][0]['metadata'];self.assertIsNone(e['http_status']);self.assertNotIn('TOP-SECRET',json.dumps(e))
 def test_jackie_reader_retains_own_provenance(self):
  d=self.diag();clock=Clock();resp=Response(clock);resp.headers.update({'X-Robot-Id':'jackie','X-Robot-Hostname':'jackie','X-ROS-Domain-Id':'43','X-Camera-Lidar-Publishers-Count':'1','X-Camera-Lidar-Publisher-Gid':'lidar-gid','X-Frame-Age-Seconds':'0.01'})
  reader=JackieFreshCamera(open_request=lambda *a,**kw:resp,clock=clock.monotonic);reader.diagnostic_observer=self.sink(d);f=reader.fetch_frame();e=d.snapshot()['evidence_events'][0]['metadata'];self.assertEqual(e['provenance']['x-robot-id'],'jackie');self.assertEqual(f.source_frame_stamp_ns,1793918142341384928)
 def camera(self,*,frozen=False):
  d=self.diag();clock=Clock();calls=[];b=BehaviorManager.__new__(BehaviorManager);b.marvin_diagnostic_observer=self.sink(d)
  def fetch():
   calls.append(clock.now);clock.now+=.05
   return NS(source_frame_stamp_ns=10 if frozen else 10+len(calls),received_monotonic_seconds=clock.now)
  o=AprilTagObserver.__new__(AprilTagObserver);o.fetch_frame=fetch;o.last_stamp=1;o.timeout_seconds=3.;o.poll_seconds=.05
  def detect(f):
   tag=copy.deepcopy(DATA['positive_tag']);tag.update(source_frame_stamp_ns=f.source_frame_stamp_ns,received_monotonic_seconds=f.received_monotonic_seconds);return tag
  o.detector=NS(detect=detect);o.diagnostic_observer=b._retain_camera_evidence;b._marvin_apriltag_observer=o;b._marvin_apriltag_stopped_at=100.;b._marvin_apriltag_post_search=True;b._strict_v2_current_execution_guard=lambda:None
  return b,d,clock,calls
 def test_actual_post_stop_timeout_predicate_and_fixed_deadline(self):
  b,d,c,calls=self.camera(frozen=True)
  with patch('time.monotonic',c.monotonic),patch('time.sleep',c.sleep):
   with self.assertRaisesRegex(ValueError,'^apriltag_new_camera_frame_timeout$'):b._observe_marvin_apriltag()
  e=d.snapshot()['first_camera_timeout']['metadata'];self.assertEqual(e['predicate'],'post_stop_source_advance_before_deadline');self.assertEqual(e['acquisition_deadline_monotonic_seconds'],101.5);self.assertEqual(e['last_source_stamp_ns'],10);self.assertTrue(e['baseline_established']);self.assertLessEqual(c.now,101.6)
 def test_actual_caller_detector_id0_and_advancement_retained(self):
  b,d,c,calls=self.camera()
  with patch('time.monotonic',c.monotonic),patch('time.sleep',c.sleep):out=b._observe_marvin_apriltag()
  self.assertTrue(out['preview_result']['identity_confirmed']);events=d.snapshot()['evidence_events'];tags=[e['metadata']for e in events if e['kind']=='apriltag_detector'];self.assertEqual([e['marker_id']for e in tags],[0,0]);self.assertTrue(all(e['source_advanced']for e in tags));self.assertTrue(all(e['remaining_acquisition_seconds']>0 for e in tags))
 def test_http_records_share_existing_acquisition_deadline(self):
  b,d,c,calls=self.camera();b._retain_camera_evidence('camera_window',dict(acquisition_deadline_monotonic_seconds=101.5))
  with patch('time.monotonic',c.monotonic):sv._retain_camera_request(b._retain_camera_evidence,100.,Response(c),None,clock=c.monotonic)
  e=d.snapshot()['evidence_events'][-1]['metadata'];self.assertEqual(e['acquisition_deadline_monotonic_seconds'],101.5);self.assertEqual(e['remaining_acquisition_seconds'],1.5)
 def test_initial_follower_path_unmodified(self):
  after=ast.parse((ROOT/'marvin_robot_context.py').read_text())
  def method(tree,name):return next(n for c in tree.body if isinstance(c,ast.ClassDef)and c.name=='_CooperativeCompletion'for n in c.body if isinstance(n,ast.FunctionDef)and n.name==name)
  for name in ['_initial_current','_initial_stop_proof','stop_proof','step_stop','motion']:
   self.assertEqual(DATA['baseline_unchanged_initial_methods'][name],ast.dump(method(after,name)))
 def test_heading_unknown_is_not_measured_rotation(self):
  from marvin_imu_yaw import ImuYawObserver
  o=ImuYawObserver();s=o.snapshot();self.assertFalse(s['integration_valid']);self.assertFalse(s['coverage_eligible']);self.assertIsNone(s['source']);self.assertIsNone(s['source_stamp_ns'])

 def test_camera_decisions_and_deadlines_unchanged_with_sink(self):
  for frozen in [False,True]:
   results=[]
   for enabled in [False,True]:
    b,d,c,calls=self.camera(frozen=frozen)
    if not enabled:b.marvin_diagnostic_observer=None
    with patch('time.monotonic',c.monotonic),patch('time.sleep',c.sleep):
     try:out=b._observe_marvin_apriltag()
     except Exception as exc:out=(type(exc).__name__,str(exc))
    results.append((out,c.now,calls))
   self.assertEqual(results[0],results[1])
 def test_solo_http_fetch_fields_and_timeout_match_baseline(self):
  fn=ast.parse(DATA['baseline_camera_fetch']).body[0];ns=dict(sv.__dict__);exec(compile(ast.Module(body=[fn],type_ignores=[]),'baseline','exec'),ns)
  outputs=[];timeouts=[]
  for f in [ns['fetch_frame'],sv.SemanticVisionClient.fetch_frame]:
   clock=Clock();client=sv.SemanticVisionClient(client=None,model=None,camera_url='http://fixture',timeout_seconds=.75)
   def get(*a,**kw):timeouts.append(kw['timeout']);return Response(clock)
   with patch.object(sv.requests,'get',side_effect=get),patch('time.monotonic',clock.monotonic):out=f(client)
   outputs.append((out.data,out.width,out.height,out.source_frame_stamp_ns,out.received_monotonic_seconds,clock.now))
  self.assertEqual(outputs[0],outputs[1]);self.assertEqual(timeouts,[.75,.75])
 def test_execute_child_scopes_and_restores_camera_sink(self):
  c,d=self.comp();ctx=c.context;ctx.parent._state_lock=threading.RLock();parent=NS(mission_id=DATA['parent_mission_id'],mission_type='FIND_MARVIN_FLEET',robot_id='both');ctx.parent.mission_manager=NS(get_active_mission=lambda:parent);ctx._control_generation=0;ctx._marvin_native_collision_protected=False;ctx.robot_client.motion=lambda *a,**kw:self.fail('motion forbidden');ctx.world_model=NS(update_robot_state=lambda **kw:None);ctx.behavior_manager=BehaviorManager.__new__(BehaviorManager)
  mission=NS(mission_id=DATA['mayday_mission_id'],parent_mission_id=parent.mission_id,robot_id='mayday',target='marvin',marvin_target_mode='apriltag',to_dict=lambda:{})
  def execute(m,**kw):
   ctx.behavior_manager._retain_camera_evidence('camera_window',dict(acquisition_deadline_monotonic_seconds=1000.));return dict(ok=True)
  ctx._execute_normal_marvin_find_mission=execute;result=ctx.execute_child(mission,lambda:True);self.assertTrue(result['ok']);event=d.snapshot()['evidence_events'][0]['metadata'];self.assertEqual(event['robot_id'],'mayday');self.assertEqual(event['child_mission_id'],mission.mission_id);self.assertIsNone(ctx.behavior_manager.marvin_diagnostic_observer)

class CompatibilityTests(unittest.TestCase):
 setUp=EvidenceTests.setUp
 diag=EvidenceTests.diag
 comp=EvidenceTests.comp
 # One focused256-combination decision comparison with the exact baseline finalizer.
 def test_stop_acceptance_matches_baseline_256_combinations(self):
  fn=ast.parse(DATA['baseline_stop_method']).body[0];ns=dict(context_module.__dict__);exec(compile(ast.Module(body=[fn],type_ignores=[]),'baseline','exec'),ns);baseline=ns['_bounded_stop_proof']
  for mask in range(256):
   with self.subTest(mask=mask):
    s=copy.deepcopy(DATA['later_status']);g=s['guarded_controller']
    if mask&1:g['generation']+=1
    if mask&2:g['sequence']+=1
    if mask&4:g['controller_session']='wrong'
    if mask&8:g['bridge_epoch']='wrong'
    if mask&16:g['gait_zero']=False
    if mask&32:g['effective_age_seconds']=.3
    if mask&64:s['controller_status_round_trip_seconds']=.3
    if mask&128:g['last_operation']=4
    old,_=self.comp(s);new,_=self.comp(s);self.assertEqual(baseline(old),new._bounded_stop_proof())

if __name__=='__main__':unittest.main(verbosity=2)
