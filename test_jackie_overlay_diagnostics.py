"""Focused projection/caller diagnostics. No real robot client or transport."""
import copy,json
from unittest.mock import Mock,patch
import pytest
from test_jackie_matched_overlay import replay
from marvin_tracking_display import jackie_display_snapshot
from voice_relay import server

def test_diagnostics_do_not_change_projection_or_frame_bytes(replay):
 rt,*_=replay();plain=jackie_display_snapshot(rt);diagnosed=jackie_display_snapshot(rt,diagnostics=True)
 details=diagnosed.pop('overlay_diagnostics');assert diagnosed==plain
 assert details['reason']=='positive_pair_ready'and details['jpeg_saved']and details['jpeg_geometry_matches']
 assert details['jpeg_bytes']>0 and details['frame_record_present']
 assert all(details[k]for k in ['reader_robot_matches','reader_domain_matches','record_stamp_matches','camera_session_matches','publisher_matches'])
 assert 'jpeg_base64'not in json.dumps(details)and'_display_jpeg'not in json.dumps(details)

@pytest.mark.parametrize('fault,expected',[('expired','tracking_expired'),('session','frame_provenance_unverified'),
 ('missing_record','frame_provenance_unverified'),('source_age','source_expired'),('jpeg','paired_jpeg_unavailable'),
 ('ended','no_active_jackie_mission'),('ownership','execution_not_current')])
def test_precise_backend_failure_reason(replay,monkeypatch,fault,expected):
 rt,r,o,record,m,c=replay()
 if fault=='expired':monkeypatch.setattr('marvin_tracking_display.time.monotonic',lambda:o['opencv_tracker']['received_monotonic_seconds']+.6)
 elif fault=='session':record['source_session']='other'
 elif fault=='missing_record':r.frames={}
 elif fault=='source_age':record['source_age_at_receipt_bound_seconds']=.49
 elif fault=='jpeg':record.pop('_display_jpeg')
 elif fault=='ended':m.status='COMPLETED'
 else:c._behavior_execution_generation=None
 plain=jackie_display_snapshot(rt);full=jackie_display_snapshot(rt,diagnostics=True)
 details=full.pop('overlay_diagnostics');assert full==plain and details['reason']==expected

def test_negative_decode_is_identified_without_fabricating_a_box(replay):
 rt,*_=replay(9);out=jackie_display_snapshot(rt,diagnostics=True)
 assert out['tracker']is None and out['overlay_diagnostics']['reason']=='negative_pair_ready'

def test_dashboard_correlates_payload_and_logs_only_metadata(replay,capsys):
 rt,*_=replay();payload=jackie_display_snapshot(rt,diagnostics=True)
 h=object.__new__(server.VoiceRelayHandler);h.path='/dashboard/robots/jackie/marvin-tracking';h.send_json=Mock()
 with patch.object(server,'request_json',return_value={'ok':True,'status_code':200,'data':payload}):h.do_GET()
 out=h.send_json.call_args.args[1];log=json.loads(capsys.readouterr().out.split('[jackie-overlay] ',1)[1])
 assert log['request_id']==out['overlay_request_id']and log['reason']=='positive_pair_ready'
 assert log['jpeg_saved']and log['has_frame']and log['has_tracker']
 assert not any(key in json.dumps(log)for key in ['jpeg_base64','Authorization','token'])
