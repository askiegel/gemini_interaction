import json,copy,math,importlib.util,wave
from types import SimpleNamespace as NS
import pytest
from harness import Rig,P,D,lv
spec=importlib.util.spec_from_file_location('installed_beacon_signal','/home/tkieg/robot_services/cognitive/beacon_signal.py');beacon=importlib.util.module_from_spec(spec);spec.loader.exec_module(beacon)
@pytest.mark.parametrize('robot',['mayday','jackie'])
@pytest.mark.parametrize('mode',['valid_FRONT','missing_bearing','contradictory_bearing'])
def test_retained_received_PCM_to_qualified_front_or_refusal(robot,mode):
 base=P/'evidence/8c7d0a4ffabd96ba8be9f71af17a4eff/0'if robot=='mayday'else P/'evidence/success-valid-bearing/0';cap=json.loads((base/(robot+'-evidence.json')).read_text())['capture'];cal=NS(front_raw_degrees=272 if robot=='mayday'else 273,clockwise_sign=1)
 a=beacon.associate_pulse_direction(base/(robot+'-receive.wav'),cap,cal);assert a['detection']['detected']and len(a['detection']['pulses'])==3
 if mode=='missing_bearing':cap['direction_observations']=[]
 if mode=='contradictory_bearing':
  for i,row in enumerate(cap['direction_observations']):
   if i%2:row['beam_reads']['AEC_AZIMUTH_VALUES']['values'][2]=math.radians((cal.front_raw_degrees+180)%360)
 selected=beacon.select_chirp_sector(a,cap,cal,robot_id=robot,device_serial=cap['device_serial'])
 if mode=='valid_FRONT':assert selected['status']=='COARSE_SECTOR_HINT'and selected['sector']=='FRONT'and lv.chirp_direction_usable(selected)
 else:assert selected['status']=='UNVERIFIED'and not lv.chirp_direction_usable(selected)
 assert selected['motion_eligible']is False

def test_absent_beacon_cannot_qualify(tmp_path):
 p=tmp_path/'silence.wav'
 with wave.open(str(p),'wb')as f:f.setparams((6,2,16000,192000,'NONE','not compressed'));f.writeframes(bytes(6*2*192000))
 a=beacon.detect_beacon(p);assert a['detected']is False
@pytest.mark.parametrize('robot',['mayday','jackie'])
@pytest.mark.parametrize('fault',['watchdog_expiry','wrong_epoch','wrong_session'])
def test_actual_native_watchdog_and_owner_refusals(robot,fault):
 rig=Rig(robot)
 try:
  now=rig.clock();p=dict(operation=1,controller_session=rig.manager.session,host_boot_id=robot+'-boot',bridge_epoch=rig.manager.epoch,generation=1,sequence=1,issued_ns=now,start_ns=now,deadline_ns=now+1000000000,linear_x=.15,linear_y=0.,angular_z=0.)
  if fault=='wrong_epoch':p['bridge_epoch']='not-owner'
  if fault=='wrong_session':p['controller_session']='not-controller'
  rig.publish(p);s=rig.acknowledgement(p)
  if fault=='watchdog_expiry':
   assert s['accepted']and s['active'];rig.clock.sleep(.501);s=rig.snapshot()[0];assert s['reason']=='command_receipt_expired'and not s['active']and s['gait_zero']
  else:assert not s['accepted']and not s['active']and s['gait_zero']
 finally:rig.close()


def test_this_mission_three_chirps_received_but_direction_is_contradictory():
 base=D/'evidence/audio/0';cap=json.loads((base/'mayday-evidence.json').read_text())['capture'];cal=NS(front_raw_degrees=272,clockwise_sign=1)
 a=beacon.associate_pulse_direction(base/'mayday-receive.wav',cap,cal);assert a['detection']['detected']and len(a['detection']['pulses'])==3
 chosen=beacon.select_chirp_sector(a,cap,cal,robot_id='mayday',device_serial=cap['device_serial']);assert chosen['reason']=='contradictory_chirp_sectors'and chosen['status']=='UNVERIFIED'and chosen['sector']is None
 assert not lv.chirp_direction_usable(chosen)
 recorded=json.loads((D/'cooperative.json').read_text())['acoustic']['beacon_reception'];assert recorded['direction']=='UNKNOWN'and recorded['detected_chirp_count']==3
