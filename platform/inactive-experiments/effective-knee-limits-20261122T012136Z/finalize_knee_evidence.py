from pathlib import Path
import sys,json,hashlib,urllib.request,difflib,shutil,csv,datetime
D=Path(Path('/tmp/effective-knee-review-path').read_text())
prior=Path('/home/tkieg/mayday_acceptance_runs/gait-transition-native-review-20261122T002525Z')
for p in ['/tmp/collect_knee_evidence.py','/tmp/collect_knee_history.py',__file__]:shutil.copyfile(p,D/Path(p).name)
old=json.loads((prior/'PROTECTED.json').read_text());bad=[]
for p,h in old.items():
 try:now=hashlib.sha256(Path(p).read_bytes()).hexdigest()
 except OSError:now=None
 if now!=h:bad.append(dict(path=p,expected=h,actual=now))
out=dict(captured_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),protected_files_checked=len(old),protected_differences=bad,robots={})
for robot in ('mayday','jackie'):
 prev=json.loads((prior/(robot+'-installed.json')).read_text());cur=json.loads((D/(robot+'-passive-evidence.json')).read_text());hist=json.loads((D/(robot+'-limits-history.json')).read_text())
 out['robots'][robot]=dict(boot_unchanged=prev['boot_id']==cur['boot_id'],source_differences=[p for p,v in prev['files'].items()if v.get('sha256')and v['sha256']!=cur['files'].get(p,{}).get('sha256')],parameter_differences=[p for p,t in prev['parameters'].items()if hist['files'].get(p,{}).get('text')!=t],native_pid=[p['pid']for p in cur['processes']if Path(p['args'][0]).name=='quadruped_controller_node'])
(D/'PRESERVATION_CHECK.json').write_text(json.dumps(out,indent=2)+'\n')
docs=[('firmware-servos.cpp','https://raw.githubusercontent.com/mangdangroboticsclub/mini_pupper_2_bsp/bcb545f7b2d0b299f815386a015bfa99685c8144/esp32/main/mini_pupper_servos.cpp','home/ubuntu/mini_pupper_bsp/esp32/main/mini_pupper_servos.cpp'),('manufacturer-model.xacro','https://raw.githubusercontent.com/mangdangroboticsclub/mini_pupper_ros/529ac67763e46ec1e47d717a867a9a47b5a548ff/mini_pupper_description/urdf/mini_pupper_2/mini_pupper_description.urdf.xacro','home/ubuntu/ros2_ws/src/mini_pupper_ros/mini_pupper_description/urdf/mini_pupper_2/mini_pupper_description.urdf.xacro')]
(D/'documentation').mkdir(exist_ok=True);manifest=[]
for name,url,relative in docs:
 item=dict(url=url)
 try:
  with urllib.request.urlopen(url,timeout=15)as r:b=r.read()
  (D/'documentation'/name).write_bytes(b);item['sha256']=hashlib.sha256(b).hexdigest()
  item['matches_robot_copy']={r:hashlib.sha256((D/'source'/r/relative).read_bytes()).hexdigest()==item['sha256']for r in ('mayday','jackie')}
  t=(D/'source'/'jackie'/relative).read_text()
  (D/'documentation'/(name+'.installed.diff')).write_text(''.join(difflib.unified_diff(b.decode().splitlines(True),t.splitlines(True),fromfile='pinned-manufacturer-source',tofile='installed-source')))
 except Exception as e:item['error']=str(e)
 manifest.append(item)
(D/'documentation'/'SOURCES.json').write_text(json.dumps(manifest,indent=2)+'\n')
k=json.loads((prior/'KNEE_RECONCILIATION.json').read_text());shutil.copyfile(prior/'KNEE_RECONCILIATION.json',D/'REUSED_KNEE_RECONCILIATION.json')
with (D/'LIMIT_COMPARISON.csv').open('w')as f:
 w=csv.writer(f);w.writerow(['robot','servo_id','calibrated_goal_min','calibrated_goal_max','actual_MCU_trim','raw_goal_min_before_clamp','raw_goal_max_before_clamp','actual_servo_min','actual_servo_max','hardware_limit_exceeded'])
 for r in ('mayday','jackie'):
  for item in k[r]['servo_goal_ranges']:
   w.writerow([r,item['servo_ID'],item['calibrated_goal_min'],item['calibrated_goal_max'],'UNKNOWN',str(item['calibrated_goal_min'])+' - trim',str(item['calibrated_goal_max'])+' - trim','UNKNOWN','UNKNOWN','UNDETERMINED'])
print(json.dumps(out,indent=2));print(json.dumps(manifest,indent=2))
