"""Extract retained observations silently; native pixels and display crops stay distinct."""
from pathlib import Path
import cv2,numpy as np,json,hashlib
R=Path(__file__).resolve().parent;rows=[];excluded=[];(R/'forward-display-crops').mkdir(exist_ok=True)
for mission in ['mission-b7bcd8e1','mission-ef3849f7']:
 seen=set()
 for p in sorted((R/'evidence'/mission/'arrival').rglob('metadata.json')):
  d=json.loads(p.read_text())
  for f in d.get('frames',[]):
   if not f.get('native_image_available'):continue
   im=p.parent/Path(f['native_image_path']).name;h=hashlib.sha256(im.read_bytes()).hexdigest()
   if h in seen:continue
   seen.add(h);o=f['observation'];rows.append(dict(dataset=mission,robot='jackie',leader='mayday',path=str(im),native=True,sha256=h,label='target_present',source_stamp_ns=o['source_frame_stamp_ns'],original_receipt_monotonic=o['received_monotonic_seconds'],original_age_bound=o['source_age_at_receipt_bound_seconds'],observation=o))
video=Path('/home/tkieg/mayday_acceptance_runs/performance-baseline-ef3849f7-20261122T143623Z/20261122-1424-53.0620360.mp4');cap=cv2.VideoCapture(str(video));fps=cap.get(cv2.CAP_PROP_FPS);times={round(t*fps):t for t in np.arange(30.,144.01,.25)};start=min(times);cap.set(cv2.CAP_PROP_POS_FRAMES,start)
for i in range(start,max(times)+1):
 ok,im=cap.read()
 if not ok:raise RuntimeError('decode ended early')
 if i not in times:continue
 t=float(times[i]);matches=[]
 for y in range(175,400):
  if np.mean(np.linalg.norm(im[y,1000:1700].astype(float)-np.array([81,65,55]),axis=1)<20)>.85:matches.append(y)
 if not matches:
  excluded.append(dict(video_seconds=t,reason='camera upper boundary unavailable, scrolling/fixed banner occlusion'));continue
 top=min(matches)+3
 if top+576>im.shape[0]:
  excluded.append(dict(video_seconds=t,reason='full camera rectangle not visible'));continue
 crop=im[top:top+576,958:1726];assert crop.shape==(576,768,3);crop=cv2.resize(crop,(640,480));p=R/'forward-display-crops'/('%06.2f.png'%t);cv2.imwrite(str(p),crop)
 rows.append(dict(dataset='mission-ef3849f7-display',robot='jackie',leader='mayday',path=str(p),native=False,label='background'if t<63 else'target_present'if t>=75 else'partial_or_transition',video_seconds=t,video_frame=i,crop=[958,top,1726,top+576],sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
 if i%300==0:print('decoded forward video',t,flush=True)
cap.release();(R/'EXCLUDED_FORWARD_DISPLAY_VIEWS.json').write_text(json.dumps(excluded,indent=2))
for p in sorted((R/'camera-display-crops').glob('*.png')):
 t=float(p.stem);rows.append(dict(dataset='mission-84bd62a5-display',robot='mayday',leader='jackie',path=str(p),native=False,label='background'if t<51 or t>=70 else'target_present'if 54<=t<=65 else'partial_or_transition',video_seconds=t,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
(R/'IMAGE_CORPUS.json').write_text(json.dumps(rows,indent=2));print('corpus',len(rows),'native',sum(x['native']for x in rows),flush=True)
