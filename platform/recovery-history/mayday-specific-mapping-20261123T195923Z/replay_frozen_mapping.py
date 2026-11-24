"""Replay frozen one-parameter candidate through installed unmodified surface helper.
Every accepted run is retained; no range/bearing filter removes false matches.
"""
from pathlib import Path
import json,sys,hashlib
sys.dont_write_bytecode=True;sys.path.insert(0,'/home/tkieg/robot_services/cognitive_deployed')
from cooperative_camera_lidar import camera_confirmed_reflector_runs as associate
from semantic_vision import JpegFrame
O=Path(__file__).resolve().parent;f=O/'FROZEN_YAW_MAPPING_CANDIDATE.json';sha=hashlib.sha256(f.read_bytes()).hexdigest();c=json.loads(f.read_text());m=c['model'];root=Path('/home/tkieg/mayday_acceptance_runs');known=json.loads((root/'mayday-final-arrival-20261123T150304Z/REFLECTOR_COMPATIBLE_RUNS.json').read_text());ix={x['pair']:x['raw_indices']for x in known};results={}
for name,directory in [('positive','mayday-final-arrival-20261123T150304Z'),('cropped_reflector_negative','mayday-arrival-position-20261123T145049Z')]:
 P=root/directory;ss=json.loads((P/'evidence/stationary-pairs/snapshots.json').read_text());aa=json.loads((P/'STATIONARY_ANALYSIS.json').read_text());rows=[]
 for j,(s,a)in enumerate(zip(ss,aa)):
  val=dict(s['camera']);data=Path(s['camera_path']).read_bytes();val['frame']=JpegFrame(data,640,480,'retained mapping replay',val['source_frame_stamp_ns'],val['received_monotonic_seconds']);runs,diag=associate(val,a['body'],s['lidar']['response']['telemetry']['scan'],m,leader='jackie');target=[r for r in runs if [q['raw_index']for q in r['selected_returns']]==ix.get(j+1)]if name=='positive'else[];other=[r for r in runs if r not in target];rows.append({'pair':j+1,'body_qualified':a['body'].get('acquired'),'nativeID0':a['tag']['valid'],'same_original_image':str(s['camera_path']),'accepted_runs':runs,'intended_target_runs':target,'other_runs':other,'diagnostic':diag})
 results[name]=rows
out={'frozen_candidate_sha256':sha,'unchanged_association_function':True,'range_filter_used_to_select_or_hide_associations':False,'results':results,'positive_target_accept_count':sum(bool(x['intended_target_runs'])for x in results['positive']),'positive_other_accept_count':sum(bool(x['other_runs'])for x in results['positive']),'negative_accept_count':sum(bool(x['accepted_runs'])for x in results['cropped_reflector_negative']),'production_changed':False};(O/'FROZEN_MAPPING_REPLAY.json').write_text(json.dumps(out,indent=2));assert hashlib.sha256(f.read_bytes()).hexdigest()==sha
print(json.dumps({k:v for k,v in out.items()if k!='results'},indent=2))
for n,rr in results.items():
 print(n)
 for r in rr:print(r['pair'],'body',r['body_qualified'],'target',[round(q['median_range_m']*1e3,1)for q in r['intended_target_runs']],'other',[(round(q['median_range_m']*1e3,1),[x['raw_index']for x in q['selected_returns']],q['image_center'])for q in r['other_runs']],r['diagnostic']['reason'])
