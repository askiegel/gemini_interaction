"""Temporary read-only maintenance scheduler; deployed validation is unchanged."""
from pathlib import Path
import sys,json,time,urllib.request,concurrent.futures
sys.path.insert(0,'/home/tkieg/robot_services/cognitive_deployed')
from robot_bridge.client import RobotBridgeClient
from robot_bridge.status_observation import validate
p=Path(__file__).resolve().parent
config=json.loads(Path('/home/tkieg/robot_services/cognitive_deployed/config/find_marvin_robots.json').read_text())
expected=json.loads((p/'expected-identities.json').read_text())
IDS=('mayday','jackie')
def get(port,path):
 with urllib.request.urlopen('http://127.0.0.1:'+str(port)+path,timeout=3)as r:
  assert r.status==200
  return json.load(r)
def stationary(robot,s):
 g=s.get('guarded_controller')or{}
 assert s.get('ok')is True and s.get('service')=='mini_pupper_robot_bridge',(robot,'Bridge identity')
 assert s.get('controller')=='/quadruped_controller_node',(robot,'controller executable')
 assert all(g.get(k)==expected[robot][k]for k in('controller_session','bridge_epoch')),(robot,'controller session/Bridge epoch mismatch')
 assert s.get('status')=='READY'and s.get('ros_ready')is True,(robot,'Bridge/controller not READY')
 assert g.get('gait_zero')is True and g.get('last_request_accepted')is True,(robot,'native zero/acceptance unavailable')
 assert all(g.get(k)is False for k in('active','command_pending','admission_quarantined')),(robot,'command/pending/quarantine')
 assert all(g.get(k)==0 for k in('linear_x','linear_y','angular_z')),(robot,'nonzero native velocity')
 assert all(s.get('motion',{}).get(k)==0 for k in('linear_x','linear_y','angular_z')),(robot,'nonzero manager velocity')
 assert s.get('motion',{}).get('streaming')is False,(robot,'active/unknown stream')
 assert s.get('commissioning_admission',{}).get('active')is not True,(robot,'active commissioning admission')
 assert s.get('ownership_admission',{}).get('state')not in('ACTIVE','PREPARING','CLOSING'),(robot,'active ownership')
 if robot=='jackie':assert s.get('robot_id')=='jackie'and s.get('motion_admission')=='DISABLED',(robot,'identity/admission')
def snapshot():
 out=dict(passed=False,robots={},warmup={},read_only=True,request_policy='one parallel warmup GET per robot, local idle checks, one parallel final GET per robot; no retries')
 clients={r:RobotBridgeClient(base_url=config[r]['bridge_url'],timeout=3)for r in IDS}
 def read(robot):
  try:return robot,clients[robot].find_marvin_status()
  except Exception as e:return robot,dict(exception=type(e).__name__,error=str(e))
 try:
  # Warm both clients/provenance before the final window. Warm samples are
  # retained as source-progress/identity baselines, never final stationary proof.
  with concurrent.futures.ThreadPoolExecutor(2)as pool:out['warmup']=dict(pool.map(read,IDS))
  for r,s in out['warmup'].items():
   e=s.get('_find_marvin_status_observation')or{}
   valid,reason=validate(s,now=e.get('received_monotonic',time.monotonic()),max_age_seconds=.5)
   assert valid,(r,'warmup',reason)
   stationary(r,s)
  # These potentially large local responses precede BOTH final robot reads.
  runtime=get(8770,'/status');out['runtime']={k:runtime.get(k)for k in('running','runtime_state','active_mission','queue_count','last_error')}
  assert runtime['running']is True and runtime['runtime_state']=='IDLE'and runtime['active_mission']is None and runtime['queue_count']==0 and runtime['last_error']is None,'Runtime not healthy IDLE'
  controls=get(8765,'/dashboard/controls/status');auth=controls['robots']['jackie']['find_marvin']['commissioning']['operator_authorization'];out['authorization']=auth
  assert auth['fresh']is False and auth['live_motion']is False and auth['supervised']is False,'backend Live Motion active'
  out['audio']=get(8765,'/onboard-voice/exchange');assert out['audio']['state']=='IDLE','audio exchange not IDLE'
  with concurrent.futures.ThreadPoolExecutor(2)as pool:
   pending={r:pool.submit(get,8765,'/dashboard/robots/'+r+'/status')for r in IDS}
   out['ros_isolation']={r:f.result()for r,f in pending.items()}
  for r,s in out['ros_isolation'].items():
   identity=s.get('identity')or{};graph=s.get('graph')or{}
   assert s.get('isolation_verified')is True and identity.get('robot_id')==r,(r,'ROS robot identity')
   assert identity.get('domain_id')==config[r]['domain_id']and graph.get('domain_id')==config[r]['domain_id'],(r,'ROS domain')
   assert graph.get('fresh')is True and all(len(graph.get(k,[]))==1 for k in('camera_publishers','lidar_publishers')),(r,'ROS publishers')
  out['final_collection_started_monotonic']=time.monotonic()
  with concurrent.futures.ThreadPoolExecutor(2)as pool:values=dict(pool.map(read,IDS))
  decision=time.monotonic();out['decision_monotonic']=decision
  # Preserve every sibling result before any assertion or refusal.
  for r,s in values.items():
   valid,reason=validate(s,now=decision,max_age_seconds=.5)
   out['robots'][r]=dict(status=s,first_evaluated_ns=out['warmup'][r].get('guarded_controller',{}).get('evaluated_ns'),valid=valid,predicate=reason)
  for r,row in out['robots'].items():
   assert row['valid'],(r,row['predicate'])
   stationary(r,row['status'])
  out['passed']=True
 except Exception as exc:out['first_blocker']=str(exc)
 return out
if __name__=='__main__':
 out=snapshot();(p/sys.argv[1]).write_text(json.dumps(out,indent=2)+'\n');print('Fresh concurrent snapshot','PASS'if out['passed']else'BLOCKED',out.get('first_blocker',''))
 if not out['passed']:raise SystemExit(2)
