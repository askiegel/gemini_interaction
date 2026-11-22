"""Pure compiled native state machine. No ROS, network or actuators."""
import pathlib,subprocess,json,sys
root=pathlib.Path(sys.argv[1]);binary=str(root/'guard_contract')
def audit(event,args):
 if event=='socket.connect':raise AssertionError('No network in native boundary test')
 if event=='subprocess.Popen':assert args[0]==binary
sys.addaudithook(audit)
class Guard:
 def __init__(self):
  self.p=subprocess.Popen([binary,'testcontroller','testhost'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True);self.now=10_000_000_000;self.rows=[]
  assert self.send(0)['accepted'];self.now+=5_000_000;assert self.send(3,generation=1,sequence=1)['accepted'];self.now+=5_000_000
 def ask(self,line):
  self.p.stdin.write(line+'\n');self.p.stdin.flush();s=json.loads(self.p.stdout.readline());self.rows.append(dict(input=line,status=s));return s
 def tick(self,ns):self.now=ns;return self.ask('T '+str(ns))
 def send(self,op,**kw):
  fields=dict(controller_session='testcontroller',host_boot_id='testhost',bridge_epoch='bridge',generation=0,sequence=0,issued_ns=self.now,start_ns=0,deadline_ns=0,linear_x=0,linear_y=0,angular_z=0,previous_generation=0,source_stamp_ns=0,guidance_scope='test-mission',producer_session='test-camera');fields.update(kw)
  return self.ask('P '+str(self.now)+' '+str(op)+' '+' '.join(str(v)for v in fields.values()))
 def start(self,duration=1_000_000_000):
  p=dict(generation=2,sequence=1,start_ns=self.now,deadline_ns=self.now+duration,linear_x=.15,previous_generation=1,source_stamp_ns=1795140000000000000);assert self.send(5,**p)['accepted'];return p
 def close(self):self.p.stdin.close();self.p.wait(timeout=2)
rows=[]
for age in (499_000_000,500_000_000,501_000_000):
 g=Guard();p=g.start();s=g.tick(g.now+age);assert s['active']is(age<500_000_000);rows.append(dict(case='watchdog',age_ns=age,final=s));g.close()
g=Guard();p=g.start();begin=g.now
for i in range(1,20):g.tick(begin+i*50_000_000);assert g.send(2,**dict(p,sequence=i+1))['accepted']
s=g.tick(p['deadline_ns']);assert not s['active']and s['reason']=='command_deadline_expired';rows.append(dict(case='independent_one_second_expiration',final=s));g.close()
g=Guard();p=g.start(700_000_000)
for i in range(1,10):
 g.tick(g.now+100_000_000);p=dict(p,generation=p['generation']+1,previous_generation=p['generation'],start_ns=g.now,deadline_ns=g.now+700_000_000,source_stamp_ns=p['source_stamp_ns']+1,angular_z=.04 if i%2 else-.04)
 s=g.send(5,**p);assert s['accepted']and s['active']
 assert p['deadline_ns']-p['start_ns']<=1_000_000_000
s=g.send(3,generation=p['generation'],sequence=2,deadline_ns=p['deadline_ns']);assert s['accepted']and not s['active'];rows.append(dict(case='seamless_handoffs_and_scoped_STOP',handoffs=10,final=s));g.close()
g=Guard();p=g.start(700_000_000);g.tick(g.now+100_000_000)
bad=dict(p,generation=3,previous_generation=100,source_stamp_ns=p['source_stamp_ns']+1,start_ns=g.now,deadline_ns=g.now+700_000_000)
s=g.send(5,**bad);assert not s['accepted']and s['deadline_ns']==p['deadline_ns'];s=g.send(3,generation=2,sequence=2,deadline_ns=p['deadline_ns']);assert s['accepted']and not s['active'];rows.append(dict(case='refused_handoff_does_not_extend_and_current_STOP_accepted',final=s));g.close()
g=Guard();p=g.start(700_000_000);g.tick(g.now+100_000_000);s=g.send(4);assert s['accepted']and not s['active'];assert not g.send(2,**dict(p,sequence=2))['accepted'];rows.append(dict(case='emergency_preemption_no_resurrection',final=s));g.close()
(root/'ARM_GUARD_VALIDATION.json').write_text(json.dumps(dict(passed=True,pure_state_machine=True,no_ROS_or_actuation=True,cases=rows),indent=2));print(json.dumps(dict(passed=True,case_count=len(rows),no_ROS_or_actuation=True)))
