"""Bounded subscriber only. No publishers, commands, services or actuators."""
import json,time,rclpy
from rclpy.node import Node
from champ_msgs.msg import GuardedCommandStatus
rclpy.init();node=Node('deployment_read_only_status');rows=[]
def receive(s):
 rows.append({k:getattr(s,k)for k in('controller_session','host_boot_id','bridge_epoch','evaluated_ns','generation','sequence','synchronized','active','gait_zero','last_operation','last_request_accepted','guided_handoff_supported')})
sub=node.create_subscription(GuardedCommandStatus,'/guarded_command/status',receive,1)
end=time.monotonic()+4
while time.monotonic()<end and len(rows)<20:rclpy.spin_once(node,timeout_sec=.1)
node.destroy_node();rclpy.shutdown()
assert len(rows)>=3,'native status absent'
assert all(s['guided_handoff_supported']and s['synchronized']and not s['active']and s['gait_zero']and s['last_operation']==3 and s['last_request_accepted']for s in rows)
assert len({s['controller_session']for s in rows})==1
assert all(b['evaluated_ns']>a['evaluated_ns']for a,b in zip(rows,rows[1:]))
print(json.dumps(dict(samples=len(rows),first=rows[0],last=rows[-1],strictly_advancing=True,subscription_only=True)))
