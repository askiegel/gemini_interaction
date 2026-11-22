"""Finite existing-admission transaction, launched only for an explicit trial.
No START/HEARTBEAT publisher; only the existing owner's zero-only SYNC.
EOF, timeout or cancellation STOPs and reloads disabled Bridge configuration.
"""
from collections import deque
import datetime,hashlib,json,os,pathlib,signal,socket,subprocess,sys,threading,time,urllib.request
ROOT=pathlib.Path('/home/ubuntu/jackie_releases/guarded-control-20261030T004410Z')
UNIT='mayday-robot-bridge.service'
OVERRIDE=pathlib.Path('/run/systemd/system/mayday-robot-bridge.service.d/99-jackie-one-commissioning.conf')

class OwnerInput:
    """The existing finite lease input, observed throughout preparation too."""
    def __init__(self,stream,attempt):
        self.closed=threading.Event();self.active=threading.Event()
        self.last=time.monotonic();self.error='owner disconnected or cancelled'
        def read():
            try:
                for line in stream:
                    message=json.loads(line)
                    if message=={'close':True}:return
                    if message!={'keepalive':attempt}:
                        self.error='invalid admission owner message';return
                    self.last=time.monotonic();self.active.set()
            except (OSError,ValueError):self.error='admission owner input failed'
            finally:self.closed.set()
        self.reader=threading.Thread(target=read,name='jackie-admission-owner',daemon=True)
        self.reader.start()
    def check(self):
        if self.closed.is_set() or time.monotonic()-self.last>2:
            raise InterruptedError(self.error)
    def wait_active(self):
        # Require the same existing owner keepalive before enabling, rather
        # than buffering cancellation until after the long Bridge restart.
        while not self.active.wait(.05):self.check()
        self.check()

def synchronize_owner(manager,wait,owner):
    # A newly created ROS subscription can first contain delayed feedback.
    # Wait for the native manager's existing current-and-zero predicate,
    # then make ONE synchronization attempt with unchanged native limits.
    wait(lambda:manager._zero(manager._status()))
    owner.check()
    with manager.lock:ok,why=manager._synchronize()
    if not ok:raise RuntimeError('Native zero-only synchronization refused: '+why)
    owner.check()

def main():
    assert socket.gethostname()=='jackie' and os.environ['ROS_DOMAIN_ID']=='43'
    spec=json.loads(sys.stdin.readline())
    import re
    assert re.fullmatch('[a-f0-9]{32}',spec['attempt_id'])
    assert re.fullmatch('[a-f0-9]{64}',spec['secret'])
    assert hashlib.sha256((ROOT/'bridge/app.py').read_bytes()).hexdigest()==spec['bridge_sha256']
    assert not OVERRIDE.exists()
    assert hashlib.sha256((ROOT/'guarded_install/champ_base/lib/libquadruped_controller.so').read_bytes()).hexdigest()=='465d075c4a5a5a8fea3c5ea3e27426a544411ba59b5152b6e413aa9ae0ec2d92'
    events=[];commands=[];statuses=deque(maxlen=2048);transport=None;node=None;executor=None;spinner=None;enabled=False
    owner=OwnerInput(sys.stdin,spec['attempt_id']);stage='owner_before_preparation'
    def event(kind,**kw):
        data=dict(type=kind,utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),**kw)
        print(json.dumps(data),flush=True)
    def request(path,post=False):
        req=urllib.request.Request('http://127.0.0.1:8090'+path,data=b'{}' if post else None,headers={'Content-Type':'application/json'},method='POST' if post else 'GET')
        with urllib.request.urlopen(req,timeout=2) as r:return json.load(r)
    def ctl(*args):subprocess.run(['systemctl',*args],check=True,stdout=subprocess.DEVNULL,timeout=25)
    def zero(g):return (g and not g['active'] and g['gait_zero'] and not g.get('command_pending',False) and not g.get('admission_quarantined',False) and all(g[k]==0 for k in ['linear_x','linear_y','angular_z']))
    def interrupted(signum,frame):raise InterruptedError('trial owner disconnected or cancelled')
    for sig in [signal.SIGHUP,signal.SIGTERM,signal.SIGINT,signal.SIGALRM]:signal.signal(sig,interrupted)
    signal.alarm(750)
    try:
        owner.wait_active()
        stage='initial_stationary_status'
        before=request('/status');assert before['robot_id']=='jackie' and before['motion_admission']=='DISABLED' and zero(before['guarded_controller'])
        controller_session=before['guarded_controller']['controller_session']
        boot=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        deadline=time.monotonic_ns()+720_000_000_000
        owner.check();stage='enable_owned_admission'
        OVERRIDE.parent.mkdir(parents=True,exist_ok=True)
        OVERRIDE.write_text('[Service]\nEnvironment=ROBOT_BRIDGE_READ_ONLY=0\nEnvironment=JACKIE_TRIAL_ID='+spec['attempt_id']+'\nEnvironment=JACKIE_TRIAL_TOKEN='+spec['secret']+'\nEnvironment=JACKIE_TRIAL_BOOT='+boot+'\nEnvironment=JACKIE_TRIAL_DEADLINE_NS='+str(deadline)+'\n')
        OVERRIDE.chmod(0o600);enabled=True
        ctl('daemon-reload');owner.check();ctl('restart',UNIT);owner.check()
        # A restart/crash must load the normal disabled configuration.
        OVERRIDE.unlink();ctl('daemon-reload')
        ready=None
        stage='enabled_bridge_stationary_status'
        for i in range(250):
            owner.check()
            try:
                ready=request('/status')
                if ready['motion_admission']=='ENABLED' and zero(ready['guarded_controller']):break
            except OSError:pass
            time.sleep(.1)
        assert ready and ready['robot_id']=='jackie' and ready['motion_admission']=='ENABLED'
        assert ready['guarded_controller']['controller_session']==controller_session
        assert ready['commissioning_admission']['attempt_id']==spec['attempt_id']
        owner.check();stage='native_ownership_preparation'
        # Reuse the previously verified same-owner zero-only synchronization.
        sys.path.insert(0,str(ROOT/'bridge'))
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from champ_heartbeat import HeartbeatCommands,SYNC,EMERGENCY
        from champ_ros_adapter import ChampTransport
        from champ_msgs.msg import GuardedCommand,GuardedCommandStatus
        rclpy.init(args=[]);assert rclpy.get_default_context().get_domain_id()==43
        node=rclpy.create_node('jackie_commissioning_evidence',enable_rosout=False,start_parameter_services=False)
        def record(msg):
            d={k:getattr(msg,k) for k in msg.get_fields_and_field_types() if k!='velocity'}
            d.update(linear_x=msg.velocity.linear.x,linear_y=msg.velocity.linear.y,angular_z=msg.velocity.angular.z,received_ns=time.monotonic_ns());return d
        def command(msg):
            d=record(msg);commands.append(d);event('native_command',packet=d)
        def status(msg):
            d=record(msg);statuses.append(d)
            # Keep all native source evidence; no manufactured observation stamps.
            key=(d.get('last_request_issued_ns'),d.get('active'),d.get('gait_zero'),d.get('reason'))
            if d.get('last_request_accepted') and (not events or events[-1]!=key):
                events.append(key);event('native_ack',packet=d)
        node.create_subscription(GuardedCommand,'/guarded_command',command,100)
        node.create_subscription(GuardedCommandStatus,'/guarded_command/status',status,100)
        executor=SingleThreadedExecutor();executor.add_node(node)
        spinner=threading.Thread(target=executor.spin,daemon=True);spinner.start()
        def wait(predicate,seconds=8):
            until=time.monotonic()+seconds
            while time.monotonic()<until:
                owner.check()
                if predicate():return
                time.sleep(.01)
            raise RuntimeError('stationary synchronization/evidence gate timed out')
        wait(lambda:len(statuses)>=3 and zero(statuses[-1]) and [x.node_name for x in node.get_publishers_info_by_topic('/guarded_command')]==['robot_bridge_publisher'])
        stage='native_preparation_stop'
        owner.check()
        stopped=request('/stop',True)
        if (stopped.get('stop_result')or{}).get('controller_gait_zero')is not True:
            raise RuntimeError('Native preparation STOP unverified: '+str(stopped.get('stop_result')))
        owner.check()
        wait(lambda:commands and commands[-1]['operation']==EMERGENCY)
        actual=commands[-1]
        class ZeroOnly(ChampTransport):
            def publish(self,p):
                assert p['operation']==SYNC and all(p[k]==0 for k in ['linear_x','linear_y','angular_z','generation','sequence','start_ns','deadline_ns'])
                assert all(p[k]==actual[k] for k in ['controller_session','host_boot_id','bridge_epoch'])
                return super().publish(p)
        transport=ZeroOnly(node,lambda:None,motion_enabled=lambda:False)
        manager=HeartbeatCommands(transport,boot,epoch=actual['bridge_epoch'])
        owner.check();stage='native_zero_only_sync'
        synchronize_owner(manager,wait,owner)
        node.destroy_publisher(transport.publisher);transport=None
        wait(lambda:[x.node_name for x in node.get_publishers_info_by_topic('/guarded_command')]==['robot_bridge_publisher'])
        owner.check();stage='ready'
        event('ready',attempt_id=spec['attempt_id'],status=request('/status'))
        epoch=request('/status')['guarded_controller']['bridge_epoch']
        while time.monotonic_ns()<deadline:
            owner.check()
            if not statuses or time.monotonic_ns()-statuses[-1]['evaluated_ns']>=250_000_000:break
            if statuses[-1]['controller_session']!=controller_session or statuses[-1]['bridge_epoch']!=epoch:break
            if [x.node_name for x in node.get_publishers_info_by_topic('/guarded_command')]!=['robot_bridge_publisher']:break
            owner.closed.wait(.1)
    except Exception as exc:
        # Use the existing evidence stream; stderr was previously discarded,
        # losing the first preparation failure when cleanup also failed.
        if stage!='ready' or not isinstance(exc,InterruptedError):
            event('failed',attempt_id=spec['attempt_id'],stage=stage,
                  error_type=type(exc).__name__,error=str(exc)[:500])
            raise
    finally:
        signal.alarm(0)
        for sig in [signal.SIGHUP,signal.SIGTERM,signal.SIGINT]:signal.signal(sig,signal.SIG_IGN)
        stop=None;error=None
        try:stop=request('/stop',True)
        except Exception as e:error=type(e).__name__
        if transport is not None:node.destroy_publisher(transport.publisher)
        if enabled:
            if OVERRIDE.exists():OVERRIDE.unlink()
            ctl('daemon-reload');ctl('restart',UNIT)
            after=None
            for i in range(250):
                try:
                    after=request('/status')
                    if after['motion_admission']=='DISABLED' and zero(after['guarded_controller']):break
                except OSError:pass
                time.sleep(.1)
            assert after and after['motion_admission']=='DISABLED' and zero(after['guarded_controller'])
        else:after=request('/status')
        if executor is not None:executor.shutdown(timeout_sec=2)
        if spinner is not None:spinner.join(2)
        if node is not None:node.destroy_node();rclpy.shutdown()
        event('closed',stop=stop,stop_error=error,status=after,admission_disabled=after['motion_admission']=='DISABLED',nonzero_commands=sum(any(p[k]!=0 for k in ['linear_x','linear_y','angular_z']) for p in commands))

if __name__=='__main__':main()
