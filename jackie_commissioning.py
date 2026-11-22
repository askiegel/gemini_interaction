"""Jackie-only, one-use supervised commissioning in the existing Runtime.
Eligibility is not certification. No constructor/readiness/attestation enables
motion. Only an explicit accepted trial mission can open the existing admission
transaction. Physical verification is separately required for certification.
"""
import re
import copy,datetime,hashlib,json,math,os,pathlib,secrets,shlex,subprocess,threading,time,uuid
from urllib.parse import urlsplit
ATTEST_TTL=5.0
ROOT=pathlib.Path('/home/tkieg/mayday_acceptance_runs/jackie-first-commissioning')

def atomic_json(path,value):
    path.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    temp=path.with_name('.'+path.name+'.tmp')
    fd=os.open(temp,os.O_WRONLY|os.O_CREAT|os.O_TRUNC,0o600)
    with os.fdopen(fd,'w') as f:
        json.dump(value,f,indent=2,allow_nan=False);f.flush();os.fsync(f.fileno())
    os.replace(temp,path)
    fd=os.open(path.parent,os.O_RDONLY)
    try:os.fsync(fd)
    finally:os.close(fd)

def now_utc():return datetime.datetime.now(datetime.timezone.utc).isoformat()

def commissioning_ssh_target(config_path=None):
    """Reuse the configured native Jackie endpoint, with her pinned SSH identity."""
    path=pathlib.Path(config_path) if config_path is not None else pathlib.Path(__file__).parent/'config/find_marvin_robots.json'
    config=json.loads(path.read_text());jackie=config['jackie']
    url=urlsplit(jackie['bridge_url']);mayday=urlsplit(config['mayday']['bridge_url'])
    if (jackie.get('domain_id')!=43 or config['mayday'].get('domain_id')!=42
            or url.scheme!='http' or not url.hostname or url.username or url.password
            or url.hostname==mayday.hostname
            or url.hostname in ('127.0.0.1','localhost','192.168.68.101','192.168.137.95')):
        raise ValueError('Verified direct Jackie/domain43 SSH binding required')
    return ['ssh','-o','BatchMode=yes','-o','ConnectTimeout=3','-o','StrictHostKeyChecking=yes',
            '-o','HostKeyAlias=jackie.local','-i','/home/tkieg/.ssh/id_ed25519_mayday_codex','ubuntu@'+url.hostname]

class RemoteAdmission:
    """Finite SSH transaction, not a persistent service. No motion publisher."""
    def __init__(self,attempt,secret,bridge_hash,record):
        self.attempt=attempt;self.record=record;self.ready=threading.Event();self.closed=threading.Event();self.error=None;self.final=None;self.send_lock=threading.Lock()
        self.closing=threading.Event();self.close_lock=threading.Lock()
        source=pathlib.Path(__file__).with_name('jackie_commissioning_remote.py').read_text()
        bootstrap=("import os,pathlib,socket,subprocess;assert socket.gethostname()=='jackie';pid=subprocess.check_output(['systemctl','show','mayday-robot-bridge','-p','MainPID','--value'],text=True).strip();"
            "env=dict(x.split('=',1) for x in pathlib.Path('/proc/'+pid+'/environ').read_text().split(chr(0)) if '=' in x);"
            "assert env['ROS_DOMAIN_ID']=='43' and env['ROBOT_BRIDGE_READ_ONLY']=='1';"
            "os.execve('/usr/bin/python3',['python3','-B','-u','-c',"+repr(source)+"],env)")
        remote='sudo -n python3 -B -u -c '+shlex.quote(bootstrap)
        self.ssh=commissioning_ssh_target()
        self.process=subprocess.Popen(self.ssh+[remote],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True,bufsize=1)
        self.send(dict(attempt_id=attempt,secret=secret,bridge_sha256=bridge_hash))
        self.reader=threading.Thread(target=self._read,name='jackie-admission-evidence',daemon=True);self.reader.start()
    def _read(self):
        try:
            for line in self.process.stdout:
                item=json.loads(line);self.record(item)
                if item['type']=='failed':self.error=str(item.get('stage','preparation'))+': '+str(item.get('error','native preparation failed'))
                if item['type']=='ready' and not self.closing.is_set():self.ready.set()
                if item['type']=='closed':self.final=item;self.closed.set()
        except Exception as e:self.error=type(e).__name__
        finally:
            if not self.ready.is_set():self.error=self.error or 'admission transaction ended before ready'
            self.closed.set()
    def send(self,value):
        with self.send_lock:
            if self.closing.is_set() and value!={'close':True}:raise ValueError('Admission transaction closing')
            self.process.stdin.write(json.dumps(value)+'\n');self.process.stdin.flush()
    def keepalive(self):self.send({'keepalive':self.attempt})
    def cancel(self):
        # STOP revokes locally before any pipe I/O. Closing the input also
        # cancels a helper which has not reached its ready/lease loop yet.
        with self.close_lock:
            if self.closing.is_set():return
            self.closing.set()
        def close():
            try:self.send({'close':True})
            except (OSError,ValueError):pass
            try:self.process.stdin.close()
            except OSError:pass
        threading.Thread(target=close,name='jackie-admission-close',daemon=True).start()
    def finish(self):
        self.cancel()
        self.closed.wait(35)
        try:self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:self.process.terminate()
        if not self.final or self.final.get('admission_disabled') is not True:
            # Finite zero-only cleanup, never a retry of an attempt or motion.
            cleanup = """import json,pathlib,socket,subprocess,time,urllib.request
assert socket.gethostname()=='jackie'
def read(post=False):
 r=urllib.request.Request('http://127.0.0.1:8090'+('/stop' if post else '/status'),data=b'{}' if post else None,headers={'Content-Type':'application/json'},method='POST' if post else 'GET')
 with urllib.request.urlopen(r,timeout=2) as f:return json.load(f)
try:stop=read(True)
except Exception:stop=None
p=pathlib.Path('/run/systemd/system/mayday-robot-bridge.service.d/99-jackie-one-commissioning.conf')
if p.exists():
 assert 'JACKIE_TRIAL_ID=ATTEMPT_ID' in p.read_text()
 p.unlink()
subprocess.run(['systemctl','daemon-reload'],check=True)
subprocess.run(['systemctl','restart','mayday-robot-bridge.service'],check=True,timeout=25)
after=None
for i in range(250):
 try:
  after=read()
  g=after['guarded_controller']
  if after['motion_admission']=='DISABLED' and g['gait_zero'] and not g['active'] and not g['command_pending'] and all(g[k]==0 for k in ['linear_x','linear_y','angular_z']):break
 except OSError:pass
 time.sleep(.1)
assert after and after['motion_admission']=='DISABLED' and after['guarded_controller']['gait_zero']
print(json.dumps(dict(type='closed',stop=stop,status=after,admission_disabled=True,fallback_cleanup=True)))
""".replace('ATTEMPT_ID',self.attempt)
            response=subprocess.run(self.ssh+['sudo -n python3 -B -c '+shlex.quote(cleanup)],capture_output=True,text=True,timeout=40,check=True)
            self.final=json.loads(response.stdout);self.record(self.final)
        if not self.final or self.final.get('admission_disabled') is not True:raise RuntimeError('Jackie disabled admission/zero cleanup is unverified')
        return self.final

class JackieCommissioning:
    def __init__(self,fleet,*,root=ROOT,clock=time.monotonic,probe=None,admission_factory=None,config_path=None,ordinary=False):
        self.fleet=fleet;self.runtime=fleet.runtime;self.root=pathlib.Path(root);self.clock=clock;self.probe=probe or self._probe
        self.admission_factory=admission_factory or (self._resident_admission if ordinary else RemoteAdmission)
        self.config_path=pathlib.Path(config_path) if config_path is not None else pathlib.Path(__file__).parent/'config/find_marvin_robots.json'
        self.lock=threading.RLock();self.probe_lock=threading.Lock();self.attestation=None;self.attempt=None;self.remote=None;self.monitor_stop=threading.Event();self.cancelled=False;self.last_probe=None
        self.ledger_root=self.root;self.preparation=None;self.next_attempt_lock=threading.Lock()
        self.ordinary=ordinary
        if ordinary:
            # Ordinary missions reuse the finite native admission/STOP lease,
            # never the first-demonstration ledger or certification lifecycle.
            self.root=self.root.parent/'jackie-find-marvin-missions'
            self.ledger_root=self.root
            return
        pointer=self.ledger_root/'next-attempt.json'
        if pointer.exists():
            prepared=json.loads(pointer.read_text())
            self._select_preparation(prepared)
        marker=self.root/'attempt.json'
        if marker.exists():
            try:self.attempt=json.loads(marker.read_text())
            except (ValueError,OSError):self.attempt={'status':'INTERRUPTED','attempt_id':'unreadable'}
            if self.attempt.get('status') in ('RESERVED','RUNNING'):self.attempt['status']='INTERRUPTED'
            if self.preparation and self.attempt.get('attempt_id')!=self.preparation['attempt_id']:
                raise ValueError('Prepared attempt identity does not match retained attempt')
    def _select_preparation(self,prepared):
        # The original ledger is never moved, rewritten or reused for a retry.
        ident=prepared['attempt_id'];previous=prepared['previous_attempt']
        if any(not isinstance(value,str) or len(value)!=32 or any(c not in '0123456789abcdef'for c in value)for value in(ident,previous['attempt_id'])):
            raise ValueError('Invalid prepared attempt identity')
        path=pathlib.Path(previous['record_path'])
        permitted=[self.ledger_root/'attempt.json',self.ledger_root/'attempts'/previous['attempt_id']/'attempt.json']
        if path not in permitted or hashlib.sha256(path.read_bytes()).hexdigest()!=previous['record_sha256']:
            raise ValueError('Previous commissioning evidence changed')
        native=path.with_name('native-evidence.jsonl')
        digest=hashlib.sha256(native.read_bytes()).hexdigest()if native.exists()else None
        if digest!=previous['native_evidence_sha256']:
            raise ValueError('Previous native evidence changed')
        self.preparation=prepared;self.root=self.ledger_root/'attempts'/ident
    def _attempt_view(self,result):
        result['next_attempt']=dict(prepare_available=bool(self.attempt and self.attempt.get('status')in('FAILED','INTERRUPTED')and not self.fleet.config['jackie'].get('solo_commissioned')),
            pending=self.preparation is not None and self.attempt is None,
            attempt_id=self.preparation['attempt_id']if self.preparation else None,
            previous_attempt=copy.deepcopy(self.preparation['previous_attempt'])if self.preparation else None)
        return result
    def _next_state_reasons(self):
        rt=self.runtime;reasons=[]
        if (not rt.running or rt.last_error is not None or rt.mission_manager.get_active_mission()is not None
                or rt.mission_manager.get_queue()or rt._behavior_execution_generation is not None
                or rt.world_model.robot_state.get('runtime_state')!='IDLE' or any(self.fleet.stop_pending.values())):
            reasons.append('Runtime must be idle with no pending behavior or STOP')
        if self._attested():reasons.append('Turn Live Motion and Jackie supervision OFF before preparing another attempt')
        if self.remote is not None and (not self.remote.closed.is_set()
                or getattr(self.remote,'reader',None)is not None and self.remote.reader.is_alive()
                or getattr(self.remote,'process',None)is not None and self.remote.process.poll()is None):
            reasons.append('Previous native admission transaction has not closed')
        if self.fleet.config['jackie'].get('solo_commissioned')is True:reasons.append('Jackie is already commissioned')
        return reasons
    def prepare_next(self,previous_attempt_id,operator_confirmed):
        base=dict(ok=False,prepared=False,mission_submitted=False,authorizes_motion=False)
        if self.ordinary:return dict(base,reasons=['Ordinary Find Marvin does not use commissioning preparation'])
        if operator_confirmed is not True:return dict(base,reasons=['Explicit operator action required'])
        if not self.next_attempt_lock.acquire(blocking=False):return dict(base,reasons=['Next-attempt preparation already evaluating'])
        try:
            with self.runtime._state_lock,self.lock:
                reasons=self._next_state_reasons()
                if reasons:return dict(base,reasons=reasons)
                if self.preparation and self.attempt is None:
                    if previous_attempt_id==self.preparation['previous_attempt']['attempt_id']:
                        return dict(base,ok=True,prepared=True,already_prepared=True,attempt_id=self.preparation['attempt_id'])
                    return dict(base,reasons=['Previous attempt identity changed; refresh the dashboard'])
                if (not self.attempt or self.attempt.get('status')not in('FAILED','INTERRUPTED')
                        or self.attempt.get('attempt_id')!=previous_attempt_id):
                    return dict(base,reasons=['Matching terminal failed/interrupted attempt required'])
                previous=copy.deepcopy(self.attempt);old_root=self.root
                generation=(self.runtime._control_generation,self.fleet.submission_generation['jackie'])
            # Read evidence and GET-only sensors without holding either STOP lock.
            path=old_root/'attempt.json';raw=path.read_bytes();retained=json.loads(raw)
            if retained!=previous:return dict(base,reasons=['Terminal attempt must match its retained evidence'])
            native=old_root/'native-evidence.jsonl'
            link=dict(attempt_id=previous_attempt_id,mission_id=previous.get('mission_id'),status=previous['status'],
                result_state=(previous.get('result')or{}).get('state'),record_path=str(path),record_sha256=hashlib.sha256(raw).hexdigest(),
                native_evidence_sha256=hashlib.sha256(native.read_bytes()).hexdigest()if native.exists()else None)
            context=self.fleet.contexts.get('jackie');cfg=self.fleet.config['jackie']
            if (context is None or getattr(context,'robot_id',None)!='jackie' or cfg.get('domain_id')!=43
                    or context.robot_client.base_url!=str(cfg['bridge_url']).rstrip('/')):
                return dict(base,reasons=['Existing Jackie/domain43 sensing identity required'])
            clear_started=self.clock();clear=context.robot_client._request('GET','/local-motion/status')
            snapshot=context.get_find_marvin_admission_snapshot(refresh_lidar=True);received=self.clock()
            with self.runtime._state_lock,self.lock:
                reasons=self._next_state_reasons()
                if (generation!=(self.runtime._control_generation,self.fleet.submission_generation['jackie'])
                        or self.attempt!=previous or self.root!=old_root):reasons.append('Preparation preempted; current state changed')
                zero=snapshot.get('native_stationary')or{};g=zero.get('guarded_controller')or{}
                lidar=snapshot.get('lidar')or{};binding=snapshot.get('robot_binding_status')or{};interlock=snapshot.get('forward_interlock')or{}
                def age_ok(value,elapsed,limit):return type(value)in(int,float)and math.isfinite(value)and 0<=value and math.isfinite(elapsed)and 0<=elapsed and value+elapsed<limit
                residence=self.clock()-received
                from robot_bridge.status_observation import validate
                span=zero.get('controller_status_round_trip_seconds')
                if (zero.get('ok')is not True or type(span)not in(int,float)or not math.isfinite(span)or span<0
                        or not validate(zero.get('observed_status'),now=self.clock())[0]):
                    reasons.append('Fresh native stationary ownership required')
                if (binding.get('robot_id')!='jackie' or binding.get('motion_admission')!='DISABLED'
                        or g.get('available')is not True or g.get('gait_zero')is not True
                        or any(g.get(k)is not False for k in ('active','command_pending','admission_quarantined'))
                        or any(type(g.get(k))not in(int,float)or g[k]!=0 for k in ('linear_x','linear_y','angular_z'))):
                    reasons.append('Jackie must be stationary with guarded admission DISABLED')
                if (not all(lidar.get(k)is True for k in('valid','session_matches','required_sectors_valid','local_motion_geometry_valid'))
                        or lidar.get('reason')!='fresh' or not age_ok(lidar.get('age_seconds'),residence,.30)
                        or clear.get('start_clear')is not True or clear.get('conflict')is not False
                        or not age_ok(clear.get('lidar_age_seconds'),self.clock()-clear_started,.30)):
                    reasons.append('Fresh valid isolated LiDAR and existing clearance required')
                if (interlock.get('configured')is not True or interlock.get('monitor_running')is not True
                        or interlock.get('active_forward')is not False or interlock.get('pending_forward')is not False
                        or interlock.get('last_stop_error')is not None):reasons.append('Native STOP/interlock availability required')
                if reasons:return dict(base,reasons=reasons)
                prepared=dict(attempt_id=uuid.uuid4().hex,prepared_at=now_utc(),operator_confirmed=True,previous_attempt=link)
                if prepared['attempt_id']==previous_attempt_id or (self.ledger_root/'attempts'/prepared['attempt_id']).exists():
                    return dict(base,reasons=['New attempt identity collision; no attempt prepared'])
            # Only a pending identity is durable here: no lease, mission or
            # admission. Disk I/O must not delay STOP/invalidate on either lock.
            persistence_uncertain=False
            try:atomic_json(self.ledger_root/'next-attempt.json',prepared)
            except OSError:
                # A rename may have succeeded before directory fsync failed.
                # Retain that one identity; never allocate a second on replay.
                if json.loads((self.ledger_root/'next-attempt.json').read_text())!=prepared:raise
                persistence_uncertain=True
            with self.runtime._state_lock,self.lock:
                self.preparation=prepared;self.root=self.ledger_root/'attempts'/prepared['attempt_id'];self.attempt=None;self.attestation=None
                preempted=(persistence_uncertain or generation!=(self.runtime._control_generation,self.fleet.submission_generation['jackie'])or self._next_state_reasons())
                return dict(base,ok=not bool(preempted),prepared=not bool(preempted),attempt_id=prepared['attempt_id'],
                    reasons=['Preparation preempted; pending identity retained without authorization']if preempted else [])
        except (OSError,ValueError,KeyError,TypeError)as exc:
            return dict(base,reasons=['Next-attempt preparation unavailable: '+type(exc).__name__])
        finally:self.next_attempt_lock.release()
    def _save(self):atomic_json(self.root/'attempt.json',self.attempt)
    def _record(self,item):
        # Dedicated evidence writer; no credential-bearing HTTP headers/env recorded.
        if item.get('type')=='ownership_renewal':
            # Fixed attempt path; a late old-session diagnostic cannot enter the
            # next mission. No STOP/admission lock is held during evidence I/O.
            ident=item.get('attempt_id')
            if not isinstance(ident,str)or re.fullmatch('[a-f0-9]{32}',ident)is None:return
            root=self.ledger_root/ident if self.ordinary else self.ledger_root/'attempts'/ident
            root.mkdir(mode=0o700,parents=True,exist_ok=True)
            raw=(json.dumps(item,allow_nan=False)+'\n').encode()
            fd=os.open(root/'native-evidence.jsonl',os.O_WRONLY|os.O_APPEND|os.O_CREAT,0o600)
            try:
                if os.write(fd,raw)!=len(raw):raise OSError('renewal_evidence_short_write')
                os.fsync(fd)
            finally:os.close(fd)
            return
        self.root.mkdir(mode=0o700,parents=True,exist_ok=True)
        with self.lock:
            fd=os.open(self.root/'native-evidence.jsonl',os.O_WRONLY|os.O_APPEND|os.O_CREAT,0o600)
            with os.fdopen(fd,'w') as f:f.write(json.dumps(item,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
    def _attested(self,token=None,*,scope=None,diagnostics=None):
        a=self.attestation
        def failed(predicate,age=None):
            if diagnostics is not None:
                diagnostics.update(failed_predicate=predicate,auth_age_seconds=age)
            return False
        if not a:return failed('auth.present')
        if a['live_motion'] is not True:return failed('auth.live_motion')
        if a['supervised'] is not True:return failed('auth.supervised')
        age=self.clock()-a['seen']
        if not 0<=age<ATTEST_TTL:return failed('auth.age_under_5s',age)
        if token is not None and not secrets.compare_digest(token,a['authorization']):return failed('auth.token_matches')
        if scope is not None and a.get('robot_scope','jackie')!=scope:return failed('auth.scope_matches')
        return True
    def authorization_status(self):
        with self.lock:
            a=self.attestation
            remaining=max(0,ATTEST_TTL-(self.clock()-a['seen'])) if a else 0
            return dict(fresh=self._attested(),live_motion=bool(a and a['live_motion']),
                supervised=bool(a and a['supervised']),remaining_seconds=remaining)
    def attest(self,session,live_motion,supervised,*,scope='jackie'):
        if scope not in ('jackie','both') or scope=='both' and not self.ordinary:raise ValueError('Unsupported authorization scope')
        if type(live_motion) is not bool or type(supervised) is not bool:raise ValueError('Live Motion/supervision must be explicit booleans')
        if not isinstance(session,str) or len(session)!=32 or any(c not in '0123456789abcdef' for c in session):raise ValueError('operator session invalid')
        cancel=False;resume_run=None
        with self.lock:
            own=self.attestation and self.attestation['session']==session
            if not live_motion or not supervised:
                # A different/closing tab cannot revoke the active operator.
                cancel=bool(own and self.attempt)
                if cancel:
                    from marvin_progress_diagnostics import cooperative_control_event
                    cooperative_control_event(self.fleet,'cooperative_cancel_requested',
                        action='authorization_withdrawal',reason_code='live_motion_or_supervision_withdrawn',
                        robot_scope=scope,initiating=True,detail=dict(operator_session_owned=True))
                if own:self.attestation=None
                result=dict(ok=True,revoked=bool(own),mission_submitted=False,operator_authorization=self.authorization_status())
            else:
                if self.ordinary and self.attempt and self.attempt.get('status') in ('FAILED','COMPLETED','INTERRUPTED'):
                    rt=self.runtime
                    if (rt.mission_manager.get_active_mission() is not None or rt.mission_manager.get_queue()
                            or rt._behavior_execution_generation is not None or any(self.fleet.stop_pending.values())
                            or self.remote is not None and (not self.remote.closed.is_set()
                                or getattr(self.remote,'reader',None) is not None and self.remote.reader.is_alive()
                                or getattr(self.remote,'process',None) is not None and self.remote.process.poll() is None)):
                        return dict(ok=False,reason='Previous guarded mission/STOP has not retired',operator_authorization=self.authorization_status())
                    # A new explicit command may renew ordinary operation after
                    # terminal work. Prior mission files are never reused.
                    self.attempt=None;self.remote=None;self.cancelled=False;self.attestation=None
                if self.attempt and self.attempt.get('status') not in ('RESERVED','RUNNING'):
                    return dict(ok=False,reason='Commissioning authorization already consumed; no automatic retry',operator_authorization=self.authorization_status())
                run=getattr(self.fleet,'job',None)
                recovering=(self.ordinary and run is not None and run.parent.robot_id=='both'
                    and self.owns(run.parent) and not self.cancelled and not self._attested()
                    and self.runtime.mission_manager.get_active_mission() is run.parent
                    and self.runtime._control_generation==self.attempt.get('control_generation'))
                if self.attestation and not recovering and (own or self._attested() or self.attempt and self.attempt.get('status') in ('RESERVED','RUNNING')):
                    return dict(ok=False,reason='Existing operator authorization requires renewal; new tab cannot replace it',operator_authorization=self.authorization_status())
                self.attestation=dict(session=session,authorization=secrets.token_hex(32),live_motion=True,supervised=True,seen=self.clock(),robot_scope=scope)
                result=dict(ok=True,authorization=self.attestation['authorization'],expires_in_seconds=ATTEST_TTL,mission_submitted=False,operator_authorization=self.authorization_status())
                if recovering:
                    resume_run=run
                    result['resuming_mission_id']=run.parent.mission_id
        if resume_run is not None:
            resume_run.request_pause('authorization_required')
            resume_run.recovery_event.set()
        if cancel:self.cancel()
        return result
    def renew(self,session,authorization,live_motion,supervised,*,scope='jackie'):
        if scope not in ('jackie','both') or scope=='both' and not self.ordinary:raise ValueError('Unsupported authorization scope')
        with self.lock:
            evidence={}
            def failed(predicate):
                evidence.setdefault('failed_predicate',predicate)
                return True
            if ((live_motion is not True and failed('request.live_motion'))
                    or (supervised is not True and failed('request.supervised'))
                    or (not isinstance(authorization,str) and failed('request.credential_type'))
                    or (not self.attestation and failed('auth.present'))
                    or (session!=self.attestation['session'] and failed('request.operator_session_matches'))
                    or (not self._attested(authorization,scope=scope,diagnostics=evidence) and failed('auth.current'))):
                from marvin_progress_diagnostics import cooperative_control_event
                cooperative_control_event(self.fleet,'cooperative_auth_refusal',action='renew',
                    robot_scope=scope,detail=dict(failed_predicate=evidence['failed_predicate'],
                        auth_age_seconds=evidence.get('auth_age_seconds'),cancellation_triggered=False))
                return dict(ok=False,reason='Authorization expired, revoked or not owned; explicitly re-enable supervised Live Motion',
                    reason_code='authorization_expired' if evidence.get('failed_predicate')=='auth.age_under_5s' else 'authorization_rejected',
                    operator_authorization=self.authorization_status(),mission_submitted=False)
            self.attestation['seen']=self.clock()
            return dict(ok=True,authorization=authorization,expires_in_seconds=ATTEST_TTL,operator_authorization=self.authorization_status(),mission_submitted=False)
    def pause_authorization(self,session,authorization):
        """Expire an owned motion lease while retaining its cooperative parent."""
        with self.runtime._state_lock,self.lock:
            run=getattr(self.fleet,'job',None)
            a=self.attestation
            if (run is None or run.parent.robot_id!='both' or not self.mission_current(run.parent)
                    or not a or a['session']!=session or not isinstance(authorization,str)
                    or not secrets.compare_digest(a['authorization'],authorization)):
                return dict(ok=False,reason='Pending cooperative mission/operator identity required',
                    reason_code='authorization_rejected',mission_submitted=False)
            # Retain who owns cancellation while removing every motion grant.
            # Explicit OFF from this operator must still cancel a paused parent.
            self.attestation.update(live_motion=False,supervised=False)
            run.request_pause('authorization_required')
            return dict(ok=True,mission_id=run.parent.mission_id,mission_submitted=False,
                state='PAUSED_WAITING_FOR_RECOVERY',authorization_required=True)

    def eligibility(self,parent=None,diagnostic=False):
        if self.ordinary:
            with self.lock:
                attested=self._attested()
                busy=self.attempt is not None and self.attempt.get('status') in ('RESERVED','RUNNING') and parent is None
            reasons=['Another Jackie mission is active'] if busy else []
            checks={}
            if not busy and (attested or diagnostic):
                try:probe=self.probe(parent)
                except Exception as e:probe=dict(reasons=['Fresh guarded preflight unavailable: '+type(e).__name__+': '+str(e)[:180]],checks={})
                self.last_probe=probe;reasons.extend(probe.get('reasons',[]));checks=probe.get('checks',{})
            if not self._attested():reasons.append('Live Motion and explicit Jackie mission request required')
            return dict(mode='ordinary',state='NORMAL_GUARDED_MISSION',eligible=not reasons,reasons=reasons,
                checks=checks,operator_authorization=self.authorization_status(),verification_ready=False)
        with self.lock:
            attempt=copy.copy(self.attempt)
            if self.fleet.config['jackie'].get('solo_commissioned') is True:
                return self._attempt_view(dict(state='COMMISSIONED',eligible=False,reasons=[],operator_authorization=self.authorization_status(),attempt_status=attempt.get('status') if attempt else None))
            used=attempt is not None and parent is None
            attested=self._attested()
        if used:
            return self._attempt_view(dict(state='NOT_COMMISSIONED',eligible=False,operator_authorization=self.authorization_status(),reasons=['One commissioning authorization already consumed; review retained evidence before another attempt'],attempt_status=attempt['status'],attempt_id=attempt.get('attempt_id'),verification_ready=attempt.get('status')=='AWAITING_PHYSICAL_VERIFICATION',mission_id=attempt.get('mission_id')))
        if not attested and not diagnostic:
            return self._attempt_view(dict(state='NOT_COMMISSIONED',eligible=False,operator_authorization=self.authorization_status(),reasons=['Enable Live Motion and explicitly attest continuous supervision for one first mission'],safety_checks_pass=None,checks={}))
        try:probe=self.probe(parent)
        except Exception as e:probe=dict(reasons=['Fresh commissioning preflight unavailable: '+type(e).__name__+': '+str(e)[:180]],checks={})
        self.last_probe=probe
        reasons=list(probe.get('reasons',[]))
        with self.lock:attested=self._attested()
        if not attested:reasons.append('Fresh Live Motion and continuous operator supervision attestation required')
        return self._attempt_view(dict(state='COMMISSIONING_ELIGIBLE' if not reasons else 'NOT_COMMISSIONED',eligible=not reasons,operator_authorization=self.authorization_status(),reasons=reasons,safety_checks_pass=not probe.get('reasons'),checks=probe.get('checks',{}),attempt_status=attempt.get('status') if attempt else None))
    def _probe(self,parent=None):
        if not self.probe_lock.acquire(timeout=3):
            return dict(reasons=['Another current commissioning preflight is still evaluating'],checks={})
        try:return self._probe_current(parent)
        finally:self.probe_lock.release()
    def _probe_current(self,parent=None):
        from jackie_fresh_camera import JackieFreshCamera
        from marvin_apriltag import AprilTagObserver,visual_reference_valid,calibration_valid,tag_identity_valid
        from urllib.request import urlopen
        reasons=[];checks={};cfg=self.fleet.config['jackie'];rt=self.runtime
        with rt._state_lock:
            generation=rt._control_generation
            active=rt.mission_manager.get_active_mission()
            if not rt.running or rt.last_error is not None:reasons.append('Runtime unavailable or reporting error')
            if active is not parent or rt.mission_manager.get_queue():reasons.append('Conflicting active/queued mission')
            if parent is None and rt._behavior_execution_generation is not None:reasons.append('Previous behavior execution has not retired')
            if parent is None and rt.world_model.robot_state.get('runtime_state')!='IDLE':reasons.append('Runtime is not IDLE')
        if cfg.get('domain_id')!=43:reasons.append('Jackie domain43 binding invalid')
        context=self.fleet.context('jackie')
        demo=self.ordinary
        cal=cfg.get('apriltag_calibration') or {}
        reader=JackieFreshCamera()
        if self.ordinary:
            # Normal Find Marvin may begin in SEARCH without seeing its target.
            # Verify camera provenance/progression here; the unchanged mission
            # loop requires its two-frame ID0 proof before alignment/approach.
            deadline=time.monotonic()+2.  # Existing preparation acquisition window.
            def camera_current():
                with rt._state_lock:
                    if (not rt.running or rt._control_generation!=generation
                            or parent is not None and not (
                                self.mission_current(parent) if self.ordinary and parent.robot_id=='both'
                                else self.current(parent))):
                        raise ValueError('Mission cancelled during camera preparation')
            cooperative=(getattr(parent,'robot_id',None)=='both'or parent is None and self._attested(scope='both'))
            run=getattr(self.fleet,'job',None)
            if cooperative and parent is not None and run is not None:
                run.observation_boundary('jackie')
            camera_current()
            if cooperative:
                while True:
                    try:
                        observation=reader.acquire_pair(deadline=deadline,guard=camera_current)
                        break
                    except Exception as exc:
                        from cooperative_find_marvin import transient_observation_failure
                        if parent is None or run is None or not transient_observation_failure(exc):
                            raise
                        run.recover('jackie','preparation_camera:'+type(exc).__name__)
                        deadline=min(time.monotonic()+2.,parent._marvin_apriltag_admitted_monotonic_seconds+660.)
            else:
                first=reader.fetch_frame()
                camera_current()
                latest=context.behavior_manager._fetch_strict_v2_frame_after(
                    first.source_frame_stamp_ns,execution_guard=camera_current,
                    deadline=deadline,fetch_frame=reader.fetch_frame)
                observation=dict(identity_source_frame_stamp_ns=first.source_frame_stamp_ns,
                    source_frame_stamp_ns=latest.source_frame_stamp_ns,
                    apriltag=dict(image_width=latest.width,image_height=latest.height,
                        reason='Target acquisition belongs to the normal search loop'))
        else:observation=AprilTagObserver(reader.fetch_frame,calibration=cal,timeout_seconds=2).observe()
        identity=reader.identity or {};graph=reader.graph or {}
        if not (identity.get('robot_id')=='jackie' and identity.get('hostname')=='jackie' and identity.get('domain_id')==43 and graph.get('domain_id')==43 and graph.get('fresh') is True and len(graph.get('camera_publishers',[]))==1 and len(graph.get('lidar_publishers',[]))==1):reasons.append('Camera/ROS43 source isolation unverified')
        tag=observation.get('apriltag') or {}
        identity_verified=tag_identity_valid(observation)
        if not self.ordinary and not identity_verified:reasons.append('Two current Jackie AprilTag36h11 ID0 frames required')
        if not (cal.get('robot_id')=='jackie' and cal.get('camera_url')==cfg['camera_url'] and (visual_reference_valid(cal,tag.get('image_width'),tag.get('image_height')) or calibration_valid(cal,tag.get('image_width'),tag.get('image_height')))):reasons.append('Jackie-specific approach reference invalid')
        source_pair=reader.pair_evidence(observation)
        if source_pair['valid'] is not True:reasons.append('Two fresh Jackie camera source frames required')
        checks['camera']=dict(source_pair=source_pair,identity=identity,origin_url=cfg['camera_url'],capture_url='http://127.0.0.1:8765/dashboard/robots/jackie/camera-frame',source_frame_stamp_ns=observation.get('source_frame_stamp_ns'),identity_source_frame_stamp_ns=observation.get('identity_source_frame_stamp_ns'),tag_id=tag.get('marker_id'),tag_reason=tag.get('reason'),identity_verified=identity_verified)
        def read_clearance():
            started=self.clock()
            return context.robot_client._request('GET','/local-motion/status'),started
        if demo:
            # Ordinary AprilTag Find Marvin uses Mayday's display-only demo.
            # Keep real scan/error observations for display, independent of
            # admission. Controller/ownership/STOP proof remains mandatory.
            remote=self.remote
            if (parent is not None and parent.robot_id=='both' and remote is not None
                    and remote.ready.is_set() and callable(getattr(remote,'ownership_matches',None))):
                # Same finite three-read stationary policy as pre-enable
                # preparation. Reacquire only observations, never prepare,
                # renew, STOP or motion transactions. Keep the source history.
                end=min(self.clock()+context.robot_client.timeout,
                    parent._marvin_apriltag_admitted_monotonic_seconds+660.)
                scope=None;samples=[]
                for sample in range(3):
                    remaining=end-self.clock()
                    if remaining<=0:raise RuntimeError('post_enable_stationary_acquisition_deadline')
                    if not self.current(parent):raise RuntimeError('post_enable_authority_not_current')
                    snapshot=context.get_find_marvin_admission_snapshot(timeout=remaining)
                    zero=snapshot.get('native_stationary')or{}
                    status=zero.get('observed_status')or{}
                    native=status.get('guarded_controller')or{}
                    command=tuple(native.get(k)for k in ('controller_session','bridge_epoch','generation',
                        'sequence','last_operation','last_request_generation','last_request_sequence','last_request_issued_ns'))
                    if scope is None:scope=command
                    payload=remote.payload or{}
                    if (not remote.ownership_matches(status)
                            or any(native.get(k)!=payload.get(k)for k in ('controller_session','bridge_epoch'))):
                        zero.update(ok=False,diagnostics=dict(failed_predicate='ownership_binding_mismatch'))
                    elif command!=scope:
                        zero.update(ok=False,diagnostics=dict(failed_predicate='native_scope_changed'))
                    if self.clock()>=end:raise RuntimeError('post_enable_stationary_acquisition_deadline')
                    if not self.current(parent):raise RuntimeError('post_enable_authority_not_current')
                    predicate=(zero.get('diagnostics')or{}).get('failed_predicate')
                    status_evidence=status.get('_find_marvin_status_observation')or{}
                    samples.append(dict(sample=sample+1,accepted=zero.get('ok')is True,
                        failed_predicate=predicate,status_observation=copy.deepcopy(status_evidence),
                        native_status=copy.deepcopy(native)))
                    if zero.get('ok')is True:break
                    motion=status.get('motion')or{};interlock=context.forward_interlock.status()
                    if (predicate not in ('status_observation.native_not_advancing','status_observation.source_sample_expired')
                            or native.get('available')is not True or type(native.get('protocol_version'))is not int
                            or native['protocol_version']!=1 or native.get('last_request_accepted')is not True
                            or native.get('last_operation')not in(3,4)or native.get('gait_zero')is not True
                            or any(native.get(k)is not False for k in ('active','command_pending','admission_quarantined'))
                            or motion.get('streaming')is not False
                            or any(type(state.get(k))not in(int,float)or state[k]!=0
                                for state in(native,motion)for k in ('linear_x','linear_y','angular_z'))
                            or any(interlock.get(k)is not False for k in ('active_forward','pending_forward','stop_pending'))
                            or interlock.get('last_stop_error')is not None):break
                checks['native_reacquisition']=samples
                self._record(dict(type='post_enable_stationary_reacquisition',samples=samples))
            else:
                snapshot=context.get_find_marvin_admission_snapshot()
            snapshot_received=self.clock();clear={};clear_started=None
        else:
            clear,clear_started=read_clearance()
            snapshot=context.get_find_marvin_admission_snapshot(refresh_lidar=True)
        age=clear.get('lidar_age_seconds')
        if not demo and not (clear.get('start_clear') is True and clear.get('conflict') is False and type(age) in (int,float) and 0<=age<.30):reasons.append('Existing LiDAR clearance preflight refused')
        lidar=snapshot.get('lidar') or {};interlock=snapshot.get('forward_interlock') or {}
        if self.ordinary:
            if (interlock.get('configured') is not True or interlock.get('monitor_running') is not True
                    or interlock.get('last_stop_error') is not None):
                reasons.append('Native STOP/interlock availability required')
        if not demo and not (lidar.get('valid') is True and lidar.get('reason')=='fresh' and lidar.get('session_matches') is True and lidar.get('required_sectors_valid') is True and lidar.get('local_motion_geometry_valid') is True):
            reasons.append('Fresh valid isolated LiDAR required: '+str(lidar.get('reason'))+'; age='+str(lidar.get('age_seconds')))
        if interlock.get('active_forward') or interlock.get('pending_forward'):reasons.append('Forward command already active/pending')
        if demo and getattr(getattr(context.robot_client,'forward_interlock',None),'bridge_guarded_bounded',False) is not True:
            reasons.append('Native bounded command transport unavailable')
        checks['lidar']=dict(start_clear=clear.get('start_clear'),age_seconds=age,clearance_m=clear.get('forward_clearance_m'),runtime_sample=copy.deepcopy(lidar))
        zero=snapshot.get('native_stationary') or {}
        binding=snapshot.get('robot_binding_status') or {}
        if binding.get('robot_id')!='jackie' or not zero.get('ok'):reasons.append('Fresh native stationary ownership unverified: '+str((zero.get('diagnostics') or {}).get('failed_predicate','native certificate unavailable')))
        if binding.get('motion_admission') not in ('DISABLED','ENABLED'):reasons.append('Jackie guarded admission state invalid')
        checks['native']=dict(zero,robot_id='jackie')
        checks['admission_snapshot']=snapshot
        if demo:checks['lidar']['safety_authority']='display_only'
        checks['camera']['current_source']=reader.latest_evidence(observation)
        if checks['camera']['current_source']['valid'] is not True:reasons.append('Current Jackie camera source observation expired before admission')
        if self.ordinary:
            checks['lidar'].update(clearance_requested_monotonic_seconds=clear_started,
                snapshot_received_monotonic_seconds=snapshot_received)
            reasons.extend(self._ordinary_observation_reasons(checks))
        return dict(reasons=reasons,checks=checks)
    def _ordinary_observation_reasons(self,checks):
        """Age this request's original observations at the guarded decision.

        Local monotonic anchors never replace native scan ages/timestamps.
        Controller currentness uses the actual GET receipt and source progression;
        transport duration is retained separately as a diagnostic.
        """
        now=self.clock();lidar=checks.get('lidar') or {};native=checks.get('native') or {}
        def bounded_age(age,started,span=0):
            if (any(type(v) not in (int,float) or not math.isfinite(v) or v<0 for v in (age,started,span,now))
                    or now<started):return None
            return age+span+(now-started)
        received=lidar.get('snapshot_received_monotonic_seconds')
        clearance=bounded_age(lidar.get('age_seconds'),lidar.get('clearance_requested_monotonic_seconds'))
        scan=bounded_age((lidar.get('runtime_sample') or {}).get('age_seconds'),received)
        controller=bounded_age((native.get('guarded_controller') or {}).get('effective_age_seconds'),
            received,native.get('controller_status_round_trip_seconds'))
        lidar.update(clearance_effective_age_seconds=clearance,runtime_effective_age_seconds=scan,
            evaluation_monotonic_seconds=now)
        native['effective_age_at_evaluation_seconds']=controller
        reasons=[]
        if not self.ordinary and lidar.get('safety_authority')!='native_per_command' and (clearance is None or clearance>=.30):reasons.append('Native clearance scan expired before evaluation (300ms limit)')
        if not self.ordinary and lidar.get('safety_authority')!='native_per_command' and (scan is None or scan>=.30):reasons.append('Runtime LiDAR scan unavailable or stale (300ms limit)')
        from robot_bridge.status_observation import validate
        valid,predicate=validate(native.get('observed_status'),now=now)
        if not valid:reasons.append('Fresh native stationary ownership unverified: '+predicate)
        return reasons
    def submit(self,authorization,control_token,*,scope='jackie',orientation_test=False):
        if type(orientation_test)is not bool or orientation_test and(not self.ordinary or scope!='both'):
            return dict(ok=False,accepted=False,reasons=['Orientation test requires ordinary both-scope authority'])
        if scope not in ('jackie','both') or scope == 'both' and not self.ordinary:
            return dict(ok=False,accepted=False,reasons=['Unsupported mission authorization scope'])
        with self.lock:
            if not isinstance(authorization,str) or len(authorization)!=64 or self.attempt is not None or not self._attested(authorization,scope=scope):return dict(ok=False,accepted=False,reasons=['Unused fresh Live Motion/supervision authorization required'])
        ready=self.eligibility()
        if not ready['eligible']:return dict(ok=False,accepted=False,reasons=ready['reasons'])
        rt=self.runtime
        with rt._state_lock,self.lock:
            if self.attempt is not None or not self._attested(authorization,scope=scope) or control_token!=self.fleet.authorization(scope) or rt.mission_manager.get_active_mission() is not None or rt.mission_manager.get_queue() or rt._behavior_execution_generation is not None or any(self.fleet.stop_pending.values()):
                return dict(ok=False,accepted=False,reasons=['Readiness cancelled, busy, stale or already consumed'])
            if self.ordinary:
                stale=self._ordinary_observation_reasons(ready.get('checks') or {})
                if stale:return dict(ok=False,accepted=False,reasons=stale)
            from mission_types import create_mission
            mission=create_mission('FIND_OBJECT' if self.ordinary and scope == 'jackie' else 'FIND_MARVIN_FLEET',target='marvin',marvin_target_mode='apriltag',marvin_open_space_confirmed=True)
            if orientation_test:mission.target='audio_turn_test' # Persist restrictive mode through normal mission serialization.
            mission.robot_id=scope;attempt_id=self.preparation['attempt_id']if self.preparation else uuid.uuid4().hex
            if self.ordinary:
                self.root=self.ledger_root/attempt_id
                if self.root.exists():return dict(ok=False,accepted=False,reasons=['Mission admission identity collision'])
            mission._jackie_commissioning_attempt=attempt_id
            mission._marvin_apriltag_admitted_monotonic_seconds=self.clock()
            self.attempt=dict(attempt_id=attempt_id,mission_id=mission.mission_id,robot_scope=scope,status='RESERVED',orientation_test=orientation_test,authorized_at=now_utc(),preflight=copy.deepcopy(ready),independently_verified=False)
            if self.preparation:self.attempt['preparation']=copy.deepcopy(self.preparation)
            self._save() # durable consumed marker BEFORE queuing or enabling admission
            self.cancelled=False
            for robot in (('mayday','jackie') if scope == 'both' else ('jackie',)):
                self.fleet.submission_generation[robot] += 1
            self.attempt['verification_generation'] = self.fleet.submission_generation['jackie']
            self.attempt['control_generation']=rt._control_generation;self._save()
            if scope == 'both':
                from marvin_progress_diagnostics import begin_cooperative_control_evidence
                begin_cooperative_control_evidence(self.fleet, mission)
            rt.mission_manager.submit_mission(mission)
            rt.world_model.update_robot_state(runtime_state='MISSION_ACCEPTED',mission=mission.to_dict(),mission_queue=[])
            return dict(ok=True,accepted=True,mission_submitted=True,commissioning=not self.ordinary,mission=mission.to_dict())
    def owns(self,parent):
        if not self.attempt or parent is None:return False
        scope=self.attempt.get('robot_scope','jackie')
        return bool(getattr(parent,'_jackie_commissioning_attempt',None)==self.attempt['attempt_id']
            and parent.mission_id==self.attempt['mission_id'] and parent.robot_id==scope
            and (scope=='jackie' or scope=='both' and self.ordinary
                and parent.mission_type=='FIND_MARVIN_FLEET'))
    def _resident_admission(self,attempt,secret,bridge_hash,record):
        from resident_admission import ResidentAdmission
        with self.runtime._state_lock:
            mission=self.runtime.mission_manager.get_active_mission()
            if not self.owns(mission):raise RuntimeError('Resident mission ownership unverified')
        return ResidentAdmission(attempt,secret,record,client=self.fleet.context('jackie').robot_client,
            mission_id=mission.mission_id,current=lambda:(
                self.mission_current(mission) if self.ordinary and mission.robot_id=='both'
                else self.current(mission)),state_lock=self.runtime._state_lock)
    def current(self,parent,*,diagnostics=None):
        def failed(predicate):
            if diagnostics is not None:diagnostics.setdefault('failed_predicate',predicate)
            return False
        with self.runtime._state_lock,self.lock:
            return bool((self.runtime.running or failed('runtime.running'))
                and (self.runtime._control_generation==self.attempt.get('control_generation') or failed('runtime.control_generation'))
                and (self.runtime.mission_manager.get_active_mission() is parent or failed('parent.active_identity'))
                and (self.owns(parent) or failed('parent.owned_scope'))
                and (not self.cancelled or failed('admission.not_cancelled'))
                and (self._attested(scope=self.attempt.get('robot_scope','jackie'),diagnostics=diagnostics) or failed('auth.fresh_supervised_scope'))
                and (self.attempt['status'] in ('RESERVED','RUNNING') or failed('admission.running_or_reserved')))
    def mission_current(self,parent):
        """An existing parent may wait without permission to dispatch motion."""
        with self.runtime._state_lock,self.lock:
            return bool(self.ordinary and self.runtime.running and self.owns(parent)
                and not self.cancelled and self.attempt.get('status') in ('RESERVED','RUNNING')
                and self.runtime._control_generation==self.attempt.get('control_generation')
                and self.runtime.mission_manager.get_active_mission() is parent)

    def begin(self,parent):
        preparing_current=lambda: self.mission_current(parent) if self.ordinary and parent.robot_id=='both' else self.current(parent)
        if self.ordinary and parent.robot_id=='both':
            self.fleet.job.observation_boundary('jackie')
        if not preparing_current():raise RuntimeError('Commissioning authorization revoked')
        if self.ordinary:
            # Native preparation changes the Bridge ownership epoch. Retain
            # fresh bound controller-zero/STOP proof before that transaction,
            # then acquire the complete sensing bundle AFTER preparation.
            if parent.robot_id=='both':
                # Same finite three-read preparation policy used by child STOP
                # preparation. A duplicate fresh publication is not authority:
                # remain idle and require an actually advancing accepted read.
                context=self.fleet.context('jackie')
                deadline=self.clock()+context.robot_client.timeout
                initial=None;reads=[];zero=dict(ok=False)
                for _ in range(3):
                    remaining=deadline-self.clock()
                    if remaining<=0 or not preparing_current():break
                    check={};zero=self.fleet.certify_zero('jackie',diagnostics=check,timeout=remaining)
                    native=zero.get('guarded_controller')or{}
                    identity=tuple(native.get(k)for k in('controller_session','bridge_epoch','generation','sequence'))
                    if initial is None:initial=identity
                    reads.append(dict(check))
                    with self.lock:self.attempt['stationary_preparation']=copy.deepcopy(reads)
                    if identity!=initial:
                        zero=dict(zero,ok=False);break
                    if zero.get('ok')is True:
                        if self.clock()>deadline:zero=dict(zero,ok=False)
                        break
                    interlock=check.get('interlock_status')or{}
                    motion=check.get('bridge_motion')or{}
                    if (check.get('failed_predicate')not in('status_observation.native_not_advancing','status_observation.source_sample_expired')
                            or native.get('available')is not True or native.get('protocol_version')!=1
                            or any(not isinstance(v,str)or not v for v in identity[:2])
                            or native.get('last_request_accepted')is not True
                            or native.get('last_operation')not in(3,4)
                            or any(native.get(k)is not False for k in('active','command_pending','admission_quarantined'))
                            or native.get('gait_zero')is not True or motion.get('streaming')is not False
                            or any(type(state.get(k))not in(int,float)or state[k]!=0
                                for state in(native,motion)for k in('linear_x','linear_y','angular_z'))
                            or any(interlock.get(k)is not False for k in('active_forward','pending_forward','stop_pending'))
                            or check.get('interlock_stop_error_present')is not False):break
            else:zero=self.fleet.certify_zero('jackie')
            if zero.get('ok') is not True or zero.get('robot_id')!='jackie':
                raise RuntimeError('Fresh Jackie native stationary ownership required before preparation')
            if not preparing_current():raise RuntimeError('Mission authorization revoked during native preparation check')
        else:
            probe=self.probe(parent)
            if probe.get('reasons'):raise RuntimeError('; '.join(probe['reasons']))
        manifest=json.loads(pathlib.Path(__file__).with_name('jackie_commissioning_bridge.json').read_text())
        with self.runtime._state_lock,self.lock:
            if not preparing_current():raise RuntimeError('Mission authorization revoked before native preparation')
            attempt_id=self.attempt['attempt_id'];secret=secrets.token_hex(32)
        remote=self.admission_factory(attempt_id,secret,manifest['app_sha256'],self._record)
        with self.runtime._state_lock,self.lock:
            owned=self.owns(parent)
            if owned:self.remote=remote;self.secret=secret
            current=owned and preparing_current()
        if not current:
            cancel=getattr(remote,'cancel',None)
            if callable(cancel):cancel()
            if not owned:remote.finish()
            raise RuntimeError('Mission authorization revoked during native preparation')
        self.monitor_stop.clear()
        def maintain():
            # Keep the existing 400 ms start cadence. Waiting 400 ms after a slow
            # renewal accumulated request time against the Bridge's unchanged
            # two-second ownership heartbeat. Skip missed slots, never replay
            # renewals or revive a failed/expired owner.
            renewal_due=self.clock()+.4
            while not self.monitor_stop.wait(max(0.,renewal_due-self.clock())):
                renewal_started=self.clock()
                renewal_due=renewal_started+.4
                evidence={}
                run=getattr(self.fleet,'job',None)
                recoverable_parent=(self.ordinary and parent.robot_id=='both' and run is not None
                    and run.parent is parent and self.mission_current(parent))
                if recoverable_parent and not self._attested(scope='both'):
                    run.request_pause('authorization_required')
                if (not recoverable_parent and not self.current(parent,diagnostics=evidence)) or remote.closed.is_set():
                    from marvin_progress_diagnostics import cooperative_control_origin, cooperative_control_event
                    predicate=evidence.get('failed_predicate','resident.closed')
                    reason='authorization_expired' if predicate=='auth.age_under_5s' else 'lease_not_current'
                    with cooperative_control_origin('JackieCommissioning.lease_monitor', reason_code=reason):
                        cooperative_control_event(self.fleet,'cooperative_cancel_requested',action='cancel',
                            reason_code='lease_not_current',robot_scope='jackie',initiating=True,
                            detail=dict(failed_predicate=predicate,auth_age_seconds=evidence.get('auth_age_seconds'),cancellation_triggered=True,
                                status_age_seconds=None,request_rtt_seconds=None,status_evidence_used=False))
                        cancel=getattr(remote,'cancel',None)
                        if callable(cancel):cancel()
                        self.cancel();return
                # One end-to-end normal-call + existing recovery window, clamped
                # once to the parent. ResidentAdmission also fences at its actual
                # confirmed ownership bound while the shared RPC is pending.
                renewal_deadline=min(renewal_started+2*remote.client.timeout,
                    getattr(parent,'_marvin_apriltag_admitted_monotonic_seconds',renewal_started)+660.)
                try:remote.keepalive(deadline=min(renewal_started+remote.client.timeout,renewal_deadline))
                except (OSError,ValueError) as exc:
                    from resident_admission import OwnershipTransportTimeout
                    # Only this uncertain transport result may ask the existing
                    # STOP-gated recovery worker to verify the SAME owner once.
                    # Rejections/expiry are terminal; no prepare or lease reset.
                    if (recoverable_parent and isinstance(exc,OwnershipTransportTimeout)
                            and callable(getattr(remote,'reverify',None))):
                        deadline=min(renewal_deadline,self.clock()+remote.client.timeout)
                        ticket=run.request_ownership_verification(remote,deadline)
                        if ticket is not None:
                            while (self.clock()<deadline and self.mission_current(parent)
                                    and self._attested(scope='both')):
                                # Preserve the existing 400ms start cadence while
                                # STOP/status/camera proof is pending. This only
                                # maintains an ACK-current SAME owner; it cannot
                                # satisfy the recovery ticket or authorize motion.
                                maintain=getattr(remote,'maintain_renewal',None)
                                if callable(maintain)and self.clock()>=renewal_due:
                                    try:
                                        started=maintain()
                                        if started is not None:renewal_due=started+.4
                                    except OwnershipTransportTimeout:
                                        pass # No new RPC without current proof.
                                    except (OSError,ValueError)as renewal_error:
                                        exc=renewal_error;break
                                if ticket['done'].wait(min(.05,max(0.,deadline-self.clock()))):break
                            if (ticket['done'].is_set()and ticket['verified']and self.clock()<deadline
                                    and self.mission_current(parent)and self._attested(scope='both')):
                                continue
                    from marvin_progress_diagnostics import cooperative_control_origin, cooperative_control_event
                    with cooperative_control_origin('JackieCommissioning.lease_monitor', reason_code='keepalive_failed'):
                        cooperative_control_event(self.fleet,'cooperative_cancel_requested',action='cancel',
                            reason_code='keepalive_failed',robot_scope='jackie',initiating=True,
                            detail=dict(failed_predicate='resident.keepalive_succeeded',exception_type=type(exc).__name__,
                                error_reason=str(exc)[:160],renewal_started_monotonic_seconds=renewal_started,
                                renewal_completed_monotonic_seconds=self.clock(),
                                renewal_elapsed_seconds=self.clock()-renewal_started,
                                cancellation_triggered=True,status_age_seconds=None,request_rtt_seconds=None,status_evidence_used=False))
                        self.cancel();return
        self.monitor=threading.Thread(target=maintain,name='jackie-commissioning-lease',daemon=True);self.monitor.start()
        prepare=getattr(remote,'prepare',None)
        if callable(prepare):prepare()
        deadline=self.clock()+35
        while not remote.ready.wait(.1):
            if getattr(remote,'error',None):raise RuntimeError('Native preparation failed: '+remote.error)
            if remote.closed.is_set() or not preparing_current() or self.clock()>=deadline:
                raise RuntimeError('Guarded commissioning admission failed/cancelled: '+str(getattr(remote,'error',None)or 'owner closed, revoked or preparation deadline expired'))
        if not preparing_current():raise RuntimeError('Commissioning cancelled while preparing')
        context=self.fleet.context('jackie');context.robot_client._jackie_commissioning_token=self.secret
        status=context.robot_client.status();lease=status.get('commissioning_admission') or {}
        if status.get('motion_admission')!='ENABLED' or lease.get('attempt_id')!=self.attempt['attempt_id'] or not lease.get('active'):raise RuntimeError('Wrong or expired native commissioning admission')
        post_probe=self.probe(parent)
        if post_probe.get('reasons'):
            self._record(dict(type='post_enable_preflight_refusal',reasons=post_probe['reasons'],
                camera=(post_probe.get('checks')or{}).get('camera')))
            raise RuntimeError('; '.join(post_probe['reasons']) if self.ordinary else 'Fresh post-enable commissioning preflight failed')
        if self.ordinary:
            stale=self._ordinary_observation_reasons(post_probe.get('checks') or {})
            if stale:raise RuntimeError('; '.join(stale))
            if not preparing_current():raise RuntimeError('Mission authorization revoked before execution')
        with self.runtime._state_lock,self.lock:
            if not preparing_current():raise RuntimeError('Mission authorization revoked before execution')
            self.attempt['status']='RUNNING';self._save()
    def invalidate(self):
        from marvin_progress_diagnostics import cooperative_control_event
        cooperative_control_event(self.fleet, 'cooperative_cancel_requested', action='invalidate',
            reason_code='admission_invalidated', robot_scope='jackie', initiating=True)
        with self.lock:
            self.cancelled=True;self.attestation=None
            remote=self.remote
            if self.attempt and self.attempt.get('status') in ('RESERVED','AWAITING_PHYSICAL_VERIFICATION'):
                # Never delay native STOP on filesystem I/O. The consumed marker
                # already exists; restart cannot renew the authorization.
                self.attempt['status']='INTERRUPTED'
        cancel=getattr(remote,'cancel',None)
        if callable(cancel):cancel()
    def cancel(self):
        from marvin_progress_diagnostics import cooperative_control_event
        cooperative_control_event(self.fleet, 'cooperative_cancel_requested', action='cancel',
            reason_code='admission_cancelled', robot_scope='jackie', initiating=True)
        with self.lock:
            self.attestation=None
            active=self.attempt and self.attempt.get('status') in ('RESERVED','RUNNING') and not self.cancelled
            self.cancelled=True
        if active:self.fleet.stop('jackie')
    def _native_success(self):
        path=self.root/'native-evidence.jsonl'
        if not path.exists():return False
        events=[json.loads(line) for line in path.read_text().splitlines()]
        starts=[x['packet'] for x in events if x.get('type')=='native_command' and x['packet'].get('operation')==1]
        acknowledgments=[x['packet'] for x in events if x.get('type')=='native_ack']
        if not starts or not any(x.get('linear_x')==.15 for x in starts):return False
        for start in starts:
            identity=lambda ack:all(ack.get(k)==start.get(k) for k in ('controller_session','bridge_epoch','generation'))
            accepted=any(identity(a) and a.get('last_request_accepted') is True and a.get('last_operation')==1 and a.get('last_request_issued_ns')==start.get('issued_ns') and a.get('active') is True for a in acknowledgments)
            completed=any(identity(a) and a.get('last_request_accepted') is True and a.get('last_operation')==3 and a.get('last_request_issued_ns',0)>start.get('issued_ns',0) and a.get('evaluated_ns',0)>=start.get('deadline_ns',1) and a.get('active') is False and a.get('gait_zero') is True and all(a.get(k)==0 for k in ('linear_x','linear_y','angular_z')) for a in acknowledgments)
            if not accepted or not completed:return False
        return True
    def finish(self,parent,result,stops):
        # A delayed completion must never close or clear a successor's lease.
        with self.runtime._state_lock,self.lock:
            if not self.owns(parent):return
        self.monitor_stop.set()
        if hasattr(self,'monitor'):self.monitor.join(2)
        cleanup=None;error=None
        try:
            if self.remote is not None:cleanup=self.remote.finish()
        except Exception as e:error=str(e)
        context=self.fleet.contexts.get('jackie')
        if context is not None:context.robot_client.__dict__.pop('_jackie_commissioning_token',None)
        with self.lock:
            if self.attempt is None:return
            self.attempt.update(finished_at=now_utc(),result=copy.deepcopy(result),stops=copy.deepcopy(stops),admission_cleanup=cleanup,cleanup_error=error)
            successful=(not self.ordinary and not self.cancelled and error is None and cleanup is not None and cleanup.get('admission_disabled') is True
                and result.get('ok') is True and result.get('state') in ('SAFE_APPROACH_COMPLETE','ARRIVED')
                and result.get('actions_executed',0)>0 and result.get('completed_forward_actions',0)>0 and result.get('interrupted_forward_attempts',0)==0 and self._native_success() and all(v.get('ok') is True for v in stops.values()))
            if self.ordinary:
                # Normal mission completion is not commissioning certification.
                self.attempt['status']='COMPLETED' if (not self.cancelled and error is None
                    and cleanup is not None and cleanup.get('admission_disabled') is True
                    and result.get('ok') is True and all(v.get('ok') is True for v in stops.values())) else 'FAILED'
            else:self.attempt['status']='AWAITING_PHYSICAL_VERIFICATION' if successful else 'FAILED'
            self.attestation=None;self._save()
        if error:raise RuntimeError(error)
    def verify(self,mission_id,physical_observed,correct_robot_and_target,physical_stop_confirmed,observation):
        if self.ordinary:raise ValueError('Ordinary missions do not change historical commissioning certification')
        if not isinstance(observation,str) or not 20<=len(observation.strip())<=2000:raise ValueError('Retained independent physical observation required')
        if any(v is not True for v in [physical_observed,correct_robot_and_target,physical_stop_confirmed]):raise ValueError('Independent observed mission/identity/physical stop confirmation required')
        with self.runtime._state_lock,self.lock:
            if self.cancelled or not self.attempt or self.attempt['status']!='AWAITING_PHYSICAL_VERIFICATION' or self.attempt['mission_id']!=mission_id:raise ValueError('No matching successful unverified commissioning evidence')
            if self.runtime.mission_manager.get_active_mission() is not None or self.runtime.mission_manager.get_queue():raise ValueError('Runtime must be idle for physical verification')
        probe=self.probe(None)
        if probe.get('reasons'):raise ValueError('Fresh final zero/identity/sensor preflight refused')
        status=self.fleet.context('jackie').robot_client.status()
        if status.get('motion_admission')!='DISABLED':raise ValueError('Admission must be disabled before certification')
        native=self.root/'native-evidence.jsonl'
        if not native.exists():raise ValueError('Native evidence missing')
        events=[json.loads(line) for line in native.read_text().splitlines()]
        starts=[e['packet'] for e in events if e.get('type')=='native_command' and e['packet'].get('operation')==1]
        if not self._native_success():raise ValueError('Actual START/completion/forward evidence is incomplete')
        certificate=dict(mission_id=mission_id,attempt_id=self.attempt['attempt_id'],verified_at=now_utc(),operator_confirmed=dict(physical_observed=True,correct_robot_and_target=True,physical_stop_confirmed=True,observation=observation.strip()),native_evidence_sha256=hashlib.sha256(native.read_bytes()).hexdigest(),result=copy.deepcopy(self.attempt['result']),stops=copy.deepcopy(self.attempt['stops']),metric_physical_arrival_verified=False)
        reference=self.root/'certificate.json';atomic_json(reference,certificate) # evidence BEFORE certified readiness
        path=self.config_path
        with self.runtime._state_lock,self.lock:
            if self.attempt['status']!='AWAITING_PHYSICAL_VERIFICATION' or self.fleet.submission_generation['jackie']!=self.attempt['verification_generation']:raise ValueError('Verification cancelled')
            config=json.loads(path.read_text());config['jackie']['solo_commissioned']=True;config['jackie']['commissioning_reference']=str(reference)
            atomic_json(path,config)
            self.fleet.config['jackie'].update(solo_commissioned=True,commissioning_reference=str(reference))
            self.attempt.update(status='COMMISSIONED',independently_verified=True,commissioning_reference=str(reference));self._save()
        return dict(ok=True,commissioned=True,reference=str(reference),mission_submitted=False)
