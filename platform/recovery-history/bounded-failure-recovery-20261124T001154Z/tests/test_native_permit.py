import ast,copy,importlib.util,json,sys,threading,time,urllib.parse
from types import SimpleNamespace as NS
from pathlib import Path
import pytest
from harness import D

def module(robot):
    release='mayday_releases' if robot=='mayday' else 'jackie_releases'
    source=Path(__import__('os').environ['FOLLOWER_TEST_ROOT'])/'platform'/robot/'rootfs/home/ubuntu'/release/'continuous-walking-pnt7y3mh/bridge/stationary_recovery.py'
    spec=importlib.util.spec_from_file_location('recovery_'+robot,source);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

@pytest.mark.parametrize('robot',['mayday','jackie'])
@pytest.mark.parametrize('mode',['idle','paused','denied','wrong_scope','empty_scope','authority_created'])
def test_existing_zero_only_permit_requires_exact_Runtime_scope(monkeypatch,robot,mode):
    m=module(robot);now=[100.];monkeypatch.setenv('VOICE_RELAY_URL','http://127.0.0.1:8765/status')
    class Response:
        status=200;headers={'Content-Type':'application/json'}
        def __init__(self,req):
            assert req.get_method()=='GET'
            scope={k:v[0] for k,v in urllib.parse.parse_qs(urllib.parse.urlparse(req.full_url).query).items()}
            self.body=dict(ok=True,service='mini_pupper_cognitive_runtime',scope=scope,
                runtime_idle=mode=='idle',motion_authority_created=False,mission_authority_created=False)
            if mode!='idle':self.body['cooperative_stop_recovery']=dict(parent_mission_id='mission-parent',child_mission_id='mission-child',attempt_id='attempt')
            if mode=='denied':self.body['ok']=False
            if mode=='wrong_scope':self.body['scope']['controller_session']='foreign'
            if mode=='empty_scope':self.body['cooperative_stop_recovery']={}
            if mode=='authority_created':self.body['motion_authority_created']=True
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def read(self,n):return json.dumps(self.body).encode()
    monkeypatch.setattr(m.urllib.request,'build_opener',lambda *args:NS(open=lambda req,timeout:Response(req)))
    permit=m.idle_permit(robot,'controller','epoch',clock=lambda:now[0])
    assert permit() is (mode in ['idle','paused'])
    now[0]+=.251;assert not permit() # Existing permit lifetime remains unchanged.

@pytest.mark.parametrize('owner_state',['valid','absent','wrong_parent','wrong_attempt','expired','idle'])
def test_Jackie_zero_only_route_preserves_resident_ownership(monkeypatch,owner_state):
    root=Path(__import__('os').environ['FOLLOWER_TEST_ROOT'])
    source=root/'platform/jackie/rootfs/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/bridge/app.py'
    tree=ast.parse(source.read_text());fn=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='recover_stationary_failure');fn.decorator_list=[]
    permit=lambda:True
    permit.cooperative_scope=None if owner_state=='idle' else dict(parent_mission_id='mission-parent',child_mission_id='mission-child',attempt_id='attempt')
    monkeypatch.setitem(sys.modules,'stationary_recovery',NS(idle_permit=lambda *args:permit))
    owner=dict(mission_id='mission-parent',attempt_id='attempt')
    if owner_state in ['absent','idle']:owner=None
    if owner_state=='wrong_parent':owner['mission_id']='other'
    if owner_state=='wrong_attempt':owner['attempt_id']='other'
    manager=NS(epoch='epoch',recovery_status=lambda:dict(controller_session='controller'),_status=lambda:dict(controller_session='controller'),
        recover_idle=lambda *,current,verify_stop:dict(ok=current(),motion_authority_created=False))
    ns=dict(request=NS(get_json=lambda **kwargs:dict(robot_id='jackie',verify_stop=True)),ros_ready=True,
        publisher_node=NS(champ_commands=manager),jsonify=lambda *args,**kwargs:args[0] if args else kwargs,
        _JACKIE_TRIAL=NS(lock=threading.RLock(),resident=True,owner=owner,owner_current=lambda m:owner_state!='expired'),
        motion_admission_disabled=lambda:owner_state=='idle',motion_lock=threading.RLock(),local_motion_active=False,
        motion_state=dict(streaming=False,linear_x=0.,linear_y=0.,angular_z=0.))
    exec(compile(ast.Module(body=[fn],type_ignores=[]),str(source),'exec'),ns)
    result,status=ns['recover_stationary_failure']()
    assert result['ok'] is (owner_state in ['valid','idle'])
    assert status==(200 if result['ok'] else 409)
