"""Bounded read-only Runtime permission for existing zero-only Bridge recovery."""
import ipaddress
import json
import os
import time
import urllib.parse
import urllib.request
import uuid


def idle_permit(robot, session, epoch, *, clock=time.monotonic):
    # Reuse the already configured/trusted TONY2 origin. The existing relay forwards
    # to loopback Runtime; no network exposure or new recovery service.
    scope=dict(robot_id=robot,controller_session=session,bridge_epoch=epoch,request_id=uuid.uuid4().hex)
    started=clock()
    try:
        base=os.environ.get('VOICE_RELAY_URL','')
        u=urllib.parse.urlparse(base)
        if (u.scheme!='http' or u.port!=8765 or u.username or u.password or u.query or u.fragment
                or u.path not in ('','/','/status') or any(c.isspace()or ord(c)<32 for c in base)):
            return lambda:False
        address=ipaddress.ip_address(u.hostname)
        if address.version!=4 or not (address.is_loopback or any(address in ipaddress.ip_network(n)
                for n in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16'))):
            return lambda:False
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self,*args,**kwargs):raise ValueError('recovery_redirect_forbidden')
        url='http://'+str(address)+':8765/dashboard/safety/recovery-permit?'+urllib.parse.urlencode(scope)
        req=urllib.request.Request(url,headers={'Cache-Control':'no-cache'},method='GET')
        with urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect()).open(req,timeout=.1)as r:
            raw=r.read(16385)
            if r.status!=200 or len(raw)>16384 or not r.headers.get('Content-Type','').startswith('application/json'):
                return lambda:False
            body=json.loads(raw)
        if not isinstance(body,dict):return lambda:False
        cooperative = body.get('cooperative_stop_recovery')
        paused = (body.get('runtime_idle')is False and isinstance(cooperative,dict)
            and all(isinstance(cooperative.get(k),str)and cooperative[k]
                for k in ('parent_mission_id','child_mission_id','attempt_id')))
        accepted=(body.get('ok')is True and body.get('service')=='mini_pupper_cognitive_runtime'
            and body.get('scope')==scope and body.get('motion_authority_created')is False
            and body.get('mission_authority_created')is False
            and (body.get('runtime_idle')is True or paused))
        # Entire outbound/return transport AND residence count. No comparison
        # between robot and Runtime monotonic clock epochs.
        def current():return bool(accepted and 0<=clock()-started<.25)
        current.cooperative_scope = body.get('cooperative_stop_recovery') if accepted else None
        return current
    except (OSError,ValueError,TypeError):
        return lambda:False
