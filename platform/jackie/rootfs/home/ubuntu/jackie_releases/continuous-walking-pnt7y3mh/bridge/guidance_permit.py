"""Existing trusted Runtime introspection, scoped to a pending guided update."""
import ipaddress,json,os,time,urllib.parse,urllib.request,urllib.error

def verify(scope,peer):
    started=time.monotonic_ns()
    try:
        u=urllib.parse.urlparse(os.environ.get('VOICE_RELAY_URL',''))
        address=ipaddress.ip_address(u.hostname)
        if (u.scheme!='http' or u.port!=8765 or u.username or u.password or u.query or u.fragment
                or u.path not in ('','/','/status') or ipaddress.ip_address(peer)!=address
                or address.version!=4 or not(address.is_loopback or any(address in ipaddress.ip_network(n)for n in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')))):
            return None,started
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self,*a,**k):raise ValueError('guided_permit_redirect')
        query=urllib.parse.urlencode({k:scope[k]for k in ('robot_id','child_mission_id','request_id')})
        req=urllib.request.Request(u.scheme+'://'+u.netloc+'/dashboard/find-marvin/cooperative/guidance?'+query,
            headers={'Cache-Control':'no-cache'})
        try:response=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect()).open(req,timeout=1.)
        except urllib.error.HTTPError as exc:response=exc
        with response:
            raw=response.read(16385)
            if len(raw)>16384 or not response.headers.get('Content-Type','').startswith('application/json'):return None,started
            body=json.loads(raw)
            # Preserve only an explicit source refusal from this trusted Runtime.
            # It grants no permit and must never reach native dispatch.
            if response.status==409 and isinstance(body,dict) and body.get('ok') is False and body.get('reason')=='guided_source_not_current':
                return dict(ok=False,reason='guided_source_not_current'),started
            if response.status!=200:return None,started
        if (body.get('ok')is not True or body.get('service')!='mini_pupper_cognitive_runtime'
                or body.get('authority_created')is not False or body.get('scope')!=scope
                or type(body.get('remaining_seconds'))not in(int,float)
                or body.get('limiting_bound')not in('camera','mission','live_motion','ownership','native_command')
                or not 0<body['remaining_seconds']<=.750):return None,started
        return body,started
    except (OSError,ValueError,TypeError,KeyError):return None,started
