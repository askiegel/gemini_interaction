"""Read-only introspection of an existing Runtime child; creates no authority."""
import ipaddress,json,os,time,urllib.request,urllib.parse


def verify_runtime_scope(scope,*,peer):
    # A request cannot supply/change the trusted Runtime origin. Missing native
    # service configuration fails closed; no new owner/lease is commissioned.
    started=time.monotonic()
    base=os.environ.get('VOICE_RELAY_URL','')
    try:
        url=urllib.parse.urlparse(base)
        if (url.scheme!='http' or not url.hostname or url.port!=8765
                or url.username or url.password or url.query or url.fragment or url.path not in ('','/','/status')
                or any(c.isspace()or ord(c)<32 for c in base)):
            return False
        address=ipaddress.ip_address(url.hostname)
        private=address.version==4 and (address.is_loopback or any(address in ipaddress.ip_network(n)
            for n in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')))
        if not private or ipaddress.ip_address(peer)!=address:return False
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self,*a,**kw):raise ValueError('runtime_permit_redirect_forbidden')
        query=urllib.parse.urlencode({k:scope[k]for k in('robot_id','child_mission_id','request_id')})
        request=urllib.request.Request(url.scheme+'://'+url.netloc+'/dashboard/find-marvin/cooperative/initial-stop?'+query,method='GET',headers={'Cache-Control':'no-cache'})
        with urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect()).open(request,timeout=1.0)as response:
            raw=response.read(16385)
            if response.status!=200 or len(raw)>16384 or not response.headers.get('Content-Type','').startswith('application/json'):return False
            body=json.loads(raw)
        return bool(body.get('ok')is True and body.get('service')=='mini_pupper_cognitive_runtime'
            and body.get('scope')==scope and body.get('authority_created')is False)
    except (OSError,ValueError,KeyError,TypeError)as exc:
        # HTTP-path diagnostics only; never a ROS/controller callback. No token.
        try:
            print('cooperative_scope_transport_failure '+json.dumps(dict(
                robot_id=scope.get('robot_id'),child_mission_id=scope.get('child_mission_id'),
                request_id=scope.get('request_id'),elapsed_seconds=time.monotonic()-started,
                error_type=type(exc).__name__,error=str(exc)[:160]),sort_keys=True),flush=True)
        except Exception:pass
        return False
