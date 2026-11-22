"""Jackie preflight adapter over the existing identity-checked dashboard feed.
No capture process, image cache, motion client or fabricated source timestamps.
"""
import math,time,urllib.request
from datetime import datetime,timezone
from semantic_vision import JpegFrame,_jpeg_dimensions,_retain_camera_request,StaleCameraFrame

URL='http://127.0.0.1:8765/dashboard/robots/jackie/camera-frame'
MAX_BYTES=2*1024*1024
from marvin_apriltag import MAX_SOURCE_AGE_SECONDS
MAX_AGE=MAX_SOURCE_AGE_SECONDS
# The relay performs two existing, separately bounded 1 s upstream reads:
# provenance BEFORE source selection, then JPEG transfer. Do not truncate
# that sequence with a 1 s outer socket wait. Source age stays strictly <750 ms
# and the observer retains its existing 2 s acquisition window.
RELAY_SOCKET_TIMEOUT=2.0

class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs):return None

class JackieFreshCamera:
    def __init__(self,*,open_request=None,clock=None):
        self.open_request=open_request or urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect()).open
        self.clock=clock or time.monotonic;self.frames={};self.identity=None;self.graph=None
    def fetch_frame(self, *, timeout=None):
        started=self.clock()
        response=error=None
        try:
            request=urllib.request.Request(URL,headers={'Cache-Control':'no-cache'},method='GET')
            with self.open_request(request,timeout=RELAY_SOCKET_TIMEOUT if timeout is None else min(RELAY_SOCKET_TIMEOUT,timeout)) as response:
                h={k.lower():v for k,v in response.headers.items()}
                if response.status!=200 or h.get('content-type','').split(';')[0]!='image/jpeg':raise ValueError('Jackie camera proxy did not return a JPEG')
                if not (h.get('x-robot-id')=='jackie' and h.get('x-ros-domain-id')=='43' and h.get('x-robot-hostname')=='jackie'
                        and h.get('x-camera-session') and h.get('x-camera-publisher-gid') and h.get('x-camera-lidar-publishers-count')=='1' and h.get('x-camera-lidar-publisher-gid')):
                    raise ValueError('Jackie camera source identity/domain/publisher unverified')
                body=response.read(MAX_BYTES+1)
            received=self.clock();elapsed=received-started
            if not math.isfinite(elapsed) or elapsed<0:raise ValueError('Jackie camera request clock invalid')
            if not body or len(body)>MAX_BYTES:raise ValueError('Jackie camera JPEG size invalid')
            age=float(h.get('x-frame-age-seconds','nan'));preselect=float(h.get('x-frame-proxy-preselect-seconds','0'))
            if not math.isfinite(age) or age<0 or not math.isfinite(preselect) or preselect<0:raise ValueError('Jackie camera age metadata invalid')
            # Exclude only measured work BEFORE source selection, just as the
            # deployed dashboard does. Transport after selection still counts.
            excluded=preselect if preselect<=elapsed else 0.0
            bound=age+elapsed-excluded
            if not 0<=bound<MAX_AGE:raise StaleCameraFrame('Jackie source frame stale at receipt; age bound='+str(bound))
            sec=h.get('x-mayday-source-stamp-sec','');ns=h.get('x-mayday-source-stamp-nanosec','')
            if not sec.isdigit() or not ns.isdigit() or not 0<=int(ns)<1_000_000_000:raise ValueError('Jackie camera source timestamp invalid')
            stamp=int(sec)*1_000_000_000+int(ns);width,height=_jpeg_dimensions(body)
            self.identity=dict(robot_id='jackie',hostname='jackie',domain_id=43,session=h['x-camera-session'])
            self.graph=dict(domain_id=43,fresh=True,camera_publishers=[h['x-camera-publisher-gid']],lidar_publishers=[h['x-camera-lidar-publisher-gid']])
            # Receipt clocks remain actual receipt clocks; age bounds are separate.
            record=dict(source_frame_stamp_ns=str(stamp),source_session=h['x-camera-session'],publisher_gid=h['x-camera-publisher-gid'],received_monotonic_seconds=received,
                source_age_at_receipt_bound_seconds=bound,request_seconds=elapsed,proxy_preselect_seconds=excluded,relay_age_seconds=age,
                _display_jpeg=body,_display_width=width,_display_height=height)
            self.frames.setdefault(stamp,record)  # Re-reading a frozen source never rejuvenates it.
            if len(self.frames)>16:self.frames.pop(next(iter(self.frames)))
            return JpegFrame(body,width,height,datetime.now(timezone.utc).isoformat(),stamp,received)
        except Exception as exc:
            error=exc
            raise
        finally:
            _retain_camera_request(getattr(self,'diagnostic_observer',None),
                started,response,error,clock=self.clock)
    def acquire_pair(self, *, deadline, guard):
        first=None;binding=None;first_unavailable=None
        while self.clock()<deadline:
            guard()
            remaining=deadline-self.clock()
            if remaining<=0:break
            try:latest=self.fetch_frame(timeout=remaining)
            except TimeoutError as exc:
                if first_unavailable is None:first_unavailable=exc
                guard()
                time.sleep(min(.02,max(0.,deadline-self.clock())))
                continue
            guard()
            if self.clock()>=deadline:break
            identity=(self.identity['session'],self.graph['camera_publishers'][0])
            if binding is None:binding=identity
            if identity!=binding:raise ValueError('Jackie camera source changed during preparation')
            if first is not None and latest.source_frame_stamp_ns<first.source_frame_stamp_ns:
                raise ValueError('Jackie camera source regressed during preparation')
            if first is not None and latest.source_frame_stamp_ns>first.source_frame_stamp_ns:
                pair=dict(identity_source_frame_stamp_ns=first.source_frame_stamp_ns,
                    source_frame_stamp_ns=latest.source_frame_stamp_ns,
                    apriltag=dict(image_width=latest.width,image_height=latest.height,
                        reason='Target acquisition belongs to the normal search loop'))
                if self.pair_evidence(pair)['valid']is True:return pair
            if first is None or latest.source_frame_stamp_ns>first.source_frame_stamp_ns:first=latest
            time.sleep(min(.02,max(0.,deadline-self.clock())))
        detail='; first unavailable: '+str(first_unavailable)[:180]if first_unavailable is not None else ''
        raise ValueError('Two fresh Jackie camera source frames required within preparation window'+detail) from first_unavailable

    def pair_evidence(self,observation):
        stamps=[observation.get('identity_source_frame_stamp_ns'),observation.get('source_frame_stamp_ns')]
        now=self.clock();samples=[]
        for stamp in stamps:
            record=self.frames.get(stamp)
            if record is None:return dict(valid=False,reason='Pair source frame not acquired by this Jackie reader',frames=samples)
            sample={k:v for k,v in record.items() if not k.startswith('_display_')};sample['current_source_age_bound_seconds']=record['source_age_at_receipt_bound_seconds']+now-record['received_monotonic_seconds'];samples.append(sample)
        same_source=len({(x['source_session'],x['publisher_gid']) for x in samples})==1 and all(x['source_session']==self.identity['session'] and x['publisher_gid']==self.graph['camera_publishers'][0] for x in samples)
        valid=same_source and type(stamps[0]) is int and type(stamps[1]) is int and stamps[0]<stamps[1] and all(0<=x['current_source_age_bound_seconds']<MAX_AGE for x in samples)
        return dict(valid=valid,reason='fresh Jackie source pair' if valid else 'Jackie source pair expired',frames=samples)
    def latest_evidence(self,observation):
        stamp=observation.get('source_frame_stamp_ns');record=self.frames.get(stamp)
        if record is None:return dict(valid=False,reason='Current Jackie frame was not acquired')
        result={k:v for k,v in record.items() if not k.startswith('_display_')};result['current_source_age_bound_seconds']=record['source_age_at_receipt_bound_seconds']+self.clock()-record['received_monotonic_seconds']
        result['valid']=0<=result['current_source_age_bound_seconds']<MAX_AGE
        return result
