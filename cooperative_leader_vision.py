"""Yellow Mini Pupper target adapter within the existing fleet Runtime.

Appearance is recorded-view evidence, not individual authentication or range.
MarvinLocalTracker supplies the existing bounded template continuity mechanism.
No ROS publisher, server or model download is added. Calibrated robot markers
can drive the existing native bounded interface; appearance alone cannot.
"""
import copy
import hashlib
import json
import math
import time
import threading
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from semantic_vision import JpegFrame, _jpeg_dimensions
from marvin_local_tracker import MarvinLocalTracker
from marvin_motion_config import FIND_MARVIN_FORWARD_SPEED_MPS, FIND_MARVIN_FORWARD_MAX_SECONDS, FIND_MARVIN_FOLLOWER_FORWARD_SECONDS

from marvin_apriltag import MAX_SOURCE_AGE_SECONDS

IDS = ('mayday', 'jackie')
MAX_AGE = MAX_SOURCE_AGE_SECONDS
# Existing inter-observation continuity, independent of camera source age.
MAX_OBSERVATION_INTERVAL_SECONDS = .5
JACKIE_COOPERATIVE_TURN_SPEED_RADPS = .40
MAYDAY_COOPERATIVE_FOLLOWER_SEARCH_SPEED_RADPS = .20
COOPERATIVE_FOLLOWER_MIN_YELLOW_PIXELS = 200
SUPERVISED_COOPERATIVE_FOLLOWER_MOVEMENT_ALLOWANCE = 77
FOLLOWER_VISUAL_SEARCH_MAX_TURNS = 25  # Existing step budget, independent of speed.
STATIONARY_CAMERA_REACQUISITION_READS = 3  # Additional GETs per stale acquisition.
SUPERVISED_COOPERATIVE_SEARCH_CAMERA_SECONDS = MAX_AGE
from robot_bridge.status_observation import SOURCE_SAMPLE_SECONDS, SUPERVISED_COOPERATIVE_SEARCH_SOURCE_SECONDS
PROFILE = Path(__file__).with_name('config') / 'cooperative_leader_appearance.json'
HOMING_PROFILE = Path(__file__).with_name('config') / 'cooperative_homing.json'


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def frame_current(value, robot, now, *, max_age_seconds=MAX_AGE):
    if (not finite(max_age_seconds) or max_age_seconds not in
            (MAX_AGE,SUPERVISED_COOPERATIVE_SEARCH_CAMERA_SECONDS)):return False
    frame = value.get('frame')
    received, age = value.get('received_monotonic_seconds'), value.get('source_age_at_receipt_bound_seconds')
    return bool(robot in IDS and value.get('robot_id') == robot
        and value.get('domain_id') == (42 if robot == 'mayday' else 43)
        and value.get('hostname') == ('minipupperv2' if robot == 'mayday' else 'jackie')
        and value.get('source_session') and value.get('publisher_gid')
        and frame is not None and type(value.get('source_frame_stamp_ns')) is int
        and value['source_frame_stamp_ns'] == frame.source_frame_stamp_ns
        and received == frame.received_monotonic_seconds and finite(received) and finite(age)
        and 0 <= age and 0 <= now-received and age+now-received < max_age_seconds)


class LeaderCameraEvidenceError(ValueError):
    def __init__(self, reason, evidence):
        super().__init__(reason)
        self.evidence=evidence


def camera_transient_response_reason(error, robot):
    """Recognize only the existing robot-scoped camera unavailable envelopes."""
    if error.code != 503:
        return None
    try:
        raw = error.read(1025)
        if len(raw) > 1024:
            return None
        body = json.loads(raw)
    except (ValueError, OSError):
        return None
    for upstream, reason in (
            ('upstream_jpeg_body_timeout', 'leader_camera_upstream_jpeg_body_timeout'),
            ('sensor_unavailable', 'leader_camera_upstream_unavailable')):
        if body == dict(robot_id=robot, status='OFFLINE', ok=False, error=upstream):
            return reason
    return None


class LeaderCamera:
    """Read the existing robot-scoped dashboard JPEG/provenance interface."""
    def __init__(self, robot, *, opener=None, clock=time.monotonic):
        if robot not in IDS:
            raise ValueError('unknown_follower_camera')
        self.robot, self.clock = robot, clock
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self, *args, **kwargs):
                raise ValueError('leader_camera_redirect_forbidden')
        self.open = opener or urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect()).open
        self.identity, self.frames = None, {}

    def read(self, *, max_age_seconds=MAX_AGE, timeout_seconds=2.):
        if (not finite(max_age_seconds) or max_age_seconds not in
                (MAX_AGE,SUPERVISED_COOPERATIVE_SEARCH_CAMERA_SECONDS)):
            raise ValueError('leader_camera_freshness_policy_invalid')
        if not finite(timeout_seconds) or not 0 < timeout_seconds <= 2.:
            raise ValueError('leader_camera_timeout_invalid')
        started = self.clock()
        url = 'http://127.0.0.1:8765/dashboard/robots/' + self.robot + '/camera-frame'
        request = urllib.request.Request(url, headers={'Cache-Control': 'no-cache'})
        try:
            response = self.open(request, timeout=timeout_seconds)
        except urllib.error.HTTPError as exc:
            with exc:
                reason = camera_transient_response_reason(exc, self.robot)
                if reason is not None:
                    raise LeaderCameraEvidenceError(reason, dict(
                        robot_id=self.robot, http_status=503,
                        request_elapsed_seconds=self.clock()-started)) from exc
            raise
        with response:
            h = {k.lower(): v for k,v in response.headers.items()}
            data = response.read(2*1024*1024+1)
            if response.status != 200 or h.get('content-type','').split(';')[0] != 'image/jpeg':
                raise ValueError('leader_camera_not_jpeg')
        received = self.clock()
        domain = 42 if self.robot == 'mayday' else 43
        host = 'minipupperv2' if self.robot == 'mayday' else 'jackie'
        if (h.get('x-robot-id') != self.robot or h.get('x-ros-domain-id') != str(domain)
                or h.get('x-robot-hostname') != host or not h.get('x-camera-session')
                or not h.get('x-camera-publisher-gid')):
            raise ValueError('leader_camera_identity_unverified')
        sec, ns = h.get('x-mayday-source-stamp-sec',''), h.get('x-mayday-source-stamp-nanosec','')
        if not sec.isdigit() or not ns.isdigit() or not 0 <= int(ns) < 1000000000:
            raise ValueError('leader_camera_stamp_invalid')
        stamp = int(sec)*1000000000+int(ns)
        identity = (h['x-camera-session'], h['x-camera-publisher-gid'])
        if self.identity is not None and self.identity != identity:
            raise LeaderCameraEvidenceError('leader_camera_source_changed',dict(robot_id=self.robot,
                previous_source=self.identity,current_source=identity))
        self.identity = identity
        age, before = float(h.get('x-frame-age-seconds','nan')), float(h.get('x-frame-proxy-preselect-seconds','0'))
        elapsed = received-started
        if not finite(age) or not finite(before) or min(age,before) < 0:
            raise ValueError('leader_camera_age_invalid')
        bound = age+elapsed-(before if before <= elapsed else 0)
        self.last_evidence=dict(robot_id=self.robot,request_start_monotonic=started,
            request_end_monotonic=received,request_elapsed_seconds=elapsed,
            reported_source_age_seconds=age,credited_preselect_seconds=before if before<=elapsed else 0.,
            source_age_at_receipt_bound_seconds=bound,freshness_limit_seconds=max_age_seconds,
            source_frame_stamp_ns=stamp,payload_bytes=len(data))
        if not 0 <= bound < max_age_seconds:
            raise LeaderCameraEvidenceError('leader_camera_stale',self.last_evidence)
        if not 0 < len(data) <= 2*1024*1024:
            raise LeaderCameraEvidenceError('leader_camera_payload_unbounded',self.last_evidence)
        width,height = _jpeg_dimensions(data)
        key = (*identity,stamp)
        if key in self.frames:
            prior = self.frames[key]
            if hashlib.sha256(data).digest() != hashlib.sha256(prior['frame'].data).digest():
                raise ValueError('leader_camera_same_stamp_changed_pixels')
            return prior  # Frozen frames never get a new receipt clock.
        frame = JpegFrame(data,width,height,'source-clock-not-used',stamp,received)
        value = dict(frame=frame,robot_id=self.robot,hostname=host,domain_id=domain,
            source_session=identity[0],publisher_gid=identity[1],source_frame_stamp_ns=stamp,
            received_monotonic_seconds=received,source_age_at_receipt_bound_seconds=bound,
            lidar_publishers_count=1 if h.get('x-camera-lidar-publishers-count')=='1'else None,
            lidar_publisher_gid=h.get('x-camera-lidar-publisher-gid'))
        self.frames[key] = value
        if len(self.frames)>16:
            self.frames.pop(next(iter(self.frames)))
        return value


class FollowerDestinationTag:
    """ID0 image guidance in the shared follower; never leader identity/range.

    Reuses the native decoder, its two advancing decode observations, the
    follower's existing image-centering band and stationary observation loop.
    No metric bearing, free corridor or arrival is inferred from a tag image.
    """
    def __init__(self, robot, detector):
        self.robot, self.detector = robot, detector
        self.scene_scope = None
        self.clear()

    def clear(self):
        self.support = []
        self.last = None

    def observe(self, frame, body):
        now = time.monotonic()
        self.last = None
        if not frame_current(frame, self.robot, now):
            self.clear()
            return dict(qualified=False, reason='destination_camera_not_current')
        tag = self.detector.detect(frame['frame'])
        now = time.monotonic()
        # Decode is local CPU work. Neither receipt nor source clock is renewed.
        if not frame_current(frame, self.robot, now):
            self.clear()
            return dict(qualified=False, reason='destination_camera_expired_during_decode', tag=tag)
        if (tag.get('valid') is not True or tag.get('family') != '36h11'
                or type(tag.get('marker_id')) is not int or tag['marker_id'] != 0
                or tag.get('decode_completed') is not True
                or tag.get('reason') != 'apriltag_id0_decoded'
                or tag.get('source_frame_stamp_ns') != frame['source_frame_stamp_ns']
                or tag.get('received_monotonic_seconds') != frame['received_monotonic_seconds']
                or (tag.get('image_width'), tag.get('image_height')) != (frame['frame'].width, frame['frame'].height)
                or not finite(tag.get('center_x')) or not finite(tag.get('center_y'))):
            self.clear()
            return dict(qualified=False, reason=tag.get('reason', 'destination_decode_invalid'), tag=tag)
        prior = self.support[-1] if self.support else None
        if prior is not None:
            same = all(frame.get(k) == prior['frame'].get(k) for k in
                ('robot_id', 'source_session', 'publisher_gid'))
            advancing = frame['source_frame_stamp_ns'] > prior['frame']['source_frame_stamp_ns']
            gap = frame['received_monotonic_seconds'] - prior['frame']['received_monotonic_seconds']
            if not same or not advancing or not 0 < gap < MAX_OBSERVATION_INTERVAL_SECONDS:
                self.clear()
        self.support = (self.support + [dict(frame=frame, tag=tag)])[-2:]
        error = tag['center_x'] - frame['frame'].width / 2
        decision = 'TURN_LEFT' if error < -.1 * frame['frame'].width else 'TURN_RIGHT' if error > .1 * frame['frame'].width else 'ALIGNED'
        qualified = len(self.support) == 2 and all(frame_current(v['frame'],self.robot,now)for v in self.support)
        body_decision = body.get('decision') if body.get('acquired') else None
        result = dict(qualified=qualified, reason='destination_tag_qualified' if qualified else 'destination_tag_acquiring',
            tag=tag, decision=decision, horizontal_error_pixels=error,
            bearing_basis='existing_native_image_centering', metric_bearing_valid=False,
            source_frame_stamp_ns=frame['source_frame_stamp_ns'],
            support_source_stamps=[v['frame']['source_frame_stamp_ns'] for v in self.support],
            body_decision=body_decision,
            image_alignment_agreement=(body_decision == decision) if body_decision else None,
            leader_destination_association_verified=False, forward_authorized=False,
            range_association_available=isinstance(body.get('camera_lidar'), dict))
        self.last = result
        return result

    def current(self, frame, *, now=None):
        now = time.monotonic() if now is None else now
        return bool(self.last and self.last.get('qualified') is True and len(self.support) == 2
            and self.support[-1]['frame'] is frame
            and all(frame_current(v['frame'], self.robot, now) for v in self.support))


def single_image_follower_navigation(value, tag_detector, yellow_detector, *, follower, leader):
    """Operator-scoped navigation: current ID0 plus one connected yellow component.

    Native camera provenance/freshness is unchanged. This is navigation evidence,
    never an arrival or range certificate; legacy tracking remains independent.
    """
    if ({follower,leader}!=set(IDS) or not frame_current(value,follower,time.monotonic())
            or (value['frame'].width,value['frame'].height)!=(640,480)):return None
    tag=tag_detector.detect(value['frame'])
    if (tag.get('valid')is not True or tag.get('family')!='36h11'
            or type(tag.get('marker_id'))is not int or tag['marker_id']!=0
            or tag.get('decode_completed')is not True or tag.get('reason')!='apriltag_id0_decoded'
            or tag.get('source_frame_stamp_ns')!=value['source_frame_stamp_ns']
            or tag.get('received_monotonic_seconds')!=value['received_monotonic_seconds']
            or (tag.get('image_width'),tag.get('image_height'))!=(640,480)):return None
    rows=yellow_detector.navigation_candidates(value['frame'])
    if not rows or not frame_current(value,follower,time.monotonic()):return None
    # Prefer the foreground body over larger upper-scene yellow regions.
    # This ranks the same full-image candidates; no ROI or identity gate is added.
    body=max(rows,key=lambda row:(row['centroid']['y'],row['area_pixels']))
    error=body['centroid']['x']-value['frame'].width/2
    decision='TURN_LEFT'if error<-.1*value['frame'].width else'TURN_RIGHT'if error>.1*value['frame'].width else'ALIGNED'
    return dict(body,policy='native_id0_and_connected_yellow',follower_id=follower,leader_id=leader,
        source_frame_stamp_ns=value['source_frame_stamp_ns'],source_session=value['source_session'],
        publisher_gid=value['publisher_gid'],source_image_sha256=hashlib.sha256(value['frame'].data).hexdigest(),
        tag=tag,decision=decision,horizontal_error_pixels=error,
        independently_verifies_arrival=False)


def single_image_follower_navigation_current(value, proof, *, follower, leader, now=None):
    """Recheck the same immutable native image at dispatch; never renew its clock."""
    return bool(isinstance(proof,dict) and proof.get('policy')=='native_id0_and_connected_yellow'
        and (proof.get('follower_id'),proof.get('leader_id'))==(follower,leader)
        and type(proof.get('area_pixels'))is int and proof['area_pixels']>=COOPERATIVE_FOLLOWER_MIN_YELLOW_PIXELS
        and (proof.get('tag')or{}).get('valid')is True and proof['tag'].get('marker_id')==0
        and frame_current(value,follower,time.monotonic()if now is None else now)
        and all(proof.get(k)==value.get(k)for k in ('source_frame_stamp_ns','source_session','publisher_gid'))
        and proof.get('source_image_sha256')==hashlib.sha256(value['frame'].data).hexdigest())


class LeaderAppearance:
    """Local recorded-view geometry AND yellow body features, never colour alone.

    Limited reference viewpoints deliberately fail closed. Local score is a
    feature-match quality, not a learned probability or hardware validation.
    """
    def __init__(self, leader, *, profile_path=PROFILE):
        if leader not in IDS:
            raise ValueError('unknown_visual_leader')
        import cv2
        import numpy as np
        self.cv, self.np, self.leader = cv2, np, leader
        self.profiles = [p for p in json.loads(Path(profile_path).read_text())['profiles'] if p['leader_id']==leader]
        for p in self.profiles:
            p['reference_scale_fractions']=None
            try:
                data=Path(p['source_path']).read_bytes()
                if hashlib.sha256(data).hexdigest()==p['reference_sha256']:
                    width,height=_jpeg_dimensions(data)
                    p['reference_scale_fractions']=[p['width']/width,p['height']/height]
            except (OSError,ValueError,KeyError,TypeError):
                pass  # Identity remains available; missing scale stops approach.
        for p in self.profiles:
            anchor=p.get('proximity_reference_sha256')
            if anchor is not None:
                # A new appearance viewpoint must not redefine proximity from
                # its own acquisition distance. Reuse only an original verified
                # same-robot reference; missing/invalid anchor stops approach.
                original=next((v for v in self.profiles if v['reference_sha256']==anchor
                    and 'proximity_reference_sha256'not in v),None)
                p['reference_scale_fractions']=copy.deepcopy(
                    original.get('reference_scale_fractions')if original else None)
        self.orb = cv2.ORB_create(nfeatures=1000,edgeThreshold=5,fastThreshold=7)

    def detect(self, frame, *, combined_visual=False):
        self.diagnostic=dict(profiles=[],reason=None)
        cv,np = self.cv,self.np
        image = cv.imdecode(np.frombuffer(frame.data,dtype=np.uint8),cv.IMREAD_COLOR)
        if image is None or image.shape[:2] != (frame.height,frame.width):
            raise ValueError('leader_frame_decode_geometry_invalid')
        hsv = cv.cvtColor(image,cv.COLOR_BGR2HSV)
        yellow = cv.inRange(hsv,np.array([18,65,15]),np.array([48,255,255]))
        points,desc = self.orb.detectAndCompute(cv.cvtColor(image,cv.COLOR_BGR2GRAY),None)
        if desc is None or cv.countNonZero(yellow) < 40:
            self.diagnostic['reason']='descriptor_or_yellow_support_unavailable'
            return []
        # Tag-qualified navigation adds independent destination evidence. Its
        # floor is the existing required3yellow+6body correspondences; all
        # matching, homography, spatial support and body geometry checks stay.
        minimum_matches=(3+6)if combined_visual else 12
        detections=[]
        for p in self.profiles:
            reference=np.array(p['points'],np.float32)
            refdesc=np.array(p['descriptors'],np.uint8)
            pairs=cv.BFMatcher(cv.NORM_HAMMING).knnMatch(desc,refdesc,k=2)
            matches=[a for a,b in pairs if a.distance < .72*b.distance]
            diagnostic=dict(reference_sha256=p['reference_sha256'],ratio_matches=len(matches),attempts=[])
            self.diagnostic['profiles'].append(diagnostic)
            for _ in range(3):  # Bounded multiple-instance rejection, not first-box wins.
                attempt=dict(remaining_matches=len(matches));diagnostic['attempts'].append(attempt)
                if len(matches)<minimum_matches:
                    attempt['rejection']='fewer_than_'+str(minimum_matches)+'_ratio_matches'
                    break
                source=np.array([reference[m.trainIdx] for m in matches],np.float32)
                dest=np.array([points[m.queryIdx].pt for m in matches],np.float32)
                transform,mask=cv.findHomography(source,dest,cv.RANSAC,3.0,maxIters=500,confidence=.99)
                if transform is None or mask is None:
                    attempt['rejection']='homography_unavailable'
                    break
                selected=[i for i,m in enumerate(mask.ravel()) if m]
                inliers=[matches[i] for i in selected]
                selected_set=set(selected)
                matches=[m for i,m in enumerate(matches) if i not in selected_set]
                attempt['inliers']=len(inliers)
                if len(inliers)<minimum_matches:
                    attempt['rejection']='fewer_than_'+str(minimum_matches)+'_homography_inliers'
                    break
                if combined_visual:
                    # Multiple query features matching one reference landmark
                    # cannot supply independent body/colour corroboration.
                    distinct={m.trainIdx for m in inliers}
                    attempt['distinct_reference_features']=len(distinct)
                    if len(distinct)<minimum_matches:
                        attempt['rejection']='fewer_than_9_distinct_reference_features'
                        continue
                ref=source[selected];scene=dest[selected]
                yellow_inliers=sum(bool(p['yellow_features'][m.trainIdx]) and
                    yellow[min(frame.height-1,max(0,round(points[m.queryIdx].pt[1]))),min(frame.width-1,max(0,round(points[m.queryIdx].pt[0])))]>0 for m in inliers)
                body_inliers=sum(not p['yellow_features'][m.trainIdx] for m in inliers)
                if combined_visual:
                    yellow_inliers=len({m.trainIdx for m in inliers if p['yellow_features'][m.trainIdx]
                        and yellow[min(frame.height-1,max(0,round(points[m.queryIdx].pt[1]))),min(frame.width-1,max(0,round(points[m.queryIdx].pt[0])))]>0})
                    body_inliers=len({m.trainIdx for m in inliers if not p['yellow_features'][m.trainIdx]})
                span=np.ptp(ref,axis=0)/np.array([p['width'],p['height']])
                corners=np.array([[0,0],[p['width'],0],[p['width'],p['height']],[0,p['height']]],np.float32).reshape(-1,1,2)
                polygon=cv.perspectiveTransform(corners,transform).reshape(-1,2)
                attempt.update(yellow_inliers=int(yellow_inliers),body_inliers=int(body_inliers),
                    spatial_span=[float(v)for v in span],polygon=polygon.tolist())
                if (not np.isfinite(polygon).all() or not cv.isContourConvex(polygon.astype(np.float32))
                        or yellow_inliers<3 or body_inliers<6 or min(span)<.35
                        or not (np.min(polygon[:,0])>=0 and np.max(polygon[:,0])<=frame.width
                                and np.min(polygon[:,1])>=0 and np.max(polygon[:,1])<=frame.height)):
                    attempt['rejection']='body_feature_or_polygon_geometry_rejected'
                    continue
                x1,y1=np.min(polygon,axis=0);x2,y2=np.max(polygon,axis=0)
                ratio=(x2-x1)/(y2-y1)
                if not .45<ratio<3 or (x2-x1)*(y2-y1)<400:
                    attempt['rejection']='body_aspect_or_area_rejected'
                    continue
                attempt['rejection']=None
                candidate=dict(bbox=dict(x1=float(x1),y1=float(y1),x2=float(x2),y2=float(y2)),
                    appearance='yellow_minipupper_recorded_view',leader_id=self.leader,
                    quality=dict(inliers=len(inliers),yellow_inliers=int(yellow_inliers),body_inliers=int(body_inliers),
                        spatial_span=[float(v) for v in span],reference_sha256=p['reference_sha256'],
                        proximity_reference_sha256=p.get('proximity_reference_sha256',p['reference_sha256']),
                        reference_scale_fractions=p['reference_scale_fractions']),
                    probability=None,individual_identity_authenticated=False,
                    role_identity_confirmed=True,
                    identity_basis='other_robot_in_scoped_two_robot_run_with_recorded_body_geometry')
                if combined_visual:candidate['quality']['visual_correspondence_policy']='existing_3yellow_6body_with_current_tag_pair'
                duplicate=False
                for existing in detections:
                    a,b=candidate['bbox'],existing['bbox']
                    overlap=max(0,min(a['x2'],b['x2'])-max(a['x1'],b['x1']))*max(0,min(a['y2'],b['y2'])-max(a['y1'],b['y1']))
                    union=(a['x2']-a['x1'])*(a['y2']-a['y1'])+(b['x2']-b['x1'])*(b['y2']-b['y1'])-overlap
                    duplicate |= union>0 and overlap/union>.8
                if not duplicate:
                    detections.append(candidate)
        return detections


def mayday_navigation_identity(value, visual, detector, *, clock=time.monotonic, require_acquired=True, diagnostics=None, combined_visual=False):
    """Corroborate an ROI-truncated navigation candidate with existing identity.

    Colour persistence supplies tracking, not object identity. Reuse the
    installed recorded-body recognizer and its unchanged matching policy on
    this very JPEG. This is not part of the independent endpoint predicate. Candidate-only
    disambiguation may omit acquisition; it grants no lock or motion authority.
    """
    def refused(reason):
        if diagnostics is not None:diagnostics['rejection']=reason
        return None
    leader=getattr(detector,'leader',None)
    follower=next((robot for robot in IDS if robot!=leader),None)
    if visual.get('tag_assisted_roi') is True and not combined_visual:
        return refused('upper_roi_requires_current_destination_tag')
    if (leader not in IDS or not isinstance(value,dict) or not frame_current(value,follower,clock())
            or (require_acquired and visual.get('acquired')is not True) or visual.get('leader_id')!=leader
            or any(visual.get(k)!=value.get(k)for k in
                ('source_frame_stamp_ns','source_session','publisher_gid'))):return refused('source_scope_freshness_or_identity_invalid')
    try:
        bodies=(detector.detect(value['frame'],combined_visual=True)if combined_visual
            else detector.detect(value['frame']))
        if diagnostics is not None:
            diagnostics.update(body_candidates=bodies[:16],body_candidate_count=len(bodies),
                detector=getattr(detector,'diagnostic',None))
        if len(bodies)!=1:return refused('body_candidate_missing'if not bodies else'body_candidates_ambiguous')
        body=bodies[0];box=body['bbox'];center=visual['centroid']
        if (body.get('leader_id')!=leader or body.get('role_identity_confirmed')is not True
                or not all(finite(box[k])for k in ('x1','y1','x2','y2'))
                or not all(finite(center[k])for k in ('x','y'))
                or not box['x1']<=center['x']<box['x2']
                or not box['y1']<=center['y']<box['y2']
                or not frame_current(value,follower,clock())):return refused('body_identity_geometry_centroid_or_freshness_rejected')
    except Exception as exc:return refused('body_detector_exception:'+type(exc).__name__)
    if diagnostics is not None:diagnostics['rejection']=None
    return dict(leader_id=leader,identity_basis='existing_recorded_body_geometry',
        source_frame_stamp_ns=value['source_frame_stamp_ns'],source_session=value['source_session'],
        publisher_gid=value['publisher_gid'],source_image_sha256=hashlib.sha256(value['frame'].data).hexdigest(),
        body_bbox=copy.deepcopy(box),quality=copy.deepcopy(body['quality']))


def follower_body_needs_corroboration(visual):
    """Keep the original full-body policy; smaller candidates need identity."""
    area=visual.get('area_pixels');w=visual.get('image_width');h=visual.get('image_height')
    return bool(visual.get('tag_assisted_roi') is True or visual.get('roi_truncated') is True
        or not all(finite(x) and x>0 for x in (area,w,h))
        or area<JackieLowerHalfYellow.MIN_AREA_FRACTION*w*h)


def follower_destination_scene(run, mission):
    """Reuse the elected leader's verified arrival/STOP in this exact child scope."""
    from robot_bridge.http_response import _controller_fields
    try:
        signal=run.signal or{};verified=signal.get('verified_result')or{}
        child=run.children[run.leader,'search']
        stop=verified['stop_result'];cert=_controller_fields(stop['stop_certificate'],stopped=True)
        if ({run.follower,run.leader}!=set(IDS) or run.parent.robot_id!='both'
                or mission.robot_id!=run.follower or mission.parent_mission_id!=run.parent.mission_id
                or run.children.get((run.follower,'join'))is not mission
                or signal.get('state')!='MARVIN_FOUND' or signal.get('leader_robot_id')!=run.leader
                or signal.get('mission_id')!=child.mission_id
                or verified.get('safe_approach_complete')is not True
                or verified.get('robot_id')!=run.leader
                or verified.get('mission_id')!=child.mission_id
                or verified.get('parent_mission_id')!=run.parent.mission_id
                or stop.get('ok')is not True or stop.get('native_operation')!='STOP'
                or stop.get('robot_id')!=run.leader or stop.get('child_mission_id')!=child.mission_id
                or stop.get('parent_mission_id')!=run.parent.mission_id
                or cert['last_operation']!=3 or cert['generation']!=cert['last_request_generation']
                or cert['sequence']!=cert['last_request_sequence']
                or any(cert[k]!=run.native_bindings[run.leader][k]for k in ('controller_session','bridge_epoch'))):return None
        return dict(parent_mission_id=run.parent.mission_id,follower_mission_id=mission.mission_id,
            leader_mission_id=child.mission_id,leader_id=run.leader,follower_id=run.follower,
            control_generation=run.generation,leader_stop=cert)
    except (AttributeError,KeyError,TypeError,ValueError):return None


def combined_candidate_identity(value, visual, destination, *, follower, leader, now=None):
    """Scene-scoped yellow association, not appearance-reference matching.

    A unique structured component must have body-like geometry below ID0 at
    a compatible image scale. Three-frame continuity is enforced by the same
    tracker; leader arrival/STOP alone supplies no visual identity.
    """
    now=time.monotonic()if now is None else now
    scene=getattr(destination,'scene_scope',None)
    if ({follower,leader}!=set(IDS) or not isinstance(scene,dict)
            or (scene.get('follower_id'),scene.get('leader_id'))!=(follower,leader)
            or not all(isinstance(scene.get(k),str)and scene[k]for k in
                ('parent_mission_id','follower_mission_id','leader_mission_id'))
            or type(scene.get('control_generation'))is not int
            or not frame_current(value,follower,now) or not destination.current(value,now=now)
            or visual.get('leader_id')!=leader or visual.get('body_structure_present')is not True
            or type(visual.get('area_pixels'))is not int
            or visual['area_pixels']<COOPERATIVE_FOLLOWER_MIN_YELLOW_PIXELS):return None
    from robot_bridge.http_response import _controller_fields
    try:
        cert=_controller_fields(scene['leader_stop'],stopped=True)
        if (cert['last_operation']!=3 or cert['generation']!=cert['last_request_generation']
                or cert['sequence']!=cert['last_request_sequence']):return None
    except (KeyError,TypeError,ValueError):return None
    tag=destination.last['tag'];box=visual.get('bbox')or{};center=visual.get('centroid')or{}
    w,h=value['frame'].width,value['frame'].height
    if (not all(finite(box.get(k))for k in ('x1','x2','y1','y2'))
            or not 0<=box['x1']<box['x2']<=w or not 0<=box['y1']<box['y2']<=h
            or not all(finite(center.get(k))for k in ('x','y'))
            or not box['x1']<=center['x']<box['x2'] or not box['y1']<=center['y']<box['y2']):return None
    width,height=box['x2']-box['x1'],box['y2']-box['y1']
    # Reuse recorded-body aspect/area limits; compare against the observed tag,
    # not a new metric range, calibrated projection or centroid-overlap rule.
    if (not .45<width/height<3 or width*height<400
            or not visual['area_pixels']<=min(width*height,JackieLowerHalfYellow.MAX_AREA_FRACTION*w*h)
            or not all(finite(tag.get(k))and tag[k]>0 for k in ('width_pixels','height_pixels'))
            or width<tag['width_pixels'] or height<tag['height_pixels']
            or center['y']<=tag['bbox']['y2']):return None
    return dict(identity_basis='scoped_destination_scene_and_yellow_component',leader_id=leader,
        follower_id=follower,scene_scope=copy.deepcopy(scene),source_frame_stamp_ns=value['source_frame_stamp_ns'],
        source_session=value['source_session'],publisher_gid=value['publisher_gid'],
        source_image_sha256=hashlib.sha256(value['frame'].data).hexdigest(),
        body_bbox=copy.deepcopy(box),body_centroid=copy.deepcopy(center),area_pixels=visual['area_pixels'],
        support_source_stamps=copy.deepcopy(destination.last['support_source_stamps']),
        body_structure_present=True,individual_identity_authenticated=False)


def combined_follower_identity(value, visual, destination, detector=None, *, follower, leader, now=None, body_identity=None, verify_only=False):
    """Qualify the independent tag/yellow path; legacy detector arg is unused."""
    now=time.monotonic()if now is None else now
    if (visual.get('follower_id')!=follower or visual.get('state')!='TRACKING'
            or visual.get('acquired')is not True or visual.get('role_identity_confirmed')is not True
            or type(visual.get('persistent_frames'))is not int or visual['persistent_frames']<3
            or visual.get('perception_policy')!=JackieLowerHalfYellow.POLICY
            or any(visual.get(k)!=value.get(k)for k in
                ('source_frame_stamp_ns','source_session','publisher_gid'))):return None
    proof=combined_candidate_identity(value,visual,destination,follower=follower,leader=leader,now=now)
    if (proof is None or (verify_only and body_identity is None)
            or (body_identity is not None and proof!=body_identity)):return None
    w,h=value['frame'].width,value['frame'].height;box=visual['bbox'];center=visual['centroid']
    if (visual.get('image_width')!=w or visual.get('image_height')!=h
            or visual.get('roi_y_min')!=(0 if visual.get('tag_assisted_roi')is True else(h+1)//2)
            or box['y1']<visual['roi_y_min']
            or visual.get('decision')!=('TURN_LEFT'if center['x']<.4*w else'TURN_RIGHT'if center['x']>.6*w else'ALIGNED')):return None
    tag=destination.last['tag']
    return dict(leader_id=leader,follower_id=follower,
        identity_basis='scoped_destination_scene_and_persistent_yellow_track',verified_monotonic_seconds=now,
        source_frame_stamp_ns=value['source_frame_stamp_ns'],source_session=value['source_session'],
        publisher_gid=value['publisher_gid'],source_image_sha256=proof['source_image_sha256'],
        body_horizontal_pixels=center['x'],tag_horizontal_pixels=tag['center_x'],
        alignment_decision=visual['decision'],tag_decision=destination.last['decision'],
        body_visual_identity=proof,independently_verifies_arrival=False)


def mayday_navigation_identity_current(value, proof, *, now=None):
    return bool(isinstance(value,dict) and isinstance(proof,dict) and proof.get('leader_id')in IDS
        and proof.get('identity_basis')=='existing_recorded_body_geometry'
        and frame_current(value,next(robot for robot in IDS if robot!=proof['leader_id']),time.monotonic()if now is None else now)
        and all(proof.get(k)==value.get(k)for k in
            ('source_frame_stamp_ns','source_session','publisher_gid'))
        and proof.get('source_image_sha256')==hashlib.sha256(value['frame'].data).hexdigest())


class LeaderTrack:
    def __init__(self, follower,leader,*,detector=None,clock=time.monotonic):
        if {follower,leader} != set(IDS):
            raise ValueError('leader_follower_identity_invalid')
        self.follower,self.leader,self.clock=follower,leader,clock
        self.detector=detector or LeaderAppearance(leader)
        self.tracker=None;self.identity=None;self.last_stamp=None;self.count=0;self.last=None

    def clear(self, reason):
        self.tracker=None;self.last=None;self.count=0
        return dict(state=reason,acquired=False,steering_permitted=False,bbox=None)

    def observe(self, value, *, max_age_seconds=MAX_AGE):
        if not frame_current(value,self.follower,self.clock(),max_age_seconds=max_age_seconds):
            return self.clear('CAMERA_STALE_OR_IDENTITY_INVALID')
        identity=(value['source_session'],value['publisher_gid'])
        stamp=value['source_frame_stamp_ns']
        if (self.identity is not None and identity!=self.identity) or (self.last_stamp is not None and stamp<=self.last_stamp):
            return self.clear('CAMERA_REPEATED_OR_CHANGED')
        self.identity,self.last_stamp=identity,stamp
        if self.last and not frame_current(self.last[0],self.follower,self.clock()):
            self.clear('CONTINUITY_EXPIRED')
        frame=value['frame']
        try:
            detections=self.detector.detect(frame)
        except Exception:
            return self.clear('CAMERA_DECODE_OR_DETECTION_FAILED')
        if not frame_current(value,self.follower,self.clock(),max_age_seconds=max_age_seconds):
            return self.clear('CAMERA_EXPIRED_DURING_DETECTION')
        if len(detections)!=1:
            return self.clear('AMBIGUOUS' if detections else 'LOST')
        if max_age_seconds!=MAX_AGE and not frame_current(value,self.follower,self.clock()):
            # An old-but-valid negative search frame may guide a bounded sweep.
            # Positive identity/steering still needs the original stricter frame.
            pending=self.clear('ACQUIRING');pending['reason']='strict_visual_refresh_required'
            return pending
        detected=detections[0]
        if self.tracker is None:
            self.tracker=MarvinLocalTracker(frame,detected['bbox']);self.count=1
            continuity=None
        else:
            box=self.tracker.update(frame);continuity=self.tracker.preview_diagnostics()
            if box is None or not continuity['matched']:
                return self.clear('LOST')
            a,b=box,detected['bbox']
            intersection=max(0,min(a['x2'],b['x2'])-max(a['x1'],b['x1']))*max(0,min(a['y2'],b['y2'])-max(a['y1'],b['y1']))
            area=(a['x2']-a['x1'])*(a['y2']-a['y1'])+(b['x2']-b['x1'])*(b['y2']-b['y1'])-intersection
            if area<=0 or intersection/area<.5:
                return self.clear('VISUAL_GEOMETRY_CONFLICT')
            self.count+=1
        box=detected['bbox'];center=(box['x1']+box['x2'])/2
        error=MarvinLocalTracker.horizontal_error(center,frame.width)
        decision='TURN_LEFT' if error<-.1*frame.width else 'TURN_RIGHT' if error>.1*frame.width else 'ALIGNED'
        result=dict(state='TRACKING' if self.count>=3 else 'ACQUIRING',acquired=self.count>=3,
            leader_id=self.leader,follower_id=self.follower,bbox=box,quality=detected['quality'],
            image_width=frame.width,image_height=frame.height,
            local_tracker=continuity,probability=None,persistent_frames=self.count,
            horizontal_error_pixels=error,decision=decision,source_frame_stamp_ns=stamp,
            source_session=identity[0],publisher_gid=identity[1],steering_permitted=False,
            target_kind='yellow_leader',marvin_apriltag_required=False,range_m=None,
            individual_identity_authenticated=detected.get('individual_identity_authenticated') is True,
            role_identity_confirmed=detected.get('role_identity_confirmed') is True,
            marker_id=detected.get('marker_id'), pose=copy.deepcopy(detected.get('pose')),
            separation=copy.deepcopy(detected.get('separation')),
            received_monotonic_seconds=value['received_monotonic_seconds'],
            source_age_at_receipt_bound_seconds=value['source_age_at_receipt_bound_seconds'])
        self.last=(value,copy.deepcopy(result))
        return result

    def current(self):
        return bool(self.last and self.last[1]['acquired'] and frame_current(self.last[0],self.follower,self.clock()))


class JackieLowerHalfYellow:
    """Shared supervised follower detector; legacy class/policy names retained.

    Nearby lower-half yellow regions identify the other robot in the scoped demo.

    Normal tracking uses lower native pixels. Tag-assisted tracking may use
    full-image candidates only after independent recorded-body corroboration.
    Closing connects two-pixel panel gaps. Legacy-size panels retain their
    grouping; small candidates stay distinct. Only original pixels count.
    These colour/size rules do not alter descriptor recognition elsewhere.
    """
    HSV_LOW=(18,120,80)
    HSV_HIGH=(48,255,255)
    MIN_AREA_FRACTION=.0025
    MAX_AREA_FRACTION=.25
    MERGE_GAP_FRACTION=.05  # Image-space proximity:24px at640x480, no metric range.
    POLICY='jackie_cooperative_lower_half_yellow'

    def __init__(self, *, profile_path=PROFILE, leader='mayday', minimum_area_pixels=None):
        if leader not in IDS:raise ValueError('unknown_visual_leader')
        import cv2
        import numpy as np
        self.cv,self.np,self.leader=cv2,np,leader
        self.minimum_area_pixels=minimum_area_pixels
        self.reference_scale=None;self.reference_sha=None
        # Reuse the original proximity view, measuring its eligible yellow
        # extent rather than applying a whole-body box to a yellow-only patch.
        try:
            for p in json.loads(Path(profile_path).read_text())['profiles']:
                if p['leader_id']!=self.leader or 'proximity_reference_sha256'in p:continue
                data=Path(p['source_path']).read_bytes()
                if hashlib.sha256(data).hexdigest()!=p['reference_sha256']:continue
                image=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
                rows,_,_=self._measure(image,body_box=p['source_bbox'])if image is not None else([],None,None)
                if len(rows)==1:
                    b=rows[0]['bbox'];h,w=image.shape[:2]
                    self.reference_scale=[(b['x2']-b['x1'])/w,(b['y2']-b['y1'])/h]
                    self.reference_sha=p['reference_sha256']
                    break  # Reuse a measurable original view, never a new reference.
        except (OSError,ValueError,KeyError,TypeError,StopIteration):
            pass  # Missing size reference permits finding, never blind travel.

    def navigation_candidates(self, frame):
        """Full-image, unmerged connected yellow pixels for ID0 navigation only."""
        cv,np=self.cv,self.np
        image=cv.imdecode(np.frombuffer(frame.data,np.uint8),cv.IMREAD_COLOR)
        if image is None or image.shape[:2]!=(480,640):return []
        mask=cv.inRange(cv.cvtColor(image,cv.COLOR_BGR2HSV),np.array(self.HSV_LOW),np.array(self.HSV_HIGH))
        count,labels,stats,centers=cv.connectedComponentsWithStats(mask,8)
        self.navigation_support=(hashlib.sha256(frame.data).hexdigest(),labels)
        rows=[]
        for label in range(1,count):
            x,y,w,h,area=(int(v)for v in stats[label])
            if area<COOPERATIVE_FOLLOWER_MIN_YELLOW_PIXELS:continue
            rows.append(dict(component=label,area_pixels=area,bbox=dict(x1=x,y1=y,x2=x+w,y2=y+h),
                centroid=dict(x=float(centers[label][0]),y=float(centers[label][1])),roi_y_min=0))
        return rows

    def _measure(self, image, *, body_box=None, expanded_roi=False):
        cv,np=self.cv,self.np;h,w=image.shape[:2];mid=0 if expanded_roi else(h+1)//2
        minimum_area=(self.MIN_AREA_FRACTION*w*h if self.minimum_area_pixels is None
            else self.minimum_area_pixels)
        mask=cv.inRange(cv.cvtColor(image[mid:],cv.COLOR_BGR2HSV),
            np.array(self.HSV_LOW),np.array(self.HSV_HIGH))
        if body_box is not None:
            x1,y1,x2,y2=body_box;bounded=np.zeros_like(mask)
            bounded[max(0,y1-mid):max(0,y2-mid),max(0,x1):min(w,x2)]=mask[max(0,y1-mid):max(0,y2-mid),max(0,x1):min(w,x2)]
            mask=bounded
        grouped=cv.morphologyEx(mask,cv.MORPH_CLOSE,np.ones((3,3),np.uint8),borderType=cv.BORDER_REPLICATE)
        count,labels,stats,_=cv.connectedComponentsWithStats(grouped,8);rows=[]
        for label in range(1,count):
            x,y,bw,bh,closed_area=(int(v)for v in stats[label])
            if closed_area<minimum_area:continue
            ys,xs=np.nonzero((labels[y:y+bh,x:x+bw]==label)&(mask[y:y+bh,x:x+bw]>0));xs+=x;ys+=y;area=len(xs)
            if not minimum_area<=area<=self.MAX_AREA_FRACTION*w*h:continue
            x1,x2=int(xs.min()),int(xs.max())+1;y1,y2=int(ys.min())+mid,int(ys.max())+mid+1
            if x2-x1<max(3,.02*w)or y2-y1<max(3,.02*h):continue
            rows.append(dict(component=label,area_pixels=area,area_fraction=area/(w*h),
                centroid=dict(x=float(xs.mean()),y=float(ys.mean()+mid)),roi_y_min=mid,
                bbox=dict(x1=x1,y1=y1,x2=x2,y2=y2)))
        # Merge nearby qualifying panels, not isolated/subthreshold pixels.
        # Group labels for the existing tracker's exact support-pixel overlap;
        # neither filled gaps nor upper-half pixels can maintain a target lock.
        parents=list(range(len(rows)))
        def root(i):
            while parents[i]!=i:
                parents[i]=parents[parents[i]];i=parents[i]
            return i
        gap=self.MERGE_GAP_FRACTION*min(w,h)
        for i,row in enumerate(rows):
            a=row['bbox']
            for j in range(i):
                # Preserve the proven body groups exactly. Small candidates
                # remain separate; they cannot grow or relabel a strong body.
                if min(row['area_pixels'],rows[j]['area_pixels'])<self.MIN_AREA_FRACTION*w*h:
                    continue
                b=rows[j]['bbox']
                dx=max(a['x1']-b['x2'],b['x1']-a['x2'],0)
                dy=max(a['y1']-b['y2'],b['y1']-a['y2'],0)
                if dx*dx+dy*dy<=gap*gap:parents[root(i)]=root(j)
        groups={}
        for i,row in enumerate(rows):groups.setdefault(root(i),[]).append(row)
        merged=[]
        for group in groups.values():
            area=sum(row['area_pixels'] for row in group)
            if area>self.MAX_AREA_FRACTION*w*h:continue
            members=[row['component'] for row in group];label=min(members)
            labels[np.isin(labels,members)]=label
            merged.append(dict(component=label,component_count=len(group),
                area_pixels=area,area_fraction=area/(w*h),
                centroid={axis:sum(row['centroid'][axis]*row['area_pixels'] for row in group)/area
                    for axis in ('x','y')},roi_y_min=mid,
                bbox={key:(min if key in ('x1','y1') else max)(row['bbox'][key] for row in group)
                    for key in ('x1','y1','x2','y2')}))
        return merged,mask,labels

    def detect(self, frame, *, expanded_roi=False):
        cv,np=self.cv,self.np
        image=cv.imdecode(np.frombuffer(frame.data,np.uint8),cv.IMREAD_COLOR)
        if image is None or image.shape[:2]!=(frame.height,frame.width):
            raise ValueError('leader_frame_decode_geometry_invalid')
        rows,self.mask,self.labels=self._measure(image,expanded_roi=expanded_roi)
        # Normal cropping must not manufacture a lower-half object from an
        # upper-scene component. The optional full-image path is marked for
        # mandatory current tag/body corroboration by the tracker and guard.
        whole=cv.inRange(cv.cvtColor(image,cv.COLOR_BGR2HSV),
            np.array(self.HSV_LOW),np.array(self.HSV_HIGH))
        grouped=cv.morphologyEx(whole,cv.MORPH_CLOSE,np.ones((3,3),np.uint8),borderType=cv.BORDER_REPLICATE)
        _,labels,stats,_=cv.connectedComponentsWithStats(grouped,8)
        mid=0 if expanded_roi else(frame.height+1)//2
        for row in rows:
            members=np.unique(labels[mid:][(self.labels==row['component'])&(self.mask>0)])
            row['roi_truncated']=any(label and stats[label,cv.CC_STAT_TOP]<mid for label in members)
        for row in rows:
            # Closed-component cavities retain native panel/vent structure;
            # a solid colour rectangle is not body evidence. No ORB is used.
            support=np.uint8(self.labels==row['component'])*255
            contours,hierarchy=cv.findContours(support,cv.RETR_CCOMP,cv.CHAIN_APPROX_SIMPLE)
            row['body_structure_present']=bool(hierarchy is not None
                and any(hierarchy[0][i][3]>=0 for i in range(len(contours))))
        return [dict(row,**({'tag_assisted_roi':True}if expanded_roi else{}),
            leader_id=self.leader,appearance='persistent_lower_half_yellow',
            quality=dict(source=self.POLICY,reference_sha256=self.reference_sha,
                reference_scale_fractions=self.reference_scale,descriptor_required=False),
            individual_identity_authenticated=False)for row in rows]


class JackieLowerHalfYellowTrack(LeaderTrack):
    def __init__(self, *, detector=None, clock=time.monotonic, navigation_identity_detector=None, follower='jackie', leader='mayday'):
        super().__init__(follower,leader,detector=detector or JackieLowerHalfYellow(leader=leader),clock=clock)
        self.navigation_identity_detector=navigation_identity_detector
        self.destination_tag=None;self.destination_guidance=None
        self.support=None;self.area=None
        self.aligned_observations = []
        self.visual_streak_source_stamp_ns=None
        # Navigation identity persists across bounded movements; each command
        # still needs a new current image. Legacy body/arrival state is separate.
        self.navigation_lock=None;self.navigation_last=None
        self.navigation_reason=None

    def clear_navigation(self, reason):
        self.navigation_lock=None;self.navigation_last=None
        self.navigation_reason=reason

    def observe_navigation(self, value, tag_detector):
        self.navigation_last=None
        now=self.clock()
        if not frame_current(value,self.follower,now):
            self.navigation_reason='camera_not_current';return None
        lock=self.navigation_lock
        if lock is None:
            proof=single_image_follower_navigation(value,tag_detector,self.detector,
                follower=self.follower,leader=self.leader)
            if proof is None:return None
            self.navigation_lock=dict(acquisition_source_stamp=value['source_frame_stamp_ns'],
                source_session=value['source_session'],publisher_gid=value['publisher_gid'],
                last_source_stamp=value['source_frame_stamp_ns'],body=copy.deepcopy(proof))
        else:
            if any(lock[k]!=value[k]for k in ('source_session','publisher_gid')):
                self.clear_navigation('camera_identity_changed');return None
            if value['source_frame_stamp_ns']<=lock['last_source_stamp']:
                self.navigation_reason='camera_not_advancing';return None
            lock['last_source_stamp']=value['source_frame_stamp_ns']
            rows=self.detector.navigation_candidates(value['frame'])
            body=lock['body'];box=body['bbox'];center=body['centroid']
            # Associate with the prior component, never re-rank the whole scene
            # by foreground position. Reuse the existing image centering band as
            # the bounded association margin; no motion parameter is added.
            dx,dy=.1*value['frame'].width,.1*value['frame'].height
            matches=[row for row in rows
                if box['x1']-dx<=row['centroid']['x']<=box['x2']+dx
                and box['y1']-dy<=row['centroid']['y']<=box['y2']+dy]
            def association(row):
                # Preserve the existing area's continuity preference before
                # distance: a nearby smaller leg/fragment must not steal the
                # acquired panel after a turn. This ranks, never merges pixels.
                size=min(body['area_pixels'],row['area_pixels'])/max(body['area_pixels'],row['area_pixels'])
                distance=((row['centroid']['x']-center['x'])/max(1,box['x2']-box['x1']))**2+(
                    (row['centroid']['y']-center['y'])/max(1,box['y2']-box['y1']))**2
                return -size,distance
            matches.sort(key=association)
            if not matches or (len(matches)>1 and all(math.isclose(a,b)for a,b in
                    zip(association(matches[0]),association(matches[1])))):
                self.navigation_reason='yellow_target_ambiguous'if matches else'yellow_target_unavailable'
                return None
            selected=matches[0];error=selected['centroid']['x']-value['frame'].width/2
            proof=dict(selected,policy='native_id0_acquired_yellow_lock',
                follower_id=self.follower,leader_id=self.leader,
                source_frame_stamp_ns=value['source_frame_stamp_ns'],source_session=value['source_session'],
                publisher_gid=value['publisher_gid'],source_image_sha256=hashlib.sha256(value['frame'].data).hexdigest(),
                decision='TURN_LEFT'if error<-dx else'TURN_RIGHT'if error>dx else'ALIGNED',
                horizontal_error_pixels=error,independently_verifies_arrival=False)
        if not frame_current(value,self.follower,self.clock()):
            self.navigation_reason='camera_expired_during_tracking';return None
        self.navigation_lock['body']=copy.deepcopy(proof)
        proof.update(state='FOLLOW',leader_locked=True,acquisition_source_stamp=self.navigation_lock['acquisition_source_stamp'])
        self.navigation_last=proof;self.navigation_reason='leader_locked'
        return proof

    def navigation_current(self, value, proof, *, now=None):
        lock=self.navigation_lock
        return bool(isinstance(proof,dict) and lock is not None and proof is self.navigation_last
            and proof.get('leader_locked')is True
            and (proof.get('follower_id'),proof.get('leader_id'))==(self.follower,self.leader)
            and proof.get('acquisition_source_stamp')==lock['acquisition_source_stamp']
            and type(proof.get('area_pixels'))is int and proof['area_pixels']>=COOPERATIVE_FOLLOWER_MIN_YELLOW_PIXELS
            and frame_current(value,self.follower,self.clock()if now is None else now)
            and all(proof.get(k)==value.get(k)for k in ('source_frame_stamp_ns','source_session','publisher_gid'))
            and all(lock[k]==value[k]for k in ('source_session','publisher_gid'))
            and proof['source_frame_stamp_ns']==lock['last_source_stamp']
            and proof.get('source_image_sha256')==hashlib.sha256(value['frame'].data).hexdigest())

    def clear(self, reason):
        if reason in ('PAUSE_REQUIRES_FRESH_VISUAL_LOCK','STATIONARY_STATUS_REACQUISITION',
                'MOTION_LIMIT_STATIONARY_REASSESSMENT','MOTION_LIMIT_CAMERA_REACQUISITION'):
            self.clear_navigation(reason)
        self.support=None;self.area=None
        self.aligned_observations.clear()
        self.visual_streak_source_stamp_ns=None
        return dict(super().clear(reason),perception_policy=JackieLowerHalfYellow.POLICY)

    def observe(self, value, *, max_age_seconds=MAX_AGE):
        had_lock=bool(self.last and self.last[1].get('acquired'))
        self.diagnostic=dict(candidates=[],corroboration=[],rejection=None)
        def lost(reason):
            self.diagnostic['rejection']=reason
            return dict(self.clear(reason),loss_requires_stop=had_lock)
        now=self.clock()
        if not frame_current(value,self.follower,now,max_age_seconds=max_age_seconds):return lost('CAMERA_STALE_OR_IDENTITY_INVALID')
        identity=(value['source_session'],value['publisher_gid']);stamp=value['source_frame_stamp_ns']
        if self.identity is not None and identity!=self.identity or self.last_stamp is not None and stamp<=self.last_stamp:
            return lost('CAMERA_REPEATED_OR_CHANGED')
        self.identity,self.last_stamp=identity,stamp
        if self.last and not frame_current(self.last[0],self.follower,now):self.clear('CONTINUITY_EXPIRED')
        interval_reset=None
        if self.last:
            interval=value['received_monotonic_seconds']-self.last[0]['received_monotonic_seconds']
            if not 0<interval<MAX_OBSERVATION_INTERVAL_SECONDS:
                # A fresh individual frame cannot bridge an expired consensus
                # interval. Rebuild the existing lock while stationary, rather
                # than promoting a window that the approach contract rejects.
                self.clear('OBSERVATION_INTERVAL_EXPIRED')
                interval_reset=interval
        self.destination_guidance=(self.destination_tag.observe(value,{})
            if self.destination_tag is not None else None)
        try:rows=self.detector.detect(value['frame'])
        except Exception:return lost('CAMERA_DECODE_OR_DETECTION_FAILED')
        self.diagnostic.update(candidate_count=len(rows),candidates=[dict(row)for row in rows[:16]])
        def ordinary_body(row):
            return (row.get('roi_truncated')is False
                and row['area_pixels']>=self.detector.MIN_AREA_FRACTION*value['frame'].width*value['frame'].height)
        if (len(rows)>1 and self.navigation_identity_detector is not None
                and sum(ordinary_body(row)for row in rows)==1):
            # The existing ROI-fragment refusal must also apply before an
            # upper-scene fragment can erase a distinct lower-half target as
            # AMBIGUOUS. Corroborated clipped bodies retain their ambiguity.
            # This selects candidates only; the unchanged three-frame lock
            # and alignment checks still supply all navigation authority.
            def corroborated(row):
                if ordinary_body(row):return True
                diagnostic=dict(candidate_bbox=row.get('bbox'))
                self.diagnostic['corroboration'].append(diagnostic)
                return mayday_navigation_identity(value,dict(row,**{k:value[k]for k in
                    ('source_frame_stamp_ns','source_session','publisher_gid')}),
                    self.navigation_identity_detector,clock=self.clock,require_acquired=False,
                    diagnostics=diagnostic) is not None
            rows=[row for row in rows if corroborated(row)]
        # Upper-scene colour is considered only with the current native ID0
        # pair and scoped coherent leader-body corroboration. It cannot
        # replace an unambiguous proven lower-half body or survive tag loss.
        strong=[row for row in rows if ordinary_body(row)]
        if (not strong and len(rows)<=1 and self.destination_tag is not None
                and self.destination_tag.current(value,now=self.clock())
                and self.destination_tag.scene_scope is not None):
            expanded=self.detector.detect(value['frame'],expanded_roi=True)
            qualified=[];self.diagnostic['expanded_roi']=[]
            for row in expanded:
                diagnostic=dict(candidate=copy.deepcopy(row))
                self.diagnostic['expanded_roi'].append(diagnostic)
                proof=combined_candidate_identity(value,row,self.destination_tag,
                    follower=self.follower,leader=self.leader,now=self.clock())
                diagnostic['scene_identity']=proof
                diagnostic['rejection']=None if proof is not None else'combined_destination_scene_unqualified'
                if proof is not None:qualified.append(row)
            if qualified:rows=qualified
            else:self.detector.detect(value['frame'])  # Restore lower-half support labels.
        support=getattr(self.detector,'navigation_support',None)
        if (len(rows)>1 and self.navigation_current(value,self.navigation_last)
                and support is not None
                and support[0]==self.navigation_last['source_image_sha256']):
            # Bind the same target through its original pixels. ROI/morphology
            # labels can differ from the full-image navigation component.
            offset=value['frame'].height-self.detector.labels.shape[0]
            target=support[1][offset:]==self.navigation_last['component']
            components=self.detector.np.unique(self.detector.labels[target])
            selected=[row for row in rows if row['component']in components]
            if len(selected)==1:
                rows=selected
                self.diagnostic['selection']='current_navigation_target'
        self.diagnostic.update(selected_roi_y_min=rows[0]['roi_y_min']if len(rows)==1 else None,
            selected_candidate_count=len(rows))
        if not frame_current(value,self.follower,self.clock(),max_age_seconds=max_age_seconds):return lost('CAMERA_EXPIRED_DURING_DETECTION')
        if len(rows)!=1:return lost('AMBIGUOUS'if rows else'LOST')
        if not frame_current(value,self.follower,self.clock()):
            return dict(lost('ACQUIRING'),reason='strict_visual_refresh_required')
        row=rows[0];support=(self.detector.labels==row['component'])&(self.detector.mask>0)
        stable=False
        if self.support is not None and self.support.shape==support.shape:
            overlap=int(self.detector.np.count_nonzero(self.support&support));union=int(self.detector.np.count_nonzero(self.support|support))
            stable=union>0 and overlap/union>=.5 and min(self.area,row['area_pixels'])/max(self.area,row['area_pixels'])>=.5
        self.count=self.count+1 if stable else 1;self.support=support;self.area=row['area_pixels']
        if not stable:self.visual_streak_source_stamp_ns=stamp
        acquired=self.count>=3;error=row['centroid']['x']-value['frame'].width/2
        decision='TURN_LEFT'if error<-.1*value['frame'].width else'TURN_RIGHT'if error>.1*value['frame'].width else'ALIGNED'
        result=dict(row,state='TRACKING'if acquired else'ACQUIRING',acquired=acquired,
            follower_id=self.follower,role_identity_confirmed=acquired,identity_basis='operator_scoped_persistent_lower_half_yellow_target',
            perception_policy=JackieLowerHalfYellow.POLICY,persistent_frames=self.count,
            visual_streak_source_stamp_ns=self.visual_streak_source_stamp_ns,
            horizontal_error_pixels=error,decision=decision,steering_permitted=False,
            loss_requires_stop=had_lock and not stable,
            image_width=value['frame'].width,image_height=value['frame'].height,
            source_frame_stamp_ns=stamp,source_session=identity[0],publisher_gid=identity[1],
            received_monotonic_seconds=value['received_monotonic_seconds'],
            source_age_at_receipt_bound_seconds=value['source_age_at_receipt_bound_seconds'])
        if interval_reset is not None:
            result.update(continuity_reset_reason='observation_interval_expired',
                observation_interval_seconds=interval_reset)
        if not stable or decision != 'ALIGNED':
            self.aligned_observations.clear()
        if decision == 'ALIGNED':
            # Keep actual measurements from this continuity streak. The third
            # observation confirms the track and can also finish comparison.
            self.aligned_observations.append(copy.deepcopy(result))
            self.aligned_observations = self.aligned_observations[-3:]
        self.last=(value,copy.deepcopy(result));return result


def homing_leader_track(context, mission, run):
    scoped=bool(context.robot_id==mission.robot_id==run.follower and {run.follower,run.leader}==set(IDS)
        and run.parent.robot_id=='both'and run.parent.mission_type=='FIND_MARVIN_FLEET'and run.parent.target=='marvin'
        and run.phase=='FOLLOWER_HOMING'and getattr(mission,'cooperative_target_kind',None)=='leader_homing'
        and mission.parent_mission_id==run.parent.mission_id and run.children.get((run.follower,'join'))is mission)
    if scoped and supervised_proximity_scope(run,mission):
        return JackieLowerHalfYellowTrack(follower=run.follower,leader=run.leader,
            detector=JackieLowerHalfYellow(leader=run.leader,
                minimum_area_pixels=COOPERATIVE_FOLLOWER_MIN_YELLOW_PIXELS))
    if scoped and run.follower=='mayday':
        return JackieLowerHalfYellowTrack(follower=run.follower,leader=run.leader)
    return JackieRearArrivalTrack()if scoped else LeaderTrack(run.follower,run.leader,detector=LeaderAppearance(run.leader))


def follower_visual_search_observation(observation):
    """Unconfirmed imagery may guide in-place search, never forward approach.

    Keep distant yellow targets ambiguous. Only Jackie's scoped demo tracker
    may continue searching from that result; descriptor ambiguity is unchanged.
    Frame freshness, source advancement, authority and STOP remain independent.
    """
    return bool(observation and (observation.get('state')=='LOST' or
        observation.get('state')=='AMBIGUOUS'
        and observation.get('perception_policy')==JackieLowerHalfYellow.POLICY
        and observation.get('acquired')is False
        and observation.get('steering_permitted')is False
        and observation.get('role_identity_confirmed')is not True))


def provisional_yellow_observation(value, track, destination=None):
    """A current yellow candidate can request stopped reads, never motion.

    Reuse full-frame segmentation and the existing foreground preference, even
    with multiple yellow components. Do not alter tracking/identity history.
    """
    if (not isinstance(track,JackieLowerHalfYellowTrack)
            or not isinstance(track.detector,JackieLowerHalfYellow)
            or not frame_current(value,track.follower,time.monotonic())):return None
    rows=track.detector.navigation_candidates(value['frame'])
    return (dict(max(rows,key=lambda row:(row['centroid']['y'],row['area_pixels'])),
        source_frame_stamp_ns=value['source_frame_stamp_ns'],
        verification_only=True,authorizes_motion=False)if rows
        and frame_current(value,track.follower,time.monotonic())else None)


def bounded_visual_turn(context,mission,track,lease,clearance):
    """Existing guarded angular-only interface, with live target/lease guards.

    Clearance is the fleet's existing supported readiness predicate. Production
    returns false while swept-area and camera/heading support are unverified.
    """
    def current():
        return bool(lease() and mission.robot_id==track.follower
            and context._lease_mission_id==mission.mission_id
            and context._marvin_motion_owner_is_current()
            and track.current() and clearance().get('ok') is True)
    if not current():
        return dict(ok=False,state='JOIN_BLOCKED',reason='visual_turn_clearance_or_evidence_missing')
    decision=track.last[1]['decision']
    if decision=='ALIGNED':
        return dict(ok=True,state='VISUALLY_CENTERED',motion_command_sent=False)
    behavior=context.behavior_manager
    try:
        result=behavior._execute_target_directed_turn('LEFT' if decision=='TURN_LEFT' else 'RIGHT',
            behavior.MARVIN_CENTERING_TURN_SPEED,behavior.MARVIN_CENTERING_TURN_DURATION,
            expected_lidar_session=context.lidar_worker.session,dispatch_guard=current)
    finally:
        # Retire image evidence even on uncertain delivery. A failure propagates
        # to the existing parent safety-STOP cleanup, never routine WAIT cleanup.
        track.clear('REFRESH_REQUIRED')
        proof=context._marvin_cooperative_final_stop()
    if result.get('ok') is not True or proof.get('ok') is not True:
        return dict(ok=False,state='BLOCKED',reason='bounded_turn_or_native_stop_unverified')
    return dict(ok=True,state='REFRESH_REQUIRED',stop_result=proof)


def observe_leader(fleet,run,*,reader=None,track=None):
    """Bounded passive camera stage, independent of Marvin visibility/admission."""
    audio=run.acoustic_result or {};bearing=audio.get('bearing') or {}
    sector=bearing.get('sector')
    if sector not in ('FRONT','RIGHT','REAR','LEFT'):
        return dict(state='SEARCH_INCOMPLETE',reason='acoustic_sector_unavailable',motion_eligible=False)
    reader=reader or LeaderCamera(run.follower)
    track=track or LeaderTrack(run.follower,run.leader)
    last=None
    for _ in range(6):
        if not run.current(run.leader) or not run.current(run.follower,'join'):
            return dict(state='SEARCH_INCOMPLETE',reason='parent_authority_cancelled',motion_eligible=False)
        if not all(run.stationary(fleet.certify_zero(r),r,run.native_bindings.get(r)) for r in IDS):
            return dict(state='SEARCH_INCOMPLETE',reason='native_stationary_identity_or_quarantine_failed',motion_eligible=False)
        try:
            last=track.observe(reader.read())
        except Exception as exc:
            return dict(state='SEARCH_INCOMPLETE',reason=type(exc).__name__,motion_eligible=False)
        if last['acquired']:
            return dict(last,acoustic_sector=sector,motion_eligible=False,
                leader_association='recorded_appearance_plus_cooperative_role; physical instance verification unvalidated',
                orientation_verified=False,turn_clearance='JOIN_BLOCKED',translation='JOIN_BLOCKED')
        if last['state'] in ('AMBIGUOUS','CAMERA_STALE_OR_IDENTITY_INVALID','CAMERA_REPEATED_OR_CHANGED'):
            break
        time.sleep(.05)
    return dict(state='SEARCH_INCOMPLETE',reason=(last or {}).get('state','no_matching_leader'),
                acoustic_sector=sector,motion_eligible=False,marvin_apriltag_required=False)


def acoustic_search_plan(sector):
    if sector not in ('FRONT','RIGHT','REAR','LEFT'):
        return dict(state='SEARCH_INCOMPLETE',reason='acoustic_sector_ambiguous')
    return dict(state='ORIENTATION_REQUIRED' if sector!='FRONT' else 'VISUAL_SEARCH',
        direction=('RIGHT' if sector in ('RIGHT','REAR') else 'LEFT' if sector=='LEFT' else None),
        uncertainty_half_width_degrees=45,angular_only=True,translation_allowed=False,
        requires_supported_swept_area_and_heading_evidence=True)


def bounded_acoustic_turn(context,mission,run,lease,sector):
    """At most one coarse orientation step through existing guarded turns.

    Reusing a sector after a turn needs a validated heading update, which is not
    available here. This function consumes the hint; no blind repeated homing.
    """
    plan=acoustic_search_plan(sector)
    if plan['state']!='ORIENTATION_REQUIRED':
        return dict(ok=False,state='SEARCH_INCOMPLETE',reason='no_supported_sector_turn')
    bearing=((run.acoustic_result or {}).get('bearing') or {})
    def current():
        ready=run.fleet.cooperative_join_readiness(run)
        return bool(lease() and context._lease_mission_id==mission.mission_id
            and context._marvin_motion_owner_is_current() and run.current(run.leader)
            and ready.get('ok') is True and ready.get('orientation_supported') is True
            and not bearing.get('consumed_for_orientation')
            and all(run.stationary(run.fleet.certify_zero(r),r,run.native_bindings.get(r))for r in IDS))
    if not current():
        return dict(ok=False,state='JOIN_BLOCKED',reason='acoustic_orientation_clearance_unverified')
    behavior=context.behavior_manager
    try:
        result=behavior._execute_target_directed_turn(plan['direction'],behavior.MARVIN_CENTERING_TURN_SPEED,
            behavior.MARVIN_CENTERING_TURN_DURATION,expected_lidar_session=context.lidar_worker.session,
            dispatch_guard=current)
    finally:
        bearing['consumed_for_orientation']=True
        proof=context._marvin_cooperative_final_stop()
    if result.get('ok') is not True or proof.get('ok') is not True:
        return dict(ok=False,state='BLOCKED',reason='acoustic_turn_or_native_stop_unverified')
    return dict(ok=True,state='REFRESH_REQUIRED',stop_result=proof,sector_consumed=True)


def run_leader_child(context,mission,run,lease,*,reader=None,track=None):
    """One separately authorized native angular request, followed by read-only CV.

    Native Bridge owns bounded timing/heartbeat/collision enforcement and ordinary
    operation-3 STOP. No generic runtime deadline STOP competes with that native
    completion. No second motion call or translation exists in this worker.
    """
    fleet=run.fleet
    reader=reader or LeaderCamera(run.follower)
    track=track or LeaderTrack(run.follower,run.leader)
    if (mission.robot_id!=run.follower or mission.parent_mission_id!=run.parent.mission_id
            or run.children.get((run.follower,'join')) is not mission or not lease()):
        return dict(ok=False,state='OWNERSHIP_REJECTED',reason='angular_child_identity_unverified')
    try:
        before=reader.read()
    except Exception as exc:
        return dict(ok=False,state='BLOCKED',reason='angular_camera_unavailable:'+type(exc).__name__)
    def camera_current():
        return bool(lease() and run.current(run.leader)
            and frame_current(before,run.follower,time.monotonic()))
    if not camera_current():
        return dict(ok=False,state='BLOCKED',reason='angular_camera_stale_or_wrong_robot')
    claimed=fleet.claim_angular_turn(run)
    if claimed.get('ok') is not True:
        return dict(ok=False,state='BLOCKED',reason=claimed.get('reason'))
    raw=None;stop=None
    try:
        raw=context.robot_client.motion(linear_x=0.,linear_y=0.,
            angular_z=.25 if claimed['direction']=='LEFT' else -.25,duration=.25,streaming=False,
            native_collision_authority=True,dispatch_guard=camera_current)
    finally:
        with run.lock:run.angular_approval['state']='USED'
        stop=context._marvin_cooperative_final_stop()
    if not isinstance(raw,dict) or raw.get('ok') is not True or stop.get('ok') is not True:
        return dict(ok=False,state='BLOCKED',reason='angular_native_command_or_stop_unverified',stop_result=stop)
    for robot in IDS:
        zero=fleet.certify_zero(robot);status=fleet.context(robot)._marvin_bridge_ready_and_stopped()
        if not fleet.bridge_identity_current(robot,status,zero,run.native_bindings.get(robot)):
            return dict(ok=False,state='BLOCKED',reason='angular_post_stop_native_identity_or_zero_unverified',stop_result=stop)
    # No source age or commanded yaw is represented as independently measured yaw.
    # The external reference's post-turn reading remains an operator test result.
    visual=dict(state='SEARCH_INCOMPLETE',reason='no_persistent_leader_after_turn')
    for _ in range(6):
        if not lease() or not run.current(run.leader):
            return dict(ok=False,state='BLOCKED',reason='angular_parent_cancelled_after_stop',stop_result=stop)
        try:
            value=reader.read()
            if value['source_frame_stamp_ns']<=before['source_frame_stamp_ns']:
                visual=dict(state='SEARCH_INCOMPLETE',reason='post_turn_frame_not_advanced');break
            visual=track.observe(value)
        except Exception as exc:
            visual=dict(state='SEARCH_INCOMPLETE',reason=type(exc).__name__);break
        if visual.get('acquired') or visual.get('state') in ('AMBIGUOUS','CAMERA_STALE_OR_IDENTITY_INVALID','CAMERA_REPEATED_OR_CHANGED'):
            break
        time.sleep(.05)
    return dict(ok=True,state='ANGULAR_ONLY_STOPPED',stop_result=stop,leader_visual=visual,
        commanded_angular_z=.25 if claimed['direction']=='LEFT' else -.25,duration=.25,
        measured_heading_after_degrees=None,heading_verified=False,
        heading_measurement_required=copy.deepcopy(run.angular_approval['physical_evidence']),
        translation_authorized=False,arrival_verified=False,marvin_apriltag_required=False)


# Robot appearance is associated with the other member of this two-robot run.
# It is not cryptographic identity and never supplies distance from colour/size.
def follower_forward_seconds(profile, observation):
    """Shorten the existing pulse near a positively associated arrival range.

    This selects duration only. Distant visual following is independent of
    cylinder association; near admission, arrival and scoped STOP stay separate.
    """
    normal = profile['visual_approach']['forward_seconds']
    if ((observation or {}).get('camera_lidar_hold') is True
            or (observation or {}).get('camera_lidar_reassessment_hold') is True):
        return 0.
    proof = (observation or {}).get('camera_lidar') or {}
    policy = profile.get('camera_lidar_arrival') or {}
    components = (policy.get('reflector_arrival') or {}).get('components') or {}
    bounds = [part['upper_boundary_m'] for part in components.values()
              if part.get('reference_validated', True) and finite(part.get('upper_boundary_m'))]
    distance = proof.get('median_range_m')
    if (proof.get('arrival_method') == 'camera_confirmed_lidar_proximity'
            and finite(distance) and bounds
            and distance - max(bounds) <= FIND_MARVIN_FORWARD_SPEED_MPS * normal):
        return max(0., min(normal, FIND_MARVIN_FORWARD_MAX_SECONDS,
            (distance-max(bounds))/FIND_MARVIN_FORWARD_SPEED_MPS))
    return normal



def follower_positioning_command(direction, seconds=1.):
    """One pure, bounded command; this creates no motion authority."""
    axes={'REVERSE':(-.10,0.,0.), 'STRAFE_LEFT':(0.,.08,0.), 'STRAFE_RIGHT':(0.,-.08,0.)}
    if direction not in axes or not finite(seconds) or not 0<seconds<=1.:
        raise ValueError('follower_positioning_command_invalid')
    x,y,z=axes[direction]
    return dict(linear_x=x,linear_y=y,angular_z=z,duration=float(seconds))


def follower_separation_command(profile, observation):
    """Only a current positively associated range below the existing reference.

    Missing arrival certification is never a reverse request. Rear and starting
    footprint clearance remain separately mandatory in the existing Bridge.
    """
    row=observation or {};proof=row.get('camera_lidar')or{}
    part=(((profile.get('camera_lidar_arrival')or{}).get('reflector_arrival')or{}).get('components')or{}).get('image_right_pole')or{}
    distance,reference=proof.get('median_range_m'),part.get('reference_m')
    from lidar_perception import MAXIMUM_EFFECTIVE_AGE_SECONDS
    received,age=proof.get('scan_receipt_monotonic'),proof.get('scan_age_at_receipt')
    now=time.monotonic()
    if (not finite(received)or not finite(age)or not received<=now
            or not 0<=age+now-received<=MAXIMUM_EFFECTIVE_AGE_SECONDS):return None
    if (proof.get('arrival_method')!='camera_confirmed_lidar_proximity'
            or not isinstance(proof.get('scope'),dict)
            or proof.get('at_boundary')is not True or not finite(distance) or not finite(reference)
            or not 0<distance<reference or proof.get('camera_stamp_ns')!=row.get('source_frame_stamp_ns')):
        return None
    return follower_positioning_command('REVERSE',min(1.,(reference-distance)/.10))


def guarded_follower_positioning(context, mission, run, direction, *, frame, track,
                                  navigation, lease, seconds=1., remaining_actions=0):
    """Existing bounded client/Bridge/native path for either follower role.

    Explicitly requested positioning only; no automatic lateral policy is added.
    The caller retains the existing action budget. A failed/uncertain command is
    never retried here. Rear/side AND starting footprint clearance are mandatory.
    """
    command=follower_positioning_command(direction,seconds)
    if type(remaining_actions)is not int or remaining_actions<=0:
        return dict(ok=False,reason='follower_positioning_budget_exhausted',actions_consumed=0)
    proof=context._marvin_cooperative_final_stop()
    if proof.get('ok')is not True:
        return dict(ok=False,reason='follower_positioning_STOP_unverified',actions_consumed=0)
    def current():
        snapshots={}
        deadline=getattr(run,'operator_arrival_deadline',None)
        if (not finite(deadline)or time.monotonic()+command['duration']>deadline
                or context.robot_id!=run.follower or run.children.get((run.follower,'join'))is not mission
                or not lease()or not run.motion_authorized(run.follower,'join')
                or not homing_native_current(context,mission,run,lease,snapshots=snapshots)
                or not frame_current(frame,run.follower,time.monotonic())
                or not track.navigation_current(frame,navigation)):
            return False
        return camera_reacquisition_stop_current(context,mission,run,proof,snapshots.get(run.follower)or{})
    if not current():return dict(ok=False,reason='follower_positioning_evidence_unverified',actions_consumed=0)
    raw=None
    try:
        raw=context.robot_client.motion(**command,streaming=False,native_collision_authority=True,
            supervised_cooperative_positioning=True,dispatch_guard=current)
    finally:
        stop=context._marvin_cooperative_final_stop()
    completed=(isinstance(raw,dict)and raw.get('ok')is True and raw.get('state')=='completed'
        and raw.get('evidence_valid')is True and raw.get('completed_progress_credit')is True
        and stop.get('ok')is True)
    return dict(ok=completed,command=command,native_result=raw,stop_result=stop,
        actions_consumed=int(isinstance(raw,dict)and raw.get('transport_attempted')is True),
        completed=completed,automatic_retry=False,requires_fresh_reobservation=True,
        consumed_source_frame_stamp_ns=frame.get('source_frame_stamp_ns'))

def homing_profile(follower, leader, path=HOMING_PROFILE, *, primary_arrival=False):
    document=json.loads(Path(path).read_text())
    value=document.get('homing') if isinstance(document,dict) else None
    if not isinstance(value,dict) or {follower,leader}!=set(IDS):
        raise ValueError('homing_configuration_shape_invalid')
    observer=(value.get('observers')or{}).get(follower)
    if (not isinstance(observer,dict) or observer.get('robot_id')!=follower
            or observer.get('domain_id')!=(42 if follower=='mayday' else 43)
            or not observer.get('direction_reference')
            or observer.get('forward_raw_degrees')!=(272 if follower=='mayday' else 273)
            or observer.get('clockwise_sign')!=1):
        raise ValueError('existing_microphone_binding_invalid')
    policy=value.get('visual_approach')or{}
    required=dict(maximum_stationary_scale_spread=.20,forward_linear_x=.15,forward_seconds=FIND_MARVIN_FOLLOWER_FORWARD_SECONDS)
    if (follower,leader)!=('jackie','mayday'):required['stop_reference_scale_ratio']=.80
    if any(policy.get(k)!=v for k,v in required.items()):
        raise ValueError('homing_visual_policy_invalid')
    result=dict(value,observer=observer,follower_id=follower,leader_id=leader)
    result['visual_approach']=dict(policy,forward_seconds=FIND_MARVIN_FOLLOWER_FORWARD_SECONDS)
    if primary_arrival:
        # One navigation/terminal sequence for either authorized follower.
        # Missing validated observer/target geometry is unavailable arrival,
        # never a generic body-size substitute or an approach prerequisite.
        result['primary_arrival']='CAMERA_CONFIRMED_LIDAR_PROXIMITY'
        result['primary_arrival_evidence']=leader.upper()+'_REFLECTOR_AND_MARVIN_ID0'
        result['visual_approach']['basis']='camera_identified_leader_guarded_following'
        # Retain the existing apparent-size STOP cue for navigation only.
        from cooperative_camera_lidar import load_policy
        result['camera_lidar_arrival']=load_policy(primary_arrival=True,follower=follower,leader=leader)
    elif follower=='jackie' and leader=='mayday':
        result['visual_approach']['basis']='operator_approved_visible_yellow_geometry'
        result['visual_approach'].pop('stop_reference_scale_ratio',None)
        result['approved_stopping_view']=approved_stopping_view()
        result['approved_rear_stopping_view']=approved_rear_stopping_view()
        from cooperative_camera_lidar import load_policy
        camera_lidar=load_policy()
        if camera_lidar is not None:result['camera_lidar_arrival']=camera_lidar
    return result


JACKIE_STOPPING_REFERENCE = Path('/home/tkieg/mayday_acceptance_runs/front-crossing-search-envelope-20261109T032820Z/followup-0300-arrival-truth/stopping-reference-preparation/reference-review-20261110T034131811494Z/APPROVED_REFERENCE.json')
JACKIE_STOPPING_REFERENCE_SHA256 = '164aafd4366185b8f9c6b4544636785b8f91da60737010ae1e757404eacd2566'


def approved_stopping_view():
    """Pinned operator-approved visible geometry, never live evidence or metres."""
    data=JACKIE_STOPPING_REFERENCE.read_bytes()
    if hashlib.sha256(data).hexdigest()!=JACKIE_STOPPING_REFERENCE_SHA256:
        raise ValueError('approved_stopping_reference_hash_invalid')
    ref=json.loads(data);root=JACKIE_STOPPING_REFERENCE.parent
    approval=(root/ref['approval_file']).read_bytes()
    if (hashlib.sha256(approval).hexdigest()!=ref['approval_sha256']
            or json.loads(approval).get('approved')is not True or ref.get('approved')is not True
            or ref.get('observer_robot')!='jackie' or ref.get('observer_ros_domain_id')!=43
            or ref.get('target_robot')!='mayday' or ref.get('image_width')!=640
            or ref.get('image_height')!=480 or ref.get('lower_half_roi_y_min')!=240):
        raise ValueError('approved_stopping_reference_binding_invalid')
    rows=ref['selected_frames']
    if len(rows)!=3:raise ValueError('approved_stopping_reference_frames_invalid')
    for row in rows:
        if hashlib.sha256((root/row['original_image']).read_bytes()).hexdigest()!=row['sha256']:
            raise ValueError('approved_stopping_image_hash_invalid')
    return dict(reference_sha256=JACKIE_STOPPING_REFERENCE_SHA256,
        observer_robot='jackie',leader_robot='mayday',image_width=640,image_height=480,roi_y_min=240,
        minimum_width_pixels=min(v['measurement']['width_pixels']for v in rows),
        minimum_height_pixels=min(v['measurement']['height_pixels']for v in rows),
        minimum_yellow_pixels=min(v['measurement']['yellow_pixels']for v in rows),
        bottom_edge_permitted=True,basis='operator_approved_visible_yellow_geometry',
        metric_distance_verified=False)


JACKIE_REAR_REFERENCE = Path('/home/tkieg/mayday_acceptance_runs/cooperative-rear-status-_w6djd7o/rear-proposal/recorded-body-profile.json')
JACKIE_REAR_REFERENCE_SHA256 = '84c5f274a82b37c3fae9532db4c681860ae49d868bd1dd39ab42016faaa3af28'
JACKIE_REAR_APPROVAL = Path('/home/tkieg/mayday_acceptance_runs/cooperative-rear-approved-eqbdo08w/OPERATOR_APPROVAL.json')
JACKIE_REAR_APPROVAL_SHA256 = '817fc2bf7d8fc3a625bddcf1444446f57bcec3e4ce7b0c4e0fbf49a8c849aba4'
JACKIE_REAR_PROPOSAL_SHA256 = '285f3ac27501064d5fe48c2cb5343a1417d2d4865e72e8e0c1b236e3dea146a4'


def approved_rear_stopping_view():
    """Pinned approval of the exact retained rear proposal; never live proof."""
    data=JACKIE_REAR_REFERENCE.read_bytes()
    approval=JACKIE_REAR_APPROVAL.read_bytes()
    if (hashlib.sha256(data).hexdigest()!=JACKIE_REAR_REFERENCE_SHA256
            or hashlib.sha256(approval).hexdigest()!=JACKIE_REAR_APPROVAL_SHA256):
        raise ValueError('approved_rear_reference_hash_invalid')
    permit=json.loads(approval)
    if (permit.get('approved')is not True or permit.get('profile_path')!=str(JACKIE_REAR_REFERENCE)
            or permit.get('profile_sha256')!=JACKIE_REAR_REFERENCE_SHA256
            or permit.get('proposal_sha256')!=JACKIE_REAR_PROPOSAL_SHA256
            or hashlib.sha256(Path(permit['proposal_path']).read_bytes()).hexdigest()!=JACKIE_REAR_PROPOSAL_SHA256):
        raise ValueError('approved_rear_reference_binding_invalid')
    profiles=json.loads(data)['profiles']
    for row in profiles:
        if (row['leader_id']!='mayday'
                or hashlib.sha256(Path(row['source_path']).read_bytes()).hexdigest()!=row['reference_sha256']):
            raise ValueError('approved_rear_image_hash_invalid')
    return dict(reference_sha256=JACKIE_REAR_REFERENCE_SHA256,
        approval_sha256=JACKIE_REAR_APPROVAL_SHA256,
        template_sha256=[row['reference_sha256']for row in profiles],
        observer_robot='jackie',leader_robot='mayday',image_width=640,image_height=480,roi_y_min=240,
        minimum_width_pixels=66,minimum_height_pixels=153,minimum_yellow_pixels=3122,
        aspect_min=.39,aspect_max=.44,minimum_inliers=40,minimum_body_inliers=30,
        minimum_yellow_inliers=6,minimum_spatial_span=.5,
        basis='operator_approved_rear_board_and_leg_view',metric_distance_verified=False)


def rear_body_qualifies(body, yellow, goal):
    """Same board/leg corroboration tested in the operator-approved proposal."""
    try:
        q=body['quality'];b=body['bbox'];y=yellow['bbox']
        return bool(q['reference_sha256']in goal['template_sha256']
            and all(type(q[k])is int and q[k]>=goal[limit]for k,limit in (
                ('inliers','minimum_inliers'),('body_inliers','minimum_body_inliers'),
                ('yellow_inliers','minimum_yellow_inliers')))
            and len(q['spatial_span'])==2
            and all(finite(n)and n>=goal['minimum_spatial_span']for n in q['spatial_span'])
            and all(finite(b[k])for k in ('x1','x2','y1','y2'))
            and b['x1']<=y['x1']<y['x2']<=b['x2']
            and b['y1']<=y['y1']<y['y2']<=b['y2'])
    except (KeyError,TypeError,ValueError):return False


class JackieRearArrivalTrack(JackieLowerHalfYellowTrack):
    """Current yellow tracker with arrival-only recorded rear corroboration."""
    def __init__(self, *, clock=time.monotonic):
        super().__init__(clock=clock)
        self.rear_goal=approved_rear_stopping_view()
        self.rear_body=LeaderAppearance('mayday',profile_path=JACKIE_REAR_REFERENCE)

    def observe(self, value, *, max_age_seconds=MAX_AGE):
        row=super().observe(value,max_age_seconds=max_age_seconds)
        # Strict-refresh acquisition has no measured target geometry yet.
        # Preserve that refusal and wait for advancing fresh evidence.
        if (row.get('state')not in ('ACQUIRING','TRACKING')
                or row.get('bbox') is None):return row
        goal=self.rear_goal;b=row['bbox']
        width,height=b['x2']-b['x1'],b['y2']-b['y1']
        # Nonqualifying dimensions cannot enter this branch. In particular,
        # broad side-view processing retains its existing fast path.
        if (width>=goal['minimum_width_pixels']and height>=goal['minimum_height_pixels']
                and row['area_pixels']>=goal['minimum_yellow_pixels']
                and goal['aspect_min']<=width/height<=goal['aspect_max']):
            bodies=self.rear_body.detect(value['frame'])
            matches=[body for body in bodies if rear_body_qualifies(body,row,goal)]
            if not frame_current(value,'jackie',self.clock()):
                return self.clear('CAMERA_EXPIRED_DURING_REAR_VALIDATION')
            if len(matches)==1:
                row['rear_view_evidence']=dict(reference_sha256=goal['reference_sha256'],
                    source_frame_stamp_ns=row['source_frame_stamp_ns'],
                    source_session=row['source_session'],publisher_gid=row['publisher_gid'],
                    body=copy.deepcopy(matches[0]))
        if (self.aligned_observations
                and self.aligned_observations[-1]['source_frame_stamp_ns']==row['source_frame_stamp_ns']):
            self.aligned_observations[-1]=copy.deepcopy(row)
        self.last=(value,copy.deepcopy(row))
        return row


def rear_view_decision(frames, profile):
    """An independent arrival predicate. Rear size alone grants no arrival."""
    goal=profile.get('approved_rear_stopping_view')
    if not goal or len(frames)!=3:return 'WAIT_FOR_VISUAL_CONSENSUS'
    try:
        for row in frames:
            proof=row.get('rear_view_evidence')or{};b=row['bbox']
            if (proof.get('reference_sha256')!=goal['reference_sha256']
                    or any(proof.get(k)!=row.get(k)for k in
                        ('source_frame_stamp_ns','source_session','publisher_gid'))
                    or not rear_body_qualifies(proof.get('body')or{},row,goal)
                    or not goal['aspect_min']<=(b['x2']-b['x1'])/(b['y2']-b['y1'])<=goal['aspect_max']):
                return 'LOCATED_STOP'
        # Reuse exact existing geometry/freshness/stability comparison, without
        # modifying the independently approved side reference.
        comparison=dict(profile,approved_stopping_view=goal)
        return approved_view_decision(frames,comparison)
    except (KeyError,TypeError,ValueError,ZeroDivisionError):return 'INVALID_VISUAL_EVIDENCE'


def qualified_arrival_view(frames, profile, *, terminal_scope=None, now=None):
    if profile.get('primary_arrival'):
        from cooperative_camera_lidar import proximity_decision
        return 'camera_lidar'if proximity_decision(frames,profile['camera_lidar_arrival'],scope=terminal_scope,now=now)=='STOP_CAMERA_LIDAR'else None
    if len(frames)!=3:return None
    if profile.get('approved_stopping_view') and approved_view_decision(frames,profile)=='STOP_VISUAL_PROXIMITY':return 'side'
    if rear_view_decision(frames,profile)=='STOP_VISUAL_PROXIMITY':return 'rear'
    if profile.get('camera_lidar_arrival'):
        from cooperative_camera_lidar import decision,terminal_decision
        if terminal_scope is not None and terminal_decision(frames,profile['camera_lidar_arrival'],scope=terminal_scope)=='STOP_CAMERA_LIDAR':return 'camera_lidar'
        if decision(frames,profile['camera_lidar_arrival'])=='STOP_CAMERA_LIDAR':return 'camera_lidar'
    return None


def approved_view_decision(frames, profile):
    """All dimensions/area reach the approved lower envelope; no 80% factor.

    Every sample was fresh when observed; only latest is current at decision.
    The old frames define stationary consistency, not renewed motion evidence.
    """
    goal=profile['approved_stopping_view'];measure=[];receipts=[]
    now=time.monotonic()
    for v in frames:
        box=v.get('bbox')or{};area=v.get('area_pixels');centroid=v.get('centroid')or{}
        received=v.get('received_monotonic_seconds');age=v.get('source_age_at_receipt_bound_seconds')
        if (v.get('perception_policy')!=JackieLowerHalfYellow.POLICY
                or v.get('follower_id')!='jackie' or v.get('image_width')!=goal['image_width']
                or v.get('image_height')!=goal['image_height'] or v.get('roi_y_min')!=goal['roi_y_min']
                or not finite(received) or not finite(age) or not 0<=age<MAX_AGE
                or not 0<=now-received
                or not all(finite(box.get(k))for k in ('x1','x2','y1','y2'))
                or not 3<=box['x1']<box['x2']<=goal['image_width']-3
                or not goal['roi_y_min']+3<=box['y1']<box['y2']<=goal['image_height']
                or type(area)is not int or not 0<area<=(box['x2']-box['x1'])*(box['y2']-box['y1'])
                or not all(finite(centroid.get(k))for k in ('x','y'))
                or not box['x1']<=centroid['x']<box['x2']
                or not box['y1']<=centroid['y']<box['y2']
                or abs(centroid['x']-goal['image_width']/2)>.1*goal['image_width']):
            return 'INVALID_VISUAL_EVIDENCE'
        receipts.append(received)
        measure.append((box['x2']-box['x1'],box['y2']-box['y1'],area))
    if (not receipts[0]<receipts[1]<receipts[2]
            or any(b-a>=MAX_OBSERVATION_INTERVAL_SECONDS for a,b in zip(receipts,receipts[1:]))
            or frames[-1]['source_age_at_receipt_bound_seconds']+now-receipts[-1]>=MAX_AGE):
        return 'INVALID_VISUAL_EVIDENCE'
    if any(max(axis)/min(axis)-1>profile['visual_approach']['maximum_stationary_scale_spread']
            for axis in zip(*measure)):
        return 'LOCATED_STOP'
    limits=(goal['minimum_width_pixels'],goal['minimum_height_pixels'],goal['minimum_yellow_pixels'])
    if all(all(value>=limit for value,limit in zip(row,limits))for row in measure):
        return 'STOP_VISUAL_PROXIMITY'
    if all(all(value<limit for value,limit in zip(row,limits))for row in measure):
        return 'APPROACH'
    return 'LOCATED_STOP' # Mixed size cues never justify further blind closing.


def visual_scale_cue(visual, profile, *, yellow_only=False, require_acquired=True, area_scale=False):
    """A recorded-view apparent-size cue, explicitly not metres or depth."""
    geometry=visual
    if (not yellow_only and visual.get('follower_id')=='mayday'
            and visual.get('perception_policy')==JackieLowerHalfYellow.POLICY):
        body=visual.get('arrival_body_geometry')or{}
        if (body.get('leader_id')!=profile['leader_id']
                or body.get('identity_basis')!='existing_recorded_body_geometry'
                or not body.get('source_image_sha256')
                or any(body.get(k)!=visual.get(k)for k in
                    ('source_frame_stamp_ns','source_session','publisher_gid'))):return None
        geometry=dict(bbox=body.get('body_bbox'),quality=body.get('quality'))
    box=geometry.get('bbox')or{};quality=geometry.get('quality')or{}
    size=quality.get('reference_scale_fractions')
    width,height=visual.get('image_width'),visual.get('image_height')
    if (visual.get('leader_id')!=profile['leader_id']
            or (require_acquired and (visual.get('role_identity_confirmed')is not True
                or visual.get('acquired')is not True)) or visual.get('decision')!='ALIGNED'
            or not all(finite(v)and v>0 for v in (width,height))
            or not isinstance(size,(list,tuple))or len(size)!=2
            or not all(finite(v)and 0<v<1 for v in size)
            or not quality.get('reference_sha256')
            or not all(finite(box.get(k))for k in ('x1','x2','y1','y2'))
            or not 3<=box['x1']<box['x2']<=width-3
            or not 3<=box['y1']<box['y2']<=height-3):
        return None
    horizontal=(box['x2']-box['x1'])/width/size[0]
    vertical=(box['y2']-box['y1'])/height/size[1]
    # Primary follower handoff uses both apparent dimensions: a tall narrow
    # leg alone is not a close-arrival view. Keep the existing linear ratio
    # through sqrt(area ratio), never a conversion into metric distance.
    # Legacy visual-arrival evaluation retains its original axis rule.
    scale=math.sqrt(horizontal*vertical)if area_scale else max(horizontal,vertical)
    return dict(relative_scale=scale,reference_sha256=quality['reference_sha256'],
        basis='recorded_body_apparent_size',metric_distance_verified=False)


def follower_navigation_proximity(observation, profile, *, require_acquired=True):
    """Existing near cues only: True near, False demonstrably distant, None unknown.

    These apparent-size hints never certify arrival or invent a metric range.
    A known close range/hold survives missing association at a later decision.
    """
    if observation.get('camera_lidar_hold') is True:return True
    normal=profile['visual_approach']['forward_seconds']
    if follower_forward_seconds(profile,observation)<normal:return True
    area_scale=bool(profile.get('primary_arrival'))
    cues=[visual_scale_cue(observation,profile,require_acquired=False,area_scale=area_scale)]
    if observation.get('roi_truncated') is False:
        cues.append(visual_scale_cue(observation,profile,yellow_only=True,require_acquired=False,area_scale=area_scale))
    cues=[cue for cue in cues if cue is not None]
    threshold=profile['visual_approach'].get('stop_reference_scale_ratio')
    if not cues or not finite(threshold) or threshold<=0:return None
    if any(cue['relative_scale']>=threshold for cue in cues):return True
    # An unconfirmed small candidate cannot prove room to advance. A positive
    # close hint may stop sooner while the same leader lock is being acquired.
    return False if (not require_acquired or (observation.get('acquired')is True
        and observation.get('role_identity_confirmed')is True)) else None


def follower_distant_visual_consensus(frames, profile):
    """Release only a visual near hint using the existing three-frame policy."""
    from cooperative_camera_lidar import proximity_identity_current
    if not proximity_identity_current(frames,follower=profile['follower_id'],
            leader=profile['leader_id']):return False
    if any(row.get('roi_truncated')is not False or
            follower_navigation_proximity(row,profile,require_acquired=False)is not False
            for row in frames):return False
    cues=[visual_scale_cue(row,profile,yellow_only=True,require_acquired=False,area_scale=bool(profile.get('primary_arrival')))
        for row in frames]
    if any(cue is None for cue in cues):return False
    if len({cue['reference_sha256']for cue in cues})!=1:return False
    scales=[cue['relative_scale']for cue in cues]
    return (min(scales)>0 and max(scales)/min(scales)-1
        <=profile['visual_approach']['maximum_stationary_scale_spread'])


def visual_approach_decision(frames, profile):
    if profile.get('primary_arrival'):
        from cooperative_camera_lidar import proximity_decision,proximity_identity_current
        if len(frames)!=3:return 'WAIT_FOR_VISUAL_CONSENSUS'
        if not proximity_identity_current(frames,follower=profile['follower_id'],leader=profile['leader_id']):return 'INVALID_VISUAL_EVIDENCE'
        proof=frames[-1].get('camera_lidar')or{}
        if proximity_decision(frames,profile.get('camera_lidar_arrival'),scope=proof.get('scope'))=='STOP_CAMERA_LIDAR':return 'STOP_VISUAL_PROXIMITY'
        return 'APPROACH'if all(r.get('decision')=='ALIGNED'and abs(r.get('horizontal_error_pixels',float('inf')))<=64 for r in frames)else'INVALID_VISUAL_EVIDENCE'
    if len(frames)!=3:return 'WAIT_FOR_VISUAL_CONSENSUS'
    stamps=[v.get('source_frame_stamp_ns')for v in frames]
    identities={(v.get('source_session'),v.get('publisher_gid'))for v in frames}
    locked = lambda v: v.get('role_identity_confirmed') is True and v.get('acquired') is True
    counts = [v.get('persistent_frames') for v in frames]
    # The latest lock can confirm the same target in the two immediately
    # preceding measurements. Their original acquisition states remain intact.
    confirmed_streak = (profile.get('approved_stopping_view')
        and all(v.get('perception_policy') == JackieLowerHalfYellow.POLICY
                and v.get('follower_id') == 'jackie' for v in frames)
        and all(type(n) is int and n >= 1 for n in counts)
        and counts == list(range(counts[0], counts[0] + 3))
        and locked(frames[-1]))
    if (not all(type(x)is int for x in stamps)or not stamps[0]<stamps[1]<stamps[2]
            or len(identities)!=1 or not all(isinstance(x,str)and x for x in next(iter(identities)))
            or not (confirmed_streak or all(locked(v) for v in frames))
            or any(v.get('leader_id')!=profile['leader_id'] or v.get('decision')!='ALIGNED' for v in frames)):
        return 'INVALID_VISUAL_EVIDENCE'
    if profile.get('approved_stopping_view'):
        side=approved_view_decision(frames,profile)
        if side=='STOP_VISUAL_PROXIMITY':return side
        if rear_view_decision(frames,profile)=='STOP_VISUAL_PROXIMITY':return 'STOP_VISUAL_PROXIMITY'
        if profile.get('camera_lidar_arrival'):
            from cooperative_camera_lidar import decision
            ranged=decision(frames,profile['camera_lidar_arrival'])
            if ranged=='STOP_CAMERA_LIDAR':return 'STOP_VISUAL_PROXIMITY'
            if ranged is not None:return ranged
        return side
    cues=[visual_scale_cue(v,profile)for v in frames]
    if any(c is None for c in cues):return 'LOCATED_STOP'
    if len({c['reference_sha256']for c in cues})!=1:return 'LOCATED_STOP'
    scales=[c['relative_scale']for c in cues]
    if min(scales)<=0 or max(scales)/min(scales)-1>profile['visual_approach']['maximum_stationary_scale_spread']:return 'LOCATED_STOP'
    # Stop at 80% of an existing body reference's apparent size. This is an
    # image-space demonstration policy, not a measured stopping distance.
    threshold=profile['visual_approach']['stop_reference_scale_ratio']
    if min(scales)>=threshold:return 'STOP_VISUAL_PROXIMITY'
    if max(scales)<threshold:return 'APPROACH'
    return 'LOCATED_STOP'  # Never advance through uncertain threshold evidence.


def forward_approach_decision(frames, profile, *, shared_tracking=False, proximity_hold=False):
    """Navigation geometry is not a proximity/arrival certificate.

    Reuse Jackie's existing three-frame support predicate for either observer.
    The legacy whole-body cue remains an independent conservative endpoint.
    """
    if not (shared_tracking and profile.get('follower_id')=='mayday'
            and profile.get('leader_id')=='jackie' and not profile.get('primary_arrival')):
        return visual_approach_decision(frames,profile)
    if len(frames)!=3:return 'WAIT_FOR_VISUAL_CONSENSUS'
    from cooperative_camera_lidar import proximity_identity_current
    if not proximity_identity_current(frames,follower='mayday',leader='jackie'):
        return 'INVALID_VISUAL_EVIDENCE'
    try:
        # These are the unchanged shared detector's eligible-pixel bounds,
        # not new size/distance thresholds or a cached identity-only permit.
        for row in frames:
            w,h=row['image_width'],row['image_height'];box=row['bbox'];center=row['centroid'];area=row['area_pixels']
            if (not all(type(n)is int and n>0 for n in (w,h,area))
                    or row['roi_y_min']!=(0 if row.get('tag_assisted_roi')is True else(h+1)//2)
                    or not all(finite(box.get(k))for k in ('x1','x2','y1','y2'))
                    or not 0<=box['x1']<box['x2']<=w
                    or not row['roi_y_min']<=box['y1']<box['y2']<=h
                    or box['x2']-box['x1']<max(3,.02*w)or box['y2']-box['y1']<max(3,.02*h)
                    or not COOPERATIVE_FOLLOWER_MIN_YELLOW_PIXELS<=area<=JackieLowerHalfYellow.MAX_AREA_FRACTION*w*h
                    or area>(box['x2']-box['x1'])*(box['y2']-box['y1'])
                    or row.get('area_fraction')!=area/(w*h)
                    or not all(finite(center.get(k))for k in ('x','y'))
                    or not box['x1']<=center['x']<box['x2']or not box['y1']<=center['y']<box['y2']
                    or row.get('decision')!='ALIGNED'
                    or row.get('horizontal_error_pixels')!=center['x']-w/2
                    or abs(row['horizontal_error_pixels'])>.1*w):return 'INVALID_VISUAL_EVIDENCE'
        arrival=visual_approach_decision(frames,profile)
        if arrival=='STOP_VISUAL_PROXIMITY':return arrival
        # An existing close cue is still a reason to hold. Collect the full
        # original arrival window; yellow geometry alone cannot finish it.
        cues=[visual_scale_cue(row,profile)for row in frames]
        if (proximity_hold and arrival!='APPROACH')or any(cue is not None and cue['relative_scale']>=profile['visual_approach']['stop_reference_scale_ratio']for cue in cues):
            return 'WAIT_FOR_VISUAL_CONSENSUS'
        return 'APPROACH'
    except (KeyError,TypeError,ValueError,OverflowError):return 'INVALID_VISUAL_EVIDENCE'


def supervised_search_freshness_scope(context, mission, run):
    """Eligibility only, never motion authority; all existing guards still run."""
    return bool(run is not None and mission is not None
        and run.parent.robot_id=='both' and run.parent.mission_type=='FIND_MARVIN_FLEET'
        and run.parent.target=='marvin' and run.phase=='FOLLOWER_HOMING'
        and getattr(mission,'cooperative_target_kind',None)=='leader_homing'
        and mission.robot_id==context.robot_id==run.follower
        and mission.parent_mission_id==run.parent.mission_id
        and run.children.get((run.follower,'join'))is mission
        and (run.acoustic_result or{}).get('beacon_playback_verified')is True)


def supervised_proximity_scope(run, child):
    """Shared supervised follower sequence; geometry availability is independent."""
    return bool({run.follower,run.leader}==set(IDS)
        and run.parent.robot_id=='both'and run.parent.mission_type=='FIND_MARVIN_FLEET'
        and run.parent.target=='marvin'and run.phase=='FOLLOWER_HOMING'
        and getattr(child,'cooperative_target_kind',None)=='leader_homing'
        and getattr(child,'cooperative_orientation_only',False)is not True
        and child.robot_id==run.follower and child.parent_mission_id==run.parent.mission_id
        and run.children.get((run.follower,'join'))is child)


def homing_movement_limits(run, child):
    """Finite action policy only; every existing motion/STOP guard still applies."""
    parent=run.parent
    if ({run.follower,run.leader}==set(IDS)
            and getattr(parent,'robot_id',None)=='both' and getattr(parent,'mission_type',None)=='FIND_MARVIN_FLEET'
            and getattr(parent,'target',None)=='marvin'
            and getattr(child,'cooperative_target_kind',None)=='leader_homing'
            and getattr(child,'cooperative_orientation_only',False)is not True
            and getattr(child,'robot_id',None)==run.follower and getattr(child,'parent_mission_id',None)==parent.mission_id
            and run.children.get((run.follower,'join'))is child):
        # The approved supervised path has one shared ceiling. No reserved
        # forward slot may stop an otherwise valid approach one action early.
        return (SUPERVISED_COOPERATIVE_FOLLOWER_MOVEMENT_ALLOWANCE,)*2
    return 32,31  # Other/legacy follower scopes retain their existing limits.


def homing_turn_speed(context, mission, run):
    """Command policy only; native identity/STOP/authority guards still apply."""
    return (JACKIE_COOPERATIVE_TURN_SPEED_RADPS
        if context.robot_id==run.follower and supervised_search_freshness_scope(context,mission,run)
            else .25)


def homing_search_turn_speed(context, mission, run):
    """Role-scoped follower search; alignment and leader policy are unchanged."""
    if (context.robot_id==run.follower
            and supervised_search_freshness_scope(context,mission,run)):
        return (MAYDAY_COOPERATIVE_FOLLOWER_SEARCH_SPEED_RADPS if run.follower=='mayday'
            else context.behavior_manager.MARVIN_APRILTAG_SEARCH_TURN_SPEED)
    return homing_turn_speed(context,mission,run)


def _homing_guard_refusal(diagnostics, predicate, context, mission, run, samples, identities,
                           interlocks, validations, *, source_limit_seconds=SOURCE_SAMPLE_SECONDS):
    """Freeze allowlisted inputs AFTER refusal, before STOP can replace them.

    No extra checks/requests/locks, persistence or motion authority. Unknown
    means not evaluated at the original short-circuit point, never False.
    """
    if diagnostics is None:return False
    try:
        now=time.monotonic()
        def fields(value, names):
            return {k:(value[k][:256]if type(value[k])is str else None if type(value[k])is float and not math.isfinite(value[k])else value[k]) for k in names if isinstance(value,dict) and k in value
                and (value[k] is None or type(value[k])in(bool,int,float,str))}
        native_keys=('protocol_version','available','controller_session','bridge_epoch','host_boot_id',
            'generation','sequence','evaluated_ns','deadline_ns','effective_age_seconds','active',
            'command_pending','gait_zero','admission_quarantined','linear_x','linear_y','angular_z',
            'last_operation','last_request_accepted','last_request_generation','last_request_sequence','last_request_issued_ns')
        obs_keys=('request_id','request_started_monotonic','received_monotonic','request_duration_seconds',
            'request_timeout_seconds','advanced','failed_predicate')
        cert_keys=('controller_session','bridge_epoch','generation','sequence','last_operation',
            'last_request_issued_ns','evaluated_ns','last_request_accepted','active','gait_zero')
        robots={}
        for robot in IDS:
            bridge=samples.get(robot)
            native=(bridge or{}).get('guarded_controller')or{}
            obs=(bridge or{}).get('_find_marvin_status_observation')or{}
            received=obs.get('received_monotonic');age=native.get('effective_age_seconds')
            source_age=(age+now-received if finite(age)and finite(received)and received<=now else None)
            record=(getattr(run,'nonmotion_stops',{})or{}).get(robot)
            certificate=getattr(record,'certificate',None)
            robots[robot]=dict(evaluated=bridge is not None,
                bridge=fields(bridge,('ok','status','ros_ready','robot_id','controller','reason','error_type',
                    'motion_admission','controller_status_round_trip_seconds')),
                native=fields(native,native_keys),observation=dict(fields(obs,obs_keys),
                    previous_native_progress=fields(obs.get('previous_native_progress'),('evaluated_ns','generation','sequence'))),
                source_age_at_refusal_seconds=source_age,source_freshness_limit_seconds=source_limit_seconds,
                identity_gate=identities.get(robot),identity_evidence_age_seconds=source_age,
                interlock=fields(interlocks.get(robot),('active_forward','pending_forward','stop_pending','last_stop_error')),
                interlock_evaluated=robot in interlocks,
                final_status_validation=validations.get(robot),
                admission=fields((bridge or{}).get('commissioning_admission'),('active','state','generation','remaining_seconds','attempt_id')),
                native_ownership=fields((bridge or{}).get('ownership_admission'),('state','robot_id','protocol_version',
                    'generation','boot_id','instance_id','controller_session','bridge_epoch')),
                stop_certificate=fields(certificate,cert_keys),
                stop_validity_at_guard=None,stop_validity_reason='not_reverified_by_this_guard',
                stop_matches_observed_command=(all(k in native and k in certificate and native[k]==certificate[k]for k in
                    ('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns'))
                    if isinstance(certificate,dict)and bridge is not None else None))
            rejected=(bridge or{}).get('rejected_bridge_status')
            if isinstance(rejected,dict):
                # The reader may have wrapped an actual busy/error response.
                # Retain that original input separately; it was not accepted.
                robots[robot]['rejected_response']=dict(
                    bridge=fields(rejected,('ok','status','ros_ready','robot_id','reason')),
                    response_timed_out=(rejected.get('error')=='bridge_response_timeout'
                        and rejected.get('http_response_received') is False),
                    native=fields(rejected.get('guarded_controller'),native_keys),
                    observation=fields(rejected.get('_find_marvin_status_observation'),obs_keys),
                    motion=fields(rejected.get('motion'),('linear_x','linear_y','angular_z','streaming')))
        owner=getattr(run.fleet,'commissioning',None);attempt=getattr(owner,'attempt',None)or{}
        auth=getattr(owner,'attestation',None)or{}
        seen=auth.get('seen');auth_age=now-seen if finite(seen)and 0<=seen<=now else None
        remote=getattr(owner,'remote',None)
        cancelled={r:(run.cancelled[r].is_set()if r in getattr(run,'cancelled',{})else None)for r in IDS}
        # Derived solely from the original ordered short-circuit exit, not a
        # second evaluation. The follower's own pending reservation is exempt.
        order=['entry.lease','entry.leader_current','entry.follower_current',
            'entry.context_robot_id','entry.context_mission_id','entry.registered_child','entry.motion_owner']
        for robot in IDS:
            order.extend([robot+'.identity',robot+'.motion.streaming_false',robot+'.interlock.no_stop_error',
                robot+'.interlock.stop_pending_false',robot+'.interlock.active_forward_false'])
            if robot!=run.follower:order.append(robot+'.interlock.pending_forward_false')
        order.extend(['final.lease','final.leader_current','final.follower_current','final.motion_owner'])
        order.extend(robot+'.final_status'for robot in IDS)
        group=next((name for name in order if predicate==name or predicate.startswith(name+'.')),None)
        cut=order.index(group)if group is not None else -1
        results={name:(i<cut if i<=cut else None)for i,name in enumerate(order)}
        if predicate=='mission.deadline_not_expired':results[predicate]=False
        diagnostics.update(version=1,failed_predicate=predicate,predicate_results=results,
            clock_domain='Runtime_host_monotonic',rejected_monotonic_seconds=now,
            parent_mission_id=run.parent.mission_id,follower_mission_id=mission.mission_id,
            leader=run.leader,follower=run.follower,robots=robots,
            ownership=dict(status=attempt.get('status'),attempt_id=attempt.get('attempt_id'),
                mission_id=attempt.get('mission_id'),control_generation=attempt.get('control_generation'),
                cancelled=getattr(owner,'cancelled',None),evidence_age_seconds=None,
                evidence_age_reason='no_owner_evidence_timestamp_in_guard',
                live_motion=auth.get('live_motion'),supervised=auth.get('supervised'),
                supervision_age_seconds=auth_age,
                ready=(remote.ready.is_set()if remote is not None else None),
                closing=(remote.closing.is_set()if remote is not None else None),
                closed=(remote.closed.is_set()if remote is not None else None)),
            execution=dict(context_robot_id=getattr(context,'robot_id',None),
                context_mission_id=getattr(context,'_lease_mission_id',None),run_generation=run.generation,
                context_control_generation=getattr(context,'_control_generation',None),
                behavior_generation=getattr(context,'_behavior_execution_generation',None),
                phase=run.phase),cancelled=cancelled,
            cancellation_observed=any(v is True for v in cancelled.values()),
            cancellation_related=None,cancellation_relation='flags_observed_after_refusal_not_re_evaluated_as_cause',
            skipped_checks='not_evaluated_after_first_false_predicate',diagnostic_only=True)
    except Exception:
        # A recording failure cannot turn False into True or raise instead of STOP.
        try:diagnostics.update(failed_predicate=predicate,diagnostic_capture_failed=True)
        except Exception:pass
    return False


def homing_native_current(context, mission, run, lease, *, snapshots=None, diagnostics=None, supervised_search=False, status_observations=None, timing=None, stationary_retry=None):
    scoped=bool(supervised_search and supervised_search_freshness_scope(context,mission,run))
    source_limit=(SUPERVISED_COOPERATIVE_SEARCH_SOURCE_SECONDS if scoped else SOURCE_SAMPLE_SECONDS)
    samples={};identities={};interlocks={};validations={}
    def refused(predicate):
        return _homing_guard_refusal(diagnostics,predicate,context,mission,run,
            samples,identities,interlocks,validations,source_limit_seconds=source_limit)
    authority_started = time.monotonic() if timing is not None else None
    if not lease():return refused('entry.lease')
    if not run.motion_authorized(run.follower,'join'):return refused('entry.motion_authorization')
    if not run.current(run.leader):return refused('entry.leader_current')
    if not run.current(run.follower,'join'):return refused('entry.follower_current')
    if context.robot_id!=run.follower:return refused('entry.context_robot_id')
    if context._lease_mission_id!=mission.mission_id:return refused('entry.context_mission_id')
    if run.children.get((run.follower,'join'))is not mission:return refused('entry.registered_child')
    if not context._marvin_motion_owner_is_current():return refused('entry.motion_owner')
    if timing is not None:
        timing['ownership_live_motion_s'] += time.monotonic() - authority_started
    # Independent read-only clients: do not age the first robot's valid sample
    # by serially waiting for its peer. Keep real receipt times and the original
    # native source limits at the common final decision; no retries or leases.
    contexts={robot:run.fleet.context(robot)for robot in IDS}
    native_deadline=time.monotonic()+min(c.robot_client.timeout for c in contexts.values())
    if stationary_retry is not None:
        stop_records, mission_deadline = stationary_retry
        native_deadline = min(native_deadline, mission_deadline)
    def read(robot):
        remaining=native_deadline-time.monotonic()
        if remaining<=0:raise TimeoutError('follower_native_request_budget_expired')
        flags=getattr(contexts[robot],'_cooperative_observation_flags',None)
        previous=getattr(flags,'guard_check',False)
        if flags is not None:flags.guard_check=True
        try:
            bridge=contexts[robot]._marvin_bridge_ready_and_stopped(timeout=remaining,
                **({'status_observations':status_observations[robot]}if status_observations is not None else{}))
        finally:
            if flags is not None:flags.guard_check=previous
        return bridge,time.monotonic()
    try:
        status_started = time.monotonic() if timing is not None else None
        with ThreadPoolExecutor(max_workers=len(IDS))as pool:
            pending={robot:pool.submit(read,robot)for robot in IDS}
            captured={robot:future.result()for robot,future in pending.items()}
    except Exception:
        return refused('native_status_request_failed')
    if timing is not None:
        timing['parallel_status_s'] += time.monotonic() - status_started
    observations=[]
    for robot in IDS:
        c=contexts[robot];bridge,received=captured[robot]
        native=bridge.get('guarded_controller')or{}
        proof=dict(ok=True,robot_id=robot,guarded_controller=native)
        samples[robot]=bridge
        identity={}
        # The existing identity checker already supports this diagnostic sink.
        # No second identity/status validation is performed for recording.
        if scoped:
            valid=run.fleet.bridge_identity_current(robot,bridge,proof,run.native_bindings.get(robot),
                diagnostics=identity,supervised_search=True)
        elif diagnostics is None:
            valid=run.fleet.bridge_identity_current(robot,bridge,proof,run.native_bindings.get(robot))
        else:
            valid=run.fleet.bridge_identity_current(robot,bridge,proof,run.native_bindings.get(robot),diagnostics=identity)
        identities[robot]=bool(valid)
        if not valid:return refused(robot+'.identity.'+identity.get('failed_predicate','unavailable'))
        if (bridge.get('motion')or{}).get('streaming')is not False:return refused(robot+'.motion.streaming_false')
        interlock=c.forward_interlock.status();interlocks[robot]=interlock
        if interlock.get('last_stop_error')is not None:return refused(robot+'.interlock.no_stop_error')
        if interlock.get('stop_pending')is not False:return refused(robot+'.interlock.stop_pending_false')
        if interlock.get('active_forward')is not False:return refused(robot+'.interlock.active_forward_false')
        if robot!=run.follower and interlock.get('pending_forward')is not False:return refused(robot+'.interlock.pending_forward_false')
        observations.append((native,bridge,received))
        if snapshots is not None:snapshots[robot]=native
    now=time.monotonic()
    if stationary_retry is not None and now>=native_deadline:
        return refused('stationary_status_retry_deadline_exceeded')
    if not lease():return refused('final.lease')
    if not run.motion_authorized(run.follower,'join'):return refused('final.motion_authorization')
    if not run.current(run.leader):return refused('final.leader_current')
    if not run.current(run.follower,'join'):return refused('final.follower_current')
    if not context._marvin_motion_owner_is_current():return refused('final.motion_owner')
    if timing is not None:
        timing['ownership_live_motion_s'] += time.monotonic() - now
    for robot,(native,bridge,received)in zip(IDS,observations):
        valid,predicate=__import__('robot_bridge.status_observation',fromlist=['validate']).validate(bridge,now=now,max_age_seconds=source_limit)
        validations[robot]=dict(valid=valid,failed_predicate=predicate,evaluated_monotonic_seconds=now)
        if not valid:return refused(robot+'.final_status.'+str(predicate))
        if stationary_retry is not None:
            from stationary_nonmotion import continuation
            record=stop_records[robot]
            child=run.children.get((robot,'join' if robot==run.follower else 'search'))
            if run.nonmotion_stops.get(robot) is not record or child is None:
                return refused(robot+'.stationary_retry.stop_scope_changed')
            try:
                # Reuse the stationary permit check's actual-receipt clock
                # and exact STOP continuity without creating audio authority.
                continuation(record,bridge,robot_id=robot,parent_mission_id=run.parent.mission_id,
                    child_mission_id=child.mission_id,binding=run.native_bindings[robot],
                    interlock=interlocks[robot],received_monotonic=received,
                    decision_monotonic=now,supervised_audio=True)
            except (ValueError,TypeError,KeyError) as exc:
                return refused(robot+'.stationary_retry.'+str(exc))
    return True


def qualified_chirp_support_valid(bearing):
    """A detected three-chirp beacon may have one to three qualified pulses."""
    if not isinstance(bearing,dict):return False
    per=bearing.get('per_chirp')
    if (not isinstance(per,list)or not 1<=len(per)<=3
            or any(not isinstance(row,dict)or type(row.get('index'))is not int
                or not 1<=row['index']<=3 or type(row.get('reads'))is not int or row['reads']<1 for row in per)):
        return False
    indices=[row['index']for row in per]
    return bool(indices==sorted(set(indices))
        and bearing.get('detected_chirp_count',3)==3
        and bearing.get('qualified_chirp_count',len(per))==len(per)
        and bearing.get('qualified_chirp_indices',indices)==indices
        and bearing.get('observation_count')==sum(row['reads']for row in per))


def chirp_search_region(bearing):
    """Validate an observed adjacent FRONT envelope; no accepted bearing/range.

    The envelope chooses an initial search direction, not a certified physical
    heading, full search extent, or positional accuracy.
    """
    if not isinstance(bearing,dict)or bearing.get('status')!='COARSE_SEARCH_REGION'or bearing.get('sector')is not None:return None
    region=bearing.get('search_region')or{}
    if not isinstance(region,dict):return None
    low,high=region.get('minimum_clockwise_degrees'),region.get('maximum_clockwise_degrees')
    spread,R=bearing.get('observed_spread_degrees'),bearing.get('repeatability_R')
    if (not all(finite(v)for v in(low,high,spread,R))or not .9<=R<=1
            or not 0<high-low<=60 or not math.isclose(high-low,spread,abs_tol=1e-6)):
        return None
    direction=region.get('turn_direction')
    if direction=='LEFT':valid=region.get('sectors')==['FRONT','LEFT']and -90<=low<-45<=high<45
    elif direction=='RIGHT':valid=region.get('sectors')==['FRONT','RIGHT']and -45<=low<45<=high<=90
    else:return None
    if not valid or not qualified_chirp_support_valid(bearing):return None
    return dict(region)


def chirp_direction_usable(bearing):
    return bool(qualified_chirp_support_valid(bearing)and (
        bearing.get('status')=='COARSE_SECTOR_HINT'and bearing.get('sector')in('FRONT','RIGHT','REAR','LEFT')
        or chirp_search_region(bearing)is not None))


def verified_beacon_search_hint(bearing):
    """Received three-chirp proof permits a visual sweep, never an audio heading."""
    return bool(isinstance(bearing,dict)and bearing.get('status')=='VERIFIED_BEACON'
        and bearing.get('source')=='three_chirp_received_PCM'and bearing.get('direction')=='UNKNOWN'
        and bearing.get('signature')=='three_rising_700_3000Hz_chirps'
        and bearing.get('detected_chirp_count')==3 and bearing.get('speech_used_for_direction')is False
        and isinstance(bearing.get('capture_id'),str)
        and bearing['capture_id'].startswith(str(bearing.get('receiver_robot_id'))+':')
        and len(bearing['capture_id'].split(':')[-1])==64)


def chirp_hint_current(run, mission, audio, snapshots, *, now=None, allow_unknown=False):
    """A recent request-scoped cue stays usable ONLY while both poses are still.

    Passive capture transfer does not create a new observation clock. Revalidate
    exact native STOP command continuity instead; consume after one turn. This
    uses the existing60second request scope, never a historical recording.
    """
    now=time.monotonic()if now is None else now
    bearing=(audio or{}).get('bearing')or{};scope=bearing.get('scope')or{}
    request=run.acoustic_request or{}
    if (audio.get('ok')is not True or audio.get('beacon_playback_verified')is not True
            or not (chirp_direction_usable(bearing)and bearing.get('source')=='three_chirp_ON_USB'
                or allow_unknown and run.parent.target=='marvin'and verified_beacon_search_hint(bearing))
            or bearing.get('fresh_at_capture')is not True or bearing.get('consumed_for_orientation')is not False
            or scope.get('request_id')!=request.get('request_id')or scope.get('request_id')!=audio.get('request_id')
            or scope.get('parent_mission_id')!=run.parent.mission_id
            or scope.get('leader')!=run.leader or scope.get('follower')!=run.follower
            or scope.get('follower_child_mission_id')!=mission.mission_id
            or scope.get('control_generation')!=run.generation or scope.get('native_bindings')!=run.native_bindings
            or not finite(scope.get('request_started_monotonic'))or not finite(scope.get('expires_monotonic'))
            or not scope['request_started_monotonic']<=now<scope['expires_monotonic']<=scope['request_started_monotonic']+60):
        return False
    keys={'controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns'}
    commands=scope.get('stationary_commands')or{}
    for robot in IDS:
        expected=commands.get(robot);native=snapshots.get(robot)or{}
        if not isinstance(expected,dict)or set(expected)!=keys or any(native.get(k)!=v for k,v in expected.items()):return False
    return True



def visual_search_current(run, mission, plan, snapshots, frame, *, now=None):
    """A scoped bounded camera search following a fresh acoustic cue.

    The chirp remains consumed. No forward command uses this search plan.
    Each next turn needs a new negative camera observation, unchanged leader
    STOP, and the follower STOP verified after its previous bounded turn.
    """
    now=time.monotonic() if now is None else now
    context=run.fleet.context(run.follower)
    camera_limit=(SUPERVISED_COOPERATIVE_SEARCH_CAMERA_SECONDS
        if supervised_search_freshness_scope(context,mission,run)else MAX_AGE)
    if (not isinstance(plan,dict) or plan.get('remaining_turns',0)<=0
            or plan.get('parent_mission_id')!=run.parent.mission_id
            or plan.get('leader')!=run.leader or plan.get('follower')!=run.follower
            or plan.get('request_id')!=(run.acoustic_request or{}).get('request_id')
            or plan.get('follower_child_mission_id')!=mission.mission_id
            or plan.get('control_generation')!=run.generation
            or plan.get('native_bindings')!=run.native_bindings
            or not finite(plan.get('expires_monotonic')) or now>=plan['expires_monotonic']
            or not frame_current(frame,run.follower,now,max_age_seconds=camera_limit)):
        return False
    if plan.get('directional_visual_sweep'):
        maximum=FOLLOWER_VISUAL_SEARCH_MAX_TURNS
        speed=homing_search_turn_speed(context,mission,run)
        done=plan.get('completed_turns')
        uncertain=plan.get('uncertain_turns',0)
        if (type(done)is not int or not 0<=done<maximum
                or type(uncertain)is not int or not 0<=uncertain<maximum or done+uncertain>=maximum
                or type(plan.get('remaining_turns'))is not int
                or plan['remaining_turns']!=maximum-done-uncertain or plan.get('maximum_turns')!=maximum
                or plan.get('angular_z')not in(-speed,speed)or plan.get('return_sweep_turns',0)!=0
                or plan.get('turn_direction')!=('LEFT'if plan['angular_z']>0 else'RIGHT')
                or not finite(plan.get('commanded_radians'))
                or not math.isclose(plan['commanded_radians'],done*speed,abs_tol=1e-9)):
            return False
    keys=('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns')
    for robot in IDS:
        expected=(plan.get('stationary_commands')or{}).get(robot)or{}
        native=snapshots.get(robot)or{}
        if (set(expected)!=set(keys) or expected.get('last_operation')!=3
                or any(native.get(k)!=expected[k] for k in keys)):
            return False
    return True

def guarded_approach_completed(result, run, child):
    """Historical native completion/STOP proof; never a displacement measurement."""
    try:
        count=result.get('completed_forward_actions')
        proof=result.get('last_completed_approach')or{}
        native=proof.get('stop_result')or{}
        from robot_bridge.http_response import _controller_fields
        stop=_controller_fields(proof.get('stop_certificate'),stopped=True)
        binding=run.native_bindings[run.follower]
        seconds=FIND_MARVIN_FORWARD_MAX_SECONDS
        return bool(type(count)is int and 0<count<=homing_movement_limits(run,child)[1]
            and proof.get('ok')is True and proof.get('native_operation')=='STOP'
            and proof.get('robot_id')==run.follower
            and proof.get('child_mission_id')==child.mission_id
            and proof.get('parent_mission_id')==run.parent.mission_id
            and native.get('ok')is True and native.get('state')=='completed'
            and native.get('evidence_valid')is True and native.get('completed_progress_credit')is True
            and native.get('transport_attempted')is True and native.get('delivery_uncertain')is False
            and native.get('reason')=='bounded_deadline_completed'
            and native.get('linear_x')==.15 and native.get('linear_y')==native.get('angular_z')==0.
            and native.get('duration')==seconds
            and type(native.get('start_ns'))is int and type(native.get('deadline_ns'))is int
            and native['deadline_ns']-native['start_ns']==round(seconds*1e9)
            and stop['last_operation']==3 and stop['generation']==native.get('generation')
            and stop['last_request_generation']==stop['generation']
            and stop['last_request_issued_ns']>=native['deadline_ns']
            and all(stop[k]==native.get(k)==binding[k] for k in ('controller_session','bridge_epoch')))
    except (KeyError,TypeError,ValueError):
        return False


# In-process receipt for completed primary sensor arrival, never motion authority.
_SENSOR_ARRIVAL_FIELDS = ('ok', 'completed', 'state', 'robot_id', 'leader_id',
    'mission_id', 'parent_mission_id', 'arrival_frames', 'stop_result',
    'homing_policy_sha256', 'arrival_view', 'arrival_source', 'completion_kind',
    'terminal_alignment_mode', 'arrival_qualification', 'sensor_verified',
    'sensor_qualified_monotonic_seconds', 'target_surface_range_m')


def _retain_sensor_arrival(result, run, child, evaluated):
    """Retain the actual fresh qualification before result handoff ages it."""
    from cooperative_camera_lidar import native_scope, proximity_decision
    from robot_bridge.http_response import _controller_fields
    if (not supervised_proximity_scope(run, child) or result.get('state') != 'LEADER_REACHED'
            or result.get('arrival_source') != 'CAMERA_CONFIRMED_LIDAR_PROXIMITY'
            or result.get('arrival_view') != 'camera_lidar'
            or result.get('arrival_qualification')!=run.leader.upper()+'_REFLECTOR_AND_MARVIN_ID0'
            or result.get('sensor_verified')is not True
            or result.get('sensor_qualified_monotonic_seconds')!=evaluated
            or not run.current(run.leader) or not run.current(run.follower, 'join')
            or not run.motion_authorized(run.follower, 'join')):
        return
    profile = homing_profile(run.follower, run.leader, primary_arrival=True)
    scope = native_scope(result.get('stop_result'), run, child)
    if (scope is not None and proximity_decision(result.get('arrival_frames') or [],
            profile['camera_lidar_arrival'], scope=scope, now=evaluated) == 'STOP_CAMERA_LIDAR'):
        try:
            leader = _controller_fields(run.signal['verified_result']['stop_result']['stop_certificate'], stopped=True)
        except (KeyError, TypeError, ValueError):
            return
        if leader['last_operation'] != 3 or leader['last_request_accepted'] is not True:
            return
        run._sensor_arrival_receipt = (child, evaluated,
            copy.deepcopy({k: result.get(k) for k in _SENSOR_ARRIVAL_FIELDS}), leader)


def homing_terminal_valid(result, run, child):
    if result.get('arrival_source')=='OPERATOR_CONFIRMED':
        from cooperative_operator_arrival import terminal_valid
        return terminal_valid(result,run,child)
    sensor_now = None
    receipt = getattr(run, '_sensor_arrival_receipt', None)
    if receipt is not None:
        owner, evaluated, evidence, leader_stop = receipt
        if (owner is not child or not finite(evaluated) or evaluated > time.monotonic()
                or evidence != {k: result.get(k) for k in _SENSOR_ARRIVAL_FIELDS}
                or not run.motion_authorized(run.follower, 'join')):
            return False
        sensor_now = evaluated  # Historical completion evidence, never fresh steering.
    stop=result.get('stop_result')or{};frames=result.get('arrival_frames')or[]
    partial=result.get('state')=='MOTION_LIMIT_REACHED'
    reassessment=result.get('final_reassessment')
    terminal_deadline=(reassessment or{}).get('verification_deadline_monotonic')
    if (run.phase!='FOLLOWER_HOMING' or not run.current(run.leader)
            or not run.current(run.follower,'join') or run.children.get((run.follower,'join'))is not child
            or result.get('ok')is not True or result.get('state')not in ('LEADER_REACHED','LEADER_VISUALLY_LOCATED','MOTION_LIMIT_REACHED')
            or result.get('robot_id')!=run.follower or result.get('leader_id')!=run.leader
            or result.get('mission_id')!=child.mission_id
            or result.get('parent_mission_id')!=run.parent.mission_id
            or (not partial and len(frames)!=(1 if supervised_proximity_scope(run,child) else 3)) or stop.get('ok')is not True or stop.get('native_operation')!='STOP'
            or stop.get('child_mission_id')!=child.mission_id
            or stop.get('parent_mission_id')!=run.parent.mission_id):return False
    try:
        profile=homing_profile(run.follower,run.leader,primary_arrival=supervised_proximity_scope(run,child))
        fingerprint=hashlib.sha256(json.dumps(profile,sort_keys=True,allow_nan=False).encode()).hexdigest()
        if result.get('homing_policy_sha256')!=fingerprint:return False
        if not partial and profile.get('primary_arrival') and (
                result.get('arrival_qualification')!=run.leader.upper()+'_REFLECTOR_AND_MARVIN_ID0'
                or result.get('sensor_verified')is not True
                or not finite(result.get('sensor_qualified_monotonic_seconds'))):return False
        if partial:
            if (result.get('partial_completion')is not True or result.get('visual_proximity_met')is not False
                    or result.get('visual_stop_cue_met')is not False or not(profile.get('approved_stopping_view')or profile.get('primary_arrival'))
                    or result.get('reason')!='Motion limit reached; approved arrival unverified.'
                    or not isinstance(reassessment,dict)
                    or reassessment.get('motion_commands_sent')!=0
                    or reassessment.get('actions_before')!=reassessment.get('actions_after')
                    or reassessment.get('actions_after')!=result.get('actions_executed')
                    or result.get('actions_executed')not in homing_movement_limits(run,child)):return False
        else:
            stamps=[v['source_frame_stamp_ns']for v in frames]
            if not all(type(x)is int for x in stamps)or not all(a<b for a,b in zip(stamps,stamps[1:])):return False
            terminal_mode=result.get('terminal_alignment_mode')in('reflector_stationary','camera_confirmed_lidar_proximity')
            if terminal_mode:
                from cooperative_camera_lidar import terminal_decision,native_scope,proximity_decision
                if profile.get('primary_arrival'):terminal_decision=proximity_decision
                stop_scope=native_scope(stop,run,child)
                decision=('STOP_VISUAL_PROXIMITY'if stop_scope and profile.get('camera_lidar_arrival')
                    and terminal_decision(frames,profile['camera_lidar_arrival'],scope=stop_scope,now=sensor_now)=='STOP_CAMERA_LIDAR'else'INVALID_VISUAL_EVIDENCE')
            else:decision=visual_approach_decision(frames,profile)
            if decision=='INVALID_VISUAL_EVIDENCE':return False
            if (profile.get('approved_rear_stopping_view')and result.get('arrival_view')=='rear'
                    and qualified_arrival_view(frames,profile)!='rear'):return False
            if(profile.get('approved_stopping_view')or profile.get('primary_arrival'))and result['state']!='LEADER_REACHED':return False
            if (result['state']=='LEADER_REACHED'
                    and decision!='STOP_VISUAL_PROXIMITY'):return False
            identities={(v['source_session'],v['publisher_gid'])for v in frames}
            now=time.monotonic() if sensor_now is None else sensor_now;last=frames[-1]
            if (len(identities)!=1 or not all(isinstance(x,str)and x for x in next(iter(identities)))
                    or not finite(last.get('received_monotonic_seconds'))
                    or now<last['received_monotonic_seconds']
                    or not finite(last.get('source_age_at_receipt_bound_seconds'))
                    or not 0<=last['source_age_at_receipt_bound_seconds']+now-last['received_monotonic_seconds']<MAX_AGE):return False
        from robot_bridge.http_response import _controller_fields
        certificate=_controller_fields(stop.get('stop_certificate'),stopped=True)
        if certificate['last_operation']!=3 or certificate['last_request_accepted']is not True:return False
        if qualified_arrival_view(frames,profile,now=sensor_now)=='camera_lidar' and result.get('arrival_view')!='camera_lidar':return False
        if result.get('arrival_view')=='camera_lidar':
            from cooperative_camera_lidar import decision as ordinary_range_decision,terminal_decision,native_scope
            range_decision=terminal_decision if result.get('terminal_alignment_mode')=='reflector_stationary'else ordinary_range_decision
            if profile.get('primary_arrival'):
                from cooperative_camera_lidar import proximity_decision
                range_decision=proximity_decision
            scope=native_scope(stop,run,child)
            if (scope is None or not profile.get('camera_lidar_arrival')
                    or range_decision(frames,profile['camera_lidar_arrival'],scope=scope,now=sensor_now)!='STOP_CAMERA_LIDAR'):
                return False
        stationary_samples=[]
        for r in IDS:
            started=time.monotonic()
            c=run.fleet.context(r)
            flags=getattr(c,'_cooperative_observation_flags',None)
            previous=getattr(flags,'guard_check',False)
            if reassessment is not None and flags is not None:flags.guard_check=True
            try:
                if reassessment is None:
                    zero=run.fleet.certify_zero(r)
                else:
                    remaining=min(terminal_deadline,reassessment['mission_deadline_monotonic'])-time.monotonic()
                    if remaining<=0:return False
                    zero=run.fleet.certify_zero(r,timeout=remaining)
            finally:
                if flags is not None:flags.guard_check=previous
            stationary_samples.append((zero['guarded_controller'],time.monotonic()))
            if not run.stationary(zero,r,run.native_bindings.get(r)):return False
            if receipt is not None and r == run.leader:
                current_leader = _controller_fields(run.signal['verified_result']['stop_result']['stop_certificate'], stopped=True)
                if current_leader != leader_stop or any(zero['guarded_controller'].get(k) != leader_stop.get(k) for k in
                        ('controller_session','bridge_epoch','generation','sequence','last_operation',
                         'last_request_generation','last_request_sequence','last_request_issued_ns')):
                    return False
            if r==run.follower and any(zero['guarded_controller'].get(k)!=certificate.get(k)for k in
                    ('controller_session','bridge_epoch','generation','sequence','last_operation',
                     'last_request_generation','last_request_sequence','last_request_issued_ns')):return False
        decision=time.monotonic()
        if reassessment is not None:
            if (decision>=min(terminal_deadline,reassessment['mission_deadline_monotonic'])
                    or not run.motion_authorized(run.follower,'join')
                    or not run.current(run.leader) or not run.current(run.follower,'join')):return False
            if not partial and sensor_now is None and not 0<=last['source_age_at_receipt_bound_seconds']+decision-last['received_monotonic_seconds']<MAX_AGE:return False
        return all(finite(n.get('effective_age_seconds'))
            and 0<=n['effective_age_seconds']+decision-started<SOURCE_SAMPLE_SECONDS
            for n,started in stationary_samples)
    except (OSError,ValueError,TypeError,KeyError):return False


def homing_arrival_valid(result, run, child):
    # Partial completion is deliberately not an arrival certificate.
    return (result.get('state')in ('LEADER_REACHED','LEADER_VISUALLY_LOCATED')
        and homing_terminal_valid(result,run,child))


def visual_search_yaw_sample(context):
    """Only reuse the existing domain42 gyro cache for its own robot.

    That observer is not a domain43 Jackie heading source. Missing/invalid
    measurements never get filled using the requested angular velocity.
    """
    if getattr(context,'robot_id',None)!='mayday':return None
    try:return context._marvin_search_yaw_sample()
    except Exception:return None


def visual_search_progress(plan, coverage):
    if not plan or not plan.get('directional_visual_sweep'):return None
    measured=coverage.snapshot()if coverage is not None else{}
    return dict(turn_direction=plan['turn_direction'],completed_turns=plan['completed_turns'],
        uncertain_turns=plan.get('uncertain_turns',0),
        initial_direction=plan.get('initial_direction'),search_direction_basis=plan.get('search_direction_basis'),
        maximum_turns=plan['maximum_turns'],remaining_turns=plan['remaining_turns'],
        commanded_radians=plan['commanded_radians'],commanded_limit_radians=plan['maximum_turns']*abs(plan['angular_z']),
        measured_rotation_radians=measured.get('measured_radians')if measured.get('coverage_verified')else None,
        physical_coverage_verified=measured.get('coverage_verified',False),
        full_circle_verified=measured.get('full_circle_verified',False),
        orientation_evidence=measured,acoustic_role=('beacon_verified_direction_UNKNOWN'
            if plan.get('initial_direction')=='UNKNOWN'else'initial_direction_only'),
        rotation_limit_basis='finite_command_budget_not_assumed_physical_yaw')


def camera_reacquisition_stop_current(context, mission, run, proof, native):
    """Match existing verified STOP to this loop's already validated native read."""
    try:
        from robot_bridge.http_response import _controller_fields
        cert=_controller_fields(proof.get('stop_certificate'),stopped=True)
        keys=('controller_session','bridge_epoch','generation','sequence','last_operation',
            'last_request_generation','last_request_sequence','last_request_issued_ns')
        return bool(context.robot_id==run.follower and {run.follower,run.leader}==set(IDS)
            and supervised_search_freshness_scope(context,mission,run)
            and proof.get('ok')is True and proof.get('native_operation')=='STOP'
            and proof.get('robot_id')==run.follower and proof.get('child_mission_id')==mission.mission_id
            and proof.get('parent_mission_id')==run.parent.mission_id
            and cert['last_operation']==3 and all(native.get(k)==cert[k]for k in keys))
    except (AttributeError,KeyError,TypeError,ValueError):return False


def endpoint_alignment_request(frame, row, navigation, track, profile, turn_speed, *, now=None):
    """Existing zero-forward turn, aimed by the locked body, within 1 s.

    Registered ray geometry bounds body framing and current ID0 when present.
    Otherwise a bounded body turn permits fresh post-turn ID0 reacquisition.
    This is not range association or arrival evidence.
    """
    import cv2
    import numpy as np
    now=time.monotonic()if now is None else now
    def held(reason):return dict(action='HOLD',reason=reason)
    if not frame_current(frame,profile['follower_id'],now):return held('endpoint_camera_not_current')
    if navigation is None or not track.navigation_current(frame,navigation,now=now):return held('endpoint_leader_lock_unavailable')
    tag=row.get('marvin_apriltag')or{}
    tag_current=not(tag.get('valid')is not True or tag.get('marker_id')!=0 or tag.get('family')!='36h11'
            or tag.get('reason')!='apriltag_id0_decoded'
            or tag.get('source_frame_stamp_ns')!=frame['source_frame_stamp_ns']
            or tag.get('received_monotonic_seconds')!=frame['received_monotonic_seconds']
            or tag.get('image_sha256')!=hashlib.sha256(frame['frame'].data).hexdigest()
            or any(tag.get(k)!=frame.get(k)for k in('robot_id','domain_id','source_session','publisher_gid')))
    if navigation['decision']not in('TURN_LEFT','TURN_RIGHT'):
        return held('endpoint_already_aligned_association_unresolved'if tag_current else'endpoint_Marvin_ID0_reacquisition_required')
    model=profile['camera_lidar_arrival']['model'];K=np.array(model['camera_matrix']);dist=np.array(model['distortion_coefficients']);R=np.array(model['T_camera_optical_from_lidar'])[:3,:3]
    center=navigation['centroid'];uv=np.array([[[center['x'],center['y']]],[[frame['frame'].width/2,center['y']]]],dtype=float)
    rays=cv2.undistortPoints(uv,K,dist,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,100,1e-12)).reshape(-1,2)
    lidar=[R.T@np.array([*r,1.])for r in rays]
    yaw=(math.atan2(lidar[0][1],lidar[0][0])-math.atan2(lidar[1][1],lidar[1][0])+math.pi)%(2*math.pi)-math.pi
    angular_z=turn_speed if navigation['decision']=='TURN_LEFT'else-turn_speed
    if not finite(yaw)or yaw*angular_z<=0:return held('endpoint_visual_bearing_geometry_disagrees')
    duration=min(1.,abs(yaw)/abs(angular_z));angle=angular_z*duration
    rot=np.array([[math.cos(angle),math.sin(angle),0.],[-math.sin(angle),math.cos(angle),0.],[0.,0.,1.]])
    transformed=R@rot@R.T
    boxes=[navigation['bbox']]+([tag.get('bbox')or{}]if tag_current else[]);predicted=[]
    margin=profile['camera_lidar_arrival']['reflector_arrival']['terminal_alignment']['minimum_image_border_pixels']
    for box in boxes:
        if not all(k in box for k in('x1','x2','y1','y2')):return held('endpoint_visual_extent_unavailable')
        points=np.array([[[x,y]]for x in(box['x1'],box['x2'])for y in(box['y1'],box['y2'])],dtype=float)
        rays=cv2.undistortPoints(points,K,dist,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,100,1e-12)).reshape(-1,2)
        directions=np.array([transformed@np.array([*r,1.])for r in rays])
        if any(q[2]<=0 for q in directions):return held('endpoint_turn_would_lose_visual_guidance')
        projected=cv2.projectPoints(directions,np.zeros(3),np.zeros(3),K,dist)[0].reshape(-1,2)
        if any(not(margin<=x<640-margin and margin<=y<480-margin)for x,y in projected):
            return held('endpoint_turn_would_lose_visual_guidance')
        predicted.append(projected.tolist())
    return dict(action=navigation['decision'],reason='endpoint_visual_alignment_with_forward_hold',
        linear_x=0.,angular_z=angular_z,duration=duration,source_frame_stamp_ns=frame['source_frame_stamp_ns'],
        Marvin_framing='predicted_preserved'if tag_current else'fresh_post_turn_reacquisition_required',
        source_image_sha256=navigation['source_image_sha256'],predicted_body_and_tag_extents=predicted)


def run_homing_child(context, mission, run, lease, *, reader=None, track=None, profile=None):
    """Bounded visual following via the existing native /motion interface.

    Recorded body features supply role-scoped visual identity. Three stable
    aligned image-scale observations can support a short supervised step.
    Unknown proximity completes audio-to-visual finding without forward travel.
    """
    from cooperative_operator_arrival import checkpoint, OperatorArrivalComplete
    run.operator_arrival_thread=threading.get_ident()
    class _FollowerObservationPause(Exception):
        pass
    from collections import deque
    from cooperative_arrival_evidence import retain as retain_arrival_evidence
    native_arrival_frames=deque(maxlen=3)
    tracking_snapshots=deque(maxlen=3)
    from cooperative_arrival_evidence import prepare_association_writer,native_outcome
    prepare_association_writer()
    terminal_native_frames=deque(maxlen=3)
    def retain_evaluation(decision, proof=None, *, evaluated=None):
        # Retain final/held/refused evaluations, never start diagnostic work
        # immediately ahead of an ordinary motion dispatch.
        if decision in ('APPROACH','WAIT_FOR_VISUAL_CONSENSUS'):
            return getattr(run,'arrival_evidence',None)
        # Missing scan samples need not evict the original images belonging to
        # the three qualified terminal pairs. Bytes remain private and bounded.
        frames={(v['source_frame_stamp_ns'],v['source_session'],v['publisher_gid']):v
            for v in list(native_arrival_frames)+list(terminal_native_frames)}
        return retain_arrival_evidence(run,mission,list(frames.values()),arrivals or ([last]if last else []),
            profile,decision,proof if proof is not None else stationary_stop,evaluated=evaluated)
    actions=0;dispatch_attempts=0;last=None;search_plan=None;search_coverage=None
    stationary_stop=None;camera_retry=None;camera_retry_history=[];camera_retry_dropped=0
    provisional_acquiring=False;stationary_visual_used=False
    status_retry=None
    recovery_generation=run.recovery_generation
    cycle = None
    action_timing = []
    def tracking_snapshot():
        try:
            tracking_snapshots.append(dict(frame=last_frame,raw=dict(last),effective=dict(last),
                tracker=getattr(track,'diagnostic',None),body_corroboration={},
                evaluated_monotonic=time.monotonic(),recorded_wall_time_ns=time.time_ns(),freshness_limit_seconds=camera_limit,
                follower_state=run.robot_states.get(run.follower)))
        except Exception:pass
    retained_tracking_snapshot=None;retained_tracking_reference=None
    first_range_hold_reference=None
    def retain_tracking(decision, next_action=None, outcome=None, stop=None):
        nonlocal retained_tracking_snapshot,retained_tracking_reference
        # Called after native return/STOP or while stationary, never within heartbeat/dispatch.
        try:
            if not tracking_snapshots:return None
            if decision.startswith('REFUSED:') and tracking_snapshots[-1]is retained_tracking_snapshot:
                return retained_tracking_reference  # Do not evict the same failed pulse's queued images.
            from cooperative_arrival_evidence import retain_association
            reference=retain_association(dict(kind='follower_tracking',parent_mission_id=run.parent.mission_id,
                follower_mission_id=mission.mission_id,robot_id=run.follower,leader_id=run.leader,
                snapshots=tuple(tracking_snapshots),profile=profile,
                evaluated_monotonic=time.monotonic(),decision=decision,next_action=next_action,
                native_outcome=native_outcome(outcome),stop_reference=native_outcome(stop),
                first_range_hold_evidence=first_range_hold_reference))
            if isinstance(reference,dict)and reference.get('status')=='queued':
                retained_tracking_snapshot=tracking_snapshots[-1];retained_tracking_reference=reference
            return reference
        except Exception:return None
    def new_cycle(started):
        return dict(started_monotonic=started, camera_reads=0, camera_fetch_s=0.,
                    camera_validation_s=0., tracker_s=0., consensus_s=0.,
                    status_identity_authority_s=0., parallel_status_s=0., camera_status_overlap_s=0.,
                    ownership_live_motion_s=0.)
    def camera_retry_evidence():
        return dict(maximum_additional_reads=STATIONARY_CAMERA_REACQUISITION_READS,
            history=copy.deepcopy(camera_retry_history),history_dropped=camera_retry_dropped)
    def begin_camera_retry(reason,evidence,stamp,*,visual_qualification=False):
        nonlocal camera_retry,camera_retry_dropped
        camera_retry=dict(initial_failure=reason,initial_evidence=copy.deepcopy(evidence),
            additional_reads=0,source_stamp_floor=max(stamp,track.last_stamp or 0),completed=False)
        if visual_qualification:camera_retry['visual_qualification']=True
        camera_retry_history.append(camera_retry)
        if len(camera_retry_history)>8:
            camera_retry_history.pop(1);camera_retry_dropped+=1
    def native_observation_refusal(guard):
        predicate=guard.get('failed_predicate','')
        observation_refusal=False
        for item in (guard.get('robots') or {}).values():
            rejected=item.get('rejected_response') or {}
            unavailable=(item.get('native') or {})
            observation_refusal=observation_refusal or (
                rejected.get('response_timed_out') is True
                or (predicate.endswith('.identity.native.available')
                    and unavailable.get('available') is False
                    and set(unavailable)<={'available','protocol_version','effective_age_seconds'}
                    and unavailable.get('protocol_version',1)==1)
                or (item.get('observation') or{}).get('failed_predicate') in
                    ('native_unavailable','native_not_advancing','source_sample_expired','request_deadline_exceeded')
                or (rejected.get('observation') or{}).get('failed_predicate') in
                    ('native_unavailable','native_not_advancing','source_sample_expired','request_deadline_exceeded'))
        return (observation_refusal
            or predicate in tuple(robot+'.identity.status_observation.source_sample_expired' for robot in IDS))
    def operator_finished(accepted):
        result=copy.deepcopy(accepted)
        result.update(actions_executed=actions,dispatch_attempts=dispatch_attempts,
            completed_forward_actions=completed_forward_actions,leader_visual=copy.deepcopy(last),
            first_range_hold_evidence=first_range_hold_reference,
            visual_search=visual_search_progress(search_plan,search_coverage),last_movement=copy.deepcopy(run.angular_result))
        run.homing_ready=False
        return result
    def failed(reason, **evidence):
        try:checkpoint(run)
        except OperatorArrivalComplete as accepted:return operator_finished(accepted.result)
        from cooperative_find_marvin import transient_observation_failure
        guard=evidence.get('guard_refusal') or {}
        predicate=guard.get('failed_predicate','')
        recoverable=(transient_observation_failure(ValueError(reason)) or native_observation_refusal(guard)
            or predicate in ('entry.motion_authorization','final.motion_authorization'))
        if recoverable and run.current(run.follower,'join'):
            raise _FollowerObservationPause(predicate if native_observation_refusal(guard) and predicate else reason)
        try:record_association(last,forced_reset_reason='REFUSED:'+reason)
        except Exception:pass
        run.homing_ready=False
        evidence['tracking_evidence']=retain_tracking('REFUSED:'+reason,outcome=run.angular_result,stop=stationary_stop)
        if native_arrival_frames:
            retain_evaluation('REFUSED:'+reason)
        evidence.setdefault('arrival_evidence',getattr(run,'arrival_evidence',None))
        evidence.setdefault('first_range_hold_evidence',first_range_hold_reference)
        evidence.setdefault('actions_executed',actions)
        evidence.setdefault('dispatch_attempts',dispatch_attempts)
        evidence.setdefault('leader_visual',copy.deepcopy(last))
        evidence.setdefault('last_movement',copy.deepcopy(run.angular_result))
        evidence.setdefault('visual_search',visual_search_progress(search_plan,search_coverage))
        evidence.setdefault('camera_reacquisition',camera_retry_evidence())
        if status_retry is not None:
            evidence['stationary_status_retry']=copy.deepcopy(status_retry)
        if cycle is not None:
            evidence['approach_timing'] = dict(actions=action_timing, final_cycle=cycle)
        return dict(ok=False,completed=True,state='JOIN_BLOCKED',reason=reason,
            robot_id=run.follower,leader_id=run.leader,mission_id=mission.mission_id,
            parent_mission_id=run.parent.mission_id,**evidence)
    try:
        profile=(homing_profile(run.follower,run.leader,primary_arrival=True)if supervised_proximity_scope(run,mission)
            else profile or homing_profile(run.follower,run.leader))
        reader=reader or LeaderCamera(run.follower)
        track=track or homing_leader_track(context,mission,run)
        range_adapter=None;tag_detector=None;destination_tag=None
        if profile.get('primary_arrival') or supervised_proximity_scope(run,mission):
            from marvin_apriltag import AprilTagDetector
            tag_detector=AprilTagDetector(calibration=getattr(context.behavior_manager,'marvin_apriltag_calibration',{}))
            if supervised_proximity_scope(run,mission):
                destination_tag=FollowerDestinationTag(run.follower,tag_detector)
        if profile.get('camera_lidar_arrival'):
            from cooperative_camera_lidar import HousingRange
            range_adapter=HousingRange(profile['camera_lidar_arrival'],proximity_only=profile.get('primary_arrival')=='CAMERA_CONFIRMED_LIDAR_PROXIMITY')
            from cooperative_arrival_evidence import prepare_association_writer
            prepare_association_writer()
    except (OSError,ValueError,TypeError,KeyError)as exc:return failed(str(exc))
    movement_limit,forward_cutoff=homing_movement_limits(run,mission)
    admitted=getattr(run.parent,'_marvin_apriltag_admitted_monotonic_seconds',time.monotonic())
    deadline=min(time.monotonic()+context.MARVIN_APRILTAG_APPROACH_TIMEOUT_SECONDS,admitted+context.MARVIN_APRILTAG_MISSION_TIMEOUT_SECONDS)
    run.operator_arrival_deadline=deadline
    arrivals=[];last=None;actions=0;audio_uses=0;frame_floor=None;last_received=None
    completed_forward_actions=0;last_completed_approach=None
    body_proximity_hold=False
    native_snapshots={};native_observations=None;search_plan=None;last_frame=None;first_pre_transport_refusal=None
    terminal_window=[];terminal_hold_scope=None;terminal_alignment_used=False
    near_approach_pending=None
    test=getattr(mission,'cooperative_orientation_only',False)is True
    test_camera_reads=0
    three_observation_approach = isinstance(track, JackieLowerHalfYellowTrack)
    navigation=None
    navigation_identity_detector=None
    body_identity_required=(not test and isinstance(track,JackieLowerHalfYellowTrack)
        and (profile.get('primary_arrival')or run.follower=='mayday'))
    if isinstance(track,JackieLowerHalfYellowTrack):
        track.navigation_identity_detector=navigation_identity_detector
        track.destination_tag=destination_tag
        if destination_tag is not None:destination_tag.scene_scope=follower_destination_scene(run,mission)
    def current(diagnostics=None, *, supervised_search=False, stationary_retry=None):
        checkpoint(run)
        native_snapshots.clear()
        if not time.monotonic()<deadline:
            if diagnostics is not None:
                _homing_guard_refusal(diagnostics,'mission.deadline_not_expired',context,mission,run,{},{},{},{})
            return False
        options = dict(snapshots=native_snapshots, status_observations=native_observations)
        if diagnostics is not None:
            options['diagnostics'] = diagnostics
        if supervised_search:
            options['supervised_search'] = True
        if stationary_retry is not None:
            options['stationary_retry'] = stationary_retry
        if cycle is None:
            return homing_native_current(context, mission, run, lease, **options)
        started = time.monotonic()
        try:
            return homing_native_current(context, mission, run, lease, timing=cycle, **options)
        finally:
            cycle['status_identity_authority_s'] += time.monotonic() - started
    def approach_decision():
        nonlocal body_proximity_hold
        shared=isinstance(track,JackieLowerHalfYellowTrack)and supervised_search_freshness_scope(context,mission,run)
        if shared and run.follower=='mayday' and not profile.get('primary_arrival'):
            cues=[visual_scale_cue(row,profile)for row in arrivals]
            if any(cue is not None and cue['relative_scale']>=profile['visual_approach']['stop_reference_scale_ratio']for cue in cues):
                body_proximity_hold=True
            elif body_proximity_hold and visual_approach_decision(arrivals,profile)=='APPROACH':
                body_proximity_hold=False  # Original three fresh, consistent far cues.
        return forward_approach_decision(arrivals,profile,shared_tracking=shared,proximity_hold=body_proximity_hold)
    def update_visual_proximity(row):
        nonlocal body_proximity_hold
        near=follower_navigation_proximity(row,profile)
        if near is not False:
            # A visual hint (or unavailable size cue) shortens an otherwise
            # qualified visual approach; it is not a cylinder-admission gate.
            body_proximity_hold=True
        elif body_proximity_hold and follower_distant_visual_consensus(identity_window,profile):
            body_proximity_hold=False
    association_pending=None;terminal_diagnostic={};identity_window=[]
    sensor_qualified_at=None
    def attach_range(frame,row):
        nonlocal association_pending,identity_window,near_approach_pending
        if range_adapter is None:return row
        association_pending=None;scan=None;diagnostic_scans=()
        from cooperative_camera_lidar import native_scope
        if navigation is not None and track.navigation_current(frame,navigation):
            row['reflector_target_lock']=copy.deepcopy(navigation)
        signal=run.signal or {}
        verified=signal.get('verified_result') or {}
        scope=native_scope(stationary_stop,run,mission)
        if (signal.get('state')=='MARVIN_FOUND'and signal.get('leader_robot_id')==run.leader
                and verified.get('safe_approach_complete')is True
                and run.current(run.leader)and run.current(run.follower,'join')):
            worker=getattr(context,'lidar_worker',None)
            if worker is not None and hasattr(worker,'arrival_observation_for_frame'):
                scan=worker.arrival_observation_for_frame(frame,expected_session=worker.session,not_before_monotonic=last_received)
            else:
                scan=(worker.arrival_observation(expected_session=worker.session)
                    if worker is not None and hasattr(worker,'arrival_observation')else None)
            if scan is not None and last_received is not None and scan['received_monotonic_seconds']-scan['age_at_receipt_seconds']<=last_received:
                scan=None  # A pre-movement sample cannot earn the new STOP scope.
            evidence=range_adapter.observe(frame,row,scan,scope)
            try:
                if worker is not None and hasattr(worker,'arrival_diagnostic_observations'):
                    diagnostic_scans=worker.arrival_diagnostic_observations(expected_session=worker.session)
                association_pending=dict(frame=frame,selected_scan=scan,scan_candidates=diagnostic_scans,
                    reason=range_adapter.last_reason,evaluated_monotonic=time.monotonic(),
                    diagnostics=dict(range_adapter.diagnostics,
                        reflector=dict(range_adapter.reflector.diagnostics)if range_adapter.reflector is not None else {}))
            except Exception:pass
            if evidence is not None:
                row['camera_lidar']=evidence
            if tag_detector is not None and (range_adapter.hold or near_approach_pending is not None
                    or evidence is not None and evidence.get('at_boundary')is True):
                # Same-image ID0 also bounds a held endpoint's visual turn;
                # missing reflector pixels do not prevent this observation.
                tag=tag_detector.detect(frame['frame'])
                row['marvin_apriltag']=dict(tag,
                    **{k:frame[k]for k in ('robot_id','domain_id','hostname','source_session','publisher_gid')},
                    image_sha256=hashlib.sha256(frame['frame'].data).hexdigest())
        # Snapshot the same verified provenance the live row carries. The
        # three-frame window must not lose robot/source identity before the
        # final same-session range/STOP check consumes it.
        for key in ('robot_id','domain_id','hostname','lidar_publishers_count','lidar_publisher_gid'):
            if key in frame:row[key]=frame[key]
        if near_approach_pending is not None and row.get('camera_lidar'):
            from cooperative_camera_lidar import proximity_range_decision
            if proximity_range_decision([row],profile['camera_lidar_arrival'],scope=scope,
                    now=time.monotonic()) in ('APPROACH','STOP_CAMERA_LIDAR'):
                # Only a new, current associated measurement resolves the
                # post-pulse uncertainty. A genuine boundary hold stays latched.
                near_approach_pending=None
        row['camera_lidar_reassessment_hold']=near_approach_pending is not None
        if near_approach_pending is not None:
            row['camera_lidar_reassessment']=copy.deepcopy(near_approach_pending)
        if profile.get('primary_arrival'):
            if (row.get('state')not in('ACQUIRING','TRACKING') or not row.get('visual_streak_source_stamp_ns')):
                identity_window=[]
            else:
                if identity_window and(row['visual_streak_source_stamp_ns']!=identity_window[-1].get('visual_streak_source_stamp_ns')
                        or row['source_frame_stamp_ns']<=identity_window[-1]['source_frame_stamp_ns']):identity_window=[]
                identity_window=(identity_window+[copy.deepcopy(row)])[-3:]
        row['camera_lidar_hold']=range_adapter.hold
        row['camera_lidar_association_status']=range_adapter.last_reason
        if track.aligned_observations and track.aligned_observations[-1]['source_frame_stamp_ns']==row.get('source_frame_stamp_ns'):
            track.aligned_observations[-1]=copy.deepcopy(row)
        if track.last is not None:track.last=(track.last[0],copy.deepcopy(row))
        return row
    def _terminal_check(row):
        nonlocal terminal_window,terminal_hold_scope,sensor_qualified_at
        option=profile.get('camera_lidar_arrival')
        terminal_diagnostic.update(reset_reason=None)
        if profile.get('primary_arrival'):
            from cooperative_camera_lidar import native_scope,proximity_decision
            scope=native_scope(stationary_stop,run,mission)
            if terminal_hold_scope is not None and scope!=terminal_hold_scope:
                terminal_window=[];terminal_hold_scope=None;sensor_qualified_at=None
                terminal_diagnostic['reset_reason']='STOP_scope_changed'
            proof=row.get('camera_lidar')or{}
            if (scope and proof.get('scope')==scope and proof.get('arrival_method')=='camera_confirmed_lidar_proximity'
                    and proof.get('at_boundary')is True):terminal_hold_scope=copy.deepcopy(scope)
            update_visual_proximity(row)
            if terminal_hold_scope is None:
                # Missing cylinder association never vetoes a qualified visual
                # action. Genuine range holds and final qualification below
                # retain their independent STOP/evidence requirements.
                return None
            qualified=time.monotonic()
            result=proximity_decision([row],option,scope=scope,now=qualified)
            # Geometry validation can take longer than the original pixel-only
            # consumer. Record actual qualification, not its entry time, and
            # reject a pair that expires while that validation executes.
            qualified=time.monotonic()
            if result=='STOP_CAMERA_LIDAR':
                from lidar_perception import MAXIMUM_EFFECTIVE_AGE_SECONDS
                if (not frame_current(last_frame,run.follower,qualified)
                        or not 0<=proof['scan_age_at_receipt']+qualified-proof['scan_receipt_monotonic']<=MAXIMUM_EFFECTIVE_AGE_SECONDS):
                    result=None;terminal_diagnostic['reset_reason']='endpoint_pair_expired_during_validation'
            terminal_diagnostic['arrival_evaluated_monotonic']=qualified
            terminal_window=[copy.deepcopy(row)]
            if result=='STOP_CAMERA_LIDAR':sensor_qualified_at=qualified
            # A missing final pair remains stationary verification under the
            # original deadline, not a successful transport-recovery cycle.
            return 'STOP_CAMERA_LIDAR'if result=='STOP_CAMERA_LIDAR'else'WAIT_FOR_VISUAL_CONSENSUS'
        if not option or not(option.get('reflector_arrival')or{}).get('terminal_alignment',{}).get('enabled'):return None
        from cooperative_camera_lidar import native_scope,reflector_terminal_pose,terminal_decision
        scope=native_scope(stationary_stop,run,mission)
        if terminal_hold_scope is not None and scope!=terminal_hold_scope:
            terminal_window=[];terminal_hold_scope=None
            terminal_diagnostic['reset_reason']='STOP_scope_changed'
        proof=row.get('camera_lidar')or{}
        if scope and proof.get('scope')==scope and reflector_terminal_pose(row,option,stopping_hold=True):
            terminal_hold_scope=copy.deepcopy(scope)
            if terminal_window and (row['source_frame_stamp_ns']<=terminal_window[-1]['source_frame_stamp_ns']
                    or row['persistent_frames']<=terminal_window[-1]['persistent_frames']
                    or row.get('visual_streak_source_stamp_ns')!=terminal_window[-1].get('visual_streak_source_stamp_ns')):
                terminal_window=[];terminal_diagnostic['reset_reason']='nonadvancing_source_or_changed_visual_streak'
            if reflector_terminal_pose(row,option):
                terminal_window=(terminal_window+[copy.deepcopy(row)])[-3:]
                terminal_diagnostic['pair_result']='qualified_pair_appended'
            else:
                terminal_window=[];terminal_diagnostic['reset_reason']='terminal_pose_or_range_band_unqualified'
        elif terminal_hold_scope is not None:
            # A missing range sample earns no observation and no renewed clock.
            # Keep prior qualified pairs only inside the SAME proven visual lock.
            if (not terminal_window or row.get('state')!='TRACKING' or row.get('role_identity_confirmed')is not True
                    or row.get('visual_streak_source_stamp_ns')!=terminal_window[-1].get('visual_streak_source_stamp_ns')
                    or row.get('persistent_frames',0)<=terminal_window[-1].get('persistent_frames',0)):
                terminal_window=[];terminal_diagnostic['reset_reason']='visual_identity_or_streak_lost'
            else:terminal_diagnostic['pair_result']='unavailable_pair_window_preserved'
        if terminal_hold_scope is None:
            if terminal_diagnostic['reset_reason']is None:terminal_diagnostic['reset_reason']='no_qualified_association_hold'
            terminal_native_frames.clear();return None
        available={v['source_frame_stamp_ns']:v for v in terminal_native_frames}
        if last_frame is not None:available[last_frame['source_frame_stamp_ns']]=last_frame
        terminal_native_frames.clear()
        terminal_native_frames.extend(available[r['source_frame_stamp_ns']]for r in terminal_window
            if r['source_frame_stamp_ns']in available)
        result=terminal_decision(terminal_window,option,scope=scope)
        return result if result=='STOP_CAMERA_LIDAR'else'WAIT_FOR_VISUAL_CONSENSUS'

    def record_association(row, *, result=None, forced_reset_reason=None):
        nonlocal association_pending,first_range_hold_reference
        # Diagnostic references only: original bytes/scan samples are immutable.
        # No decode/hash/projection/deep-copy/filesystem or HTTP in this path.
        try:
            pending=association_pending
            if pending is not None and pending['frame'].get('source_frame_stamp_ns')==row.get('source_frame_stamp_ns',pending['frame']['source_frame_stamp_ns']):
                from cooperative_arrival_evidence import retain_association
                association_pending=None
                if forced_reset_reason:terminal_diagnostic['reset_reason']=forced_reset_reason
                medians=tuple((r.get('camera_lidar')or{}).get('median_range_m')for r in terminal_window)
                medians=tuple(m for m in medians if finite(m))
                payload=dict(pending,row=dict(row),profile=profile,
                    parent_mission_id=run.parent.mission_id,follower_mission_id=mission.mission_id,
                    stop_reference=stationary_stop,
                    progress=dict(terminal_diagnostic,
                        qualified_pair_count=(int(bool(row.get('camera_lidar')))if profile.get('primary_arrival')else len(terminal_window)),
                        visual_observation_count=len(identity_window),
                        associated_cluster_medians=[r['median_range_m']for r in(row.get('camera_lidar')or{}).get('associated_runs',[])],
                        three_medians=()if profile.get('primary_arrival')else medians,
                        median_spread_m=None if profile.get('primary_arrival')else max(medians)-min(medians)if medians else None,
                        terminal_decision=result,terminal_hold=terminal_hold_scope is not None,
                        visual_streak=row.get('visual_streak_source_stamp_ns'),
                        visual_count=row.get('persistent_frames'),
                        final_evaluation_link='same parent/follower and sensor stamps in final arrival metadata'))
                proof=row.get('camera_lidar')or{}
                if (first_range_hold_reference is None and profile.get('primary_arrival')
                        and row.get('camera_lidar_hold')is True and proof.get('at_boundary')is True):
                    # Pin the first actual associated pair, including its own
                    # tag and STOP scope; later stationary ring rollover cannot
                    # replace it. The existing worker does all persistence and
                    # diagnostic predicate evaluation, outside ACK/HTTP paths.
                    first_range_hold_reference=retain_association(dict(payload,kind='first_range_hold',
                        continuation_snapshot=dict(native_status=native_outcome(native_snapshots.get(run.follower)),
                            scoped_STOP_current=camera_reacquisition_stop_current(context,mission,run,stationary_stop,native_snapshots.get(run.follower)or{}),
                            child_authority_current=run.current(run.follower,'join')),
                        arrival_evaluated_monotonic=terminal_diagnostic.get('arrival_evaluated_monotonic',time.monotonic())))
                    run.first_range_hold_evidence=first_range_hold_reference
                payload['first_range_hold_evidence']=first_range_hold_reference
                retain_association(payload)
        except Exception as exc:
            if (first_range_hold_reference is None and row and row.get('camera_lidar_hold')is True
                    and (row.get('camera_lidar')or{}).get('at_boundary')is True):
                first_range_hold_reference=dict(status='unavailable',error=type(exc).__name__,authoritative=False)
                run.first_range_hold_evidence=first_range_hold_reference

    def terminal_check(row):
        terminal_diagnostic.clear()
        result=_terminal_check(row)
        record_association(row,result=result)
        return result

    def finished(decision,proof):
        # The fresh joint sensor decision precedes STOP/result processing. Keep
        # its real qualification point; this is completion evidence, not renewed
        # steering freshness. Native STOP/authority are still verified currently.
        qualified_at = (sensor_qualified_at if decision=='STOP_VISUAL_PROXIMITY'
            and profile.get('primary_arrival') and sensor_qualified_at is not None else time.monotonic())
        retain_evaluation(decision,proof,evaluated=qualified_at)
        run.homing_ready=False
        near=decision=='STOP_VISUAL_PROXIMITY'
        from cooperative_camera_lidar import native_scope
        terminal_scope=native_scope(proof,run,mission)if terminal_alignment_used else None
        view=qualified_arrival_view(arrivals,profile,terminal_scope=terminal_scope,now=qualified_at)if near and(profile.get('approved_stopping_view')or profile.get('primary_arrival'))else None
        reference=(profile.get('camera_lidar_arrival')if view=='camera_lidar'else
            profile.get('approved_rear_stopping_view')if view=='rear'else profile.get('approved_stopping_view'))
        range_proof=(arrivals[-1].get('camera_lidar')or{})if view=='camera_lidar'else{}
        if range_proof.get('arrival_method')in('reflector_assembly','camera_confirmed_lidar_proximity'):
            reference=profile['camera_lidar_arrival']['reflector_arrival']
        result=dict(ok=True,completed=True,state='LEADER_REACHED'if near else'LEADER_VISUALLY_LOCATED',
            completion_kind='camera_lidar'if view=='camera_lidar'else'visual_proximity'if near else'audio_to_visual',
            visual_proximity_met=near,visual_stop_cue_met=decision=='STOP_VISUAL_PROXIMITY',
            completed_forward_actions=completed_forward_actions,
            last_completed_approach=copy.deepcopy(last_completed_approach),
            camera_reacquisition=camera_retry_evidence(),
            **({'stationary_status_retry': copy.deepcopy(status_retry)} if status_retry is not None else {}),
            **({'approach_timing': dict(actions=action_timing, final_cycle=cycle)} if cycle is not None else {}),
            completion_limitation=None if near else'visual_proximity_unverified',
            follower_state='ARRIVED'if near else'ALIGNED',
            arrival_view=view,
            arrival_basis='operator_approved_installed_reflector_endpoint'if profile.get('primary_arrival')else(reference or{}).get('basis','recorded_body_apparent_size'),
            arrival_reference_sha256=(reference or{}).get('reference_sha256'),
            metric_distance_verified=view=='camera_lidar',
            camera_lidar_method=range_proof.get('arrival_method','housing')if view=='camera_lidar'else None,
            terminal_alignment_mode=('camera_confirmed_lidar_proximity'if profile.get('primary_arrival')else'reflector_stationary')if terminal_alignment_used and near else None,
            reflector_component_ranges_m={name:part['median_range_m']for name,part in range_proof.get('reflector_components',{}).items()},
            associated_cluster_medians_m=[r['median_range_m']for r in range_proof.get('associated_runs',[])],
            arrival_source=profile.get('primary_arrival','CAMERA_LIDAR')if view=='camera_lidar'else view,
            arrival_qualification=profile.get('primary_arrival_evidence')if near and view=='camera_lidar'else None,
            sensor_verified=bool(near and view=='camera_lidar'),
            sensor_qualified_monotonic_seconds=qualified_at if near and view=='camera_lidar'else None,
            target_surface_range_m=(arrivals[-1].get('camera_lidar')or{}).get('median_range_m')if view=='camera_lidar'else None,
            robot_id=run.follower,leader_id=run.leader,mission_id=mission.mission_id,
            parent_mission_id=mission.parent_mission_id,arrival_frames=arrivals,
            stop_result=proof,leader_visual=last,actions_executed=actions,dispatch_attempts=dispatch_attempts,
            movement_allowance=movement_limit,arrival_evidence=getattr(run,'arrival_evidence',None),
            first_range_hold_evidence=first_range_hold_reference,
            visual_search=visual_search_progress(search_plan,search_coverage),
            homing_policy_sha256=hashlib.sha256(json.dumps(profile,sort_keys=True,allow_nan=False).encode()).hexdigest())
        if near and profile.get('primary_arrival') and view == 'camera_lidar':
            _retain_sensor_arrival(result, run, mission, qualified_at)
        return result
    def reassess_motion_limit():
        """One stationary pass; no path from here returns to motion dispatch."""
        nonlocal last,last_frame,arrivals,terminal_alignment_used
        started=time.monotonic()
        read_deadline=min(deadline,started+context.robot_client.timeout)
        end=min(deadline,started+2*context.robot_client.timeout)
        evidence=dict(attempted=True,actions_before=actions,actions_after=actions,
            movement_allowance=movement_limit,forward_cutoff=forward_cutoff,
            motion_commands_sent=0,maximum_reads=1+STATIONARY_CAMERA_REACQUISITION_READS,
            camera_reads=0,observations=[],started_monotonic=started,
            read_deadline_monotonic=read_deadline,verification_deadline_monotonic=end,
            mission_deadline_monotonic=deadline)
        records=dict(run.nonmotion_stops)
        def blocked(reason,guard=None):
            run.homing_ready=False
            return dict(ok=False,completed=True,state='JOIN_BLOCKED',reason=reason,
                robot_id=run.follower,leader_id=run.leader,mission_id=mission.mission_id,
                parent_mission_id=run.parent.mission_id,actions_executed=actions,
                completed_forward_actions=completed_forward_actions,stop_result=stationary_stop,
                final_reassessment=evidence,guard_refusal=guard,
                leader_visual=copy.deepcopy(last),visual_search=visual_search_progress(search_plan,search_coverage))
        def stopped():
            guard={}
            if (stationary_stop is None or not all(r in records for r in IDS)
                    or not current(guard,stationary_retry=(records,end))
                    or not camera_reacquisition_stop_current(context,mission,run,stationary_stop,
                        native_snapshots.get(run.follower)or{})):
                evidence['guard_refusal']=guard
                return False
            return True
        if not stopped():return blocked('follower_terminal_reassessment_STOP_or_authority_unverified',evidence.get('guard_refusal'))
        floor=max(frame_floor or 0,track.last_stamp or 0)
        track.clear('MOTION_LIMIT_STATIONARY_REASSESSMENT')
        arrivals=[];last=None;last_frame=None
        decision='WAIT_FOR_VISUAL_CONSENSUS';range_pending=False
        for _ in range(evidence['maximum_reads']):
            remaining=read_deadline-time.monotonic()
            if remaining<=0:
                evidence['observation_failure']='stationary_reassessment_read_deadline'
                break
            if not stopped():return blocked('follower_terminal_reassessment_STOP_or_authority_unverified',evidence.get('guard_refusal'))
            remaining=read_deadline-time.monotonic()
            if remaining<=0:
                evidence['observation_failure']='stationary_reassessment_read_deadline'
                break
            evidence['camera_reads']+=1
            try:
                frame=reader.read(timeout_seconds=min(2.,remaining))
                if not frame_current(frame,run.follower,time.monotonic()):
                    received=frame.get('received_monotonic_seconds')
                    if not finite(received) or not frame_current(frame,run.follower,received):
                        return blocked('follower_terminal_camera_identity_or_evidence_invalid')
                    raise LeaderCameraEvidenceError('leader_camera_stale',{})
                stamp=frame['source_frame_stamp_ns']
                if (stamp<=floor or (last_received is not None and
                        frame['received_monotonic_seconds']-frame['source_age_at_receipt_bound_seconds']<=last_received)):
                    evidence['observation_failure']='stationary_reassessment_source_not_advancing_or_not_post_STOP'
                    track.clear('MOTION_LIMIT_REQUIRES_NEW_POST_STOP_FRAMES');arrivals=[]
                    continue
                floor=stamp
                native_arrival_frames.append(frame)
                last=attach_range(frame,track.observe(frame));last_frame=frame
                evidence['observations'].append(copy.deepcopy(last))
                run.visual_result=copy.deepcopy(last)
                terminal=terminal_check(last)
                if terminal is not None:
                    arrivals=copy.deepcopy(terminal_window)
                    decision='STOP_VISUAL_PROXIMITY'if terminal=='STOP_CAMERA_LIDAR'else'WAIT_FOR_VISUAL_CONSENSUS'
                    range_pending=terminal=='STOP_CAMERA_LIDAR'
                    if range_pending:terminal_alignment_used=True;break
                    continue
                arrivals=copy.deepcopy(track.aligned_observations)
                decision=visual_approach_decision(arrivals,profile)
                range_pending=qualified_arrival_view(arrivals,profile)=='camera_lidar'
                retain_evaluation(decision)
                if (last.get('acquired')is True and last.get('role_identity_confirmed')is True
                        and last.get('leader_id')==run.leader and last.get('decision')=='ALIGNED'
                        and decision=='STOP_VISUAL_PROXIMITY'):break
            except Exception as exc:
                from cooperative_find_marvin import transient_observation_failure
                if not transient_observation_failure(exc):
                    return blocked('follower_terminal_camera:'+str(exc))
                evidence['observation_failure']=str(exc)
                track.clear('MOTION_LIMIT_CAMERA_REACQUISITION');arrivals=[];last=None;last_frame=None
        if not stopped():return blocked('follower_terminal_reassessment_STOP_or_authority_unverified',evidence.get('guard_refusal'))
        near=bool(decision=='STOP_VISUAL_PROXIMITY' and len(arrivals)==(1 if profile.get('primary_arrival')else 3)
            and last_frame is not None and (sensor_qualified_at is not None if profile.get('primary_arrival')
                else frame_current(last_frame,run.follower,time.monotonic())))
        if near and range_pending:
            from cooperative_camera_lidar import decision as ordinary_range_decision,terminal_decision,native_scope
            range_decision=terminal_decision if terminal_alignment_used else ordinary_range_decision
            if profile.get('primary_arrival'):
                from cooperative_camera_lidar import proximity_decision
                range_decision=proximity_decision
            scope=native_scope(stationary_stop,run,mission)
            near=bool(scope and range_decision(arrivals,profile['camera_lidar_arrival'],scope=scope,
                now=sensor_qualified_at if profile.get('primary_arrival')else None)=='STOP_CAMERA_LIDAR')
        evidence.update(completed_monotonic=time.monotonic(),approved_arrival_established=near,
            last_visual_decision=decision,stop_verified=True)
        result=finished('STOP_VISUAL_PROXIMITY'if near else'LOCATED_STOP',stationary_stop)
        result['final_reassessment']=evidence
        if not near:
            result.update(state='MOTION_LIMIT_REACHED',partial_completion=True,
                completion_kind='motion_limit_partial',follower_state='MOTION_LIMIT_REACHED',
                completion_limitation='approved_arrival_unverified',
                reason='Motion limit reached; approved arrival unverified.')
        return result
    def motion(x,z,*,camera_search=False,destination_alignment=False,combined_visual=False,endpoint_request=None,
               positioning=False,positioning_request=None):
        nonlocal actions,dispatch_attempts,frame_floor,last_received,search_plan,first_pre_transport_refusal
        nonlocal last,last_frame,near_approach_pending
        nonlocal completed_forward_actions,last_completed_approach,stationary_stop
        nonlocal cycle
        nonlocal provisional_acquiring,stationary_visual_used
        selected_follower_state=run.robot_states.get(run.follower)
        scoped_search=bool(camera_search and not x and abs(z)==search_turn_speed
            and supervised_search_freshness_scope(context,mission,run))
        visual_alignment=bool(not x and not camera_search and (combined_visual or destination_alignment or last and last.get('acquired')))
        camera_limit=SUPERVISED_COOPERATIVE_SEARCH_CAMERA_SECONDS if scoped_search else MAX_AGE
        guard_diagnostics={}
        guard_finished = None
        def guard():
            guard.decision=dict(guard_stage='follower_homing',reason='follower_native_or_authority_not_current',
                evaluation_monotonic_seconds=time.monotonic())
            if not current(guard_diagnostics,supervised_search=scoped_search):
                guard.decision['reason']=guard_diagnostics.get('failed_predicate','follower_native_or_authority_not_current')
                return False
            guard.decision.update(reason='follower_visual_or_audio_scope_not_current',
                evaluation_monotonic_seconds=time.monotonic())
            identity_now=time.monotonic()
            if identity_now+duration>deadline:
                guard.decision['reason']='follower_movement_does_not_fit_existing_deadline'
                return False
            if x>0 and (follower_forward_seconds(profile,last)<=0
                    or range_adapter is not None and (range_adapter.hold or near_approach_pending is not None)):
                guard.decision['reason']='follower_proximity_hold'
                return False
            if positioning:
                from cooperative_camera_lidar import native_scope
                fresh=follower_separation_command(profile,last)
                return bool(fresh==positioning_request and fresh is not None
                    and (last.get('camera_lidar')or{}).get('scope')==native_scope(stationary_stop,run,mission)
                    and frame_current(last_frame,run.follower,identity_now)
                    and track.navigation_current(last_frame,navigation,now=identity_now)
                    and camera_reacquisition_stop_current(context,mission,run,stationary_stop,
                        native_snapshots.get(run.follower)or{}))
            if combined_visual:
                if not frame_current(last_frame,run.follower,identity_now):
                    guard.decision['reason']='follower_camera_expired_before_dispatch'
                    return False
                if not track.navigation_current(last_frame,navigation,now=identity_now):return False
                if not camera_reacquisition_stop_current(context,mission,run,stationary_stop,
                        native_snapshots.get(run.follower)or{}):return False
                if endpoint_request is not None:
                    fresh=endpoint_alignment_request(last_frame,last,navigation,track,profile,turn_speed,now=identity_now)
                    if fresh!=endpoint_request:
                        guard.decision['reason']='endpoint_alignment_evidence_changed';return False
                return bool((x==FIND_MARVIN_FORWARD_SPEED_MPS and z==0. and navigation['decision']=='ALIGNED')
                    or (not x and z==(turn_speed if navigation['decision']=='TURN_LEFT'else-turn_speed)
                        and navigation['decision']in('TURN_LEFT','TURN_RIGHT')))
            if destination_alignment:
                # Same native ownership/Live Motion/STOP gates as body turns.
                # Landmark bearing can authorize only this bounded zero-forward
                # alignment; it never substitutes for the leader/forward guard.
                if not frame_current(last_frame,run.follower,identity_now):
                    guard.decision['reason']='follower_camera_expired_before_dispatch'
                    return False
                if (destination_tag is not None
                        and destination_tag.current(last_frame,now=last_frame['received_monotonic_seconds'])
                        and not destination_tag.current(last_frame,now=identity_now)):
                    # Historical freshness is only an expiry witness, never
                    # renewed authority. Either expired support still vetoes POST.
                    guard_diagnostics['failed_predicate']=run.follower+'.camera.source_sample_expired'
                    guard.decision.update(reason='follower_camera_expired_before_dispatch',
                        observation_kind='destination_tag_pair')
                    return False
                return bool(not x and abs(z)==turn_speed and destination_tag is not None
                    and destination_tag.current(last_frame,now=identity_now)
                    and destination_tag.last['decision']==('TURN_LEFT'if z>0 else'TURN_RIGHT')
                    and camera_reacquisition_stop_current(context,mission,run,stationary_stop,native_snapshots.get(run.follower)or{}))
            # Expired camera evidence keeps the existing refusal/reacquisition
            # path below, rather than becoming an identity failure.
            if (navigation_identity_detector is not None and not camera_search
                    and follower_body_needs_corroboration(last or{})
                    and frame_current(last_frame,run.follower,identity_now)
                    and not mayday_navigation_identity_current(last_frame,(last or{}).get('navigation_identity'),now=identity_now)):
                previous=(last or{}).get('combined_navigation_identity')or{}
                combined=combined_follower_identity(last_frame,last,destination_tag,navigation_identity_detector,
                    follower=run.follower,leader=run.leader,now=identity_now,
                    body_identity=previous.get('body_visual_identity'),verify_only=True)
                if combined is None:
                    verified=previous.get('verified_monotonic_seconds')
                    was_current=(combined_follower_identity(last_frame,last,destination_tag,navigation_identity_detector,
                        follower=run.follower,leader=run.leader,now=verified,
                        body_identity=previous.get('body_visual_identity'),verify_only=True)
                        if finite(verified)and verified<=identity_now else None)
                    if was_current==previous:
                        # A once-valid visual pair aged before any POST.
                        # Reuse the existing STOP-gated follower camera recovery.
                        guard_diagnostics['failed_predicate']=run.follower+'.camera.source_sample_expired'
                        guard.decision['reason']='follower_camera_expired_before_dispatch'
                        guard.decision['observation_kind']='combined_body_destination_visual'
                    else:
                        guard.decision['reason']='follower_mayday_navigation_identity_unverified'
                    return False
            if x:
                if not track.current():
                    now=time.monotonic()
                    received=(last_frame or{}).get('received_monotonic_seconds')
                    age=(last_frame or{}).get('source_age_at_receipt_bound_seconds')
                    expired=(finite(received)and finite(age)and now>=received
                        and frame_current(last_frame,run.follower,received)
                        and age+now-received>=MAX_AGE)
                    if expired:
                        guard_diagnostics['failed_predicate']=run.follower+'.camera.source_sample_expired'
                        guard.decision.update(reason='follower_camera_expired_before_dispatch',
                            evaluation_monotonic_seconds=now,source_fresh=False,
                            freshness_limit_seconds=MAX_AGE,
                            source_stamp=(last_frame or{}).get('source_frame_stamp_ns'),
                            source_receipt_monotonic_seconds=received,source_age_seconds=age+now-received)
                    return False
                if not last or not last.get('acquired'):return False
                return approach_decision()=='APPROACH'
            if last and last.get('acquired'):
                now=time.monotonic()
                if not track.current():
                    received=(last_frame or{}).get('received_monotonic_seconds')
                    age=(last_frame or{}).get('source_age_at_receipt_bound_seconds')
                    expired=(finite(received)and finite(age)and now>=received
                        and frame_current(last_frame,run.follower,received)
                        and age+now-received>=MAX_AGE)
                    if expired:
                        guard.decision.update(reason='follower_camera_expired_before_dispatch',
                            evaluation_monotonic_seconds=now,source_fresh=False,
                            freshness_limit_seconds=MAX_AGE,
                            source_stamp=(last_frame or{}).get('source_frame_stamp_ns'),
                            source_receipt_monotonic_seconds=received,source_age_seconds=age+now-received)
                    return False
                return last.get('decision')==('TURN_LEFT'if z>0 else'TURN_RIGHT')
            if camera_search:
                now=time.monotonic()
                if not frame_current(last_frame,run.follower,now,max_age_seconds=camera_limit):
                    received=(last_frame or{}).get('received_monotonic_seconds')
                    age=(last_frame or{}).get('source_age_at_receipt_bound_seconds')
                    expired=(finite(received)and finite(age)and now>=received
                        and frame_current(last_frame,run.follower,received,max_age_seconds=camera_limit)
                        and age+now-received>=camera_limit)
                    guard.decision.update(reason='follower_camera_expired_before_dispatch'if expired else'follower_camera_invalid_before_dispatch',
                        evaluation_monotonic_seconds=now,source_fresh=False,freshness_limit_seconds=camera_limit,
                        source_stamp=(last_frame or{}).get('source_frame_stamp_ns'),
                        source_receipt_monotonic_seconds=received,
                        source_age_seconds=age+now-received if finite(received)and finite(age)else None)
                    return False
                return bool(follower_visual_search_observation(last)
                    and visual_search_current(run,mission,search_plan,native_snapshots,last_frame)
                    and z==search_plan['angular_z'])
            audio=run.acoustic_result or{};bearing=audio.get('bearing')or{}
            sector=bearing.get('sector');allowed=profile.get('audio_orientation',{}).get(run.follower,{}).get('supported_turn_sectors',[])
            return bool(chirp_hint_current(run,mission,audio,native_snapshots)
                and sector in allowed and sector==('LEFT'if z>0 else'RIGHT'))
        checkpoint(run)
        raw=None;stop=None;started=time.monotonic()
        duration=(endpoint_request['duration']if endpoint_request is not None else
            positioning_request['duration']if positioning else follower_forward_seconds(profile,last)if x else 1.)
        near_range_step=bool(x>0 and profile.get('primary_arrival')
            and 0<duration<profile['visual_approach']['forward_seconds']
            and (last.get('camera_lidar')or{}).get('arrival_method')=='camera_confirmed_lidar_proximity')
        if x>0:
            from guided_walking import select_bounded_forward_duration
            proposal=context._marvin_leader_clearance(0.,maximum=duration)if duration>0 else None
            duration=select_bounded_forward_duration(proposal,duration)
            if duration is None:
                # No command was dispatched. Reuse the existing stopped arrival
                # observations; missing certification is not permission to advance.
                run.robot_states[run.follower]='FOLLOWER_WAITING'
                retain_tracking('STOP_FORWARD_CLEARANCE_HOLD',stop=stationary_stop)
                return None  # No dispatch, action credit, or gait reset.
        dispatch_attempts+=1
        def measured_guard():
            nonlocal guard_finished
            try:
                return guard()
            finally:
                guard_finished = time.monotonic()
                measured_guard.decision = getattr(guard, 'decision', {})
        yaw_before=visual_search_yaw_sample(context)if camera_search else None
        run.robot_states[run.follower]='FOLLOWER_REPOSITIONING'if positioning else'FOLLOWER_APPROACHING'if x else'FOLLOWER_TURNING'
        # Active readiness reads run.robot_states directly. Persist the result
        # after native STOP below; synchronous presentation I/O here must not
        # consume the camera/native dispatch window.
        try:
            raw=context.robot_client.motion(linear_x=x,
                linear_y=positioning_request['linear_y']if positioning else 0.,angular_z=z,duration=duration,
                streaming=False,native_collision_authority=True,dispatch_guard=measured_guard if cycle is not None else guard,
                **(dict(follower_endpoint_alignment=endpoint_request)if endpoint_request is not None else {}),
                **(dict(supervised_cooperative_positioning=True)if positioning else {}))
        finally:
            client_returned = time.monotonic()
            if not x and not camera_search and not destination_alignment and not combined_visual and not(last and last.get('acquired')):
                ((run.acoustic_result or{}).get('bearing')or{})['consumed_for_orientation']=True
            stop=context._marvin_cooperative_final_stop()
        stationary_stop=stop if stop.get('ok')is True else None
        if (near_range_step and isinstance(raw,dict) and raw.get('transport_attempted')is True
                and type(raw.get('generation'))is int and raw.get('state')in('completed','interrupted')
                and stop.get('ok')is True):
            # The range-qualified endpoint step has been used. Its commanded
            # travel is not measured displacement or arrival proof. Losing the
            # next association cannot restore a full distant-approach pulse.
            proof=last['camera_lidar']
            near_approach_pending=dict(reason='range_qualified_step_requires_fresh_reassessment',
                range_m=proof['median_range_m'],camera_stamp_ns=proof['camera_stamp_ns'],
                scan_stamp_ns=proof['scan_stamp_ns'],native_generation=raw['generation'],
                duration=duration,interrupted=raw['state']=='interrupted')
        if (isinstance(raw,dict) and raw.get('transport_attempted') is False
                and raw.get('delivery_uncertain') is False and stop.get('ok') is True
                and run.current(run.follower,'join') and not run.motion_authorized(run.follower,'join')):
            run.recover(run.follower,'authorization_required',deadline=deadline,source_floor=track.last_stamp)
            track.clear('PAUSE_REQUIRES_FRESH_VISUAL_LOCK')
            last=None;last_frame=None;arrivals.clear()
            return True
        if stop.get('ok')is True:
            run.robot_states[run.follower]='FOLLOWER_WAITING'
            # The existing publication below includes this waiting state AND
            # the completed native/STOP result. Avoid persisting it twice.
        actions+=1
        frame_floor=last_frame['source_frame_stamp_ns']if destination_alignment or combined_visual or positioning else track.last_stamp
        last_received=time.monotonic()
        track.clear('POST_MOTION_REFRESH_REQUIRED')
        if destination_tag is not None:destination_tag.clear()
        completed=bool(isinstance(raw,dict)and raw.get('ok')is True and raw.get('state')=='completed'
            and raw.get('evidence_valid')is True and stop.get('ok')is True)
        if completed:
            provisional_acquiring=False;stationary_visual_used=False
        run.angular_result=dict(kind=('reverse'if x<0 else'strafe_left'if positioning_request['linear_y']>0 else'strafe_right')if positioning else'forward'if x else'camera_search_turn'if camera_search else'destination_tag_turn'if destination_alignment else'visual_turn'if combined_visual or last and last.get('acquired')else'audio_turn',
            action_number=dispatch_attempts,linear_x=x,linear_y=positioning_request['linear_y']if positioning else 0.,angular_z=z,duration=duration,
            started_monotonic=started,completed_monotonic=last_received,
            completed=completed,native_result={k:(raw or{}).get(k)for k in
                ('ok','state','evidence_valid','reason','error','forwarded','transport_attempted','delivery_uncertain',
                 'dispatch_guard_rejection','controller_session','bridge_epoch','generation','sequence',
                 'ownership_admission_refusal','native_dispatch_excluded')},
            stop_verified=stop.get('ok')is True,stop_certificate=copy.deepcopy(stop.get('stop_certificate')))
        if combined_visual:run.angular_result['visual_navigation']=copy.deepcopy(navigation)
        if endpoint_request is not None:run.angular_result['endpoint_alignment']=copy.deepcopy(endpoint_request)
        if near_approach_pending is not None:
            run.angular_result['range_reassessment']=copy.deepcopy(near_approach_pending)
        try:
            run.angular_result['native_failure_evidence']=dict(response=native_outcome(raw),
                scoped_stop=native_outcome(stop),
                existing_native_status=native_outcome(native_snapshots.get(run.follower)or{}))
            run.angular_result['tracking_evidence']=retain_tracking(run.angular_result['kind'],
                dict(kind=run.angular_result['kind'],follower_state=selected_follower_state,action_number=dispatch_attempts,linear_x=x,angular_z=z,
                    duration=duration,prepared_monotonic=started),outcome=raw,stop=stop)
        except Exception:pass
        if cycle is not None:
            response = raw or {}
            native_start, native_deadline = response.get('start_ns'), response.get('deadline_ns')
            cycle.update(action=dispatch_attempts, kind=run.angular_result['kind'], completed=completed,
                         prepared_monotonic=started, dispatch_guard_finished_monotonic=guard_finished,
                         client_returned_monotonic=client_returned, stop_verified_monotonic=last_received,
                         native_start_ns=native_start, native_deadline_ns=native_deadline,
                         native_generation=response.get('generation'),
                         bridge_after_guard_s=client_returned-guard_finished if guard_finished is not None else None,
                         scoped_stop_s=last_received-client_returned)
            action_timing.append(cycle)
            run.angular_result['approach_cycle_timing'] = cycle
            cycle = new_cycle(last_received)
        if scoped_search:
            run.angular_result['freshness_policy']=dict(scope='supervised_cooperative_inplace_visual_search',
                native_decision_seconds=SUPERVISED_COOPERATIVE_SEARCH_SOURCE_SECONDS,
                native_receipt_seconds=SOURCE_SAMPLE_SECONDS,camera_seconds=camera_limit)
        if guard_diagnostics:
            # Native STOP has already run. Preserve the pre-STOP capture in the
            # existing bounded mission ledger/event sink; no I/O on guard success.
            guard_diagnostics.update(action_number=dispatch_attempts,dispatch_attempt=dispatch_attempts,
                command_generation=None,command_generation_reason='no_POST_no_new_native_generation',
                transport_attempted=(raw or{}).get('transport_attempted'),
                requested_command=dict(linear_x=x,linear_y=0.,angular_z=z,duration=duration))
            run.angular_result['guard_refusal']=guard_diagnostics
            try:
                from marvin_progress_diagnostics import cooperative_control_event
                cooperative_control_event(run.fleet,'follower_guard_refusal',action='pre_dispatch_check',
                    robot_scope=run.follower,detail=guard_diagnostics)
            except Exception:pass
        # A camera that aged out while native checks ran is still refused.
        # Reacquire a NEW frame only when nothing was sent and the previous
        # genuine scoped STOP has just been verified. Never retry a command
        # with uncertain delivery or reinterpret a failed STOP as completion.
        reacquire=bool((bool(x) or camera_search or visual_alignment) and isinstance(raw,dict)
            and raw.get('error')=='motion_dispatch_preempted'
            and all(raw.get(k)is False for k in ('ok','forwarded','transport_attempted','delivery_uncertain'))
            and getattr(guard,'decision',{}).get('reason')in (
                'follower_camera_expired_before_dispatch','follower_proximity_evidence_not_current')
            and (raw.get('dispatch_guard_rejection')or{}).get('reason')==getattr(guard,'decision',{}).get('reason')
            and stop.get('ok')is True)
        if isinstance(raw,dict)and raw.get('error')=='motion_dispatch_preempted'and first_pre_transport_refusal is None:
            first_pre_transport_refusal=copy.deepcopy(run.angular_result)
        if first_pre_transport_refusal is not None:
            run.angular_result['first_pre_transport_refusal']=copy.deepcopy(first_pre_transport_refusal)
        # A fresh-at-receipt native sample can expire while its peer is read.
        # Only a local pre-POST refusal with verified scoped STOP may reuse the
        # existing observation pause. Uncertain/executed commands and real STOP,
        # identity or ownership refusals do not enter this continuation.
        # The Bridge's nonblocking status reader can return only available=False
        # while its native snapshot is unavailable. This is no identity/STOP
        # proof and never grants motion. After a conclusively undispatched local
        # refusal, use the same bounded STOP/reacquisition as expired samples.
        unavailable_native=any(
            guard_diagnostics.get('failed_predicate')==robot+'.identity.bridge.ready'
            and item.get('bridge',{}).get('status')=='MOTION_INHIBITED'
            and item.get('bridge',{}).get('ok')is True
            and item.get('bridge',{}).get('ros_ready')is True
            and item.get('bridge',{}).get('robot_id',robot)==robot
            and item.get('native')=={'available':False}
            and item.get('observation',{}).get('failed_predicate')=='native_unavailable'
            for robot,item in (guard_diagnostics.get('robots')or{}).items() if robot in IDS)
        native_reacquire=bool(not completed and isinstance(raw,dict)
            and raw.get('error')=='motion_dispatch_preempted'
            and all(raw.get(k)is False for k in ('ok','forwarded','transport_attempted','delivery_uncertain'))
            and 'http_status'not in raw and raw.get('http_response_received')is not True
            and (raw.get('dispatch_guard_rejection')or{}).get('transport_boundary')=='before_POST_motion'
            and (raw.get('dispatch_guard_rejection')or{}).get('reason')==guard_diagnostics.get('failed_predicate')
            and stop.get('ok')is True and native_observation_refusal(guard_diagnostics)
            and (unavailable_native or guard_diagnostics.get('failed_predicate')in tuple(
                robot+stage+failure for robot in IDS
                for stage in ('.identity.status_observation.','.final_status.')
                for failure in ('source_sample_expired','native_not_advancing'))))
        from robot_bridge.http_response import certified_active_lidar_interruption, certified_pre_start_sensing_refusal
        interruption = certified_active_lidar_interruption(raw)
        sensing_refusal = bool(supervised_proximity_scope(run, mission)
            and certified_pre_start_sensing_refusal(raw) is not None
            and stop.get('ok') is True)
        # Visual turns and bounded forward approaches use the same certified
        # STOP path as search turns. Interruption is not completion or permission
        # to replay: recovery needs fresh evidence for a new guarded decision.
        safely_interrupted_motion = bool((scoped_search or (visual_alignment or x>0)
                and supervised_proximity_scope(run, mission))
            and not completed and interruption is not None
            and stop.get('ok') is True
            and stop.get('stop_certificate') == interruption['stop_certificate'])
        completion = getattr(context, '_cooperative_completion', None)
        stopped_failure = bool(not completed and supervised_proximity_scope(run, mission)
            and completion is not None and completion.stopped_heartbeat_failure() is not None)
        if search_plan is not None and not (stopped_failure or safely_interrupted_motion or sensing_refusal):
            certificate=stop.get('stop_certificate')or{}
            keys=('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns')
            if (not(completed or reacquire or native_reacquire) or certificate.get('last_operation')!=3
                    or certificate.get('last_request_accepted')is not True
                    or any(k not in certificate for k in keys)):
                search_plan=None
                completed=False;reacquire=False;native_reacquire=False
            else:
                search_plan['stationary_commands'][run.follower]={k:certificate[k]for k in keys}
                if completed and camera_search:
                    search_plan['remaining_turns']-=1
                    if search_plan.get('directional_visual_sweep'):
                        search_plan['completed_turns']+=1
                        search_plan['commanded_radians']+=abs(z)
                        search_coverage.completed_turn(yaw_before,visual_search_yaw_sample(context),duration=1.,speed=abs(z))
                        run.angular_result['visual_search']=visual_search_progress(search_plan,search_coverage)
        if completed and x:
            completed_forward_actions+=1
            last_completed_approach=copy.deepcopy(stop)
        admission_refused=bool(isinstance(raw,dict)and raw.get('native_dispatch_excluded')is True
            and (raw.get('ownership_admission_refusal')or{}).get('scope_validated_locally')is True)
        if admission_refused:
            # A matching Bridge before-request receipt excludes native START,
            # not STOP failure or lost authority. It grants no retry/recovery.
            actions-=1
            run.angular_result['continuation']='ADMISSION_REFUSED_NO_NATIVE_START'
        if reacquire:
            # Existing narrow recovery proves no POST, certain delivery and
            # scoped STOP. Executed/uncertain attempts remain charged.
            actions-=1
            run.angular_result['continuation']='REACQUIRE_FRESH_CAMERA'
        if native_reacquire:
            actions-=1
            run.angular_result['continuation']='REACQUIRE_FRESH_NATIVE'
        if stopped_failure or safely_interrupted_motion or sensing_refusal:
            run.angular_result['continuation']=('STOP_GATED_LIDAR_INTERRUPTION_RECOVERY'
                if safely_interrupted_motion else 'STOP_GATED_SENSING_REFUSAL_RECOVERY'
                if sensing_refusal else 'STOP_GATED_NATIVE_FAILURE_RECOVERY')
        operator_fenced=bool(isinstance(raw,dict) and raw.get('error')=='operator_arrival_dispatch_fenced'
            and raw.get('forwarded')is False and raw.get('transport_attempted')is False
            and raw.get('delivery_uncertain')is False and stop.get('ok')is True)
        if operator_fenced:
            actions-=1
            run.angular_result['continuation']='OPERATOR_ARRIVAL_FENCED_NO_TRANSMISSION'
        run.angular_result.update(movement_budget_consumed=not(reacquire or native_reacquire or admission_refused or operator_fenced),movement_budget_used=actions)
        if action_timing:
            action_timing[-1].update(movement_budget_consumed=not(reacquire or native_reacquire or admission_refused or operator_fenced),movement_budget_used=actions)
        run.fleet.publish(run)
        if cycle is not None:
            cycle['previous_action_publish_s'] = time.monotonic() - last_received
        checkpoint(run)
        if stopped_failure or safely_interrupted_motion or sensing_refusal:
            # Reuse the same stationary recovery. A LiDAR interruption already
            # has its scoped STOP; it needs fresh evidence, not another STOP or
            # completed-turn credit. Every later command keeps native clearance.
            run.recover(run.follower, raw['reason'] if sensing_refusal else 'active_lidar_interruption' if safely_interrupted_motion
                else 'bounded_action_native_failure', deadline=deadline, source_floor=frame_floor)
            stationary_stop = context._marvin_cooperative_final_stop()
            if stationary_stop.get('ok') is not True:
                return False
            if search_plan is not None:
                certificate = stationary_stop['stop_certificate']
                keys = ('controller_session','bridge_epoch','generation','sequence','last_operation','last_request_issued_ns')
                search_plan['stationary_commands'][run.follower] = {k:certificate[k] for k in keys}
                if camera_search and not sensing_refusal:
                    # Transported turns consume an attempt, with no completed
                    # coverage. A later action requires a new observed decision.
                    search_plan['remaining_turns'] -= 1
                    search_plan['uncertain_turns'] = search_plan.get('uncertain_turns', 0) + 1
            run.angular_result['recovery_stop'] = copy.deepcopy(stationary_stop)
            run.fleet.publish(run)
            last = None; last_frame = None; arrivals.clear()
            return True  # Observation continuation, not successful action credit.
        if native_reacquire:
            raise _FollowerObservationPause(guard_diagnostics['failed_predicate'])
        return completed or reacquire
    def freeze_visual_search(*, accepted_reception=False):
        nonlocal search_plan,search_coverage
        if search_plan is not None:return True
        bearing=(run.acoustic_result or{}).get('bearing')or{}
        if accepted_reception:
            scope=bearing.get('scope')or{}
            if (not (run.acoustic_result or{}).get('beacon_playback_verified')
                    or scope.get('parent_mission_id')!=run.parent.mission_id
                    or scope.get('follower_child_mission_id')!=mission.mission_id
                    or scope.get('native_bindings')!=run.native_bindings):
                return False
        elif not chirp_hint_current(run,mission,run.acoustic_result or{},native_snapshots,allow_unknown=True):
            return False
        region=chirp_search_region(bearing)
        sector=bearing.get('sector')
        unknown=verified_beacon_search_hint(bearing)
        direction='LEFT'if unknown else region['turn_direction']if region is not None else sector
        if direction=='FRONT':direction='LEFT'  # Existing initial camera-search direction.
        if direction not in('LEFT','RIGHT'):return False
        # Consume the fresh cue ONCE. The continuing sweep is visual,
        # with its own existing mission deadline and live native/STOP
        # scope; it does not extend/reuse an expired acoustic bearing.
        maximum=FOLLOWER_VISUAL_SEARCH_MAX_TURNS
        search_plan=dict(copy.deepcopy(bearing['scope']),directional_visual_sweep=True,
            initial_acoustic_status=bearing['status'],initial_sector='UNKNOWN'if unknown else sector,
            initial_direction='UNKNOWN'if unknown else direction,
            search_direction_basis='visual_sweep_default'if unknown else'qualified_chirp_direction',
            initial_acoustic_region=copy.deepcopy(region),
            initial_cue_expires_monotonic=bearing['scope']['expires_monotonic'],
            expires_monotonic=deadline,maximum_turns=maximum,remaining_turns=maximum,
            completed_turns=0,commanded_radians=0.,turn_direction=direction,
            angular_z=search_turn_speed if direction=='LEFT'else-search_turn_speed)
        from marvin_apriltag_search import SearchCoverage
        search_coverage=SearchCoverage()
        bearing['consumed_for_orientation']=True
        return True
    try:
        run.observation_boundary(run.follower,deadline=deadline)
        initial=context._marvin_cooperative_final_stop()
        if initial.get('ok')is not True:return failed('follower_initial_stop_unverified',initial_stop_evidence=copy.deepcopy(initial))
        run.follower_stop=initial
        stationary_stop=initial
        run.robot_states[run.follower]='FOLLOWER_WAITING'
        # First cue is acquired after this child has its current operation3
        # STOP. No old search-child cue is inherited across an ownership change.
        run.observation_boundary(run.follower,deadline=deadline)
        run.acoustic_navigation_deadline=deadline
        run.acoustic_result=run.fleet.acoustic_rendezvous(run)
        from cooperative_acoustics import acquisition_verified
        if not acquisition_verified(run.acoustic_result or{}):return failed('follower_beacon_unverified')
        turn_speed=homing_turn_speed(context,mission,run)
        search_turn_speed=homing_search_turn_speed(context,mission,run)
        if not test and profile.get('approved_stopping_view'):
            # Preserve the accepted reception as the initial search hint.
            # Every turn still requires its own fresh native/camera admission.
            if not freeze_visual_search(accepted_reception=True):
                return failed('follower_fresh_chirp_direction_unavailable')
        if supervised_search_freshness_scope(context,mission,run):
            # One progression history per robot for this follower child, shared
            # by its loop and dispatch checks. Independent readiness/status
            # readers cannot consume a source publication on its behalf.
            # Seed at genuine STOP; retain the same history through turns,
            # camera loss/reacquisition and later STOPs. No retry/retimestamp.
            from robot_bridge.status_observation import StatusObservations
            native_observations={robot:StatusObservations(
                native_baseline=run.nonmotion_stops[robot].certificate)for robot in IDS}
        audio_uses=1
        run.homing_ready=True
        run.fleet.publish(run)
        if three_observation_approach:
            cycle = new_cycle(time.monotonic())
        if test:
            if not current()or not chirp_hint_current(run,mission,run.acoustic_result,native_snapshots):return failed('fresh_chirp_sector_unverified')
            sector=run.acoustic_result['bearing']['sector']
            supported=profile.get('audio_orientation',{}).get(run.follower,{}).get('supported_turn_sectors',[])
            if sector!='FRONT':
                if sector not in supported or sector not in ('LEFT','RIGHT'):return failed('chirp_sector_turn_not_supported')
                if not motion(0.,.25 if sector=='LEFT'else-.25):return failed('audio_test_turn_or_STOP_failed')
        while actions<movement_limit and time.monotonic()<deadline:
            try:
                run.observation_boundary(run.follower,deadline=deadline)
                if recovery_generation!=run.recovery_generation:
                    recovery_generation=run.recovery_generation
                    if destination_tag is not None:destination_tag.clear()
                    native_observations=run.recovery_observations
                    track.clear('PAUSE_REQUIRES_FRESH_VISUAL_LOCK')
                    terminal_window=[];terminal_native_frames.clear()
                    arrivals=[];last=None;last_frame=None;camera_retry=None
                searching=bool(not(last and last.get('acquired'))
                    and not (isinstance(track,JackieLowerHalfYellowTrack)and track.navigation_lock is not None)
                    and supervised_search_freshness_scope(context,mission,run))
                camera_limit=(MAX_AGE if camera_retry is not None else
                    SUPERVISED_COOPERATIVE_SEARCH_CAMERA_SECONDS if searching else MAX_AGE)
                loop_guard={}
                captured_camera=None
                if (three_observation_approach and camera_retry is None
                        and stationary_stop is not None and stationary_stop.get('ok')is True):
                    # Independent read-only acquisition after genuine STOP.
                    # Join before evaluating the image or entering recovery;
                    # neither receipt nor source age is refreshed by waiting.
                    def acquire_camera():
                        started=time.monotonic()
                        try:
                            value=(reader.read(max_age_seconds=camera_limit)if searching else reader.read())
                            return value,None,started,time.monotonic()
                        except Exception as error:
                            return None,error,started,time.monotonic()
                    with ThreadPoolExecutor(max_workers=1)as pool:
                        pending_camera=pool.submit(acquire_camera)
                        native_started=time.monotonic()
                        loop_current=current(loop_guard,supervised_search=searching)
                        native_finished=time.monotonic()
                        captured_camera=pending_camera.result()
                    if cycle is not None:
                        cycle['camera_reads']+=1
                        cycle['camera_fetch_s']+=captured_camera[3]-captured_camera[2]
                        cycle['camera_status_overlap_s']+=max(0.,min(native_finished,captured_camera[3])
                            -max(native_started,captured_camera[2]))
                else:
                    loop_current=current(loop_guard,supervised_search=searching)
                if not loop_current:
                    # Only retry a read-only leader timeout between completed,
                    # STOP-verified movements. Both prior status samples are
                    # discarded, including the sibling read that aged in flight.
                    leader_read=loop_guard.get('robots',{}).get(run.leader,{})
                    rejected=leader_read.get('rejected_response',{})
                    stop_records=dict(run.nonmotion_stops)
                    recoverable=(status_retry is None and stationary_stop is not None
                        and (run.angular_result or{}).get('completed') is True
                        and supervised_search_freshness_scope(context,mission,run)
                        and loop_guard.get('failed_predicate')==run.leader+'.identity.bridge.service_and_robot_identity'
                        and leader_read.get('bridge',{}).get('reason')=='bridge_motion_state_missing'
                        and rejected.get('response_timed_out') is True
                        and rejected.get('observation',{}).get('failed_predicate')=='request_deadline_exceeded'
                        and all(robot in stop_records for robot in IDS))
                    if not recoverable:
                        return failed('follower_authority_identity_or_stationary_lost',guard_refusal=loop_guard)
                    retry_guard={}
                    status_retry=dict(initial_guard=loop_guard,completed=False,maximum_additional_reads_per_robot=1)
                    if not current(retry_guard,supervised_search=searching,
                            stationary_retry=(stop_records,deadline)):
                        status_retry['retry_guard']=retry_guard
                        return failed('follower_stationary_status_retry_failed',guard_refusal=retry_guard)
                    status_retry['completed']=True
                    captured_camera=None  # Discard evidence from the refused acquisition window.
                    # Evidence collected before the timeout cannot carry a lock.
                    track.clear('STATIONARY_STATUS_REACQUISITION')
                    arrivals=[];last=None;last_frame=None
                if (profile.get('approved_stopping_view')or profile.get('primary_arrival'))and search_plan is None and camera_retry is None:
                    # Freeze a live accepted hint before a visual turn changes the
                    # STOP generation. Later recovery is visual, not beacon replay.
                    freeze_visual_search()
                if camera_retry is not None:
                    if not camera_reacquisition_stop_current(context,mission,run,stationary_stop,native_snapshots.get(run.follower)or{}):
                        return failed('follower_camera_reacquisition_STOP_scope_lost')
                    camera_retry['additional_reads']+=1
                try:
                    fetch_started = time.monotonic()
                    try:
                        if captured_camera is None:
                            frame=(reader.read(max_age_seconds=camera_limit)if searching else reader.read())
                        else:
                            frame,error,_,_=captured_camera
                            if error is not None:raise error
                    finally:
                        if cycle is not None and captured_camera is None:
                            cycle['camera_reads'] += 1
                            cycle['camera_fetch_s'] += time.monotonic() - fetch_started
                    validation_started = time.monotonic()
                    if test:test_camera_reads+=1
                    if not frame_current(frame,run.follower,time.monotonic(),max_age_seconds=camera_limit):
                        received=frame.get('received_monotonic_seconds')
                        if (finite(received) and frame_current(frame,run.follower,received,max_age_seconds=camera_limit)):
                            raise LeaderCameraEvidenceError('leader_camera_stale',dict(
                                source_frame_stamp_ns=frame['source_frame_stamp_ns'],
                                source_age_at_receipt_bound_seconds=frame['source_age_at_receipt_bound_seconds'],
                                received_monotonic_seconds=received,freshness_limit_seconds=camera_limit))
                        return failed('follower_camera_stale_or_wrong_identity')
                    stamp=frame['source_frame_stamp_ns']
                    if camera_retry is not None and stamp<=camera_retry['source_stamp_floor']:
                        camera_retry['last_failure']='follower_camera_reacquisition_nonadvancing'
                        if camera_retry['additional_reads']>=STATIONARY_CAMERA_REACQUISITION_READS:
                            return failed(camera_retry['last_failure'])
                        continue
                    if track.last_stamp is not None and stamp<track.last_stamp:
                        raise _FollowerObservationPause('camera_source_regressed')
                    if (track.last_stamp is not None and stamp==track.last_stamp
                            or frame_floor is not None and (stamp<=frame_floor
                                or frame['received_monotonic_seconds']-frame['source_age_at_receipt_bound_seconds']<=last_received)):
                        # A duplicate never earns a new timestamp or observation.
                        # Wait stationary within the same deadline/freshness bound.
                        if camera_retry is None and track.last_stamp is not None and stamp==track.last_stamp:
                            raise _FollowerObservationPause('camera_source_not_advancing')
                        if test and test_camera_reads>=6:
                            last=dict(state='SEARCH_INCOMPLETE',acquired=False,reason='post_turn_frames_not_advanced')
                            break
                        if camera_retry is not None:
                            camera_retry['last_failure']='follower_camera_reacquisition_not_post_STOP'
                            if camera_retry['additional_reads']>=STATIONARY_CAMERA_REACQUISITION_READS:
                                return failed(camera_retry['last_failure'])
                        time.sleep(.02)
                        continue
                    tracking_started = time.monotonic()
                    navigation=(track.observe_navigation(frame,tag_detector)
                        if not test and destination_tag is not None and isinstance(track,JackieLowerHalfYellowTrack)else None)
                    if (navigation is None and body_identity_required and navigation_identity_detector is None
                            and track.navigation_lock is None):
                        navigation_identity_detector=LeaderAppearance(run.leader)
                    if isinstance(track,JackieLowerHalfYellowTrack):
                        # The legacy tracker supplies independent arrival/body-only
                        # evidence; none of its recognition gates qualify this policy.
                        track.navigation_identity_detector=(None if navigation is not None or track.navigation_lock is not None
                            else navigation_identity_detector)
                    native_arrival_frames.append(frame)
                    last=attach_range(frame,(track.observe(frame,max_age_seconds=camera_limit)if searching else track.observe(frame)));last_frame=frame
                    tracking_snapshot()
                    if tracking_snapshots and isinstance(track,JackieLowerHalfYellowTrack):
                        tracking_snapshots[-1].update(navigation=copy.deepcopy(navigation),
                            navigation_reason=track.navigation_reason,leader_locked=track.navigation_lock is not None)
                    if cycle is not None:
                        cycle['camera_validation_s'] += tracking_started - validation_started
                        cycle['tracker_s'] += time.monotonic() - tracking_started
                        cycle['target_streak'] = last.get('persistent_frames', 0)
                    if (last.get('state')=='CAMERA_EXPIRED_DURING_DETECTION'
                            and frame_current(frame,run.follower,frame['received_monotonic_seconds'],
                                max_age_seconds=camera_limit)):
                        # The tracker correctly refused a frame that aged while
                        # processing. Reuse the existing scoped-STOP/bounded
                        # acquisition path; this is not an invalid-identity or
                        # negative-search observation and grants no steering.
                        raise LeaderCameraEvidenceError('leader_camera_stale',dict(
                            source_frame_stamp_ns=stamp,
                            received_monotonic_seconds=frame['received_monotonic_seconds'],
                            source_age_at_receipt_bound_seconds=frame['source_age_at_receipt_bound_seconds'],
                            freshness_limit_seconds=camera_limit))
                    if camera_retry is not None and not frame_current(frame,run.follower,time.monotonic()):
                        raise LeaderCameraEvidenceError('leader_camera_stale',dict(
                            source_frame_stamp_ns=stamp,received_monotonic_seconds=frame['received_monotonic_seconds'],
                            source_age_at_receipt_bound_seconds=frame['source_age_at_receipt_bound_seconds'],
                            freshness_limit_seconds=MAX_AGE))
                    if camera_retry is not None and not camera_retry.get('visual_qualification'):
                        # Only a genuinely newer, <750ms frame ends observation
                        # recovery. No previous target lock survives the refusal.
                        camera_retry.update(completed=True,accepted_source_stamp=stamp,
                            accepted_receipt_monotonic=frame['received_monotonic_seconds'],
                            accepted_age_seconds=frame['source_age_at_receipt_bound_seconds']+time.monotonic()-frame['received_monotonic_seconds'])
                        camera_retry=None
                except LeaderCameraEvidenceError as exc:
                    if str(exc)=='leader_camera_source_changed':
                        raise _FollowerObservationPause('leader_camera_source_changed') from exc
                    try:record_association(last,forced_reset_reason=str(exc))
                    except Exception:pass
                    if str(exc) in ('leader_camera_upstream_jpeg_body_timeout',
                            'leader_camera_upstream_unavailable') and camera_retry is not None:
                        # This read already consumed one slot after current scoped
                        # STOP. No frame arrived, so the source floor cannot move.
                        camera_retry.update(last_failure=str(exc), last_evidence=copy.deepcopy(exc.evidence))
                        if camera_retry['additional_reads'] >= STATIONARY_CAMERA_REACQUISITION_READS:
                            return failed(str(exc), camera_evidence=exc.evidence)
                        continue
                    stamp=exc.evidence.get('source_frame_stamp_ns')
                    eligible=bool(str(exc)=='leader_camera_stale' and type(stamp)is int
                        and camera_reacquisition_stop_current(context,mission,run,stationary_stop,native_snapshots.get(run.follower)or{}))
                    if not eligible:return failed(str(exc),camera_evidence=exc.evidence)
                    if camera_retry is None:
                        begin_camera_retry(str(exc),exc.evidence,stamp)
                    else:
                        camera_retry['source_stamp_floor']=max(camera_retry['source_stamp_floor'],stamp)
                    camera_retry.update(last_failure=str(exc),last_evidence=copy.deepcopy(exc.evidence))
                    arrivals=[];track.clear('STALE_CAMERA_STATIONARY_REACQUISITION')
                    last=dict(state='ACQUIRING',acquired=False,steering_permitted=False,
                        reason='stationary_camera_reacquisition');last_frame=None
                    run.visual_result=copy.deepcopy(last);run.robot_states[run.follower]='FOLLOWER_WAITING'
                    if camera_retry['additional_reads']>=STATIONARY_CAMERA_REACQUISITION_READS:
                        return failed(str(exc),camera_evidence=exc.evidence)
                    continue
                except _FollowerObservationPause:
                    raise
                except Exception as exc:
                    from cooperative_find_marvin import transient_observation_failure
                    if transient_observation_failure(exc) and run.current(run.follower,'join'):
                        run.recover(run.follower,'camera_observation:'+str(exc),deadline=deadline,
                            source_floor=track.last_stamp)
                        continue
                    return failed('follower_camera:'+type(exc).__name__)
                run.visual_result=copy.deepcopy(last)
                if last.get('perception_policy')==JackieLowerHalfYellow.POLICY and last.get('loss_requires_stop'):
                    proof=context._marvin_cooperative_final_stop()
                    if proof.get('ok')is not True:return failed('follower_lower_yellow_loss_stop_unverified')
                    stationary_stop=proof
                    last['stop_verified_on_loss']=True
                    run.visual_result=copy.deepcopy(last)
                if (navigation is None and last.get('state')in ('AMBIGUOUS','CAMERA_STALE_OR_IDENTITY_INVALID','CAMERA_REPEATED_OR_CHANGED')
                        and not follower_visual_search_observation(last)):
                    return failed('follower_visual_evidence_invalid',leader_visual=last)
                terminal=terminal_check(last)if not test else None
                if (profile.get('primary_arrival') and range_adapter is not None
                        and (range_adapter.hold or near_approach_pending is not None)
                        and terminal!='STOP_CAMERA_LIDAR'):
                    if not camera_reacquisition_stop_current(context,mission,run,stationary_stop,native_snapshots.get(run.follower)or{}):
                        return failed('follower_endpoint_STOP_or_scope_lost')
                    endpoint=endpoint_alignment_request(last_frame,last,navigation,track,profile,turn_speed)
                    last['endpoint_decision']=endpoint;run.visual_result=copy.deepcopy(last)
                    if endpoint['action']in('TURN_LEFT','TURN_RIGHT'):
                        if actions>=movement_limit:return reassess_motion_limit()
                        if not motion(0.,endpoint['angular_z'],combined_visual=True,endpoint_request=endpoint):
                            return failed('follower_visual_turn_or_stop_failed')
                        arrivals=[]
                        continue  # New STOP scope, post-turn frame and scan required.
                    run.robot_states[run.follower]='FOLLOWER_WAITING'
                    retain_tracking('STOP_ENDPOINT:'+endpoint['reason'],stop=stationary_stop)
                    time.sleep(.02)
                    continue  # Existing hold/deadline; no transport-recovery success.
                if terminal is not None:
                    if not camera_reacquisition_stop_current(context,mission,run,stationary_stop,native_snapshots.get(run.follower)or{}):
                        return failed('follower_reflector_terminal_STOP_or_scope_lost')
                    arrivals=copy.deepcopy(terminal_window)
                    run.robot_states[run.follower]='FOLLOWER_WAITING'
                    run.visual_result=dict(last,terminal_alignment_mode='reflector_stationary',terminal_pair_count=len(terminal_window))
                    if terminal!='STOP_CAMERA_LIDAR':
                        # Separate only for a fresh positively associated range
                        # below the existing desired reference, never merely
                        # because final arrival has not yet qualified.
                        request=follower_separation_command(profile,last)
                        if (request is not None and navigation is not None
                                and actions<movement_limit and track.navigation_current(last_frame,navigation)):
                            if not motion(request['linear_x'],0.,positioning=True,
                                    positioning_request=request):
                                return failed('follower_separation_or_STOP_unverified')
                            continue
                        time.sleep(.02);continue
                    proof=context._marvin_cooperative_final_stop()
                    if proof.get('ok')is not True or not current():return failed('follower_final_stop_unverified')
                    from cooperative_camera_lidar import terminal_decision,native_scope,proximity_decision
                    if profile.get('primary_arrival'):terminal_decision=proximity_decision
                    scope=native_scope(proof,run,mission)
                    if scope is None:return failed('follower_final_STOP_scope_unverified')
                    if terminal_decision(arrivals,profile['camera_lidar_arrival'],scope=scope,
                            now=sensor_qualified_at if profile.get('primary_arrival')else None)!='STOP_CAMERA_LIDAR':
                        raise _FollowerObservationPause('reflector_terminal_pair_requires_refresh')
                    terminal_alignment_used=True
                    return finished('STOP_VISUAL_PROXIMITY',proof)
                if range_adapter is not None and range_adapter.hold:
                    # A previous positive near-range result remains a STOP cue
                    # even if a later association/tag/identity window is missing.
                    # The original terminal verifier above alone grants arrival.
                    request=follower_separation_command(profile,last)
                    if (request is not None and navigation is not None
                            and actions<movement_limit and track.navigation_current(last_frame,navigation)):
                        if not motion(request['linear_x'],0.,positioning=True,
                                positioning_request=request):
                            return failed('follower_separation_or_STOP_unverified')
                        continue
                    run.robot_states[run.follower]='FOLLOWER_WAITING'
                    retain_tracking('STOP_RANGE_PROXIMITY_HOLD',stop=stationary_stop)
                    time.sleep(.02)
                    continue
                if destination_tag is not None:
                    guidance=(track.destination_guidance if isinstance(track,JackieLowerHalfYellowTrack)
                        else destination_tag.observe(last_frame,last))
                    if guidance is not None:
                        body_decision=last.get('decision')if last.get('acquired')else None
                        guidance.update(body_decision=body_decision,
                            image_alignment_agreement=(body_decision==guidance.get('decision'))if body_decision else None)
                    if not frame_current(last_frame,run.follower,time.monotonic()):
                        raise _FollowerObservationPause('leader_camera_stale')
                    last=dict(last,destination_navigation=guidance)
                    run.visual_result=copy.deepcopy(last)
                if (navigation is None and isinstance(track,JackieLowerHalfYellowTrack)
                        and track.navigation_lock is not None):
                    # Keep the target identity only for the existing bounded,
                    # scoped-STOP camera recheck. No old image authorizes motion.
                    last=dict(last,state='LOST',acquired=False,steering_permitted=False,
                        role_identity_confirmed=False,reason=track.navigation_reason)
                    if camera_retry is None:
                        if not camera_reacquisition_stop_current(context,mission,run,stationary_stop,
                                native_snapshots.get(run.follower)or{}):
                            return failed('follower_camera_reacquisition_STOP_scope_lost')
                        begin_camera_retry('leader_locked_target_unavailable',
                            dict(reason=track.navigation_reason),last_frame['source_frame_stamp_ns'],
                            visual_qualification=True)
                        stationary_visual_used=True
                        run.robot_states[run.follower]='FOLLOWER_WAITING'
                        retain_tracking('STATIONARY_VISUAL_REACQUISITION',stop=stationary_stop)
                        continue
                if navigation is not None:
                    if not track.navigation_current(last_frame,navigation):
                        raise _FollowerObservationPause('leader_camera_stale')
                    if camera_retry is not None:
                        camera_retry.update(completed=True,outcome='visual_navigation_qualified',
                            accepted_source_stamp=last_frame['source_frame_stamp_ns'])
                        camera_retry=None
                    run.visual_result=copy.deepcopy(navigation)
                    run.robot_states[run.follower]=('FOLLOWER_ALIGNED'if navigation['decision']=='ALIGNED'else'FOLLOWER_FOUND')
                    if navigation['decision']!='ALIGNED':
                        if not motion(0.,turn_speed if navigation['decision']=='TURN_LEFT'else-turn_speed,combined_visual=True):
                            return failed('follower_visual_turn_or_stop_failed')
                    else:
                        if actions>=forward_cutoff:return reassess_motion_limit()
                        moved=motion(FIND_MARVIN_FORWARD_SPEED_MPS,0.,combined_visual=True)
                        if moved is None:continue
                        if not moved:return failed('follower_approach_or_stop_failed')
                    arrivals=[]
                    continue
                if (not test and navigation_identity_detector is not None
                        and last.get('acquired') and follower_body_needs_corroboration(last)):
                    body_diagnostic={}
                    combined=combined_follower_identity(last_frame,last,destination_tag,navigation_identity_detector,
                        follower=run.follower,leader=run.leader)
                    identity=(None if combined is not None else mayday_navigation_identity(
                        last_frame,last,navigation_identity_detector,diagnostics=body_diagnostic))
                    body_diagnostic['combined_identity']=combined
                    if tracking_snapshots:tracking_snapshots[-1]['body_corroboration']=body_diagnostic
                    if not frame_current(last_frame,run.follower,time.monotonic()):
                        # Disambiguation may age a positive image. It cannot
                        # turn that expired positive into a search negative.
                        raise _FollowerObservationPause('leader_camera_stale')
                    if identity is None and combined is None:
                        # Endpoint qualification above remains independent of
                        # body appearance. An ROI-clipped colour fragment must
                        # not replace the qualified beacon's existing bounded
                        # search with visual steering or forward travel.
                        candidate=copy.deepcopy(last)
                        last=dict(track.clear('LOST'),reason='mayday_navigation_identity_unconfirmed',
                            yellow_candidate_bbox=candidate.get('bbox'),
                            source_frame_stamp_ns=candidate.get('source_frame_stamp_ns'),
                            source_session=candidate.get('source_session'),publisher_gid=candidate.get('publisher_gid'))
                        arrivals=[]
                    else:
                        last=dict(last,navigation_identity=identity,combined_navigation_identity=combined)
                        if (track.aligned_observations and track.aligned_observations[-1].get('source_frame_stamp_ns')
                                ==last.get('source_frame_stamp_ns')):
                            track.aligned_observations[-1]=copy.deepcopy(last)
                    run.visual_result=copy.deepcopy(last)
                if (run.follower=='mayday' and isinstance(track,JackieLowerHalfYellowTrack)
                        and navigation_identity_detector is not None and last.get('acquired')
                        and not profile.get('primary_arrival')):
                    # Navigation uses the same yellow-support lock as Jackie.
                    # Keep this whole-body evidence for ARRIVAL only;
                    # a yellow patch must never redefine its size reference.
                    body=last.get('navigation_identity')or mayday_navigation_identity(
                        last_frame,last,navigation_identity_detector)
                    last=dict(last,arrival_body_geometry=body)
                    if track.aligned_observations and track.aligned_observations[-1]['source_frame_stamp_ns']==last['source_frame_stamp_ns']:
                        track.aligned_observations[-1]=copy.deepcopy(last)
                    run.visual_result=copy.deepcopy(last)
                if tracking_snapshots:
                    tracking_snapshots[-1].update(effective=dict(last),evaluated_monotonic=time.monotonic(),
                        follower_state=run.robot_states.get(run.follower))
                if test:
                    if last.get('acquired')or test_camera_reads>=6:break
                    time.sleep(.05);continue
                if camera_retry is not None and camera_retry.get('visual_qualification'):
                    # Same stopped camera retry, but a fresh response alone is
                    # not a qualified visual lock. Consume at most three reads.
                    camera_retry.update(source_stamp_floor=last_frame['source_frame_stamp_ns'],
                        last_visual_state=last.get('state'),
                        accepted_source_stamp=last_frame['source_frame_stamp_ns'])
                    if last.get('acquired'):
                        camera_retry.update(completed=True,outcome='visual_qualified')
                        camera_retry=None
                    elif camera_retry['additional_reads']>=STATIONARY_CAMERA_REACQUISITION_READS:
                        camera_retry.update(exhausted=True,outcome='visual_unqualified')
                        camera_retry=None;provisional_acquiring=False
                        if isinstance(track,JackieLowerHalfYellowTrack):
                            track.clear_navigation('stationary_visual_qualification_exhausted')
                        destination=(copy.deepcopy(destination_tag.last)
                            if destination_tag is not None and destination_tag.current(last_frame)else None)
                        last=dict(track.clear('LOST'),reason='stationary_visual_qualification_exhausted')
                        if destination is not None:last['destination_navigation']=destination
                        run.visual_result=copy.deepcopy(last)
                    else:
                        run.robot_states[run.follower]='FOLLOWER_WAITING'
                        continue
                if (not test and supervised_search_freshness_scope(context,mission,run)
                        and isinstance(track,JackieLowerHalfYellowTrack)):
                    if last.get('state')=='ACQUIRING':provisional_acquiring=True
                    if (last.get('state')=='LOST' and not stationary_visual_used
                            and camera_retry is None):
                        candidate=(None if provisional_acquiring else provisional_yellow_observation(last_frame,track,destination_tag))
                        if provisional_acquiring or candidate is not None:
                            if not camera_reacquisition_stop_current(context,mission,run,stationary_stop,
                                    native_snapshots.get(run.follower)or{}):
                                return failed('follower_camera_reacquisition_STOP_scope_lost')
                            begin_camera_retry('provisional_leader_unqualified',dict(
                                transition='ACQUIRING_to_LOST'if provisional_acquiring else'full_frame_yellow_candidate',
                                candidate=candidate),last_frame['source_frame_stamp_ns'],visual_qualification=True)
                            stationary_visual_used=True;provisional_acquiring=False
                            run.robot_states[run.follower]='FOLLOWER_WAITING'
                            retain_tracking('STATIONARY_VISUAL_REACQUISITION',stop=stationary_stop)
                            continue
                if not last.get('acquired') and last.get('state')!='ACQUIRING':
                    guidance=(last.get('destination_navigation')or{})
                    if destination_tag is not None and destination_tag.last is not None:
                        if not camera_reacquisition_stop_current(context,mission,run,stationary_stop,native_snapshots.get(run.follower)or{}):
                            return failed('follower_destination_reacquisition_STOP_scope_lost')
                        if destination_tag.current(last_frame) and guidance.get('decision')in('TURN_LEFT','TURN_RIGHT'):
                            arrivals=[]
                            run.robot_states[run.follower]='FOLLOWER_FOUND'
                            if not motion(0.,turn_speed if guidance['decision']=='TURN_LEFT'else-turn_speed,destination_alignment=True):
                                return failed('follower_destination_turn_or_stop_failed')
                            continue
                        # Reuse the stationary consensus loop until the existing
                        # mission deadline. A centered landmark is not a search
                        # negative; observe for the leader without rotating away
                        # or inventing forward clearance from that landmark.
                        arrivals=[]
                        run.robot_states[run.follower]='FOLLOWER_WAITING'
                        time.sleep(.02)
                        continue
                if not last.get('acquired'):
                    arrivals=[]
                    if last.get('state')=='ACQUIRING':
                        time.sleep(.02);continue
                    if not follower_visual_search_observation(last):
                        return failed('follower_visual_evidence_invalid',leader_visual=last)
                    run.robot_states[run.follower]='SEARCHING_VISUAL_LEADER'
                    # The loop sampled current native authority before this frame.
                    # Recheck at actual dispatch, not in duplicate fleet HTTP passes
                    # that can expire an otherwise current camera observation.
                    if search_plan is not None and search_plan['remaining_turns']>0:
                        if search_coverage is not None and search_coverage.complete:
                            return failed('follower_visual_sweep_exhausted')
                        if not visual_search_current(run,mission,search_plan,native_snapshots,last_frame):
                            return failed('follower_visual_search_scope_or_STOP_lost')
                        if not motion(0.,search_plan['angular_z'],camera_search=True):
                            return failed('follower_visual_search_turn_or_stop_failed')
                        continue
                    if search_plan is not None and search_plan.get('directional_visual_sweep'):
                        return failed('follower_visual_sweep_exhausted')
                    # A consumed cue is not reused as bearing evidence. Complete
                    # the bounded camera sweep before at most ONE new beacon.
                    if not chirp_hint_current(run,mission,run.acoustic_result or{},native_snapshots,allow_unknown=True):
                        if audio_uses>=2:return failed('follower_audio_reacquisition_budget_exhausted')
                        proof=context._marvin_cooperative_final_stop()
                        if proof.get('ok')is not True:return failed('follower_reacquisition_stop_unverified')
                        search_plan=None
                        # Audio reacquisition requires the same verified waiting
                        # state as the first beacon, not the preceding visual
                        # search label. STOP proof is never replaced by this label.
                        run.robot_states[run.follower]='FOLLOWER_WAITING'
                        run.acoustic_result=run.fleet.acoustic_rendezvous(run);audio_uses+=1
                        acquired=run.acoustic_result or{}
                        if not acquisition_verified(acquired):
                            return failed('follower_audio_reacquisition_failed',acoustic_failure={
                                k:copy.deepcopy(acquired.get(k))for k in
                                ('request_id','reason','permit_failure','evidence_path','beacon_playback_verified')})
                        continue  # After passive capture, obtain NEW native/camera evidence.
                    audio=run.acoustic_result or{};bearing=audio.get('bearing')or{}
                    if not chirp_hint_current(run,mission,audio,native_snapshots,allow_unknown=True):
                        return failed('follower_fresh_chirp_direction_unavailable')
                    if not freeze_visual_search():return failed('chirp_sector_turn_not_supported')
                    if not visual_search_current(run,mission,search_plan,native_snapshots,last_frame):
                        return failed('follower_visual_search_scope_or_STOP_lost')
                    if not motion(0.,search_plan['angular_z'],camera_search=True):
                        return failed('follower_visual_search_turn_or_stop_failed')
                    continue
                # Visual tracking takes over. Retain the one sweep's remaining
                # budget/STOP scope in case later visual loss requires a search;
                # a brief acquisition must not reset it or request a new beacon.
                run.robot_states[run.follower]=('FOLLOWER_ALIGNED'if last.get('decision')=='ALIGNED'
                    else'FOLLOWER_FOUND')if(profile.get('approved_stopping_view')or profile.get('primary_arrival'))else'FOLLOWER_VISUALLY_TRACKING_LEADER'
                run.visual_result=dict(last,follower_state='ALIGNED'if last.get('decision')=='ALIGNED'else'FOUND')
                # Live state is already visible through fleet.state(). A pending
                # alignment/approach publishes its verified outcome below.
                if (last.get('role_identity_confirmed')is not True
                        or last.get('leader_id')!=run.leader):
                    return failed('follower_leader_identity_unconfirmed',leader_visual=last)
                if last['decision']!='ALIGNED':
                    arrivals=[]
                    if not motion(0.,turn_speed if last['decision']=='TURN_LEFT'else-turn_speed):return failed('follower_visual_turn_or_stop_failed')
                    continue
                comparison_started = time.monotonic()
                if three_observation_approach:
                    arrivals = copy.deepcopy(track.aligned_observations)
                else:
                    arrivals = (arrivals + [copy.deepcopy(last)])[-3:]
                decision=approach_decision()
                retain_evaluation(decision)
                if cycle is not None:
                    cycle['consensus_s'] += time.monotonic() - comparison_started
                if decision=='WAIT_FOR_VISUAL_CONSENSUS':time.sleep(.02);continue
                if decision=='INVALID_VISUAL_EVIDENCE':return failed('follower_visual_evidence_invalid')
                run.visual_result=dict(last,visual_approach_decision=decision,
                    metric_distance_required=False)
                if decision=='LOCATED_STOP' and (
                        profile.get('approved_stopping_view')or profile.get('primary_arrival')
                        or isinstance(track,JackieLowerHalfYellowTrack)
                            and supervised_search_freshness_scope(context,mission,run)):
                    # Unknown proximity is not completion for either authorized
                    # cooperative follower. Reuse genuine STOP-gated recovery;
                    # forward still requires fresh qualified arrival geometry.
                    raise _FollowerObservationPause('follower_visual_geometry_requires_reacquisition')
                if profile.get('approved_stopping_view')or profile.get('primary_arrival'):
                    if decision=='APPROACH' and actions>=forward_cutoff:
                        return reassess_motion_limit()
                if (decision=='APPROACH'and actions>=forward_cutoff
                        and run.follower=='mayday'and isinstance(track,JackieLowerHalfYellowTrack)
                        and supervised_search_freshness_scope(context,mission,run)):
                    return failed('follower_homing_budget_exhausted',arrival_unverified=True)
                if decision=='APPROACH' and actions<forward_cutoff:
                    if getattr(context,'guided_walking_enabled',False):
                        from guided_walking import follower_walk
                        result=follower_walk(context,mission,run,initial=last_frame,row=last,
                            reader=reader,track=track,profile=profile,range_adapter=range_adapter,
                            identity_detector=navigation_identity_detector,deadline=deadline,
                            remaining_actions=min(movement_limit,forward_cutoff)-actions)
                        stationary_stop=result['stop_result']
                        actions+=result['actions_consumed']
                        if result['motion_executed']:completed_forward_actions+=result['actions_consumed']
                        run.angular_result=dict(kind='guided_forward',completed=result['ok'],
                            native_result=result,stop_verified=stationary_stop.get('ok')is True,
                            actions_consumed=result['actions_consumed'])
                        if result.get('ok')is not True:return failed(result.get('reason','guided_follower_STOP_failed'))
                        if not result['motion_executed']:
                            if result.get('source_reacquisition_required') is True:
                                raise _FollowerObservationPause('guided_source_not_current')
                            return failed(result.get('reason','guided_follower_STOP_failed'))
                        frame_floor=track.last_stamp;last_received=time.monotonic()
                        track.clear('POST_GUIDED_STOP_REFRESH_REQUIRED')
                        arrivals=[];last=None;last_frame=None;terminal_window=[]
                        run.robot_states[run.follower]='FOLLOWER_WAITING'
                        continue
                    moved=motion(FIND_MARVIN_FORWARD_SPEED_MPS,0.)
                    if moved is None:continue
                    if not moved:return failed('follower_approach_or_stop_failed')
                    arrivals=[]
                    continue
                # Unknown proximity is successful audio-to-visual finding, not
                # invented physical arrival. Both outcomes require real nativeSTOP.
                range_pending=qualified_arrival_view(arrivals,profile)=='camera_lidar'
                proof=context._marvin_cooperative_final_stop()
                if proof.get('ok')is not True or not current():return failed('follower_final_stop_unverified')
                if range_pending:
                    from cooperative_camera_lidar import decision as range_decision,native_scope
                    range_scope=native_scope(proof,run,mission)
                    if range_scope is None:return failed('follower_final_STOP_scope_unverified')
                    if range_decision(arrivals,profile['camera_lidar_arrival'],scope=range_scope)!='STOP_CAMERA_LIDAR':
                        raise _FollowerObservationPause('camera_lidar_stationary_pair_requires_refresh')
                return finished(decision,proof)
            except _FollowerObservationPause as exc:
                changed_source=str(exc)=='leader_camera_source_changed'
                run.recover(run.follower,str(exc),deadline=deadline,
                    source_floor=None if changed_source else track.last_stamp)
                if changed_source and type(reader)is LeaderCamera:
                    reader=LeaderCamera(run.follower)
                track.clear('PAUSE_REQUIRES_FRESH_VISUAL_LOCK')
                if destination_tag is not None:destination_tag.clear()
                terminal_hold_scope=None;sensor_qualified_at=None
                terminal_window=[];terminal_native_frames.clear()
                arrivals=[];last=None;last_frame=None;camera_retry=None
                continue
        if test:
            proof=context._marvin_cooperative_final_stop()
            if proof.get('ok')is not True or not current():return failed('audio_test_final_STOP_unverified')
            run.homing_ready=False
            return dict(ok=True,completed=True,state='AUDIO_TURN_TEST_STOPPED',actions_executed=actions,
                translation_authorized=False,leader_visual=last,visual_leader_acquired=bool(last and last.get('acquired')),
                stop_result=proof,robot_id=run.follower,leader_id=run.leader,mission_id=mission.mission_id,parent_mission_id=run.parent.mission_id)
        if camera_retry is not None:
            return failed(camera_retry['last_failure'],camera_evidence=camera_retry.get('last_evidence'),
                acquisition_budget_exhausted='existing_mission_deadline')
        if actions>=movement_limit and(profile.get('approved_stopping_view')or profile.get('primary_arrival')):
            return reassess_motion_limit()
        return failed('follower_homing_budget_exhausted',actions_executed=actions)
    except OperatorArrivalComplete as accepted:
        return operator_finished(accepted.result)
    except Exception as exc:
        reason=str(exc) if isinstance(exc,RuntimeError) and str(exc).startswith('cooperative_recovery_') else 'follower_homing:'+type(exc).__name__
        return failed(reason)
