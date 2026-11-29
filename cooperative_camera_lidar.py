"""Scoped housing-range arrival evidence within the existing follower.

No transport, publisher, motion controller, retries, or background task here.
Recorded housing geometry is independent of the arrival-distance comparison.
"""
import copy
import hashlib
import json
import math
import statistics
import time
from pathlib import Path

CONFIG = Path(__file__).with_name('config')/'cooperative_camera_lidar.json'
MAYDAY_CONFIG = CONFIG.with_name('cooperative_camera_lidar_mayday.json')
GEOMETRY_CONTINUITY = 'scoped_leader_reflector_geometry_continuity'


def _reflector_raw_runs(scan, model):
    """Same complete, consecutive cylinder-bounded runs as image association."""
    diameter=(model.get('reflector_geometry')or{}).get('diameter_m',.020)
    runs=[];part=[]
    for index,r in enumerate(scan['ranges']):
        if type(r)not in(int,float)or not math.isfinite(r)or not scan['range_min']<=r<=scan['range_max']:continue
        point=dict(raw_index=index,raw_angle_rad=scan['angle_min']+index*scan['angle_increment'],range_m=r)
        step=.10
        if (model.get('reflector_geometry')or{}).get('cylinder_bounded_run_segmentation')is True and part:
            step=min(step,diameter+2*max(r,part[-1]['range_m'])*abs(math.sin(scan['angle_increment'])))
        if part and(index!=part[-1]['raw_index']+1 or abs(r-part[-1]['range_m'])>step):runs.append(part);part=[]
        part.append(point)
    if part:runs.append(part)
    return runs


def _cylinder_geometry(part, increment, policy):
    """Existing registered diameter, sampling envelope and arc-fit tolerance.

    All returns participate. Fitted centre/radius identify the surface; the
    reported distance remains the median of the measured surface returns.
    """
    import numpy as np
    p=policy['reflector_arrival'];diameter=p['pole_diameter_m']
    ix=[q['raw_index']for q in part]
    if not p['minimum_returns_per_surface']<=len(ix)<=p['maximum_returns']or ix!=list(range(ix[0],ix[0]+len(ix))):return None
    xy=np.array([[q['range_m']*math.cos(q['raw_angle_rad']),q['range_m']*math.sin(q['raw_angle_rad'])]for q in part])
    if not np.isfinite(xy).all()or any(q['range_m']<=0 for q in part):return None
    median=statistics.median(q['range_m']for q in part);cell=median*abs(math.sin(increment))
    span=max(float(np.linalg.norm(a-b))for a in xy for b in xy)
    if not max(0.,diameter-2*cell)<=span<=diameter+2*cell:return None
    solution,_,rank,_=np.linalg.lstsq(np.column_stack((2*xy,np.ones(len(xy)))),np.sum(xy*xy,axis=1),rcond=None)
    radius2=solution[2]+sum(solution[:2]**2)
    if rank!=3 or radius2<=0:return None
    radius=math.sqrt(radius2);residual=float(max(abs(np.linalg.norm(xy-solution[:2],axis=1)-radius)))
    if abs(radius-diameter/2)>cell or residual>p['maximum_arc_fit_residual_m']:return None
    T=np.array(policy['model']['T_camera_optical_from_lidar'])
    # Registered camera is ahead of chassis/self returns. A behind-camera
    # surface cannot be the previously identified leader's reflector.
    if any((T[:3,:3]@np.array([*q,0.])+T[:3,3])[2]<=0 for q in xy):return None
    return dict(center_sensor_xy_m=solution[:2].tolist(),circle_radius_m=radius,
        maximum_arc_residual_m=residual,native_point_span_m=span,angular_cell_m=cell)


def _target_lock_current(row, image_sha256):
    lock=row.get('reflector_target_lock')or{}
    return bool(row.get('state')in('ACQUIRING','TRACKING')
        and lock.get('policy')in('native_id0_and_connected_yellow','native_id0_acquired_yellow_lock')
        and lock.get('leader_locked')is True and lock.get('leader_id')==row.get('leader_id')
        and lock.get('follower_id')==row.get('follower_id')
        and lock.get('source_image_sha256')==image_sha256
        and all(lock.get(k)==row.get(k)for k in('source_frame_stamp_ns','source_session','publisher_gid'))
        and type(lock.get('acquisition_source_stamp'))is int and lock['acquisition_source_stamp']<=row['source_frame_stamp_ns'])


def _geometry_anchor_current(anchor, row, scope, policy, image_sha256):
    """Old evidence is object identity only, never current range or freshness."""
    try:
        lock=row['reflector_target_lock'];old=anchor['target_lock']
        if (not _target_lock_current(row,image_sha256)or anchor['scope']!=scope
                or anchor['identity_registration_basis']!='verified_leader_reflector_surface'
                or anchor['policy_sha256']!=policy['policy_sha256']
                or anchor['leader_id']!=policy['leader_id']or anchor['follower_id']!=policy['robot_id']
                or anchor['camera_stamp_ns']>=row['source_frame_stamp_ns']
                or old['source_frame_stamp_ns']!=anchor['camera_stamp_ns']
                or old['source_image_sha256']!=anchor['image_sha256']
                or old['acquisition_source_stamp']>anchor['camera_stamp_ns']
                or any(old[k]!=lock[k]for k in('acquisition_source_stamp','source_session','publisher_gid'))):return False
        # Existing navigation association margin and stationary scale spread.
        a,b=old['bbox'],lock['bbox'];ca,cb=old['centroid'],lock['centroid']
        if abs(ca['x']-cb['x'])>.1*row['image_width']or abs(ca['y']-cb['y'])>.1*row['image_height']:return False
        spread=policy['reflector_arrival']['terminal_alignment']['maximum_stationary_scale_spread']
        if any(min(x,y)<=0 or max(x,y)/min(x,y)-1>spread for x,y in
            ((a['x2']-a['x1'],b['x2']-b['x1']),(a['y2']-a['y1'],b['y2']-b['y1']))):return False
        return True
    except (KeyError,TypeError,ValueError):return False


def geometry_continuity_reflector_runs(row, scan, scope, policy, anchor, image_sha256):
    """Unique fresh cylinder at a positively identified, unchanged STOP scope.

    Does not inspect reflector pixels. No hold flag, nearest-return ranking,
    stale range reuse, movement extrapolation or automatic mount calibration.
    """
    import numpy as np
    if not anchor:return [],dict(reason='reflector_identity_anchor_unavailable')
    if not _geometry_anchor_current(anchor,row,scope,policy,image_sha256):return [],dict(reason='reflector_identity_scope_or_target_changed')
    old=_cylinder_geometry(anchor['reference_surface_run']['selected_returns'],anchor['scan_increment_rad'],policy)
    if old is None:return [],dict(reason='identity_anchor_cylinder_geometry_unqualified')
    matches=[]
    for part in _reflector_raw_runs(scan,policy['model']):
        current=_cylinder_geometry(part,scan['angle_increment'],policy)
        if current is None:continue
        allowance=max(policy['reflector_arrival']['maximum_arc_fit_residual_m'],old['angular_cell_m']+current['angular_cell_m'])
        delta=float(np.linalg.norm(np.array(current['center_sensor_xy_m'])-old['center_sensor_xy_m']))
        if delta<=allowance:matches.append(dict(selected_returns=part,
            median_range_m=statistics.median(p['range_m']for p in part),
            association_basis=GEOMETRY_CONTINUITY,geometry=current,
            identity_displacement_m=delta,identity_sampling_envelope_m=allowance))
    if len(matches)!=1:return [],dict(reason='reflector_identity_not_unique'if matches else'reflector_identity_run_unavailable',matching_runs=len(matches))
    return matches,dict(reason='associated_geometry_continuity',matching_runs=1)


def camera_confirmed_reflector_runs(value, row, scan, model, *, leader='mayday'):
    """Candidate geometric association, independent of stopping distance.

    Existing yellow identity selects the robot. Complete raw runs must agree
    with the installed20mm cylindrical surface AND actual upright image edges.
    No stored PCB similarity, nearest-return choice or arrival-range filtering.
    """
    import cv2
    import numpy as np
    gray=cv2.imdecode(np.frombuffer(value['frame'].data,np.uint8),cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.shape!=(480,640):return [],dict(reason='native_image_invalid')
    box=row.get('bbox')or{};centroid=row.get('centroid')or{}
    assembly=model.get('reflector_geometry')
    if assembly is None and leader=='mayday':
        assembly=dict(diameter_m=.020,vertical_levels_m=(-.0375,-.030,-.0225,-.015,-.0075,0.,.0075,.015,.0225,.030,.0375),image_side='RIGHT')
    if not assembly:return [],dict(reason='target_reflector_geometry_unavailable')
    diameter=assembly['diameter_m'];radius=diameter/2
    side=assembly['image_side']
    if (row.get('leader_id')!=leader or row.get('perception_policy')!='jackie_cooperative_lower_half_yellow'
            or row.get('state')not in('ACQUIRING','TRACKING') or not all(k in box for k in('x1','x2','y1','y2'))):
        return [],dict(reason=leader.title()+'_visual_identity_unavailable')
    K=np.array(model['camera_matrix']);D=np.array(model['distortion_coefficients']);T=np.array(model['T_camera_optical_from_lidar'])
    def project(x,y,z=0.):
        q=T[:3,:3]@np.array([x,y,z])+T[:3,3]
        if q[2]<=0:return None
        uv=cv2.projectPoints(q.reshape(1,3),np.zeros(3),np.zeros(3),K,D)[0].reshape(2)
        if not(0<=uv[0]<640 and 0<=uv[1]<480):return None
        inv=cv2.undistortPoints(uv.reshape(1,1,2),K,D,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,100,1e-12)).reshape(2)
        return uv if np.linalg.norm(inv-q[:2]/q[2])<=1e-6 else None
    rays=[]
    for i,r in enumerate(scan['ranges']):
        if type(r)not in(int,float)or not math.isfinite(r)or not scan['range_min']<=r<=scan['range_max']:continue
        a=scan['angle_min']+i*scan['angle_increment'];uv=project(r*math.cos(a),r*math.sin(a))
        rays.append(dict(raw_index=i,raw_angle_rad=a,range_m=r,native_pixel=None if uv is None else uv.tolist()))
    runs=[];part=[]
    for q in rays:
        step=.10
        if part and assembly.get('cylinder_bounded_run_segmentation')is True:
            # A radial jump beyond the same diameter/sampling envelope used
            # below cannot belong to this cylinder. Keep every resulting run;
            # no nearest-return selection or arrival-distance filtering.
            step=min(step,diameter+2*max(q['range_m'],part[-1]['range_m'])*abs(math.sin(scan['angle_increment'])))
        if part and(q['raw_index']!=part[-1]['raw_index']+1 or abs(q['range_m']-part[-1]['range_m'])>step):
            runs.append(part);part=[]
        part.append(q)
    if part:runs.append(part)
    accepted=[];rejected=[]
    for part in runs:
        why='complete_cylinder_run_unqualified'
        quantization_only_levels=0
        if 3<=len(part)<=32 and all(q['native_pixel']is not None for q in part):
            median=statistics.median(q['range_m']for q in part);angle=statistics.median(q['raw_angle_rad']for q in part)
            xy=np.array([[q['range_m']*math.cos(q['raw_angle_rad']),q['range_m']*math.sin(q['raw_angle_rad'])]for q in part])
            cell=median*abs(math.sin(scan['angle_increment']));span=max(np.linalg.norm(a-b)for a in xy for b in xy)
            if max(0.,diameter-2*cell)<=span<=diameter+2*cell:
                cx=(median+radius)*math.cos(angle);cy=(median+radius)*math.sin(angle)
                middle=project(cx,cy);uvs=[q['native_pixel']for q in part]
                mx=statistics.median(p[0]for p in uvs);my=statistics.median(p[1]for p in uvs)
                width=box['x2']-box['x1'];height=box['y2']-box['y1']
                # Assembly context only, never a pixel-size arrival reference.
                context=((centroid.get('x',640)<mx<box['x2']+2*max(width,height) if side=='RIGHT'
                    else box['x1']-2*max(width,height)<mx<centroid.get('x',0) if side=='LEFT' else False)
                    and box['y1']-2*height<my<centroid.get('y',0))
                levels=[];width_refusals=0;previous_level=None;continuous_surface=False
                if context and middle is not None:
                    for level_index,z in enumerate(assembly['vertical_levels_m']):
                        circle=[project(cx+radius*math.cos(a),cy+radius*math.sin(a),z)for a in np.linspace(0,2*math.pi,32)]
                        if any(p is None for p in circle):continue
                        edges=(min(p[0]for p in circle),max(p[0]for p in circle));y=int(round(statistics.median(p[1]for p in circle)))
                        a=project((median+radius)*math.cos(angle-scan['angle_increment']/2),(median+radius)*math.sin(angle-scan['angle_increment']/2),z)
                        b=project((median+radius)*math.cos(angle+scan['angle_increment']/2),(median+radius)*math.sin(angle+scan['angle_increment']/2),z)
                        if a is None or b is None or not 0<=y<480:continue
                        allowance=abs(a[0]-b[0])+1.;padding=max(edges[1]-edges[0],2*allowance)
                        l=max(0,int(edges[0]-padding));r=min(640,int(edges[1]+padding)+1);x=int(round((edges[0]+edges[1])/2))
                        if not l<x<r-1:continue
                        strip=gray[y,l:r].reshape(1,-1)
                        # Otsu splits even a clipped JPEG background containing
                        # only codes0/1. A one-code quantization fluctuation is
                        # not resolved visual evidence of a cylinder edge.
                        # Reject this image level, independently of range.
                        if int(strip.max())-int(strip.min())<=1:
                            quantization_only_levels+=1
                            continue
                        _,dark=cv2.threshold(strip,0,255,cv2.THRESH_BINARY_INV|cv2.THRESH_OTSU)
                        if dark[0,x-l]==0:continue
                        left=right=x-l
                        while left>0 and dark[0,left-1]:left-=1
                        while right<r-l-1 and dark[0,right+1]:right+=1
                        if left==0 or right==r-l-1:continue
                        observed=[left+l,right+l+1]
                        # The beam's sampling allowance belongs to ONE physical
                        # surface. Independent edge-position tolerances must not
                        # double it into an unsupported cylinder diameter: that
                        # admitted Marvin's wider dark feature as Mayday's pole.
                        width_error=abs((observed[1]-observed[0])-(edges[1]-edges[0]))
                        if max(abs(observed[i]-edges[i])for i in(0,1))<=allowance:
                            if width_error>allowance:
                                width_refusals+=1
                                continue
                            # Two isolated edges on different structures do not
                            # demonstrate one upright reflector surface. Reuse
                            # the existing two-height evidence, on adjacent
                            # samples rather than across an unsupported gap.
                            if previous_level is not None and previous_level[0]+1==level_index and previous_level[1]!=y:
                                continuous_surface=True
                            previous_level=(level_index,y)
                            levels.append(dict(y=y,z_relative_scan_m=z,observed_edges=observed,projected_edges=list(edges),sampling_allowance_pixels=allowance))
                why='camera_reflector_edges_or_assembly_context_unqualified'
                if len({p['y']for p in levels})>=assembly.get('minimum_upright_edge_levels',2) and continuous_surface:
                    accepted.append(dict(selected_returns=part,median_range_m=median,
                        image_center=[mx,my],native_point_span_m=float(span),upright_edge_levels=levels,
                        association_basis=('yellow_identified_Mayday_rear_assembly_complete20mm_run_and_projected_upright_surface_edges' if leader=='mayday' else 'yellow_identified_'+leader+'_reflector_complete_run_and_projected_upright_surface_edges')))
                    continue
                if len({p['y']for p in levels})>=2 and not continuous_surface:
                    why='camera_reflector_surface_not_continuous'
                elif width_refusals:why='camera_reflector_cylinder_width_inconsistent'
                elif quantization_only_levels and not levels:
                    why='camera_reflector_edges_below_quantization_resolution'
        if any(q['native_pixel']is not None for q in part):
            rejected.append(dict(raw_indices=[q['raw_index']for q in part],reason=why,
                quantization_only_levels=quantization_only_levels))
    return accepted,dict(reason='associated'if accepted else'reflector_region_unassociated',candidate_rejections=rejected)


def load_policy(*, primary_arrival=False, follower='jackie', leader='mayday'):
    # Mayday's supervised primary-arrival policy is an operator-directed copy
    # of Jackie's deployed numerical policy. Provenance is stored in that file.
    # Keep the legacy non-primary path restricted to Jackie.
    if (follower,leader)==('jackie','mayday'):
        config=CONFIG
    elif primary_arrival and (follower,leader)==('mayday','jackie'):
        config=MAYDAY_CONFIG
    else:return None
    if not config.exists():
        return None
    raw=config.read_bytes();p=json.loads(raw)
    if p.get('enabled') is not True:
        return None
    if primary_arrival:
        goal=p['reflector_arrival']['components']['image_right_pole']
        # Role-specific endpoint configuration; association and STOP rules stay shared.
        endpoint=(.395,.0395,.4345)if follower=='mayday'else(.359,.0359,.4345)
        if ((p['robot_id'],p['leader_id'])!=(follower,leader)or goal.get('reference_validated')is not True
                or (goal.get('reference_m'),goal.get('empirical_tolerance_m'),
                    goal.get('upper_boundary_m'))!=endpoint):
            raise ValueError('supervised_reflector_endpoint_policy_not_reviewed')
    else:
        if (p['robot_id'],p['leader_id'],p['reference_m'],p['additional_acceptance_tolerance_m']) != ('jackie','mayday',.342,.005):
            raise ValueError('camera_lidar_policy_not_reviewed')
        if hashlib.sha256((CONFIG.parent/p['reference_image']).read_bytes()).hexdigest()!=p['reference_sha256']:
            raise ValueError('camera_lidar_reference_hash_mismatch')
    return dict(p,policy_sha256=hashlib.sha256(raw).hexdigest())


def boundary(policy):
    import numpy as np
    # Match the native float32 representation, not an extra physical tolerance.
    return float(np.float32(policy['reference_m']+policy['additional_acceptance_tolerance_m']))


def native_scope(proof,run,mission):
    if not proof or proof.get('ok') is not True or proof.get('native_operation')!='STOP':return None
    from robot_bridge.http_response import _controller_fields
    try:
        c=_controller_fields(proof['stop_certificate'],stopped=True)
        if (proof['robot_id']!=run.follower or proof['child_mission_id']!=mission.mission_id
                or proof['parent_mission_id']!=run.parent.mission_id or c['last_operation']!=3
                or c['last_request_accepted']is not True
                or c['generation']!=c['last_request_generation']
                or c['sequence']!=c['last_request_sequence']):return None
        return dict(parent_mission_id=run.parent.mission_id,mission_id=mission.mission_id,
            control_generation=run.generation,controller_session=c['controller_session'],
            bridge_epoch=c['bridge_epoch'],native_generation=c['generation'])
    except (KeyError,TypeError,ValueError):return None


def live_source_binding(value, observation, scope, policy):
    """Use verified live provenance; measured intrinsics/extrinsics stay fixed.

    Registration is not current motion authority. The caller still requires
    current frame/scan ages, a same-controller scoped STOP and mission authority.
    Capture-session IDs remain provenance for the calibration, not eternal IDs.
    """
    source = observation.get('source_verification') or {}
    native = observation.get('native') or {}
    historical = policy['model']['camera_binding']
    follower=policy['robot_id'];domain=42 if follower=='mayday'else 43
    host='minipupperv2'if follower=='mayday'else'jackie'
    if (source.get('robot_id') != follower or source.get('domain_id') != domain
            or historical.get('robot_id') != follower or historical.get('domain_id') != domain
            or value.get('robot_id') != follower or value.get('domain_id') != domain
            or value.get('hostname') != host
            or value.get('lidar_publishers_count') != 1
            or any(type(value.get(k)) is not str or not value[k]
                for k in ('source_session', 'publisher_gid', 'lidar_publisher_gid'))
            or type(native.get('producer_session')) is not str or not native['producer_session']
            or source.get('producer_session') != native.get('producer_session')
            or any(source.get(k) != scope.get(k) for k in ('controller_session', 'bridge_epoch'))
            or not source.get('controller_session') or not source.get('bridge_epoch')):
        return None
    return dict(robot_id=follower, domain_id=domain, camera_session=value['source_session'],
        camera_publisher_gid=value['publisher_gid'], lidar_publisher_gid=value['lidar_publisher_gid'],
        scan_producer_session=native['producer_session'], controller_session=source['controller_session'],
        bridge_epoch=source['bridge_epoch'], policy_sha256=policy['policy_sha256'])


class HousingRange:
    def __init__(self,policy,*,clock=time.monotonic,proximity_only=False):
        from semantic_vision import JpegFrame
        self.p=policy;self.clock=clock;self.hold=False;self.last_stamp=None;self.last_scan=None;self.last_reason='not_observed';self.diagnostics={}
        self.proximity_only=proximity_only
        self.follower=policy['robot_id'];self.leader=policy['leader_id']
        self.live_binding = None
        self.geometry_anchor = None
        data=(CONFIG.parent/policy['reference_image']).read_bytes()if not proximity_only else None
        self.seed=JpegFrame(data,640,480,'reference-not-live',1,0.)if data else None
        option=policy.get('reflector_arrival')or{}
        self.reflector=ReflectorAssembly(option)if option.get('enabled')is True and not proximity_only else None

    def observe(self,value,row,observation,scope,*,evidence_use='arrival'):
        """Return bounded evidence; unavailable range never becomes zero or authority."""
        from cooperative_leader_vision import frame_current,MAX_AGE,JackieLowerHalfYellow
        from lidar_perception import MAXIMUM_EFFECTIVE_AGE_SECONDS
        from marvin_local_tracker import MarvinLocalTracker
        import cv2
        import numpy as np
        now=self.clock();p=self.p
        if evidence_use not in ('arrival','stop_candidate'):return None
        if evidence_use=='stop_candidate' and not (scope or{}).get('guided_active'):return None
        if evidence_use=='arrival' and (scope or{}).get('guided_active'):return None
        self.diagnostics=dict(evaluated_monotonic=now,scope_present=bool(scope),
            observation_present=bool(observation),previous_camera_stamp=self.last_stamp,
            previous_scan_stamp=self.last_scan)
        if self.reflector is not None:self.reflector.diagnostics={}
        try:
            self.last_reason='STOP_scope_or_observation_not_current'
            if not scope or not observation or not frame_current(value,self.follower,now):return None
            if (row.get('perception_policy')!=JackieLowerHalfYellow.POLICY
                    or row.get('leader_id')!=self.leader or row.get('state')not in ('ACQUIRING','TRACKING')):return None
            self.last_reason='camera_binding_mismatch'
            binding=p['model']['camera_binding']
            live = live_source_binding(value, observation, scope, p) if self.proximity_only else None
            if observation.get('source_verification') and self.proximity_only and live is None:
                self.last_reason='live_sensor_binding_unverified';return None
            if live is None and (value['source_session']!=binding['source_session']or value['publisher_gid']!=binding['publisher_gid']):return None
            if live != self.live_binding:
                self.hold=False;self.last_stamp=None;self.last_scan=None
                self.geometry_anchor=None
                self.live_binding=copy.deepcopy(live)
            if self.geometry_anchor is not None and self.geometry_anchor['scope']!=scope:
                self.geometry_anchor=None  # No unmeasured extrapolation through a turn/walk.
            self.diagnostics['live_source_binding']=copy.deepcopy(live)
            if (value['frame'].width,value['frame'].height)!=(640,480):return None
            self.last_reason='scan_pair_timing_or_identity_invalid'
            scan=observation['scan'];native=observation['native'];received=observation['received_monotonic_seconds'];age=observation['age_at_receipt_seconds']
            self.diagnostics.update(scan_receipt_monotonic=received,scan_age_at_receipt=age,
                scan_effective_age_seconds=age+now-received,
                camera_scan_source_gap_seconds=abs(value['source_frame_stamp_ns']-native['source_stamp_ns'])/1e9,
                scan_period_seconds=scan['scan_time'],pairing_passed=False)
            if (scan['frame_id']!='lidar_link' or native['producer_session']!=(live['scan_producer_session'] if live else p['lidar_producer_session'])
                    or not 0<=age+now-received<=MAXIMUM_EFFECTIVE_AGE_SECONDS
                    or now<received or not math.isfinite(age)
                    or not 0<scan['scan_time']<=.5  # Preserve the independent native scan-period bound.
                    or abs(value['source_frame_stamp_ns']-native['source_stamp_ns'])/1e9>scan['scan_time']):return None
            self.diagnostics['pairing_passed']=True
            if self.proximity_only:
                if ((self.last_stamp is not None and value['source_frame_stamp_ns']<=self.last_stamp)
                        or(self.last_scan is not None and native['source_stamp_ns']<=self.last_scan)):
                    self.last_reason='camera_or_scan_not_advancing';return None
                runs,diagnostic=camera_confirmed_reflector_runs(value,row,scan,p['model'],leader=self.leader)
                self.diagnostics.update(diagnostic)
                self.last_reason=diagnostic['reason']
                image_runs=bool(runs)
                if not runs:
                    runs,geometry_diagnostic=geometry_continuity_reflector_runs(row,scan,scope,p,
                        self.geometry_anchor,hashlib.sha256(value['frame'].data).hexdigest())
                    self.diagnostics['geometry_association']=geometry_diagnostic
                if not runs:return None
                evaluated=self.clock()
                if not frame_current(value,self.follower,evaluated):
                    self.last_reason='camera_expired_during_reflector_association';return None
                if not 0<=age+evaluated-received<=MAXIMUM_EFFECTIVE_AGE_SECONDS:
                    self.last_reason='scan_expired_during_reflector_association';return None
                # Whole-run medians, then the farthest associated reflector.
                # Neither selection nor association uses the stopping boundary.
                median=max(r['median_range_m']for r in runs)
                result=dict(arrival_method='camera_confirmed_lidar_proximity',arrival_eligible=evidence_use=='arrival',
                    associated_runs=runs,median_range_m=median,
                    selected_returns=sorted([q for run in runs for q in run['selected_returns']],key=lambda q:q['raw_index']),
                    at_boundary=median<=p['reflector_arrival']['components']['image_right_pole']['upper_boundary_m'],
                    policy_sha256=p['policy_sha256'],scope=copy.deepcopy(scope),
                    image_sha256=hashlib.sha256(value['frame'].data).hexdigest(),
                    camera_stamp_ns=value['source_frame_stamp_ns'],camera_session=value['source_session'],
                    camera_publisher_gid=value['publisher_gid'],scan_stamp_ns=native['source_stamp_ns'],
                    scan_producer_session=native['producer_session'],scan_sequence=native['acquisition_sequence'],
                    scan_receipt_monotonic=received,scan_age_at_receipt=age,scan_time_seconds=scan['scan_time'],
                    association_evaluated_monotonic=evaluated,scan_effective_age_at_association=age+evaluated-received,
                    camera_effective_age_at_association=value['source_age_at_receipt_bound_seconds']+evaluated-value['received_monotonic_seconds'],
                    association_basis=('camera_identified_Mayday_installed_rear_reflector_geometry'if self.leader=='mayday'else'camera_identified_'+self.leader+'_installed_reflector_geometry'),
                    metric_reference=('lidar_sensor_to_Mayday_installed_rear_reflector_surface'if self.leader=='mayday'else'lidar_sensor_to_'+self.leader+'_installed_reflector_surface'),
                    **(dict(live_source_binding=copy.deepcopy(live),
                        source_verification=copy.deepcopy(observation['source_verification'])) if live else {}))
                self.last_stamp=result['camera_stamp_ns'];self.last_scan=result['scan_stamp_ns']
                self.hold=self.hold or result['at_boundary']
                if not image_runs:
                    evidence_scan=copy.deepcopy(scan)
                    evidence_scan['ranges']=[r if type(r)in(int,float)and math.isfinite(r)else None for r in scan['ranges']]
                    result.update(geometry_identity_anchor=copy.deepcopy(self.geometry_anchor),
                        geometry_scan=evidence_scan)
                elif len(runs)==1 and _target_lock_current(row,result['image_sha256']):
                    self.geometry_anchor=dict(scope=copy.deepcopy(scope),policy_sha256=p['policy_sha256'],
                        follower_id=self.follower,leader_id=self.leader,
                        camera_stamp_ns=result['camera_stamp_ns'],image_sha256=result['image_sha256'],
                        scan_stamp_ns=result['scan_stamp_ns'],scan_increment_rad=scan['angle_increment'],
                        target_lock=copy.deepcopy(row['reflector_target_lock']),
                        identity_registration_basis='verified_leader_reflector_surface',
                        reference_surface_run=dict(median_range_m=runs[0]['median_range_m'],selected_returns=[
                            {k:q[k]for k in('raw_index','raw_angle_rad','range_m')}for q in runs[0]['selected_returns']]),
                        live_source_binding=copy.deepcopy(live))
                self.last_reason='associated_reflector_proximity'
                return result
            if self.reflector is not None:
                candidate=self.reflector.observe(value,row,scan,p['model'])
                if candidate is not None:
                    if not frame_current(value,self.follower,self.clock()):
                        self.last_reason='reflector_camera_expired_during_association';return None
                    evaluated=self.clock()
                    if not 0<=age+evaluated-received<=MAXIMUM_EFFECTIVE_AGE_SECONDS:
                        self.last_reason='reflector_scan_expired_during_association';return None
                    result=dict(candidate,association_evaluated_monotonic=evaluated,
                        scan_effective_age_at_association=age+evaluated-received,
                        camera_effective_age_at_association=value['source_age_at_receipt_bound_seconds']+evaluated-value['received_monotonic_seconds'],
                        policy_sha256=p['policy_sha256'],scope=copy.deepcopy(scope),
                        image_sha256=hashlib.sha256(value['frame'].data).hexdigest(),
                        camera_stamp_ns=value['source_frame_stamp_ns'],camera_session=value['source_session'],
                        camera_publisher_gid=value['publisher_gid'],scan_stamp_ns=native['source_stamp_ns'],
                        scan_producer_session=native['producer_session'],scan_sequence=native['acquisition_sequence'],
                        scan_receipt_monotonic=received,scan_age_at_receipt=age,scan_time_seconds=scan['scan_time'])
                    if ((self.last_stamp is None or result['camera_stamp_ns']>self.last_stamp)
                            and(self.last_scan is None or result['scan_stamp_ns']>self.last_scan)):
                        self.last_stamp=result['camera_stamp_ns'];self.last_scan=result['scan_stamp_ns']
                        self.hold=self.hold or result['at_boundary']
                    self.last_reason=self.reflector.last_reason
                    return result
            self.last_reason='housing_template_not_matched'
            tracker=MarvinLocalTracker(self.seed,p['housing_bbox']);body=tracker.update(value['frame'])
            if body is None:
                if self.reflector is not None:
                    self.last_reason='reflector_association_unavailable:'+self.reflector.last_reason+';housing_template_not_matched'
                return None
            dx=body['x1']-p['housing_bbox']['x1'];dy=body['y1']-p['housing_bbox']['y1']
            center=((body['x1']+body['x2'])/2,(body['y1']+body['y2'])/2)
            offset=(row['centroid']['x']-center[0],row['centroid']['y']-center[1]);limits=p['yellow_offset_envelope']
            self.last_reason='housing_yellow_assembly_view_not_supported'
            if not all(limits[k][0]<=v<=limits[k][1]for k,v in zip(('x','y'),offset)):return None
            polygon=np.array(p['surface_polygon'],np.float32)+[body['x1'],body['y1']]
            K=np.array(p['model']['camera_matrix']);D=np.array(p['model']['distortion_coefficients']);T=np.array(p['model']['T_camera_optical_from_lidar']);selected=[]
            for i,r in enumerate(scan['ranges']):
                if type(r)not in (int,float)or not math.isfinite(r)or not scan['range_min']<=r<=scan['range_max']:continue
                a=scan['angle_min']+i*scan['angle_increment'];q=T[:3,:3]@np.array([r*math.cos(a),r*math.sin(a),0])+T[:3,3]
                if q[2]<=0:continue
                uv=cv2.projectPoints(q.reshape(1,3),np.zeros(3),np.zeros(3),K,D)[0].reshape(2)
                if not(0<=uv[0]<640 and 0<=uv[1]<480):continue
                inv=cv2.undistortPoints(uv.reshape(1,1,2),K,D,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,100,1e-12)).reshape(2)
                if np.linalg.norm(inv-q[:2]/q[2])>1e-6:continue
                if cv2.pointPolygonTest(polygon.astype(np.float32),tuple(float(v)for v in uv),False)>=0:
                    selected.append(dict(raw_index=i,raw_angle_rad=a,range_m=r,native_pixel=uv.tolist()))
            self.last_reason='projected_housing_cluster_not_unique_or_insufficient'
            if not p['minimum_returns']<=len(selected)<=32:return None
            # Reject the entire ambiguous set; do not trim a nearest subcluster.
            if any(b['raw_index']-a['raw_index']>2 for a,b in zip(selected,selected[1:])):return None
            ranges=[q['range_m']for q in selected];median=statistics.median(ranges)
            if min(ranges)<=0 or max(ranges)/min(ranges)-1>p['maximum_consistency_spread']:return None
            if not frame_current(value,self.follower,self.clock()):return None
            result=dict(policy_sha256=p['policy_sha256'],scope=copy.deepcopy(scope),
                image_sha256=hashlib.sha256(value['frame'].data).hexdigest(),
                camera_stamp_ns=value['source_frame_stamp_ns'],camera_session=value['source_session'],
                camera_publisher_gid=value['publisher_gid'],scan_stamp_ns=native['source_stamp_ns'],
                scan_producer_session=native['producer_session'],scan_sequence=native['acquisition_sequence'],
                scan_receipt_monotonic=received,scan_age_at_receipt=age,scan_time_seconds=scan['scan_time'],
                body_bbox=body,body_quality=tracker.preview_diagnostics()['quality'],selected_returns=selected,
                median_range_m=median,at_boundary=median<=boundary(p),
                association_basis='existing_local_housing_template_plus_yellow_assembly_and_projected_surface',
                metric_reference='lidar_sensor_to_Mayday_upper_housing')
            # Only advancing camera AND native scan evidence can initiate a hold.
            if ((self.last_stamp is None or result['camera_stamp_ns']>self.last_stamp)
                    and (self.last_scan is None or result['scan_stamp_ns']>self.last_scan)):
                self.last_stamp=result['camera_stamp_ns'];self.last_scan=result['scan_stamp_ns']
                self.hold=self.hold or result['at_boundary']
            self.last_reason='associated'
            return result
        except (KeyError,TypeError,ValueError,OverflowError):
            self.last_reason='camera_lidar_evidence_invalid'
            return None


def proximity_identity_current(frames, *, now=None, follower='jackie', leader='mayday'):
    from cooperative_leader_vision import MAX_AGE,MAX_OBSERVATION_INTERVAL_SECONDS,JackieLowerHalfYellow,IDS
    if {follower,leader}!=set(IDS):return False
    now=time.monotonic()if now is None else now
    try:
        if len(frames)!=3:return False
        stamps=[r['source_frame_stamp_ns']for r in frames]
        counts=[r['persistent_frames']for r in frames]
        identities={(r['source_session'],r['publisher_gid'])for r in frames}
        last=frames[-1];proof=last.get('camera_lidar')or{}
        if (not all(type(s)is int for s in stamps)or not stamps[0]<stamps[1]<stamps[2]
                or len(identities)!=1 or not all(type(n)is int and n>=1 for n in counts)
                or counts!=list(range(counts[0],counts[0]+3))
                or last.get('acquired')is not True or last.get('role_identity_confirmed')is not True
                or last.get('state')!='TRACKING'
                or any(r.get('leader_id')!=leader or r.get('follower_id')!=follower
                    or r.get('perception_policy')!=JackieLowerHalfYellow.POLICY
                    or r.get('visual_streak_source_stamp_ns')!=last.get('visual_streak_source_stamp_ns')for r in frames)
                or not all(0<=r['source_age_at_receipt_bound_seconds']<MAX_AGE for r in frames)
                or not all(0<b['received_monotonic_seconds']-a['received_monotonic_seconds']<MAX_OBSERVATION_INTERVAL_SECONDS for a,b in zip(frames,frames[1:]))
                or now<last['received_monotonic_seconds']
                or not 0<=last['source_age_at_receipt_bound_seconds']+now-last['received_monotonic_seconds']<MAX_AGE):return False
        return True
    except (KeyError,TypeError,ValueError,OverflowError):return False


def proximity_decision(frames,policy,*,scope=None,now=None):
    """Fresh associated Mayday reflector endpoint plus native Marvin ID0.

    Yellow context establishes the reflector association at observation time.
    A continuing yellow lock is not a completion requirement. Both observations
    retain their actual source timing and the existing mission/STOP scope.
    """
    return _proximity_decision(frames,policy,scope=scope,now=now,require_tag=True)


def proximity_range_decision(frames,policy,*,scope=None,now=None):
    """The same current range proof for forward admission; grants no arrival."""
    return _proximity_decision(frames,policy,scope=scope,now=now,require_tag=False)


def _proximity_decision(frames,policy,*,scope,now,require_tag):
    from cooperative_leader_vision import MAX_AGE,JackieLowerHalfYellow
    from lidar_perception import MAXIMUM_EFFECTIVE_AGE_SECONDS
    now=time.monotonic()if now is None else now
    if policy is None:return None
    follower=policy['robot_id'];domain=42 if follower=='mayday'else 43
    host='minipupperv2'if follower=='mayday'else'jackie'
    try:
        if any((r.get('camera_lidar')or{}).get('arrival_eligible')is False for r in frames):return 'INVALID_VISUAL_EVIDENCE'
        if not 1<=len(frames)<=3:return None
        last=frames[-1];proof=last.get('camera_lidar')or{}
        tag=last.get('marvin_apriltag')or{}
        received=last.get('received_monotonic_seconds');age=last.get('source_age_at_receipt_bound_seconds')
        if (last.get('robot_id')!=follower or last.get('domain_id')!=domain or last.get('hostname')!=host
                or not all(isinstance(last.get(k),str)and last[k]for k in ('source_session','publisher_gid'))
                or type(last.get('source_frame_stamp_ns'))is not int
                or not all(type(v)in(int,float)and math.isfinite(v)for v in (received,age))
                or now<received or not 0<=age+now-received<MAX_AGE):return None
        if require_tag and (tag.get('valid')is not True or tag.get('family')!='36h11'
                or type(tag.get('marker_id'))is not int or tag['marker_id']!=0
                or tag.get('reason')!='apriltag_id0_decoded'
                or tag.get('source_frame_stamp_ns')!=last['source_frame_stamp_ns']
                or tag.get('received_monotonic_seconds')!=received
                or any(tag.get(k)!=last.get(k)for k in ('robot_id','domain_id','hostname','source_session','publisher_gid'))
                or not isinstance(tag.get('image_sha256'),str)
                or tag['image_sha256']!=proof.get('image_sha256')):return None
        binding=policy['model']['camera_binding']
        live=proof.get('live_source_binding')
        if live is not None:
            expected=live_source_binding(last,dict(source_verification=proof.get('source_verification'),
                native=dict(producer_session=proof.get('scan_producer_session'))),scope or {},policy)
            if expected is None or live!=expected:return None
        if (not scope or proof.get('scope')!=scope
                or proof.get('arrival_method')!='camera_confirmed_lidar_proximity'
                or proof.get('policy_sha256')!=policy['policy_sha256']
                or proof.get('camera_stamp_ns')!=last['source_frame_stamp_ns']
                or proof.get('camera_session')!=last['source_session']or proof.get('camera_publisher_gid')!=last['publisher_gid']
                or (live is None and (last['source_session']!=binding['source_session']or last['publisher_gid']!=binding['publisher_gid']))
                or proof.get('scan_producer_session')!=(live['scan_producer_session'] if live else policy['lidar_producer_session'])
                or not 0<proof['scan_time_seconds']<=.5  # Preserve the independent native scan-period bound.
                or abs(proof['camera_stamp_ns']-proof['scan_stamp_ns'])/1e9>proof['scan_time_seconds']
                or now<proof['scan_receipt_monotonic']
                or not proof['scan_receipt_monotonic']<=proof['association_evaluated_monotonic']<=now
                or not 0<=proof['scan_age_at_receipt']+now-proof['scan_receipt_monotonic']<=MAXIMUM_EFFECTIVE_AGE_SECONDS
                or not 0<=proof['scan_effective_age_at_association']<=MAXIMUM_EFFECTIVE_AGE_SECONDS
                or not 0<=proof['camera_effective_age_at_association']<MAX_AGE):return None
        medians=[];indices=[]
        alternative=any(run.get('association_basis')==GEOMETRY_CONTINUITY for run in proof['associated_runs'])
        if alternative:
            scan=proof['geometry_scan'];anchor=proof['geometry_identity_anchor']
            if anchor.get('live_source_binding')!=live or anchor['scan_stamp_ns']>=proof['scan_stamp_ns']:return None
            expected,_=geometry_continuity_reflector_runs(last,scan,scope,policy,anchor,proof['image_sha256'])
            if expected!=proof['associated_runs']:return None
        for run in proof['associated_runs']:
            selected=run['selected_returns'];ix=[r['raw_index']for r in selected]
            if not 3<=len(ix)<=32 or ix!=list(range(ix[0],ix[0]+len(ix))):return None
            if run.get('association_basis')!=GEOMETRY_CONTINUITY and len({p['y']for p in run['upright_edge_levels']})<2:return None
            ranges=[r['range_m']for r in selected]
            if not all(type(r)in(int,float)and math.isfinite(r)and r>0 for r in ranges):return None
            median=statistics.median(ranges)
            if median!=run['median_range_m']:return None
            medians.append(median);indices.extend(ix)
        if not medians or len(set(indices))!=len(indices)or max(medians)!=proof['median_range_m']:return None
        limit=policy['reflector_arrival']['components']['image_right_pole']['upper_boundary_m']
        return 'STOP_CAMERA_LIDAR'if max(medians)<=limit else'APPROACH'
    except (KeyError,TypeError,ValueError,OverflowError):return None


def decision(frames,policy,*,now=None,scope=None,terminal=False):
    """Independent range path. Never changes the approved side/rear predicates."""
    now=time.monotonic()if now is None else now
    from cooperative_leader_vision import MAX_AGE,MAX_OBSERVATION_INTERVAL_SECONDS,JackieLowerHalfYellow
    from lidar_perception import MAXIMUM_EFFECTIVE_AGE_SECONDS
    if not frames:return None
    if terminal and scope is None:return None
    hold=frames[-1].get('camera_lidar_hold')is True
    if len(frames)!=3:return 'WAIT_FOR_VISUAL_CONSENSUS'if hold else None
    try:
        proofs=[f['camera_lidar']for f in frames]
        if any(p['policy_sha256']!=policy['policy_sha256']for p in proofs):raise ValueError()
        scopes=[p['scope']for p in proofs]
        if any(p!=scopes[0]for p in scopes)or(scope is not None and scope!=scopes[0]):raise ValueError()
        for keys in [('camera_stamp_ns',),('scan_stamp_ns',),('scan_sequence',)]:
            values=[p[keys[0]]for p in proofs]
            if not all(type(v)is int for v in values)or not values[0]<values[1]<values[2]:raise ValueError()
        camera_binding=policy['model']['camera_binding']
        receipts=[f['received_monotonic_seconds']for f in frames]
        if not receipts[0]<receipts[1]<receipts[2]or any(b-a>=MAX_OBSERVATION_INTERVAL_SECONDS for a,b in zip(receipts,receipts[1:])):raise ValueError()
        counts=[f['persistent_frames']for f in frames]
        if terminal:
            streaks=[f.get('visual_streak_source_stamp_ns')for f in frames]
            if (not all(type(v)is int and v>0 for v in streaks)or len(set(streaks))!=1
                    or not all(type(v)is int and v>=1 for v in counts)
                    or not counts[0]<counts[1]<counts[2]):raise ValueError()
        elif counts!=list(range(counts[0],counts[0]+3)):raise ValueError()
        if not frames[-1]['acquired']or not frames[-1]['role_identity_confirmed']:raise ValueError()
        if terminal:
            if not reflector_terminal_consensus(frames,policy):raise ValueError()
            for proof in proofs:
                evaluated=proof['association_evaluated_monotonic']
                if (not 0<=now-evaluated or evaluated<proof['scan_receipt_monotonic']
                        or not 0<=proof['scan_effective_age_at_association']<=MAXIMUM_EFFECTIVE_AGE_SECONDS
                        or not 0<=proof['camera_effective_age_at_association']<MAX_AGE):raise ValueError()
        medians=[]
        for f,p in zip(frames,proofs):
            if (f['perception_policy']!=JackieLowerHalfYellow.POLICY or f['follower_id']!='jackie'
                    or f['leader_id']!='mayday'
                    or (not terminal and(f['decision']!='ALIGNED' or abs(f['horizontal_error_pixels'])>.1*f['image_width']))
                    or f['source_frame_stamp_ns']!=p['camera_stamp_ns']
                    or f['source_session']!=p['camera_session']or f['publisher_gid']!=p['camera_publisher_gid']
                    or p['camera_session']!=camera_binding['source_session']
                    or p['camera_publisher_gid']!=camera_binding['publisher_gid']
                    or p['scan_producer_session']!=policy['lidar_producer_session']
                    or p['body_quality']<.8 or not policy['minimum_returns']<=len(p['selected_returns'])<=32
                    or not 0<=f['source_age_at_receipt_bound_seconds']<MAX_AGE
                    or not 0<=p['scan_age_at_receipt']<=MAXIMUM_EFFECTIVE_AGE_SECONDS
                    or not 0<=now-f['received_monotonic_seconds']
                    or not 0<=now-p['scan_receipt_monotonic']
                    or abs(p['camera_stamp_ns']-p['scan_stamp_ns'])/1e9>p['scan_time_seconds']):raise ValueError()
            vals=[v['range_m']for v in p['selected_returns']]
            if not all(type(v)in (int,float)and math.isfinite(v)and v>0 for v in vals):raise ValueError()
            median=statistics.median(vals)
            if median!=p['median_range_m']or max(vals)/min(vals)-1>policy['maximum_consistency_spread']:raise ValueError()
            medians.append(median)
        last=frames[-1];lastp=proofs[-1]
        if (last['source_age_at_receipt_bound_seconds']+now-last['received_monotonic_seconds']>=MAX_AGE
                or lastp['scan_age_at_receipt']+now-lastp['scan_receipt_monotonic']>MAXIMUM_EFFECTIVE_AGE_SECONDS):raise ValueError()
        import numpy as np
        # Native float32 endpoints preserve the empirical6mm envelope numerically.
        allowed_span=float(np.float32(.347))-float(np.float32(.341))
        if not any(p.get('arrival_method')=='reflector_assembly'for p in proofs):
            if policy['maximum_pair_median_spread_m']!=.006 or max(medians)-min(medians)>allowed_span:raise ValueError()
        methods=[p.get('arrival_method','housing')for p in proofs]
        if len(set(methods))!=1:raise ValueError()
        if methods[0]=='reflector_assembly':
            option=policy.get('reflector_arrival')or{}
            if option.get('enabled')is True and reflector_three_pair_boundary(proofs,option):return 'STOP_CAMERA_LIDAR'
        elif all(m<=boundary(policy)for m in medians):return 'STOP_CAMERA_LIDAR'
    except (KeyError,TypeError,ValueError,OverflowError):pass
    return 'WAIT_FOR_VISUAL_CONSENSUS'if hold else None


def reflector_pair_at_boundary(components, policy):
    """Independent role-specific envelopes; never compare a left pole to right's range."""
    goals=policy['components']
    return bool(components) and all(name in goals and goals[name].get('reference_validated',True)is True and math.isfinite(median)
        and 0<median and goals[name].get('native_lower_boundary_m',0.)<=median<=goals[name]['native_boundary_m']for name,median in components.items())


def reflector_stopping_hold(components, policy):
    goals=policy['components']
    return bool(components)and all(name in goals and goals[name].get('reference_validated',True)is True
        and math.isfinite(median)and 0<median<=goals[name]['native_boundary_m']for name,median in components.items())


def reflector_three_pair_boundary(proofs, policy):
    """Same observed surface identities and per-surface stability across three pairs."""
    try:
        if len(proofs)!=3:return False
        components=[p['reflector_components']for p in proofs]
        for proof,parts in zip(proofs,components):
            scope=proof.get('scope')or{}
            if any(not isinstance(scope.get(k),str)or not scope[k]for k in
                    ('parent_mission_id','mission_id','controller_session','bridge_epoch')):return False
            if any(type(scope.get(k))is not int or scope[k]<0 for k in('control_generation','native_generation')):return False
            flattened=[]
            for name,part in parts.items():
                if name not in policy['components']:return False
                selected=part['selected_returns']
                if not policy['minimum_returns_per_surface']<=len(selected)<=policy['maximum_returns']:return False
                if part['median_range_m']!=statistics.median(q['range_m']for q in selected):return False
                flattened.extend(dict(q,surface_id=name)for q in selected)
            flattened.sort(key=lambda q:q['raw_index'])
            if flattened!=proof['selected_returns']:return False
            indices=[q['raw_index']for q in flattened]
            if len(set(indices))!=len(indices):return False
        names=set.intersection(*(set(c)for c in components))
        if not names:return False
        if not all(reflector_pair_at_boundary({k:v['median_range_m']for k,v in c.items()},policy)for c in components):return False
        for name in names:
            medians=[c[name]['median_range_m']for c in components]
            goal=policy['components'][name]
            if not all(0<m<=goal['native_boundary_m']for m in medians):return False
            if max(medians)-min(medians)>goal['native_spread_m']:return False
        return True
    except (KeyError,TypeError,ValueError):return False


class ReflectorAssembly:
    """Additional appearance/physical-surface option inside the CAMERA_LIDAR adapter.

    The only allowed surfaces are known20mm cylinders attached to the matched PCB.
    There are no transport, command, STOP, clock-renewal or retry operations here.
    """
    def __init__(self, policy):
        from semantic_vision import JpegFrame
        self.p=policy;self.last_reason='not_observed';self.diagnostics={}
        data=(CONFIG.parent/policy['reference_image']).read_bytes()
        if hashlib.sha256(data).hexdigest()!=policy['reference_sha256']:
            raise ValueError('reflector_reference_hash_mismatch')
        self.seed=JpegFrame(data,640,480,'reflector-reference-not-live',1,0.)

    def observe(self,value,row,scan,model):
        import cv2
        import numpy as np
        from marvin_local_tracker import MarvinLocalTracker
        p=self.p;self.diagnostics={};self.last_reason='reflector_PCB_features_not_matched'
        tracker=MarvinLocalTracker(self.seed,p['pcb_bbox']);body=tracker.update(value['frame'])
        quality=tracker.preview_diagnostics()['quality'];self.diagnostics.update(pcb_quality=quality,
            pcb_reference_sha256=p['reference_sha256'],pcb_search_roi=getattr(tracker,'last_search_roi',None),
            pcb_best_candidate_bbox=getattr(tracker,'last_candidate_bbox',None))
        if body is None:return None
        center=((body['x1']+body['x2'])/2,(body['y1']+body['y2'])/2)
        offsets=[row['centroid']['x']-center[0],row['centroid']['y']-center[1]]
        self.diagnostics.update(pcb_bbox=body,yellow_relative_offset=dict(zip(('x','y'),offsets)))
        self.last_reason='reflector_yellow_assembly_view_unqualified'
        if not all(p['yellow_offset_envelope'][key][0]<=v<=p['yellow_offset_envelope'][key][1]
            for key,v in zip(('x','y'),offsets)):return None
        translation=np.array([body['x1']-p['pcb_bbox']['x1'],body['y1']-p['pcb_bbox']['y1']])
        polygons={name:np.array(points,np.float32)+translation for name,points in p['pole_polygons'].items()}
        K=np.array(model['camera_matrix']);D=np.array(model['distortion_coefficients']);T=np.array(model['T_camera_optical_from_lidar'])
        def project(xyz):
            q=T[:3,:3]@np.array(xyz)+T[:3,3]
            if q[2]<=0:return None
            uv=cv2.projectPoints(q.reshape(1,3),np.zeros(3),np.zeros(3),K,D)[0].reshape(2)
            if not(0<=uv[0]<640 and 0<=uv[1]<480):return None
            inv=cv2.undistortPoints(uv.reshape(1,1,2),K,D,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,100,1e-12)).reshape(2)
            return uv if np.linalg.norm(inv-q[:2]/q[2])<=1e-6 else None
        rays=[]
        for index,r in enumerate(scan['ranges']):
            if type(r)not in(int,float)or not math.isfinite(r)or not scan['range_min']<=r<=scan['range_max']:continue
            a=scan['angle_min']+index*scan['angle_increment'];uv=project([r*math.cos(a),r*math.sin(a),0])
            rays.append(dict(raw_index=index,raw_angle_rad=a,range_m=r,native_pixel=None if uv is None else uv.tolist()))
        self.diagnostics['projected_returns']=rays
        runs=[];current=[]
        for ray in rays:
            if current and(ray['raw_index']!=current[-1]['raw_index']+1 or abs(ray['range_m']-current[-1]['range_m'])>p['maximum_adjacent_range_step_m']):
                runs.append(current);current=[]
            current.append(ray)
        if current:runs.append(current)
        accepted={};accepted_runs=[];rejections=[]
        def interior(ray,name):
            return ray['native_pixel']is not None and cv2.pointPolygonTest(polygons[name].astype(np.float32),tuple(ray['native_pixel']),False)>=0
        def physical_surface(part,name):
            # Keep every sample, including edge points; never select nearest returns.
            if not p['minimum_returns_per_surface']<=len(part)<=p['maximum_returns']:return None
            if sum(interior(ray,name)for ray in part)<2:return None
            xy=np.array([[q['range_m']*math.cos(q['raw_angle_rad']),q['range_m']*math.sin(q['raw_angle_rad'])]for q in part])
            median=statistics.median(q['range_m']for q in part);cell=median*abs(math.sin(scan['angle_increment']))
            span=max(float(np.linalg.norm(a-b))for a in xy for b in xy)
            if not max(0.,p['pole_diameter_m']-2*cell)<=span<=p['pole_diameter_m']+2*cell:return None
            solution=np.linalg.lstsq(np.column_stack((2*xy[:,0],2*xy[:,1],np.ones(len(xy)))),np.sum(xy*xy,axis=1),rcond=None)[0]
            radius2=solution[2]+sum(solution[:2]**2)
            if radius2<=0:return None
            radius=math.sqrt(radius2)
            if abs(radius-p['pole_diameter_m']/2)>cell:return None
            residual=float(max(abs(np.linalg.norm(xy-solution[:2],axis=1)-radius)))
            if residual>p['maximum_arc_fit_residual_m']:return None
            # The known cylinder's projected footprint must match the visible
            # surface width. A distant cylinder merely behind the image box fails.
            predicted=[project([solution[0]+p['pole_diameter_m']/2*math.cos(a),solution[1]+p['pole_diameter_m']/2*math.sin(a),0])for a in np.linspace(0,2*math.pi,64)]
            predicted=[v for v in predicted if v is not None]
            if len(predicted)!=64:return None
            uv=np.array(predicted);v=float(np.median(uv[:,1]));xs=[];points=polygons[name]
            for a,b in zip(points,np.roll(points,-1,axis=0)):
                if min(a[1],b[1])<=v<max(a[1],b[1]):xs.append(float(a[0]+(v-a[1])*(b[0]-a[0])/(b[1]-a[1])))
            if len(xs)!=2:return None
            edges=[min(xs),max(xs)];predicted_edges=[float(min(uv[:,0])),float(max(uv[:,0]))]
            angular_pixels=abs(float(K[0,0])*scan['angle_increment'])*median/max(1e-9,float((T[:3,:3]@np.array([*solution[:2],0])+T[:3,3])[2]))
            if max(abs(a-b)for a,b in zip(edges,predicted_edges))>angular_pixels:return None
            return dict(median_range_m=median,selected_returns=part,point_span_m=span,
                circle_radius_m=radius,maximum_arc_residual_m=residual,
                visible_width_edges_native=edges,predicted_width_edges_native=predicted_edges,
                footprint_edge_sampling_allowance_pixels=angular_pixels)
        for run in runs:
            names=[name for name in polygons if sum(interior(q,name)for q in run)>=2]
            if not names:continue
            parts={}
            if len(names)==1:parts[names[0]]=run
            else:
                centers={name:statistics.median(q['raw_angle_rad']for q in run if interior(q,name))for name in names}
                # A merged raw run is permitted. Partition only by independently
                # identified surface bearings; all samples must remain attributable.
                for q in run:
                    name=min(names,key=lambda k:abs(q['raw_angle_rad']-centers[k]));parts.setdefault(name,[]).append(q)
            components={name:physical_surface(part,name)for name,part in parts.items()}
            if any(v is None for v in components.values()):
                rejections.append(dict(raw_indices=[q['raw_index']for q in run],reason='surface_arc_or_known_diameter_projection_not_supported'));continue
            if any(p['components'][name].get('reference_validated',True)is not True for name in components):
                rejections.append(dict(raw_indices=[q['raw_index']for q in run],reason='surface_reference_inactive'));continue
            if any(name in accepted for name in components):
                self.last_reason='reflector_multiple_competing_surface_runs';return None
            accepted.update(components);accepted_runs.append([q['raw_index']for q in run])
        self.diagnostics.update(candidate_run_rejections=rejections,associated_components=list(accepted),associated_raw_runs=accepted_runs)
        self.last_reason='reflector_surface_association_unavailable'
        if not accepted:return None
        selected=sorted([dict(q,surface_id=name)for name,v in accepted.items()for q in v['selected_returns']],key=lambda q:q['raw_index'])
        if len(selected)>32:return None
        self.last_reason='reflector_associated'
        return dict(body_bbox=body,body_quality=quality,selected_returns=selected,
            reflector_components=accepted,reflector_topology='merged'if len(accepted_runs)==1 and len(accepted)>1 else'multiple'if len(accepted)>1 else'single',
            median_range_m=statistics.median(q['range_m']for q in selected),
            at_boundary=reflector_stopping_hold({k:v['median_range_m']for k,v in accepted.items()},p),
            reflector_range_band_qualified=reflector_pair_at_boundary({k:v['median_range_m']for k,v in accepted.items()},p),
            arrival_method='reflector_assembly',association_basis='matched_PCB_and_yellow_assembly_plus_projected_known_cylinder_surface_geometry',
            metric_reference='lidar_sensor_to_Mayday_reflector_assembly')



def reflector_terminal_pose(row, policy, *, stopping_hold=False):
    """STOP-only view geometry, never an admission predicate for any movement."""
    try:
        option=policy['reflector_arrival'];terminal=option['terminal_alignment']
        proof=row['camera_lidar'];body=proof['body_bbox'];center=((body['x1']+body['x2'])/2,(body['y1']+body['y2'])/2)
        if (terminal.get('enabled')is not True or proof.get('arrival_method')!='reflector_assembly'
                or row.get('leader_id')!='mayday' or row.get('follower_id')!='jackie'
                or row.get('state')not in('ACQUIRING','TRACKING')
                or (row.get('image_width'),row.get('image_height'))!=(640,480)
                or proof['body_quality']<.8 or 'image_right_pole'not in proof['reflector_components']):return False
        margin=terminal['minimum_image_border_pixels']
        if not(margin<=body['x1']<body['x2']<=640-margin and margin<=body['y1']<body['y2']<=480-margin):return False
        for axis,index in [('x',0),('y',1)]:
            offset=row['centroid'][axis]-center[index]
            if not terminal['relative_yellow_offset_envelope'][axis][0]<=offset<=terminal['relative_yellow_offset_envelope'][axis][1]:return False
        dx=body['x1']-option['pcb_bbox']['x1'];dy=body['y1']-option['pcb_bbox']['y1']
        if not all(margin<=x+dx<=640-margin and margin<=y+dy<=480-margin for x,y in option['pole_polygons']['image_right_pole']):return False
        compare=reflector_stopping_hold if stopping_hold else reflector_pair_at_boundary
        return compare({name:part['median_range_m']for name,part in proof['reflector_components'].items()},option)
    except (KeyError,TypeError,ValueError):return False


def reflector_terminal_consensus(frames, policy):
    try:
        if len(frames)!=3 or not all(reflector_terminal_pose(row,policy)for row in frames):return False
        terminal=policy['reflector_arrival']['terminal_alignment']
        for axis in('x','y'):
            vals=[row['centroid'][axis]for row in frames]
            if max(vals)-min(vals)>terminal['maximum_centroid_span_pixels'][axis]:return False
        measures=[(r['bbox']['x2']-r['bbox']['x1'],r['bbox']['y2']-r['bbox']['y1'],r['area_pixels'])for r in frames]
        if any(min(vals)<=0 or max(vals)/min(vals)-1>terminal['maximum_stationary_scale_spread']for vals in zip(*measures)):return False
        return True
    except (KeyError,TypeError,ValueError):return False


def terminal_decision(frames, policy, *, now=None, scope=None):
    """Only valid with a separately verified current request-matched STOP scope."""
    if not scope:return None
    return decision(frames,policy,now=now,scope=scope,terminal=True)
