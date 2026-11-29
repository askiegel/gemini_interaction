"""Bounded asynchronous diagnostics only; never movement or arrival authority."""
import copy
import hashlib
import json
import math
import os
import queue
import re
import shutil
import threading
import time
import uuid
from pathlib import Path

ROOT = Path(os.environ.get('FIND_MARVIN_ARRIVAL_EVIDENCE_DIR','/home/tkieg/mayday_acceptance_runs/cooperative-arrival-evidence'))
MAX_MISSIONS = 8
MAX_EVALUATIONS = 4
MAX_FRAME_BYTES = 2 * 1024 * 1024
MAX_ASSOCIATIONS = 12
MAX_TRACKING_EVALUATIONS = 72  # bounded actions plus terminal/recovery diagnostics
MAX_SCAN_SAMPLES = 2048
MAX_SCAN_BYTES = 256 * 1024


def _json_diagnostic(value):
    if isinstance(value,float) and not math.isfinite(value):return dict(nonfinite=repr(value))
    if isinstance(value,dict):return {k:_json_diagnostic(v)for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [_json_diagnostic(v)for v in value]
    return value


def _safe_id(value):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', value):
        raise ValueError('diagnostic_mission_id_invalid')
    return value


def _predicates(rows, profile, evaluated):
    """Describe the original evaluation time; no clock or evidence is renewed."""
    from cooperative_leader_vision import MAX_AGE
    side = profile.get('approved_stopping_view') or {}
    rear = profile.get('approved_rear_stopping_view') or {}
    stamps, receipts, measures, results = [], [], [], []
    for row in rows:
        box = row.get('bbox') or {}
        width = box.get('x2', 0) - box.get('x1', 0)
        height = box.get('y2', 0) - box.get('y1', 0)
        area = row.get('area_pixels', 0)
        received = row.get('received_monotonic_seconds')
        age = row.get('source_age_at_receipt_bound_seconds')
        numeric = lambda x: type(x) in (int, float) and math.isfinite(x)
        fresh_receipt = numeric(age) and 0 <= age < MAX_AGE
        fresh_use = fresh_receipt and numeric(received) and 0 <= evaluated - received and age + evaluated - received < MAX_AGE
        stamp = row.get('source_frame_stamp_ns')
        try: advancing = not stamps or int(stamp) > int(stamps[-1]) and received > receipts[-1]
        except (ValueError, TypeError): advancing = False
        stamps.append(stamp); receipts.append(received); measures.append((width,height,area))
        geometric = lambda goal: {key: bool(type(value) in (int,float) and value >= goal.get(key, float('inf'))) for key,value in (
            ('minimum_width_pixels',width),('minimum_height_pixels',height),('minimum_yellow_pixels',area))}
        proof = row.get('rear_view_evidence') or {}
        rear_features = False
        if rear and proof:
            from cooperative_leader_vision import rear_body_qualifies
            rear_features = bool(proof.get('reference_sha256') == rear.get('reference_sha256')
                and all(proof.get(k)==row.get(k) for k in ('source_frame_stamp_ns','source_session','publisher_gid'))
                and rear_body_qualifies(proof.get('body') or {},row,rear))
        results.append(dict(source_stamp=str(stamp),fresh_at_receipt=fresh_receipt,
            fresh_at_evaluation=fresh_use,advancing_from_previous=advancing,
            acquired=row.get('acquired') is True,role_identity_confirmed=row.get('role_identity_confirmed') is True,
            aligned=row.get('decision')=='ALIGNED',width=width,height=height,yellow_area=area,
            centroid=copy.deepcopy(row.get('centroid')),side_geometry=geometric(side),
            rear_geometry=geometric(rear),rear_aspect=bool(height>0 and rear.get('aspect_min',float('inf'))<=width/height<=rear.get('aspect_max',float('-inf'))),
            rear_appearance_qualified=rear_features))
    stable = len(rows)==3 and all(min(axis)>0 and max(axis)/min(axis)-1 <= profile['visual_approach']['maximum_stationary_scale_spread'] for axis in zip(*measures))
    if profile.get('primary_arrival'):
        for result in results:
            result.update(side_geometry={'not_applicable':True},rear_geometry={'not_applicable':True},
                rear_aspect=None,rear_appearance_qualified=None)
    return dict(primary_arrival=profile.get('primary_arrival'),legacy_geometry_applicable=not bool(profile.get('primary_arrival')),
        frames=results,three_frames=len(rows)==3,scale_stable=None if profile.get('primary_arrival')else stable,
        source_advancing=all(r['advancing_from_previous'] for r in results),
        receipt_spacing_valid=len(receipts)==3 and all(type(a)in(int,float) and type(b)in(int,float) and 0<b-a<.5 for a,b in zip(receipts,receipts[1:])),
        all_fresh_at_receipt=bool(results) and all(r['fresh_at_receipt']for r in results),
        latest_fresh_at_evaluation=bool(results) and results[-1]['fresh_at_evaluation'])


class ArrivalEvidenceWriter:
    def __init__(self, root=ROOT):
        self.root=Path(root)
        self.queue=queue.Queue(maxsize=2)
        self.lock=threading.Lock()
        self.worker=None
        self.dropped=0

    def submit(self, metadata, images, callback=None, on_queued=None):
        """No HTTP, image hashing, decode, filesystem access or waiting for I/O."""
        parent=_safe_id(metadata['parent_mission_id'])
        event=uuid.uuid4().hex
        reference=dict(event_id=event,record_path=str(self.root/parent/event/'metadata.json'),
            status='queued',authoritative=False,frame_count=len(metadata['observations']))
        if on_queued:on_queued(reference)
        item=(reference,copy.deepcopy(metadata),tuple(images),callback,None)
        # Only the diagnostic startup/queue lock is held, never an authority,
        # native command or STOP lock. The writer performs all disk work.
        with self.lock:
            if self.worker is None:
                self.worker=threading.Thread(target=self._run,name='arrival-evidence',daemon=True)
                self.worker.start()
            try:self.queue.put_nowait(item)
            except queue.Full:
                # Keep the first-transition item even if final arrival follows
                # immediately. Replace only ordinary queued diagnostics. Queue
                # accounting is unchanged on replacement; the worker still
                # owes exactly one task_done for that slot.
                with self.queue.mutex:
                    if len(self.queue.queue)<self.queue.maxsize:
                        self.queue.queue.append(item);self.queue.unfinished_tasks+=1
                        self.queue.not_empty.notify()
                    else:
                        eligible=next((i for i,old in enumerate(self.queue.queue)
                            if (old[4]or{}).get('kind')!='first_range_hold'),None)
                        self.dropped+=1
                        if eligible is None:reference.update(status='dropped',reason='queue_full_preserving_first_hold')
                        else:
                            old=self.queue.queue[eligible];self.queue.queue[eligible]=item
                            old[0].update(status='dropped',reason='queue_evicted_by_final_evaluation')
        return reference

    def submit_association(self, payload):
        """Queue immutable sensor references; all copying/hash/projection/I/O is async.

        A full queue drops this diagnostic attempt rather than blocking or
        evicting a queued final STOP/arrival record. It grants no authority.
        """
        parent=_safe_id(payload['parent_mission_id']);event=uuid.uuid4().hex
        folder=('first-range-hold' if payload.get('kind')=='first_range_hold' else
            'tracking' if payload.get('kind')=='follower_tracking' else 'associations')
        reference=dict(event_id=event,record_path=str(self.root/parent/folder/event/'metadata.json'),
            status='queued',authoritative=False,frame_count=min(3,len(payload['snapshots']))if folder=='tracking'else 1)
        item=(reference,None,None,None,payload)
        # Thread startup is done at follower entry, before observations/dispatch.
        if self.worker is None:return dict(reference,status='unavailable',reason='writer_not_started')
        try:self.queue.put_nowait(item)
        except queue.Full:self.dropped+=1;reference.update(status='dropped',reason='diagnostic_queue_full')
        return reference

    def _run(self):
        while True:
            reference,metadata,images,callback,association=self.queue.get()
            try:
                if association is not None:
                    metadata,images=(self._tracking_payload(association) if association.get('kind')=='follower_tracking' else self._association_payload(association))
                self._write(reference,metadata,images)
                reference.update(status='retained')
            except Exception as exc:
                reference.update(status='unavailable',error=type(exc).__name__)
                if association is not None and association.get('kind')=='first_range_hold':
                    # The existing service journal retains failure even if the
                    # parent has already copied its queued diagnostic link.
                    print('first_range_hold_retention_failure '+json.dumps(dict(
                        parent_mission_id=association['parent_mission_id'],
                        follower_mission_id=association['follower_mission_id'],
                        event_id=reference['event_id'],error=type(exc).__name__)),flush=True)
            try:
                if callback:callback(reference)
            except Exception:
                pass  # Diagnostic callback failures cannot kill the bounded writer.
            finally:self.queue.task_done()

    @staticmethod
    def _trim(root, maximum):
        children=sorted((p for p in root.iterdir() if p.is_dir() and not p.is_symlink() and p.name not in ('associations','tracking','first-range-hold')),key=lambda p:p.stat().st_mtime_ns)
        for old in children[:-maximum]:shutil.rmtree(old)

    def _write(self, reference, metadata, images):
        root=Path(reference['record_path']).parent
        root.mkdir(mode=0o700,parents=True,exist_ok=False)
        scans=metadata.pop('_diagnostic_raw_scans',None)
        if scans is not None:
            records=[]
            for index,item in enumerate(scans):
                observation=item['observation']
                record=dict(selected=item['selected'],authoritative=False)
                try:
                    if len(observation['scan']['ranges'])>MAX_SCAN_SAMPLES:raise ValueError('diagnostic_scan_sample_bound')
                    # Original decoded native message. Nonfinite native values
                    # retain their representation; never replace them by zero.
                    raw=json.dumps(observation,allow_nan=True,separators=(',',':')).encode()
                    if len(raw)>MAX_SCAN_BYTES:raise ValueError('diagnostic_scan_byte_bound')
                    digest=hashlib.sha256(raw).hexdigest();path=root/f'scan-{index}-{digest[:16]}.json'
                    path.write_bytes(raw);path.chmod(0o600)
                    projected=self._diagnostic_projection(observation['scan'],metadata['profile'].get('camera_lidar_arrival',{}).get('model'))
                    projection_path=root/f'projection-{index}.json'
                    projection_path.write_text(json.dumps(projected,allow_nan=False));projection_path.chmod(0o600)
                    native=observation.get('native')or{}
                    record.update(raw_scan_path=str(path),sha256=digest,payload_bytes=len(raw),
                        source_stamp_ns=native.get('source_stamp_ns'),producer_session=native.get('producer_session'),
                        acquisition_sequence=native.get('acquisition_sequence'),
                        received_monotonic_seconds=observation.get('received_monotonic_seconds'),
                        age_at_receipt_seconds=observation.get('age_at_receipt_seconds'),
                        projection_path=str(projection_path),projection_sha256=hashlib.sha256(projection_path.read_bytes()).hexdigest())
                except Exception as exc:record.update(unavailable=type(exc).__name__+':'+str(exc))
                records.append(record)
            metadata['raw_scan_records']=records
        by_stamp={str(stamp):(data,scope)for stamp,data,scope in images}
        frames=[]
        for row in metadata['observations']:
            stamp=str(row.get('source_frame_stamp_ns'));item=by_stamp.get(stamp)
            # A cleared LOST row is evidence of missing provenance, not a writer error.
            record=dict(observation=row,native_image_available=item is not None)
            if item is not None:
                data,scope=item
                if not isinstance(data,bytes) or not 0<len(data)<=MAX_FRAME_BYTES:raise ValueError('diagnostic_image_size_invalid')
                digest=hashlib.sha256(data).hexdigest();name=stamp+'-'+digest[:16]+'.jpg'
                path=root/name;path.write_bytes(data);path.chmod(0o600)
                record.update(native_image_path=str(path),sha256=digest,payload_bytes=len(data),camera_scope=scope)
            frames.append(record)
        metadata=dict(metadata,frames=frames,predicate_results=_predicates(metadata['observations'],metadata['profile'],metadata['evaluated_monotonic']),
            retention=dict(maximum_missions=MAX_MISSIONS,maximum_evaluations_per_mission=MAX_EVALUATIONS,
                maximum_associations_per_mission=MAX_ASSOCIATIONS,maximum_first_range_holds_per_mission=1,
                maximum_tracking_evaluations_per_mission=MAX_TRACKING_EVALUATIONS,maximum_scans_per_association=4,
                maximum_scan_samples=MAX_SCAN_SAMPLES,maximum_scan_bytes=MAX_SCAN_BYTES,
                maximum_frames_per_evaluation=3,maximum_frame_bytes=MAX_FRAME_BYTES,queue_dropped=self.dropped),
            authoritative=False,authorizes_motion=False,certifies_arrival=False)
        tmp=root/'metadata.tmp';tmp.write_text(json.dumps(_json_diagnostic(metadata),allow_nan=False,indent=2));tmp.chmod(0o600);tmp.replace(root/'metadata.json')
        self._trim(root.parent,1 if metadata.get('kind')=='first_range_hold' else MAX_TRACKING_EVALUATIONS if metadata.get('kind')=='follower_tracking' else MAX_ASSOCIATIONS if metadata.get('kind')=='camera_lidar_association'else MAX_EVALUATIONS)
        self._trim(self.root,MAX_MISSIONS)

    @staticmethod
    def _tracking_payload(p):
        # Runs only on the existing bounded writer thread. No new camera fetch.
        snapshots=list(p['snapshots'])[-3:];rows=[];images=[];decisions=[]
        for item in snapshots:
            value=item['frame'];row=copy.deepcopy(item['effective'])
            scope={k:value.get(k) for k in ('robot_id','domain_id','hostname','source_session',
                'publisher_gid','source_frame_stamp_ns','received_monotonic_seconds',
                'source_age_at_receipt_bound_seconds')}
            for k in ('source_frame_stamp_ns','source_session','publisher_gid',
                    'received_monotonic_seconds','source_age_at_receipt_bound_seconds'):
                row.setdefault(k,value.get(k))  # Diagnostic join, never renews authority.
            rows.append(row);images.append((value['source_frame_stamp_ns'],value['frame'].data,scope))
            decision={k:copy.deepcopy(v) for k,v in item.items() if k!='frame'}
            decision['camera_scope']=scope
            received=value.get('received_monotonic_seconds');age=value.get('source_age_at_receipt_bound_seconds')
            evaluated=item['evaluated_monotonic']
            decision['source_age_at_decision_seconds']=(age+evaluated-received
                if type(age) in (int,float) and type(received) in (int,float) else None)
            decisions.append(decision)
        return dict(kind='follower_tracking',parent_mission_id=p['parent_mission_id'],
            follower_mission_id=p['follower_mission_id'],robot_id=p['robot_id'],leader_id=p['leader_id'],
            observations=rows,tracking_decisions=decisions,profile=copy.deepcopy(p['profile']),
            evaluated_monotonic=p['evaluated_monotonic'],next_action=copy.deepcopy(p['next_action']),
            decision=p['decision'],native_outcome=copy.deepcopy(p.get('native_outcome')),
            stop_reference=copy.deepcopy(p.get('stop_reference')),
            first_range_hold_evidence=copy.deepcopy(p.get('first_range_hold_evidence')),
            captured_after_native_return=True),images

    @staticmethod
    def _diagnostic_projection(scan, model):
        """Writer-thread reprojection only; never a target-association decision."""
        if not model:return dict(authoritative=False,reason='model_unavailable',returns=[])
        import cv2
        import numpy as np
        K=np.array(model['camera_matrix']);D=np.array(model['distortion_coefficients']);T=np.array(model['T_camera_optical_from_lidar'])
        indices=[];angles=[];ranges=[];points=[]
        for i,r in enumerate(scan['ranges']):
            if type(r)not in(int,float)or not math.isfinite(r)or not scan['range_min']<=r<=scan['range_max']:continue
            a=scan['angle_min']+i*scan['angle_increment'];q=T[:3,:3]@np.array([r*math.cos(a),r*math.sin(a),0])+T[:3,3]
            if q[2]>0:indices.append(i);angles.append(a);ranges.append(r);points.append(q)
        if not points:return dict(authoritative=False,returns=[])
        xyz=np.array(points);uv=cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
        result=[]
        for i,a,r,q,pixel in zip(indices,angles,ranges,xyz,uv):
            if not(0<=pixel[0]<640 and 0<=pixel[1]<480):continue
            inv=cv2.undistortPoints(pixel.reshape(1,1,2),K,D,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,100,1e-12)).reshape(2)
            if np.linalg.norm(inv-q[:2]/q[2])<=1e-6:
                result.append(dict(raw_index=i,raw_angle_rad=a,range_m=r,native_pixel=pixel.tolist()))
        return dict(authoritative=False,association_inferred=False,returns=result)

    @staticmethod
    def _association_payload(p):
        value=p['frame'];row=copy.deepcopy(p['row']);scope={k:value.get(k)for k in('robot_id','domain_id','hostname','source_session','publisher_gid','source_frame_stamp_ns','received_monotonic_seconds','source_age_at_receipt_bound_seconds')}
        for key in('source_frame_stamp_ns','source_session','publisher_gid','received_monotonic_seconds','source_age_at_receipt_bound_seconds'):
            row.setdefault(key,value.get(key))  # Evidence join only; never target qualification.
        selected=p['selected_scan'];candidates=list(p['scan_candidates'])[-4:]
        if selected is not None:
            candidates=[s for s in candidates if s.get('native')!=selected.get('native')]
            candidates=(candidates+[selected])[-4:]
        diagnostics=copy.deepcopy(p['diagnostics'])
        scans=[dict(observation=copy.deepcopy(s),selected=selected is not None and s.get('native')==selected.get('native'))for s in candidates]
        metadata=dict(kind=p.get('kind','camera_lidar_association'),parent_mission_id=p['parent_mission_id'],follower_mission_id=p['follower_mission_id'],robot_id=p['profile']['follower_id'],leader_id=p['profile']['leader_id'],domain_id=scope.get('domain_id'),
            evaluated_monotonic=p['evaluated_monotonic'],observations=[row],profile=copy.deepcopy(p['profile']),
            decision=p['reason'],stop_reference=copy.deepcopy(p['stop_reference']),
            association=diagnostics,progress=copy.deepcopy(p['progress']),_diagnostic_raw_scans=scans,
            first_range_hold_evidence=copy.deepcopy(p.get('first_range_hold_evidence')),
            selected_scan_available=selected is not None,
            unselected_scans_are_unqualified=True)
        if p.get('kind')=='first_range_hold':
            metadata['arrival_verifier']=_primary_verifier_snapshot(row,p['profile'],p['arrival_evaluated_monotonic'])
            metadata['continuation_snapshot']=copy.deepcopy(p.get('continuation_snapshot'))
        return metadata,[(value['source_frame_stamp_ns'],value['frame'].data,scope)]


def _primary_verifier_snapshot(row, profile, evaluated):
    """Writer-thread diagnostics of the real verifier at its original clock.

    Trace only this thread; no evidence is renewed, no validator is replaced,
    and neither this result nor diagnostic persistence grants authority.
    """
    import ast
    import inspect
    import sys
    from cooperative_camera_lidar import _proximity_decision,proximity_decision,proximity_range_decision
    policy=profile['camera_lidar_arrival'];scope=(row.get('camera_lidar')or{}).get('scope')
    source,first=inspect.getsourcelines(_proximity_decision)
    tree=ast.parse(''.join(source));rejections=[]
    def trace(frame,event,arg):
        if frame.f_code is not _proximity_decision.__code__:return None
        if event=='return' and arg is None:
            line=frame.f_lineno-first+1
            guards=[node for node in ast.walk(tree)if isinstance(node,ast.If)
                and any(isinstance(item,ast.Return)and item.lineno==line for item in node.body)]
            predicates=[]
            for guard in guards:
                test=guard.test
                if (isinstance(test,ast.BoolOp)and isinstance(test.op,ast.And)
                        and isinstance(test.values[0],ast.Name)and test.values[0].id=='require_tag'
                        and frame.f_locals['require_tag']):test=test.values[1]
                tests=test.values if isinstance(test,ast.BoolOp)and isinstance(test.op,ast.Or)else[test]
                for test in tests:
                    try:observed=bool(eval(compile(ast.Expression(test),'<arrival-diagnostic>','eval'),frame.f_globals,frame.f_locals))
                    except Exception as exc:observed=dict(unavailable=type(exc).__name__)
                    predicates.append(dict(predicate=ast.unparse(test),expected=False,observed=observed))
            rejections.append(dict(require_tag=frame.f_locals['require_tag'],source_line=frame.f_lineno,
                rejecting_predicates=predicates))
        return trace
    previous=sys.gettrace();sys.settrace(trace)
    try:
        full=proximity_decision([row],policy,scope=scope,now=evaluated)
        range_only=proximity_range_decision([row],policy,scope=scope,now=evaluated)
    finally:sys.settrace(previous)
    return dict(evaluated_monotonic=evaluated,full_result=full,range_only_result=range_only,
        rejected_checks=rejections,scope=copy.deepcopy(scope),
        required_surface_boundary_m=policy['reflector_arrival']['components']['image_right_pole']['upper_boundary_m'],
        observed_surface_range_m=(row.get('camera_lidar')or{}).get('median_range_m'),
        tag_evidence=copy.deepcopy(row.get('marvin_apriltag')),authoritative=False)


def native_outcome(value, *, depth=0):
    """Bounded diagnostic projection, never a receipt or safety decision."""
    if not isinstance(value,dict) or depth>4:return None
    scalar=('ok','state','evidence_valid','evidence_rejection','reason','error','delivery_uncertain','forwarded',
        'transport_attempted','native_dispatch_attempted','controller_session','bridge_epoch',
        'generation','sequence','start_ns','deadline_ns','controller_gait_zero','stop_reason',
        'native_acknowledged','controller_zero','interlock_stop_succeeded','stop_succeeded',
        'failed_predicate','accepted','recorded_monotonic_ns','last_operation',
        'last_request_accepted','last_request_generation','last_request_sequence',
        'last_request_issued_ns','evaluated_ns','active','gait_zero','admission_quarantined',
        'recovery_state','recorded_ns','started_monotonic_seconds','completed_monotonic_seconds','linear_x','linear_y','angular_z','native_operation','robot_id',
        'child_mission_id','parent_mission_id','duration','physical_stop_verified','completed_progress_credit')
    result={k:value[k] for k in scalar if k in value and (value[k] is None
        or type(value[k]) in (bool,int,float) or isinstance(value[k],str) and len(value[k])<=512)}
    for k in ('transport_result','controller_acceptance','stop_certificate','stop_result',
            'interlock_dispatch_outcome','first_failure','actual_verification_status','guarded_controller',
            'rejected_bridge_status','result'):
        if k in value:result[k]=native_outcome(value[k],depth=depth+1)
    if isinstance(value.get('stop_events'),list):
        result['stop_events']=[native_outcome(v,depth=depth+1)for v in value['stop_events'][-8:]]
    return result


_writer=None
_writer_lock=threading.Lock()

def prepare_association_writer():
    """Initialize the existing writer at follower entry, outside dispatch."""
    global _writer
    try:
        with _writer_lock:
            if _writer is None:_writer=ArrivalEvidenceWriter()
            if _writer.worker is None:
                _writer.worker=threading.Thread(target=_writer._run,name='arrival-evidence',daemon=True)
                _writer.worker.start()
        return True
    except Exception:return False

def retain_association(payload):
    try:
        if _writer is None:return dict(status='unavailable',reason='writer_not_started',authoritative=False)
        return _writer.submit_association(payload)
    except Exception as exc:return dict(status='unavailable',error=type(exc).__name__,authoritative=False)

def retain(run, mission, frames, observations, profile, decision, stop, *, evaluated=None):
    global _writer
    try:
        rows=copy.deepcopy(list(observations)[-3:])
        if not rows:return getattr(run,'arrival_evidence',None)
        metadata=dict(parent_mission_id=run.parent.mission_id,follower_mission_id=mission.mission_id,
            robot_id=run.follower,leader_id=run.leader,domain_id=43 if run.follower=='jackie' else 42,
            evaluated_monotonic=time.monotonic()if evaluated is None else evaluated,
            observations=rows,profile=copy.deepcopy(profile),decision=decision,
            stop_reference=copy.deepcopy(stop),completed_movements=getattr(run,'angular_result',{}).get('movement_budget_used') if isinstance(getattr(run,'angular_result',None),dict)else None)
        selected=[]
        for value in frames:
            if any(str(row.get('source_frame_stamp_ns'))==str(value.get('source_frame_stamp_ns'))
                    and row.get('source_session')==value.get('source_session') and row.get('publisher_gid')==value.get('publisher_gid')for row in rows):
                selected.append((value['source_frame_stamp_ns'],value['frame'].data,{k:value.get(k)for k in ('robot_id','domain_id','source_session','publisher_gid','source_frame_stamp_ns','received_monotonic_seconds','source_age_at_receipt_bound_seconds')}))
        with _writer_lock:
            if _writer is None:_writer=ArrivalEvidenceWriter()
        def ready(reference):
            if (getattr(run,'arrival_evidence',None)or{}).get('event_id')==reference['event_id']:run.arrival_evidence=reference
        reference=_writer.submit(metadata,selected,ready,
            on_queued=lambda value:setattr(run,'arrival_evidence',value))
        return reference
    except Exception as exc:
        return dict(status='unavailable',error=type(exc).__name__,authoritative=False)
