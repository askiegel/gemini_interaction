from pathlib import Path
R=Path(__file__).resolve().parent;p=R/'worktree/cooperative_leader_vision.py';s=p.read_text()
def change(old,new,n=1):
 global s
 assert s.count(old)==n,(old[:100],s.count(old),n)
 s=s.replace(old,new)
change("    if (not isinstance(value,dict) or not frame_current(value,'jackie',clock())\n            or (require_acquired and visual.get('acquired')is not True) or visual.get('leader_id')!='mayday'", "    leader=detector.leader\n    follower=next((robot for robot in IDS if robot!=leader),None)\n    if (leader not in IDS or not isinstance(value,dict) or not frame_current(value,follower,clock())\n            or (require_acquired and visual.get('acquired')is not True) or visual.get('leader_id')!=leader")
change("if (body.get('leader_id')!='mayday'", "if (body.get('leader_id')!=leader")
change("or not frame_current(value,'jackie',clock())):return None", "or not frame_current(value,follower,clock())):return None")
change("return dict(leader_id='mayday',identity_basis='existing_recorded_body_geometry'", "return dict(leader_id=leader,identity_basis='existing_recorded_body_geometry'")
change("and isinstance(proof,dict) and proof.get('leader_id')=='mayday'", "and isinstance(proof,dict) and proof.get('leader_id')in IDS")
change("and frame_current(value,'jackie',time.monotonic()if now is None else now)", "and frame_current(value,next(robot for robot in IDS if robot!=proof['leader_id']),time.monotonic()if now is None else now)")
change('''    def __init__(self, *, profile_path=PROFILE):
        import cv2
        import numpy as np
        self.cv,self.np=cv2,np
''','''    def __init__(self, *, profile_path=PROFILE, leader='mayday'):
        if leader not in IDS:raise ValueError('unknown_visual_leader')
        import cv2
        import numpy as np
        self.cv,self.np,self.leader=cv2,np,leader
''')
change("if p['leader_id']=='mayday'and 'proximity_reference_sha256'not in p)","if p['leader_id']==self.leader and 'proximity_reference_sha256'not in p)")
change("return [dict(row,leader_id='mayday',appearance='persistent_lower_half_yellow'", "return [dict(row,leader_id=self.leader,appearance='persistent_lower_half_yellow'")
change("    def __init__(self, *, detector=None, clock=time.monotonic, navigation_identity_detector=None):\n        super().__init__('jackie','mayday',detector=detector or JackieLowerHalfYellow(),clock=clock)","    def __init__(self, *, detector=None, clock=time.monotonic, navigation_identity_detector=None, follower='jackie', leader='mayday'):\n        super().__init__(follower,leader,detector=detector or JackieLowerHalfYellow(leader=leader),clock=clock)")
# Only the existing shared tracker now binds freshness and output identity to its observer.
start=s.index('class JackieLowerHalfYellowTrack');end=s.index('\ndef homing_leader_track',start);part=s[start:end];assert part.count("frame_current(value,'jackie',")==3;part=part.replace("frame_current(value,'jackie',","frame_current(value,self.follower,").replace("frame_current(self.last[0],'jackie',","frame_current(self.last[0],self.follower,");assert part.count("follower_id='jackie'")==1;part=part.replace("follower_id='jackie'","follower_id=self.follower");s=s[:start]+part+s[end:]
change("scoped=bool(context.robot_id==mission.robot_id==run.follower=='jackie'and run.leader=='mayday'", "scoped=bool(context.robot_id==mission.robot_id==run.follower and {run.follower,run.leader}==set(IDS)")
change("run.children.get(('jackie','join'))is mission)\n    return (JackieLowerHalfYellowTrack()if supervised_proximity_scope(run,mission)else JackieRearArrivalTrack())if scoped else LeaderTrack(run.follower,run.leader,detector=LeaderAppearance(run.leader))", "run.children.get((run.follower,'join'))is mission)\n    if scoped and run.follower=='mayday':\n        return JackieLowerHalfYellowTrack(follower=run.follower,leader=run.leader)\n    return (JackieLowerHalfYellowTrack()if supervised_proximity_scope(run,mission)else JackieRearArrivalTrack())if scoped else LeaderTrack(run.follower,run.leader,detector=LeaderAppearance(run.leader))")
change("    navigation_identity_detector=(LeaderAppearance('mayday')if not test and three_observation_approach\n        and profile.get('primary_arrival')else None)", "    navigation_identity_detector=(LeaderAppearance(run.leader)if not test\n        and isinstance(track,JackieLowerHalfYellowTrack)\n        and (profile.get('primary_arrival')or run.follower=='mayday')else None)")
change("                if test:\n                    if last.get('acquired')or test_camera_reads>=6:break", """                if (run.follower=='mayday' and isinstance(track,JackieLowerHalfYellowTrack)
                        and navigation_identity_detector is not None and last.get('acquired')):
                    # Navigation uses the same yellow-support lock as Jackie.
                    # Preserve Mayday's existing whole-body arrival geometry;
                    # a yellow patch must never redefine its size reference.
                    body=last.get('navigation_identity')or mayday_navigation_identity(
                        last_frame,last,navigation_identity_detector)
                    last=dict(last,arrival_body_geometry=body)
                    run.visual_result=copy.deepcopy(last)
                if test:
                    if last.get('acquired')or test_camera_reads>=6:break""")
change("    box=visual.get('bbox')or{};quality=visual.get('quality')or{}\n    size=quality.get('reference_scale_fractions')", """    geometry=visual
    if (visual.get('follower_id')=='mayday'
            and visual.get('perception_policy')==JackieLowerHalfYellow.POLICY):
        body=visual.get('arrival_body_geometry')or{}
        if (body.get('leader_id')!=profile['leader_id']
                or body.get('identity_basis')!='existing_recorded_body_geometry'
                or not body.get('source_image_sha256')
                or any(body.get(k)!=visual.get(k)for k in
                    ('source_frame_stamp_ns','source_session','publisher_gid'))):return None
        geometry=dict(bbox=body.get('body_bbox'),quality=body.get('quality'))
    box=geometry.get('bbox')or{};quality=geometry.get('quality')or{}
    size=quality.get('reference_scale_fractions')""")
# Document compatibility names instead of replacing proven code with another implementation.
change('''    """Nearby lower-half yellow regions are Mayday under the demo policy.''','''    """Shared supervised follower detector; legacy class/policy names retained.

    Nearby lower-half yellow regions identify the other robot in the scoped demo.''')
compile(s,str(p),'exec');p.write_text(s);print('Shared detector/lock parameterized; arrival predicates and motion limits preserved')
