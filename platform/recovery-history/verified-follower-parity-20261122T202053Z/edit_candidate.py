from pathlib import Path
import json
R=Path(__file__).resolve().parent;W=R/'worktree'
def edit(name, pairs):
 p=W/name;s=p.read_text()
 for a,b in pairs:
  assert a in s,(name,a[:100]);s=s.replace(a,b)
 p.write_text(s)
p=W/'cooperative_leader_vision.py';s=p.read_text()
s=s.replace("required=dict(maximum_stationary_scale_spread=.20,forward_linear_x=.15,forward_seconds=.25)","required=dict(maximum_stationary_scale_spread=.20,forward_linear_x=.15,forward_seconds=FIND_MARVIN_FORWARD_MAX_SECONDS)")
a=s.index("    if follower=='jackie' and leader=='mayday':\n",s.index('def homing_profile'))
b=s.index('    return result',a)
s=s[:a]+'''    result['visual_approach']=dict(policy,forward_seconds=FIND_MARVIN_FORWARD_MAX_SECONDS)
    if primary_arrival:
        # One navigation/terminal sequence for either authorized follower.
        # Missing validated observer/target geometry is unavailable arrival,
        # never a generic body-size substitute or an approach prerequisite.
        result['primary_arrival']='CAMERA_CONFIRMED_LIDAR_PROXIMITY'
        result['primary_arrival_evidence']=leader.upper()+'_REFLECTOR_AND_MARVIN_ID0'
        result['visual_approach']['basis']='camera_identified_leader_guarded_following'
        result['visual_approach'].pop('stop_reference_scale_ratio',None)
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
''' +s[b:]
s=s.replace("if proximity_decision(frames,profile['camera_lidar_arrival'],scope=proof.get('scope'))=='STOP_CAMERA_LIDAR'", "if proximity_decision(frames,profile.get('camera_lidar_arrival'),scope=proof.get('scope'))=='STOP_CAMERA_LIDAR'")
s=s.replace("and profile.get('leader_id')=='jackie'):","and profile.get('leader_id')=='jackie' and not profile.get('primary_arrival')):")
s=s.replace('"""One arrival policy for the existing supervised Jackie follower only."""','"""Shared supervised follower sequence; geometry availability is independent."""')
s=s.replace("return bool(run.follower=='jackie'and run.leader=='mayday'\n        and run.parent.robot_id", "return bool({run.follower,run.leader}==set(IDS)\n        and run.parent.robot_id")
s=s.replace("if (run.follower=='jackie' and run.leader=='mayday'\n            and getattr(parent", "if ({run.follower,run.leader}==set(IDS)\n            and getattr(parent")
s=s.replace("if context.robot_id=='jackie' and supervised_search_freshness_scope(context,mission,run)\n            and run.leader=='mayday' else .25)","if context.robot_id==run.follower and supervised_search_freshness_scope(context,mission,run)\n            else .25)")
s=s.replace("if (context.robot_id=='jackie' and run.leader=='mayday'\n            and supervised_search_freshness_scope(context,mission,run)):","if (context.robot_id==run.follower\n            and supervised_search_freshness_scope(context,mission,run)):")
s=s.replace("seconds=FIND_MARVIN_FORWARD_MAX_SECONDS if (run.follower,run.leader)==('jackie','mayday') else .25", "seconds=FIND_MARVIN_FORWARD_MAX_SECONDS")
s=s.replace("'MAYDAY_REFLECTOR_AND_MARVIN_ID0'", "run.leader.upper()+'_REFLECTOR_AND_MARVIN_ID0'")
s=s.replace("return bool(context.robot_id==run.follower=='jackie' and run.leader=='mayday'", "return bool(context.robot_id==run.follower and {run.follower,run.leader}==set(IDS)")
s=s.replace("if profile.get('camera_lidar_arrival') and run.follower=='jackie' and run.leader=='mayday':", "if profile.get('camera_lidar_arrival'):")
s=s.replace("if shared and run.follower=='mayday':", "if shared and run.follower=='mayday' and not profile.get('primary_arrival'):")
s=s.replace("loop_guard.get('failed_predicate')=='mayday.identity.bridge.service_and_robot_identity'", "loop_guard.get('failed_predicate')==run.leader+'.identity.bridge.service_and_robot_identity'")
s=s.replace("and navigation_identity_detector is not None and last.get('acquired')):","and navigation_identity_detector is not None and last.get('acquired')\n                        and not profile.get('primary_arrival')):")
p.write_text(s)
edit('marvin_robot_context.py',[("(FIND_MARVIN_FORWARD_MAX_SECONDS if follower_demo and self.robot_id=='jackie' else .25)","FIND_MARVIN_FORWARD_MAX_SECONDS"),("# Reuse each Bridge's existing supervised bounded shape.\n                        # Mayday keeps .25-rad/s turns and .25-s forward pulses;\n                        # Jackie retains her dedicated follower context.\n                        kwargs['supervised_cooperative_follower' if self.robot_id=='jackie'\n                            else 'supervised_apriltag_demo']=True", "# Both robots use the proven supervised follower command contract.\n                        kwargs['supervised_cooperative_follower']=True")])
edit('cooperative_find_marvin.py',[("child=self.job.children.get(('jackie','join'))", "child=self.job.children.get((self.job.follower,'join'))")])
p=W/'config/cooperative_homing.json';data=json.loads(p.read_text());data['homing']['visual_approach']['forward_seconds']=1.0;p.write_text(json.dumps(data,indent=2)+'\n')
# Reuse Jackie's native supervised follower command shape verbatim on Mayday.
name='platform/mayday/rootfs/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh/bridge/champ_heartbeat.py'
edit(name,[("demo = search or alignment or motion_context == 'find_marvin_apriltag_supervised'", "follower = motion_context == 'find_marvin_cooperative_follower_supervised'\n        demo = follower or search or alignment or motion_context == 'find_marvin_apriltag_supervised'"),("or y != 0 or not ((x == 0 and abs(yaw) == .40 and duration <= .50) if alignment else", "or y != 0 or not (((x == .15 and yaw == 0 and duration == 1.)\n                    or (x == 0 and abs(yaw) == .40)\n                    or (x == 0 and abs(yaw) == .80 and duration == 1.)) if follower else\n                    (x == 0 and abs(yaw) == .40 and duration <= .50) if alignment else")])
# Parameterize only observer/target bindings and target assembly geometry.
p=W/'cooperative_camera_lidar.py';s=p.read_text()
s=s.replace('def camera_confirmed_reflector_runs(value, row, scan, model):','def camera_confirmed_reflector_runs(value, row, scan, model, *, leader=\'mayday\'):')
s=s.replace("box=row.get('bbox')or{};centroid=row.get('centroid')or{}", "box=row.get('bbox')or{};centroid=row.get('centroid')or{}\n    assembly=model.get('reflector_geometry')\n    if assembly is None and leader=='mayday':\n        assembly=dict(diameter_m=.020,vertical_levels_m=(-.0375,-.030,-.0225,-.015,-.0075,0.,.0075,.015,.0225,.030,.0375),image_side='RIGHT')\n    if not assembly:return [],dict(reason='target_reflector_geometry_unavailable')\n    diameter=assembly['diameter_m'];radius=diameter/2\n    side=assembly['image_side']")
s=s.replace("row.get('leader_id')!='mayday'", "row.get('leader_id')!=leader",1)
s=s.replace("dict(reason='Mayday_visual_identity_unavailable')", "dict(reason=leader.title()+'_visual_identity_unavailable')",1)
s=s.replace('max(0.,.020-2*cell)<=span<=.020+2*cell','max(0.,diameter-2*cell)<=span<=diameter+2*cell')
s=s.replace('(median+.010)', '(median+radius)')
s=s.replace("context=(centroid.get('x',640)<mx<box['x2']+2*max(width,height)\n                    and box['y1']-2*height<my<centroid.get('y',0))", "context=((centroid.get('x',640)<mx<box['x2']+2*max(width,height) if side=='RIGHT'\n                    else box['x1']-2*max(width,height)<mx<centroid.get('x',0) if side=='LEFT' else False)\n                    and box['y1']-2*height<my<centroid.get('y',0))")
s=s.replace('enumerate((-.0375,-.030,-.0225,-.015,-.0075,0.,.0075,.015,.0225,.030,.0375))','enumerate(assembly[\'vertical_levels_m\'])')
s=s.replace('cx+.010*math.cos(a),cy+.010*math.sin(a)', 'cx+radius*math.cos(a),cy+radius*math.sin(a)')
s=s.replace("association_basis='yellow_identified_Mayday_rear_assembly_complete20mm_run_and_projected_upright_surface_edges'", "association_basis=('yellow_identified_Mayday_rear_assembly_complete20mm_run_and_projected_upright_surface_edges' if leader=='mayday' else 'yellow_identified_'+leader+'_reflector_complete_run_and_projected_upright_surface_edges')")
s=s.replace('def load_policy(*, primary_arrival=False):','def load_policy(*, primary_arrival=False, follower=\'jackie\', leader=\'mayday\'):\n    # Only the independently reviewed observer/target model is installed.\n    # Reverse-role motion is supported; its endpoint remains unavailable.\n    if (follower,leader)!=(\'jackie\',\'mayday\'):return None')
s=s.replace("if (proof['robot_id']!='jackie' or proof['child_mission_id']!=mission.mission_id", "if (proof['robot_id']!=run.follower or mission.robot_id!=run.follower\n                or proof['child_mission_id']!=mission.mission_id")
s=s.replace("historical = policy['model']['camera_binding']", "historical = policy['model']['camera_binding']\n    follower=policy['robot_id'];domain=42 if follower=='mayday'else 43\n    host='minipupperv2'if follower=='mayday'else'jackie'")
s=s.replace("source.get('robot_id') != 'jackie' or source.get('domain_id') != 43", "source.get('robot_id') != follower or source.get('domain_id') != domain")
s=s.replace("historical.get('robot_id') != 'jackie' or historical.get('domain_id') != 43", "historical.get('robot_id') != follower or historical.get('domain_id') != domain")
s=s.replace("value.get('robot_id') != 'jackie' or value.get('domain_id') != 43", "value.get('robot_id') != follower or value.get('domain_id') != domain")
s=s.replace("value.get('hostname') != 'jackie'", "value.get('hostname') != host")
s=s.replace("return dict(robot_id='jackie', domain_id=43, camera_session=", "return dict(robot_id=follower, domain_id=domain, camera_session=")
s=s.replace("self.proximity_only=proximity_only", "self.proximity_only=proximity_only\n        self.follower=policy['robot_id'];self.leader=policy['leader_id']")
a=s.index('class HousingRange:');b=s.index('\ndef proximity_identity_current',a);part=s[a:b]
part=part.replace("frame_current(value,'jackie',", "frame_current(value,self.follower,")
part=part.replace("row.get('leader_id')!='mayday'", "row.get('leader_id')!=self.leader")
part=part.replace("camera_confirmed_reflector_runs(value,row,scan,p['model'])", "camera_confirmed_reflector_runs(value,row,scan,p['model'],leader=self.leader)")
part=part.replace("association_basis='camera_identified_Mayday_installed_rear_reflector_geometry'", "association_basis=('camera_identified_Mayday_installed_rear_reflector_geometry'if self.leader=='mayday'else'camera_identified_'+self.leader+'_installed_reflector_geometry')")
part=part.replace("metric_reference='lidar_sensor_to_Mayday_installed_rear_reflector_surface'", "metric_reference=('lidar_sensor_to_Mayday_installed_rear_reflector_surface'if self.leader=='mayday'else'lidar_sensor_to_'+self.leader+'_installed_reflector_surface')")
s=s[:a]+part+s[b:]
a=s.index('def proximity_decision(');b=s.index('\ndef decision(',a);part=s[a:b]
part=part.replace("now=time.monotonic()if now is None else now\n    try:", "now=time.monotonic()if now is None else now\n    if policy is None:return None\n    follower=policy['robot_id'];domain=42 if follower=='mayday'else 43\n    host='minipupperv2'if follower=='mayday'else'jackie'\n    try:")
part=part.replace("last.get('robot_id')!='jackie' or last.get('domain_id')!=43 or last.get('hostname')!='jackie'", "last.get('robot_id')!=follower or last.get('domain_id')!=domain or last.get('hostname')!=host")
s=s[:a]+part+s[b:];p.write_text(s)
# Existing scan identity mechanism can serve either robot when a validated
# primary policy is installed. Mayday's ordinary producer is unchanged while
# its sensor model is absent; no new gate is added to her leader/ordinary path.
p=W/'runtime.py';s=p.read_text();s=s.replace("if getattr(self, 'robot_id', None) == 'jackie':\n                    worker_options['source_verifier'] = self._verify_jackie_lidar_source", "robot=getattr(self,'robot_id',None)\n                from cooperative_camera_lidar import load_policy\n                if robot in ('mayday','jackie') and load_policy(primary_arrival=True,\n                        follower=robot,leader='jackie'if robot=='mayday'else'mayday') is not None:\n                    worker_options['source_verifier'] = self._verify_robot_lidar_source\n                    worker_options['source_robot'] = robot")
s=s.replace('def _verify_jackie_lidar_source(self):','def _verify_robot_lidar_source(self):')
s=s.replace("if (getattr(self, 'robot_id', None) != 'jackie'\n                or self.robot_config.get('domain_id') != 43", "robot=getattr(self,'robot_id',None);domain=42 if robot=='mayday'else 43\n        if (robot not in ('mayday','jackie')\n                or self.robot_config.get('domain_id') != domain")
s=s.replace("or status.get('robot_id') != 'jackie'\n                or status.get('service')", "or ('robot_id'in status and status['robot_id']!=robot)\n                or robot=='jackie'and status.get('robot_id')!=robot\n                or status.get('service')")
s=s.replace("return dict(robot_id='jackie', domain_id=43,\n            controller_session=native", "return dict(robot_id=robot, domain_id=domain,\n            controller_session=native")
p.write_text(s)
edit('lidar_perception.py',[("monotonic=time.monotonic, wall_clock=time.time, source_verifier=None):", "monotonic=time.monotonic, wall_clock=time.time, source_verifier=None, source_robot='jackie'):"),("self._source_verifier = source_verifier", "self._source_verifier = source_verifier\n        self._source_robot = source_robot"),("proof.get('robot_id') != 'jackie'\n                        or proof.get('domain_id') != 43", "proof.get('robot_id') != self._source_robot\n                        or self._source_robot not in ('mayday','jackie')\n                        or proof.get('domain_id') != (42 if self._source_robot=='mayday'else 43)")])
for name in ['cooperative_leader_vision.py','cooperative_camera_lidar.py','marvin_robot_context.py','cooperative_find_marvin.py','runtime.py','lidar_perception.py']:
 compile((W/name).read_bytes(),str(W/name),'exec')
