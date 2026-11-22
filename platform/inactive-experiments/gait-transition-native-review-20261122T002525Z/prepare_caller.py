from pathlib import Path
import shutil,json,difflib,yaml
D=Path(Path('/tmp/native-transition-review').read_text());W=D/'worktree/native';W.mkdir(parents=True,exist_ok=True);old=Path('/home/tkieg/mayday_acceptance_runs/gait-transition-validation-20261122T000704Z')
header=r'''#pragma once
// Isolated candidate caller; NEVER installed by this review.
#include "command_watchdog.h"
#include "normal_transition_candidate.h"
#include <geometry/geometry.h>
class BoundedForwardTransition {
 bool eligible_=false;
 std::string session_,boot_,epoch_;
 uint64_t generation_=0;
 int64_t deadline_=0,first_output_=-1;
 public:
 void clear(){eligible_=false;session_.clear();boot_.clear();epoch_.clear();generation_=0;deadline_=0;first_output_=-1;}
 void after_receive(const champ_guard::Packet&p,bool accepted,const champ_guard::Watchdog&g){
  if(!g.active){clear();return;}
  if(!accepted)return; // Refused attempts cannot replace a still-valid owner.
  if(p.operation==champ_guard::GuidedHandoff){clear();return;}
  if(p.operation!=champ_guard::Start)return; // Heartbeat never reinitializes onset.
  clear();
  if(p.velocity.x!=.15||p.velocity.y!=0||p.velocity.yaw!=0||
     p.deadline_ns<=p.start_ns||p.deadline_ns-p.start_ns>1000000000)return;
  eligible_=true;session_=g.controller_session;boot_=g.host_boot_id;epoch_=g.bridge_epoch;
  generation_=g.generation;deadline_=g.deadline_ns;
 }
 void after_zero(const champ_guard::Watchdog&g){if(!g.active)clear();}
 void apply(bool enabled,int64_t now,const champ_guard::Watchdog&g,
     geometry::Transformation (&nominal)[4],geometry::Transformation (&feet)[4]){
  // Native watchdog has ALREADY ticked on the same now. No independent authority.
  if(!g.active){clear();return;}
  if(!enabled)return;
  if(!eligible_||session_!=g.controller_session||boot_!=g.host_boot_id||epoch_!=g.bridge_epoch||
     generation_!=g.generation||deadline_!=g.deadline_ns||now>=deadline_||
     g.velocity.x!=.15||g.velocity.y!=0||g.velocity.yaw!=0){clear();return;}
  bool output=false;
  for(int i=0;i<4;i++)if(std::abs(feet[i].X()-nominal[i].X())+
      std::abs(feet[i].Y()-nominal[i].Y())+std::abs(feet[i].Z()-nominal[i].Z())>1e-8)output=true;
  if(output&&first_output_<0)first_output_=now;
  const double e=first_output_<0?0:normal_forward_envelope(g.active,g.velocity.x,g.velocity.y,g.velocity.yaw,now,first_output_,deadline_,50000000);
  for(int i=0;i<4;i++)feet[i].Translate((nominal[i].X()-feet[i].X())*(1-e),
      (nominal[i].Y()-feet[i].Y())*(1-e),(nominal[i].Z()-feet[i].Z())*(1-e));
 }
 // Inspectable only in offline tests; no control authority or ROS diagnostic path.
 bool selected()const{return eligible_;}
 int64_t onset()const{return first_output_;}
 uint64_t generation()const{return generation_;}
};
'''
patch=[]
for robot in ['mayday','jackie']:
 src=D/'native-source'/robot;target=W/robot;shutil.copytree(src,target,dirs_exist_ok=True);inc=target/'champ_base/include';(inc/'bounded_forward_transition.h').write_text(header);shutil.copy2(old/'exact-candidate/normal_transition_candidate.h',inc/'normal_transition_candidate.h')
 p=inc/'quadruped_controller.h';s=p.read_text();s=s.replace('#include "command_watchdog.h"','#include "command_watchdog.h"\n#include "bounded_forward_transition.h"');s=s.replace('    bool gait_zero_applied_=false;','    bool gait_zero_applied_=false;\n    bool normal_transition_enabled_=false;\n    BoundedForwardTransition normal_transition_;');p.write_text(s)
 p=target/'champ_base/src/quadruped_controller.cpp';s=p.read_text();s=s.replace('    double loop_rate = 200.0;','    double loop_rate = 200.0;\n    this->get_parameter_or("normal_transition_enabled",normal_transition_enabled_,false);');s=s.replace('    command_watchdog_->tick(monotonicNs());','    const auto command_now=monotonicNs();\n    command_watchdog_->tick(command_now);',1);s=s.replace('    geometry::Transformation target_foot_positions[4];','    geometry::Transformation target_foot_positions[4];\n    geometry::Transformation nominal_foot_positions[4];',1);s=s.replace('    body_controller_.poseCommand(target_foot_positions, req_pose_);','    body_controller_.poseCommand(target_foot_positions, req_pose_);\n    for(int i=0;i<4;i++)nominal_foot_positions[i]=target_foot_positions[i];',1);s=s.replace('    kinematics_.inverse(target_joint_positions, target_foot_positions);','    normal_transition_.apply(normal_transition_enabled_,command_now,*command_watchdog_,\n        nominal_foot_positions,target_foot_positions);\n    kinematics_.inverse(target_joint_positions, target_foot_positions);',1)
 s=s.replace('    publishGuardedStatus_();\n}\n\nvoid QuadrupedController::cmdPoseCallback_', '    normal_transition_.after_zero(*command_watchdog_);\n    publishGuardedStatus_();\n}\n\nvoid QuadrupedController::cmdPoseCallback_',1)
 s=s.replace('    const bool accepted=command_watchdog_->receive(p,monotonicNs());','    const bool accepted=command_watchdog_->receive(p,monotonicNs());\n    normal_transition_.after_receive(p,accepted,*command_watchdog_);',1);p.write_text(s)
 for rel in ['champ_base/include/quadruped_controller.h','champ_base/src/quadruped_controller.cpp']:
  before=src/rel;after=target/rel;patch.extend(difflib.unified_diff(before.read_text().splitlines(True),after.read_text().splitlines(True),fromfile=robot+'/installed/'+rel,tofile=robot+'/isolated/'+rel))
 v=json.loads((D/(robot+'-installed.json')).read_text());params={}
 for text in v['parameters'].values():
  for node in yaml.safe_load(text).values():params.update(node.get('ros__parameters',{}))
 # Hardware output disabled. These are NEW PRIVATE FIXTURES, never live configuration.
 params.update(publish_joint_control=False,publish_joint_states=True,publish_foot_contacts=False,gazebo=False)
 for enabled in [False,True]:
  fixture=dict(params,normal_transition_enabled=enabled);(D/(robot+('-candidate'if enabled else'-baseline')+'-private.yaml')).write_text(yaml.safe_dump({'/**':{'ros__parameters':fixture}}))
(D/'isolated-integration.patch').write_text(''.join(patch));(W/'bounded_forward_transition.h').write_text(header)
cmake='''cmake_minimum_required(VERSION 3.10)
project(isolated_gait_review)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
'''
deps=['rclcpp','champ_msgs','geometry_msgs','sensor_msgs','trajectory_msgs','tf2_ros','urdf','nav_msgs','message_filters']
for dep in deps:cmake+='find_package('+dep+' REQUIRED)\n'
(W/'node.cpp').write_text('#include "quadruped_controller.h"\nint main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<QuadrupedController>());rclcpp::shutdown();}\n')
for r in ['mayday','jackie']:
 for mode in ['baseline','candidate']:
  src=D/'native-source'/r if mode=='baseline'else W/r;name=r+'_'+mode;inc=src/'champ_base/include';gait=src/'champ/include';cmake+=f'add_library({name}_lib SHARED {src}/champ_base/src/quadruped_controller.cpp)\ntarget_include_directories({name}_lib PRIVATE {inc} {gait} {gait}/champ)\nament_target_dependencies({name}_lib '+ ' '.join(deps)+f')\nadd_executable({name} node.cpp)\ntarget_include_directories({name} PRIVATE {inc} {gait} {gait}/champ)\ntarget_link_libraries({name} {name}_lib)\nament_target_dependencies({name} '+' '.join(deps)+')\n'
(W/'CMakeLists.txt').write_text(cmake);shutil.copy2('/tmp/prepare_native_caller.py',D/'prepare_caller.py');print('Isolated default-OFF caller and four native build targets prepared:',W)
