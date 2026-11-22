
#include <iostream>
#include <iomanip>
#include <cmath>
#include <limits>
#include <cstdlib>
#include <algorithm>
#include <body_controller/body_controller.h>
#include <leg_controller/leg_controller.h>
#include <kinematics/kinematics.h>
#include "normal_transition_candidate.h"
#ifdef JACKIE
#include "jackie_geometry.h"
#else
#include "mayday_geometry.h"
#endif
int main(int argc,char**argv) {
 const int mode=argc>1?std::atoi(argv[1]):0; // 0 installed, 1 velocity-only ramp, 2 foot-offset envelope
 const int end=argc>2?std::atoi(argv[2]):1000;
 const bool safety=argc>3 && std::atoi(argv[3]);
 const bool repeat=argc>4 && std::atoi(argv[4]);
 champ::QuadrupedBase base;
 for(int i=0;i<4;i++)for(int j=0;j<4;j++)
  base.legs[i]->joint_chain[j]->setTranslation(origins[i][j][0],origins[i][j][1],origins[i][j][2]);
 base.setGaitConfig(config);
 champ::BodyController body(base);champ::LegController leg(base,1000000);
 champ::Kinematics ik(base);champ::Pose pose;pose.position.z=config.nominal_height;
 std::cout<<std::setprecision(10)<<"ms,active,envelope,max_foot_delta_m,max_joint_delta_rad,max_nominal_offset_m,lf_x,lf_z,rf_x,rf_z\n";
 geometry::Transformation prev[4];float prevj[12]={};bool first=true;int64_t first_motion=-1;
 for(int ms=-10;ms<=(repeat?3025:end+25);ms+=5) {
  geometry::Transformation foot[4],nominal[4];float joints[12];
  body.poseCommand(foot,pose);body.poseCommand(nominal,pose);
  int phase=repeat&&ms>=2000?ms-2000:ms;
  if(phase==0)first_motion=-1;
  bool active=phase>=0&&phase<end;
  double e=normal_forward_envelope(active,.15,0,0,phase*1000000LL,0,(safety?1000:end)*1000000LL,50000000);
  champ::Velocities v;v.linear.x=active?.15f:0;
  if(mode==1)v.linear.x*=e;
  leg.velocityCommand(foot,v,1000000+ms*1000);
  if(mode==2 && active) {
    bool moving=false;
    for(int i=0;i<4;i++)if(std::abs(foot[i].X()-nominal[i].X())+std::abs(foot[i].Y()-nominal[i].Y())+std::abs(foot[i].Z()-nominal[i].Z())>1e-8)moving=true;
    if(moving && first_motion<0)first_motion=phase*1000000LL;
    e=first_motion<0?0:normal_forward_envelope(active,.15,0,0,phase*1000000LL,first_motion,(safety?1000:end)*1000000LL,50000000);
  }
  if(mode==2 && active) for(int i=0;i<4;i++)
    foot[i].Translate((nominal[i].X()-foot[i].X())*(1-e),
      (nominal[i].Y()-foot[i].Y())*(1-e),(nominal[i].Z()-foot[i].Z())*(1-e));
  std::fill(joints,joints+12,std::numeric_limits<float>::quiet_NaN());ik.inverse(joints,foot);
  float df=0,dj=0,offset=0;
  for(int i=0;i<4;i++) {
    auto dist=[](geometry::Transformation&a,geometry::Transformation&b){return std::sqrt(std::pow(a.X()-b.X(),2)+std::pow(a.Y()-b.Y(),2)+std::pow(a.Z()-b.Z(),2));};
    if(!first)df=std::max(df,float(dist(foot[i],prev[i])));
    offset=std::max(offset,float(dist(foot[i],nominal[i])));prev[i]=foot[i];
  }
  for(int j=0;j<12;j++) {if(!std::isfinite(joints[j])){std::cerr<<"IK invalid at "<<ms<<"\n";return 2;}if(!first)dj=std::max(dj,std::abs(joints[j]-prevj[j]));prevj[j]=joints[j];}
  first=false;
  std::cout<<ms<<","<<active<<","<<e<<","<<df<<","<<dj<<","<<offset<<","<<foot[0].X()<<","<<foot[0].Z()<<","<<foot[1].X()<<","<<foot[1].Z()<<"\n";
 }
}
