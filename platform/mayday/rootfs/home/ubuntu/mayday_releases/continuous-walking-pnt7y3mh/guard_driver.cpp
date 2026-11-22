// Hardware-disabled state-machine driver. No ROS, CHAMP startup or actuator IO.
#include "command_watchdog.h"
#include <iostream>
#include <sstream>
#include <memory>
#include <cstdlib>
int main(int argc,char**argv){
 auto instance=std::make_unique<champ_guard::Watchdog>(argc>1?argv[1]:"controller",argc>2?argv[2]:"host");
 auto &g=*instance;std::string line;
 while(std::getline(std::cin,line)){
  std::istringstream in(line);char kind;int64_t now;in>>kind>>now;bool accepted=false;
  if(kind=='T')g.tick(now);
  if(kind=='L'){double x,z;in>>x>>z;accepted=g.legacy_twist({x,0,z},true,now);}
  if(kind=='P'){
   champ_guard::Packet p;unsigned op;std::string x,y,z;
   in>>op>>p.controller_session>>p.host_boot_id>>p.bridge_epoch>>p.generation>>p.sequence>>p.issued_ns>>p.start_ns>>p.deadline_ns>>x>>y>>z;
   p.operation=op;p.velocity={std::strtod(x.c_str(),nullptr),std::strtod(y.c_str(),nullptr),std::strtod(z.c_str(),nullptr)};
#ifdef GUIDED_PROTOTYPE
   in>>p.previous_generation>>p.source_stamp_ns>>p.guidance_scope>>p.producer_session;
#endif
   accepted=g.receive(p,now);
  }
  std::cout<<"{\"protocol_version\":1,\"controller_session\":\""<<g.controller_session<<"\",\"host_boot_id\":\""<<g.host_boot_id
    <<"\",\"bridge_epoch\":\""<<g.bridge_epoch<<"\",\"evaluated_ns\":"<<g.evaluated_ns<<",\"generation\":"<<g.generation
    <<",\"sequence\":"<<g.sequence<<",\"synchronized\":"<<(g.synchronized?"true":"false")<<",\"active\":"<<(g.active?"true":"false")
    <<",\"gait_zero\":"<<(!g.active?"true":"false")<<",\"deadline_ns\":"<<g.deadline_ns<<",\"reason\":\""<<g.reason
    <<"\",\"last_operation\":"<<unsigned(g.last_request.operation)<<",\"last_request_generation\":"<<g.last_request.generation
    <<",\"last_request_sequence\":"<<g.last_request.sequence<<",\"last_request_issued_ns\":"<<g.last_request.issued_ns
    <<",\"last_request_accepted\":"<<(g.last_request_accepted?"true":"false")<<",\"accepted\":"<<(accepted?"true":"false")
    <<",\"linear_x\":"<<g.velocity.x<<",\"linear_y\":"<<g.velocity.y<<",\"angular_z\":"<<g.velocity.yaw<<"}"<<std::endl;
 }
}
