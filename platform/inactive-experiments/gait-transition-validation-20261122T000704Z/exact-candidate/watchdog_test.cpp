#include "jackie_watchdog.h"
#include "normal_transition_candidate.h"
#include <cassert>
#include <iostream>
using namespace champ_guard;
Watchdog start(Packet &p) = delete;
int main(){
 for(int mode=0;mode<5;mode++){
  Watchdog w("session","boot");Packet p;p.controller_session="session";p.host_boot_id="boot";p.bridge_epoch="epoch";p.issued_ns=1000000000;assert(w.receive(p,p.issued_ns));
  p.operation=Start;p.generation=1;p.sequence=1;p.start_ns=p.issued_ns=1010000000;p.deadline_ns=2010000000;p.velocity={.15,0,0};assert(w.receive(p,p.issued_ns));
  if(mode==0){p.operation=Heartbeat;for(int64_t n=1110000000;n<2010000000;n+=100000000){p.issued_ns=n;p.sequence++;assert(w.receive(p,n));}w.tick(2010000000);assert(!w.active&&w.reason=="command_deadline_expired");}
  if(mode==1){w.tick(1510000000);assert(!w.active&&w.reason=="command_receipt_expired");}
  if(mode==2){p.operation=Stop;p.issued_ns=1200000000;p.sequence++;p.start_ns=p.deadline_ns=0;p.velocity={};assert(w.receive(p,p.issued_ns));assert(!w.active);}
  if(mode==3){p.operation=Emergency;p.issued_ns=1200000000;assert(w.receive(p,p.issued_ns));assert(!w.active);}
  if(mode==4){assert(w.legacy_twist({},true,1200000000));assert(!w.active);}
  assert(Watchdog::is_zero(w.velocity));assert(normal_forward_envelope(w.active,.15,0,0,w.evaluated_ns,1010000000,2010000000,50000000)==0);
  p.operation=Heartbeat;p.issued_ns=w.evaluated_ns+1;p.sequence++;p.start_ns=1010000000;p.deadline_ns=2010000000;p.velocity={.15,0,0};assert(!w.receive(p,p.issued_ns));assert(!w.active);
 }
 std::cout<<"PASS: normal fixed expiry, 500ms missing heartbeat, scoped STOP, emergency, legacy zero; retired authority cannot resume; candidate output zero immediately\n";
}
