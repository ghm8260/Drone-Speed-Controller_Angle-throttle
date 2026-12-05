#include "../controller/aero_thrust_altitude_controller.hpp"
#include "generated_profile.hpp"
#include <cassert>
#include <iostream>
using namespace thrust_altitude;
int main(){
 FlightState s;s.height_m=60;Request r;r.height_m=60;r.thrust_body[2]=-.8;
 auto c=verifiedConfig();
 for(double x:{-1.,2000.,2500.,std::numeric_limits<double>::quiet_NaN()}){
  auto bad=c;bad.planned_brake_distance=x;AeroController ctrl(bad);assert(!ctrl.reset(s,.188));
 }
 for(double x:{0.,-.1,std::numeric_limits<double>::quiet_NaN()}){
  auto bad=c;bad.recovery_tracking_time=x;AeroController ctrl(bad);assert(!ctrl.reset(s,.188));
 }
 {auto bad=c;bad.recovery_lead_max=.9;AeroController ctrl(bad);assert(!ctrl.reset(s,.188));}
 AeroController ctrl(c);assert(ctrl.reset(s,.188));
 s.time_s=s.sample_time_s=.01;s.forward_distance_m=1499;s.velocity_ned[0]=80;
 auto o=ctrl.step(s,r);assert(o.valid&&!o.distance_recovery_requested&&!o.planned_recovery_requested);
 s.time_s=s.sample_time_s=.02;s.forward_distance_m=1500;
 o=ctrl.step(s,r);assert(o.valid&&o.planned_recovery_requested);
 ctrl.beginRecovery(s);s.time_s=s.sample_time_s=.03;o=ctrl.step(s,r);
 assert(o.valid&&!o.planned_recovery_requested&&!o.distance_recovery_requested&&o.phase==Phase::Recovering);
 // Safety budget may preempt the planned point at excessive speed.
 s={};s.height_m=60;AeroController emergency(c);assert(emergency.reset(s,.188));
 s.time_s=s.sample_time_s=.01;s.forward_distance_m=1400;s.velocity_ned[0]=110;
 o=emergency.step(s,r);assert(o.valid&&o.distance_recovery_requested&&!o.planned_recovery_requested);
 // Zero disables the planned point, preserving boundary-only profiles.
 c.planned_brake_distance=0;s={};s.height_m=60;AeroController legacy(c);assert(legacy.reset(s,.188));
 s.time_s=s.sample_time_s=.01;s.forward_distance_m=1500;
 o=legacy.step(s,r);assert(o.valid&&!o.planned_recovery_requested&&!o.distance_recovery_requested);
 std::cout<<"PASS: planned point, early safety budget, recovery one-shot, disabled plan, invalid route/lead settings\n";
}
