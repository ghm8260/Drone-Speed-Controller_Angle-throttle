#include "../controller/aero_thrust_altitude_controller.hpp"
#include "../braking_transition/generated_profile.hpp"
#include <cassert>
#include <iostream>
using namespace thrust_altitude;
int main(){
 const auto config=verifiedConfig();FlightState s;s.height_m=60;
 Request r;r.height_m=60;r.thrust_body[2]=-.8;
 using Field=double FlightConfig::*;
 for(Field field:{&FlightConfig::coordination_preview,&FlightConfig::coordination_horizon,
   &FlightConfig::coordination_height_guard,&FlightConfig::coordination_vup_guard,
   &FlightConfig::coordination_attitude_tau_min,&FlightConfig::vertical_dob_tau,
   &FlightConfig::vertical_dob_motor_tau,&FlightConfig::vertical_integral_leak_tau}){
   for(double invalid:{0.,-1.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}){
    auto c=config;c.*field=invalid;AeroController ctrl(c);assert(!ctrl.reset(s,.188));
   }
 }
 {auto c=config;c.coordination_preview=.3;AeroController ctrl(c);assert(!ctrl.reset(s,.188));}
 {auto c=config;c.coordination_horizon=1.1;AeroController ctrl(c);assert(!ctrl.reset(s,.188));}
 // A rising aircraft near the local prediction corridor must inhibit further tilt.
 {auto state=s;state.height_m=60.49;state.vertical_speed_mps=.49;state.velocity_ned[2]=-.49;
  AeroController ctrl(config);assert(ctrl.reset(state,.188));state.time_s=state.sample_time_s=.01;
  auto o=ctrl.step(state,r);assert(o.valid&&o.coordination_limited&&o.coordination_scale==0);
  assert(std::abs(o.thrust_body[2])<=.8);
 }
 // An implausible acceleration sample cannot overflow the bounded observer.
 // Reset must clear observer state, and the stale/clock fault must remain latched.
 AeroController ctrl(config);assert(ctrl.reset(s,.188));
 auto state=s;state.time_s=state.sample_time_s=.01;state.vertical_speed_mps=100;state.velocity_ned[2]=-100;
 auto o=ctrl.step(state,r);assert(o.valid&&o.vertical_disturbance_mps2>0&&o.vertical_disturbance_mps2<=config.vertical_disturbance_limit);
 assert(ctrl.reset(s,.188));state=s;state.time_s=state.sample_time_s=.01;
 o=ctrl.step(state,r);assert(o.valid&&std::abs(o.vertical_disturbance_mps2)<.001&&std::abs(o.modeled_collective-.188)<1e-12);
 o=ctrl.step(state,r);assert(!o.valid&&o.error==Error::ClockOrStaleState);
 state.time_s=state.sample_time_s=.02;assert(!ctrl.step(state,r).valid);
 assert(ctrl.reset(s,.188));state=s;state.time_s=.2;state.sample_time_s=0;
 assert(!ctrl.step(state,r).valid);
 std::cout<<"PASS: 34 invalid observer/predictor settings, rising-height gate, bounded residual, reset, repeated clock and stale-state rejection\n";
}
