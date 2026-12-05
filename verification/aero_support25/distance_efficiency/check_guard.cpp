#include "../controller/aero_thrust_altitude_controller.hpp"
#include <cassert>
#include <iostream>
using namespace thrust_altitude;
int main(){
 FlightConfig c;c.vertical.hover_thrust=.188;c.vertical.thrust_max=.8;
 c.vertical.gravity=c.aero.gravity;c.vertical.vertical_speed_i=.4;
 c.vertical.tilt_max_rad=radians(78.5);c.vertical.attitude_rate_rad_s=radians(20);
 c.vertical.thrust_slew_per_s=.15;c.vertical.transition_duration_s=8;
 c.forward_distance_limit=1500;c.distance_braking_deceleration=5.5;
 c.recovery_deceleration=6;c.recovery_acceleration_limit=8;c.recovery_timeout=70;
 c.distance_tracking_guard=true;
 FlightState s;s.height_m=60;Request r;r.height_m=60;r.thrust_body[2]=-.8;
 AeroController controller(c);assert(controller.reset(s,.188));
 double motor=.188;FlightOutput out;
 for(int i=1;i<=1400;++i){
  s.time_s=s.sample_time_s=i*.01;s.vertical_speed_mps=-s.velocity_ned[2];
  out=controller.step(s,r);assert(out.valid);
  const double expected=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
  const double base=expected*expected/(2*c.distance_braking_deceleration)+expected*c.distance_response_time+c.distance_margin;
  assert(out.stopping_distance_m>=base-1e-9&&out.stopping_extra_m>=0);
  s.q_body_to_ned=slerp(s.q_body_to_ned,out.q_d,-std::expm1(-.01/1.25));
  motor+=(-out.thrust_body[2]-motor)*(-std::expm1(-.01/.025));
  auto f=forces(c.aero,s.q_body_to_ned,motor,s.velocity_ned);
  for(int k=0;k<3;++k)s.velocity_ned[k]+=(f.total_ned[k]/c.aero.mass+(k==2?c.aero.gravity:0))*.01;
  s.height_m-=s.velocity_ned[2]*.01;s.forward_distance_m+=s.velocity_ned[0]*.01;
 }
 assert(out.tracking_lag_s>1.1&&out.tracking_lag_s<1.4);
 assert(out.stopping_extra_m>100&&out.recovery_stop_time_s>4.4);
 controller.beginRecovery(s);
 s.time_s+=.01;s.sample_time_s=s.time_s;s.vertical_speed_mps=-s.velocity_ned[2];
 auto braking=controller.step(s,r);assert(braking.valid&&!braking.distance_recovery_requested);
 assert(braking.recovery_stop_time_s>=out.recovery_stop_time_s-1e-9);
 s=FlightState{};s.height_m=60;assert(controller.reset(s,.188));
 s.time_s=s.sample_time_s=.01;
 out=controller.step(s,r);assert(out.valid&&out.tracking_lag_s==0&&out.stopping_extra_m==0);
 assert(out.recovery_stop_time_s==3);
 c.distance_nominal_tracking_lag=3;
 AeroController invalid(c);assert(!invalid.reset(s,.188));
 std::cout<<"PASS: lag margin grows, recovery taper grows and freezes, reset clears history, invalid limits rejected\n";
}
