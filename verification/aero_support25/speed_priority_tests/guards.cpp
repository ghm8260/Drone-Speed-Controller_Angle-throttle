#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <stdexcept>
using namespace thrust_altitude;
void require(bool b,const char* m){if(!b)throw std::runtime_error(m);}
int main(){
 FlightConfig c;c.speed_priority=true;c.vertical.thrust_max=.8;c.vertical.hover_thrust=.188;
 c.vertical.gravity=c.aero.gravity;c.vertical.vertical_speed_i=.4;c.vertical.transition_duration_s=10;
 c.vertical.tilt_max_rad=radians(78.5);c.recovery_timeout=70;
 FlightState s;s.height_m=60;Request r;r.height_m=60;r.thrust_body[2]=-.8;
 FlightConfig bad=c;bad.speed_height_margin=10;AeroController invalid(bad);
 require(!invalid.reset(s,.188),"invalid corridor accepted");
 for(double side:{-1.,1.}){
  s={};s.height_m=60;AeroController ctrl(c);require(ctrl.reset(s,.188),"reset");
  double motor=.188;FlightOutput o;
  for(int i=1;i<=2000;++i){
   s.time_s=s.sample_time_s=i*.01;s.vertical_speed_mps=-s.velocity_ned[2];
   o=ctrl.step(s,r);require(o.valid,"nominal invalid");
   s.q_body_to_ned=slerp(s.q_body_to_ned,o.q_d,1-std::exp(-.01/.25));
   motor+=(-o.thrust_body[2]-motor)*(1-std::exp(-.01/.025));
   auto f=forces(c.aero,s.q_body_to_ned,motor,s.velocity_ned);
   for(int j=0;j<3;++j)s.velocity_ned[j]+=(f.total_ned[j]/c.aero.mass+(j==2?c.aero.gravity:0))*.01;
   s.height_m-=s.velocity_ned[2]*.01;
  }
  require(o.speed_priority_active,"policy never active");
  s.height_m=60+side*9.5;s.vertical_speed_mps=side*.7;s.velocity_ned[2]=-s.vertical_speed_mps;
  s.time_s=s.sample_time_s=20.01;o=ctrl.step(s,r);
  require(o.valid&&o.recovery_requested&&o.predicted_height_excursion_m>=10,"predicted exit missing");
  require(-o.thrust_body[2]<=.8+1e-9,"cap violation");
  ctrl.beginRecovery(s);s.time_s=s.sample_time_s=20.02;o=ctrl.step(s,r);
  require(o.valid&&o.phase==Phase::Recovering&&!o.speed_priority_active,"recovery policy not disabled");
 }
 std::cout<<"PASS: invalid corridor rejected; upper/lower predicted exits trigger recovery; speed priority disabled during recovery.\n";
}
