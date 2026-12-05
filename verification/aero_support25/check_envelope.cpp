#include "controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <stdexcept>
using namespace thrust_altitude;
int main(){
 FlightConfig c;c.vertical.thrust_max=.85;c.vertical.tilt_max_rad=radians(78.5);c.vertical.measured_tilt_max_rad=radians(80);
 AeroController ctrl(c);FlightState s;s.height_m=20;Request r;r.height_m=20;r.thrust_body[2]=-.85;
 if(!ctrl.reset(s,.188))throw std::runtime_error("reset");
 s.time_s=s.sample_time_s=.01;s.q_body_to_ned=attitude(radians(-80.1),0);
 auto o=ctrl.step(s,r);
 if(o.valid||o.error!=Error::AttitudeEnvelope)throw std::runtime_error("80 degree guard not enforced");
 std::cout<<"PASS: measured tilt 80.1 deg rejected by controller; 80 deg guard retained\n";
}
