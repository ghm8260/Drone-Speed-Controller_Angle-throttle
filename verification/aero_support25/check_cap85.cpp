#include "controller/aero_thrust_altitude_controller.hpp"
#include <stdexcept>
#include <iostream>
using namespace thrust_altitude;
int main(){
 FlightConfig c;c.vertical.thrust_max=.85;c.vertical.tilt_max_rad=radians(78.5);
 FlightState s;s.height_m=20;Request r;r.height_m=20;r.thrust_body[2]=-.86;
 AeroController ctrl(c);if(!ctrl.reset(s,.188))throw std::runtime_error("reset");
 s.time_s=s.sample_time_s=.01;
 auto o=ctrl.step(s,r);if(o.valid||o.error!=Error::Input)throw std::runtime_error("above-cap request accepted");
 s.time_s=s.sample_time_s=0;if(!ctrl.reset(s,.188))throw std::runtime_error("reset2");
 s.time_s=s.sample_time_s=.01;r.thrust_body[2]=-.85;o=ctrl.step(s,r);
 if(!o.valid||-o.thrust_body[2]>.85+1e-9)throw std::runtime_error("cap handling");
 std::cout<<"PASS: above-cap 86% request rejected; 85% request accepted\n";
}
