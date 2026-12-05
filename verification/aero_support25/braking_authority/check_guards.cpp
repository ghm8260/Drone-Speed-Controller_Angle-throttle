#include "../controller/aero_thrust_altitude_controller.hpp"
#include "../braking_transition/generated_profile.hpp"
#include <cassert>
#include <iostream>
using namespace thrust_altitude;
int main(){
 const auto c=verifiedConfig();FlightState s;s.height_m=60;s.actuator_feedback_valid=true;s.motor_control.fill(.188);
 Request r;r.height_m=60;r.thrust_body[2]=-c.vertical.thrust_max;
 {auto x=s;x.actuator_feedback_valid=false;AeroController ctrl(c);assert(!ctrl.reset(x,.188));}
 {auto x=s;x.motor_control[0]=NAN;AeroController ctrl(c);assert(!ctrl.reset(x,.188));}
 {auto x=s;x.body_rates[1]=NAN;AeroController ctrl(c);assert(!ctrl.reset(x,.188));}
 for(auto field:{&FlightConfig::braking_floor_collective,&FlightConfig::braking_floor_full_speed,
                 &FlightConfig::braking_floor_release_speed,&FlightConfig::braking_motor_margin,
                 &FlightConfig::braking_floor_release_rate,&FlightConfig::braking_motor_preview,&FlightConfig::braking_thrust_horizon,&FlightConfig::braking_velocity_preview,&FlightConfig::braking_tracking_soft,
                 &FlightConfig::braking_tracking_hard,&FlightConfig::braking_rate_soft,&FlightConfig::braking_rate_hard})
  for(double value:{0.,-1.,double(NAN),double(INFINITY)}){auto b=c;b.*field=value;AeroController ctrl(b);assert(!ctrl.reset(s,.188));}
 {auto b=c;b.braking_thrust_horizon=.51;AeroController ctrl(b);assert(!ctrl.reset(s,.188));}
 {auto b=c;b.braking_velocity_preview=.51;AeroController ctrl(b);assert(!ctrl.reset(s,.188));}
 {auto b=c;b.braking_floor_collective=.86;AeroController ctrl(b);assert(!ctrl.reset(s,.188));}
 {auto b=c;b.braking_tracking_hard=b.braking_tracking_soft;AeroController ctrl(b);assert(!ctrl.reset(s,.188));}
 // Prior lower saturation: preserve thrust while stopping further command progression.
 s.q_body_to_ned=attitude(radians(-70),0);s.velocity_ned={80,0,0};
 AeroController ctrl(c);assert(ctrl.reset(s,.65));ctrl.beginRecovery(s);
 s.motor_control={0,.65,0,.65};s.torque_achieved=false;s.body_rates={0,radians(100),0};
 s.time_s=s.sample_time_s=.01;auto o=ctrl.step(s,r);
 assert(o.valid&&o.braking_authority_scale==0&&o.dob_frozen);
 assert(-o.thrust_body[2]>=.65-1e-9&&-o.thrust_body[2]<=.85);
 assert(o.braking_floor>0&&distance(o.q_d,s.q_body_to_ned)<1e-6);
 // Healthy low-speed operation releases the high-speed floor to permit hover.
 s={};s.height_m=60;s.actuator_feedback_valid=true;s.motor_control.fill(.188);
 assert(ctrl.reset(s,.188));ctrl.beginRecovery(s);
 for(int i=1;i<=100;++i){s.time_s=s.sample_time_s=i*.01;o=ctrl.step(s,r);assert(o.valid);}
 assert(o.braking_floor<.188&&std::abs(-o.thrust_body[2]-.188)<.01);
 // Invalid live telemetry latches a fault; reset required.
 s.motor_control[0]=NAN;s.time_s=s.sample_time_s=1.01;assert(!ctrl.step(s,r).valid);
 s.motor_control[0]=.188;s.time_s=s.sample_time_s=1.02;assert(!ctrl.step(s,r).valid);
 assert(ctrl.reset(s,.188));
 std::cout<<"PASS: actuator validity, 48 invalid values, cross limits, saturation thrust hold/DOB freeze, low-speed floor release, fault latch/reset\n";
}
