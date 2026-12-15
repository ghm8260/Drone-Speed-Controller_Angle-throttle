#pragma once
#include "core_runtime.hpp"
// Reduced-order test fixture from braking_authority/matrix.cpp, not PX4/Gazebo.
// First-order attitude + motor response; synthetic equal motor feedback.
// Does not model mixer saturation, rotor torques, estimator, DDS or Hold dynamics.
struct ReducedPlant {
 FlightState s;double motor;AeroConfig aero;
 double heading=0;
 double lag=.25,motor_tau=.025,dt=.01;
 ReducedPlant(const SimProfile& p,double h,double yaw,double attitude_lag):motor(p.number("initial_collective",.188)),aero(p.config().aero),lag(attitude_lag),dt(p.number("control_period_s",.01)){
  heading=yaw;s.height_m=h;s.q_body_to_ned=attitude(0,yaw);s.actuator_feedback_valid=true;s.motor_control.fill(motor);
 }
 void advance(const double* y,double up_external=0) {
  if(!y[7])return;
  Quaternion target{y[0],y[1],y[2],y[3]};const double u=-y[6];
  const auto prev=s.q_body_to_ned;
  s.q_body_to_ned=slerp(prev,target,-std::expm1(-dt/lag));const auto next=s.q_body_to_ned;
  Quaternion dq{prev[0]*next[0]+prev[1]*next[1]+prev[2]*next[2]+prev[3]*next[3],
   prev[0]*next[1]-prev[1]*next[0]-prev[2]*next[3]+prev[3]*next[2],
   prev[0]*next[2]+prev[1]*next[3]-prev[2]*next[0]-prev[3]*next[1],
   prev[0]*next[3]-prev[1]*next[2]+prev[2]*next[1]-prev[3]*next[0]};
  for(int j=0;j<3;++j)s.body_rates[j]=2*dq[j+1]/dt;
  s.motor_control.fill(u);motor+=(u-motor)*(-std::expm1(-dt/motor_tau));
  auto f=forces(aero,s.q_body_to_ned,motor,s.velocity_ned);
  for(int j=0;j<3;++j)s.velocity_ned[j]+=(f.total_ned[j]/aero.mass+(j==2?aero.gravity-up_external:0))*dt;
  s.height_m-=s.velocity_ned[2]*dt;
  // Project travel onto the captured initial heading.
  s.forward_distance_m+=(s.velocity_ned[0]*std::cos(heading)+s.velocity_ned[1]*std::sin(heading))*dt;s.vertical_speed_mps=-s.velocity_ned[2];
 }
};
