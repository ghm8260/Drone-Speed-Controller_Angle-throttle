#pragma once
#include "generated_config.hpp"
#include "generated_output.hpp"
#include <memory>
using namespace thrust_altitude;
inline FlightState decodeState(const double* a) {
 FlightState s;s.time_s=a[0];s.sample_time_s=a[1];s.height_m=a[2];s.vertical_speed_mps=a[3];
 for(int i=0;i<4;++i)s.q_body_to_ned[i]=a[4+i];
 s.estimate_valid=a[8]!=0;for(int i=0;i<3;++i)s.velocity_ned[i]=a[9+i];
 s.forward_distance_m=a[12];s.actuator_feedback_valid=a[13]!=0;s.torque_achieved=a[14]!=0;
 for(int i=0;i<3;++i)s.body_rates[i]=a[15+i];
 for(int i=0;i<4;++i)s.motor_control[i]=a[18+i];return s;
}
inline void encodeState(const FlightState& s,double* a) {
 a[0]=s.time_s;a[1]=s.sample_time_s;a[2]=s.height_m;a[3]=s.vertical_speed_mps;
 for(int i=0;i<4;++i)a[4+i]=s.q_body_to_ned[i];
 a[8]=s.estimate_valid;for(int i=0;i<3;++i)a[9+i]=s.velocity_ned[i];
 a[12]=s.forward_distance_m;a[13]=s.actuator_feedback_valid;a[14]=s.torque_achieved;
 for(int i=0;i<3;++i)a[15+i]=s.body_rates[i];
 for(int i=0;i<4;++i)a[18+i]=s.motor_control[i];
}
inline Request decodeRequest(const double* r) {
 Request q;for(int i=0;i<3;++i)q.thrust_body[i]=r[i];q.height_m=r[3];q.yaw_rad=r[4];return q;
}
// A fresh pending copy is evaluated on each mdlOutputs call; only mdlUpdate commits it.
// Thus repeated output evaluation never advances integrators/observers twice.
struct CoreRuntime {
 AeroController core;
 FlightConfig cfg;
 Request captured{};
 bool active=false,recovering=false,done=false;
 double start=0;
 int supervisor=0; // 0 reset, 1 active, 2 recovery, 3 handover-ready, 4 protection stop
 CoreRuntime(const FlightConfig& c):core(c),cfg(c) {}
 FlightOutput evaluate(const FlightState& s,Request r,const double* event,const SimProfile& p) {
  const bool automatic=event[3]!=0;
  auto failure=[&](Error e) {FlightOutput o;o.phase=Phase::Fault;o.error=e;
    o.q_d.fill(std::numeric_limits<double>::quiet_NaN());o.thrust_body.fill(std::numeric_limits<double>::quiet_NaN());return o;};
  if(event[0]!=0) {
   core=AeroController(cfg);active=core.reset(s,event[2]);recovering=done=false;start=s.time_s;supervisor=0;
   if(automatic) {
    if(p.number("capture_height_on_start",1))r.height_m=s.height_m;
    if(p.number("capture_yaw_on_start",1))r.yaw_rad=std::atan2(2*(s.q_body_to_ned[0]*s.q_body_to_ned[3]+s.q_body_to_ned[1]*s.q_body_to_ned[2]),1-2*(s.q_body_to_ned[2]*s.q_body_to_ned[2]+s.q_body_to_ned[3]*s.q_body_to_ned[3]));
   }
   captured=r;
   if(!active)return failure(Error::Configuration);
   FlightOutput o;o.valid=true;o.q_d=s.q_body_to_ned;o.thrust_body={0,0,-event[2]};return o;
  }
  if(automatic)r=captured;
  if(automatic && (std::abs(s.height_m-r.height_m)>=p.number("maximum_height_error_m",10) ||
       std::abs(s.vertical_speed_mps)>p.number("maximum_vertical_speed_mps",3) ||
       (cfg.forward_distance_limit>0&&s.forward_distance_m>=cfg.forward_distance_limit))) {
   active=false;supervisor=4;return failure(Error::Input);
  }
  // This is a local numerical harness for the existing supervisor thresholds.
  // ROS/DDS freshness, mode acknowledgement, priming and arming are not simulated.
  if(event[1]!=0 || (automatic&&!recovering&&(s.time_s-start>=p.number("trial_duration_s",40) ||
       std::abs(s.height_m-r.height_m)>=p.number("recovery_height_trigger_m",5) ||
       std::abs(s.vertical_speed_mps)>p.number("recovery_vertical_trigger_mps",1)))) {
   core.beginRecovery(s);recovering=true;
  }
  auto o=core.step(s,r);
  if(automatic&&!recovering&&(o.planned_recovery_requested||o.distance_recovery_requested||o.recovery_requested)) {
   core.beginRecovery(s);recovering=true;
  }
  supervisor=!o.valid?4:(o.handover_ready?3:(recovering?2:1));
  done=o.handover_ready;return o;
 }
};
