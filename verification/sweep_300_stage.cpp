#ifdef BASELINE
#include "highspeed_recovery_before/aero_thrust_altitude_controller.hpp"
#else
#include "../controller/aero_thrust_altitude_controller.hpp"
#endif
#include <iostream>
#include <fstream>
#include <iomanip>
using namespace thrust_altitude;
void simulate(double target,double scale,double lag,double tilt,double h0=20.4,double yaw=0,double noise=0,double rx_jitter=0) {
 FlightConfig c;c.vertical.hover_thrust=.188;c.vertical.gravity=c.aero.gravity;c.vertical.vertical_speed_i=.4;
 c.vertical.tilt_max_rad=radians(tilt); c.recovery_timeout=70; c.vertical.transition_duration_s=20; AeroController ctrl(c);FlightState s;s.height_m=h0;s.q_body_to_ned=attitude(0,yaw);Request r;r.yaw_rad=yaw;r.height_m=20;r.thrust_body[2]=-target;
 bool ok=ctrl.reset(s,.188);Quaternion previous_q=s.q_body_to_ned;double previous_u=.188,last_control_time=0,max_disturbance=0;double minforward=0, reverse_distance=0, recovery_eq_s=0; double motor=.188,maxh=0,maxv=0,maxspeed=0,maxpitch=0,firsthold=-1,done=-1,recoverytime=-1,lastprogress=0,eqtime=0;
 AeroConfig plant=c.aero;plant.cda_xy*=scale;plant.cda_z*=scale;plant.rotor_drag*=scale;
 bool recovering=false;std::string reason="trial duration";int fault=0;
 const std::string name="noise"+std::to_string(int(noise*1000))+"_jitter"+std::to_string(int(rx_jitter*1000))+"_yaw"+std::to_string(int(yaw*180/pi))+"_h"+std::to_string(int(h0*10))+"_tilt"+std::to_string(int(tilt))+"_u"+std::to_string(int(target*100))+"_drag"+std::to_string(int(scale*100))+"_lag"+std::to_string(int(lag*100));
 std::ofstream csv(name+".csv");csv<<"t,h,vup,speed,u,tilt_deg,phase,progress,eq_limited,forward,acc_actual,acc_model,pitch_goal,acc_up_sp\n";
 for(int i=1;i<=11500&&ok;++i){
  constexpr double timing_pattern[]{0,1,0,-1};
  s.time_s=s.sample_time_s=i*.01+rx_jitter*timing_pattern[i%4];s.vertical_speed_mps=-s.velocity_ned[2];
  if(std::abs(s.height_m-20)>3||std::abs(s.vertical_speed_mps)>3){reason="hard envelope";ok=false;break;}
  if(!recovering&&(i>=4000||std::abs(s.height_m-20)>1.5||std::abs(s.vertical_speed_mps)>1)){
   recovering=true;recoverytime=s.time_s;if(i<4000)reason="early envelope";ctrl.beginRecovery(s);
  }
  auto observed=s;
  observed.velocity_ned[0]+=noise*std::sin(i*1.731);
  observed.velocity_ned[1]+=noise*std::cos(i*2.173);
  const double control_dt=s.time_s-last_control_time;last_control_time=s.time_s;
  auto o=ctrl.step(observed,r);if(!o.valid){ok=false;fault=int(o.error);reason="controller fault";break;}
  const double u=-o.thrust_body[2];
  if(distance(previous_q,o.q_d)>c.vertical.attitude_rate_rad_s*control_dt+1e-7||
     std::abs(previous_u-u)>c.vertical.thrust_slew_per_s*control_dt+1e-9){
    ok=false;reason="output slew violation";break;
  }
#ifndef BASELINE
  if(!std::isfinite(o.horizontal_disturbance_mps2)||
     o.horizontal_disturbance_mps2>c.horizontal_disturbance_limit+1e-8){
    ok=false;reason="unbounded observer";break;
  }
  max_disturbance=std::max(max_disturbance,o.horizontal_disturbance_mps2);
#endif
  previous_q=o.q_d;previous_u=u;
  s.q_body_to_ned=slerp(s.q_body_to_ned,o.q_d,1-std::exp(-.01/lag));
  motor+=(u-motor)*(1-std::exp(-.01/.025));
  auto f=forces(plant,s.q_body_to_ned,motor,s.velocity_ned);
  for(int j=0;j<3;++j)s.velocity_ned[j]+=(f.total_ned[j]/plant.mass+(j==2?plant.gravity:0))*.01;
  s.height_m-=s.velocity_ned[2]*.01;
  double speed=std::hypot(s.velocity_ned[0],s.velocity_ned[1]),tilt=std::acos(clamp(verticalProjection(s.q_body_to_ned),-1.,1.))*180/pi;
  maxh=std::max(maxh,std::abs(s.height_m-20));maxv=std::max(maxv,std::abs(s.velocity_ned[2]));maxspeed=std::max(maxspeed,speed);maxpitch=std::max(maxpitch,tilt);
  if(recovering){if(o.equilibrium_limited) recovery_eq_s+=.01;const double forward=s.velocity_ned[0]*std::cos(yaw)+s.velocity_ned[1]*std::sin(yaw);
  minforward=std::min(minforward,forward);reverse_distance+=std::max(0.,-forward)*.01;}
  if(o.phase==Phase::Holding&&firsthold<0)firsthold=s.time_s;
  if(!recovering){lastprogress=o.transition_fraction;if(o.equilibrium_limited)eqtime+=.01;}
  csv<<s.time_s<<','<<s.height_m<<','<<-s.velocity_ned[2]<<','<<speed<<','<<u<<','<<tilt<<','<<int(o.phase)<<','<<o.transition_fraction<<','<<o.equilibrium_limited<<','<<s.velocity_ned[0]<<','<<f.total_ned[0]/plant.mass<<','<<forces(c.aero,s.q_body_to_ned,motor,s.velocity_ned).total_ned[0]/c.aero.mass<<','<<o.requested_pitch_rad*180/pi<<','<<o.acceleration_up_sp<<'\n';
  if(o.handover_ready){done=s.time_s;break;}
 }
 bool pass=recovery_eq_s==0&&minforward>-.05&&ok&&done>0&&firsthold>0&&firsthold<40&&recoverytime==40&&maxh<1.5&&eqtime==0;
 std::cout<<std::setprecision(8)<<noise<<','<<rx_jitter<<','<<h0<<','<<yaw*180/pi<<','<<tilt<<','<<target<<','<<scale<<','<<lag<<','<<pass<<','<<maxh<<','<<maxv<<','<<maxspeed*3.6<<','<<maxpitch<<','<<firsthold<<','<<recoverytime<<','<<done<<','<<eqtime<<','<<lastprogress<<','<<minforward<<','<<reverse_distance<<','<<recovery_eq_s<<','<<max_disturbance<<','<<fault<<','<<reason<<'\n';
}
int main(){
 std::cout<<"velocity_noise_mps,receive_time_jitter_s,initial_height,yaw_deg,tilt_limit,target,drag_scale,attitude_lag_s,pass,max_height_error_m,max_vup_mps,max_speed_kmh,max_tilt_deg,first_fixed_thrust_s,recovery_start_s,handover_s,equilibrium_limited_s,progress,min_forward_mps,reverse_distance_m,recovery_eq_s,max_disturbance_mps2,fault,reason\n";
 for(double u:{.83}) for(double scale:{1.,1.2,.8}) for(double lag:{.25,.5})
  simulate(u,scale,lag,78.5);
 for(double scale:{1.,1.2,.8}) for(double lag:{.25,.5})
  simulate(.83,scale,lag,78.5,20.4,0,.02,.001);
 simulate(.83,1.2,.5,78.5,19.6,radians(90));
 simulate(.83,.8,.5,78.5,20.,radians(135));
 simulate(.83,.8,.5,78.5,19.6,radians(135),.02,.001);

}
