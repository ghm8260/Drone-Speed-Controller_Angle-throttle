#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <string>
using namespace thrust_altitude;
AeroConfig variant(std::string kind,double factor){
 AeroConfig a;
 if(kind=="all_drag"){a.cda_xy*=factor;a.cda_z*=factor;a.rotor_drag*=factor;}
 if(kind=="normal_coeff"){a.cda_xy*=factor;a.rotor_drag*=factor;}
 if(kind=="perpendicular")a.perpendicular_force_scale=factor;
 return a;
}
void simulate(const std::string &kind,double factor,bool matched,double lag,double target,double drag_scale=1, std::string test="baseline"){

 FlightConfig c;c.vertical.thrust_max=.80;c.vertical.hover_thrust=.188;c.vertical.gravity=c.aero.gravity;
 c.vertical.vertical_speed_i=.4;c.vertical.transition_duration_s=20;
 c.vertical.tilt_max_rad=radians(78.5);c.recovery_timeout=70;
 double soft_h=1.5,soft_v=1,hard_h=3,hard_v=3,trial=40;
 if(test=="envelope"||test=="combined"){soft_h=5;soft_v=2;hard_h=10;hard_v=4;}
 if(test=="progress"||test=="combined"){c.vertical.progress_height_error_m=2;c.vertical.progress_vertical_speed_mps=1;}
 if(test=="vertical_command"){c.vertical.vertical_speed_limit_mps=3;c.vertical.acceleration_limit_mps2=4;}
 if(test=="faster_transition"){c.vertical.transition_duration_s=10;c.vertical.attitude_rate_rad_s=radians(20);c.vertical.thrust_slew_per_s=.15;}
 if(test=="transition15")c.vertical.transition_duration_s=15;
 if(test=="longer_trial")trial=60;
 if(test=="tilt79_5")c.vertical.tilt_max_rad=radians(79.5);
 AeroConfig plant=variant(kind,factor);if(matched)c.aero=plant;
 plant.cda_xy*=drag_scale;plant.cda_z*=drag_scale;plant.rotor_drag*=drag_scale;
 AeroController ctrl(c);FlightState s;s.height_m=20.4;Request req;req.height_m=20;req.thrust_body[2]=-target;
 bool ok=ctrl.reset(s,.188),recovering=false;double motor=.188,firstfixed=-1,done=-1,rec=-1,maxh=0,maxv=0,maxspeed=0,maxspeed_active=0,maxpitch=0,minvx=0,fixed_s=0,over300=0,eq_active=0,eq_recovery=0,maxobserver=0;
 double upsum=0,upsamples=0,last_u=.188,finalspeed=0;int fault=0;std::string reason="trial";
 const std::string name="strict80_"+test+"_u"+std::to_string(int(target*100))+"_drag"+std::to_string(int(drag_scale*100))+"_"+kind+"_f"+std::to_string(int(factor*100))+(matched?"_matched":"_unchanged")+"_lag"+std::to_string(int(lag*100));
 std::ofstream csv(name+".csv");csv<<"t,h,vup,speed,u,tilt_deg,phase,eq_limited,aero_up_N,thrust_up_N,observer\n";
 Quaternion lastq=s.q_body_to_ned;
 for(int i=1;i<=13100&&ok;++i){
  const double dt=.01;s.time_s=s.sample_time_s=i*dt;s.vertical_speed_mps=-s.velocity_ned[2];
  if(std::abs(s.height_m-20)>hard_h||std::abs(s.vertical_speed_mps)>hard_v){ok=false;reason="hard_envelope";break;}
  if(!recovering&&(s.time_s>=trial||std::abs(s.height_m-20)>soft_h||std::abs(s.vertical_speed_mps)>soft_v)){
   recovering=true;rec=s.time_s;if(s.time_s<trial)reason="early_envelope";ctrl.beginRecovery(s);
  }
  auto o=ctrl.step(s,req);
  if(o.valid && -o.thrust_body[2]>.80+1e-9){ok=false;reason="collective_cap_violation";break;}if(!o.valid){ok=false;fault=int(o.error);reason="controller_fault";break;}
  double u=-o.thrust_body[2];
  if(distance(lastq,o.q_d)>c.vertical.attitude_rate_rad_s*dt+1e-7||std::abs(last_u-u)>c.vertical.thrust_slew_per_s*dt+1e-9){ok=false;reason="slew_violation";break;}
  lastq=o.q_d;last_u=u;
  s.q_body_to_ned=slerp(s.q_body_to_ned,o.q_d,1-std::exp(-dt/lag));
  motor+=(u-motor)*(1-std::exp(-dt/.025));
  auto f=forces(plant,s.q_body_to_ned,motor,s.velocity_ned);
  for(int j=0;j<3;++j)s.velocity_ned[j]+=(f.total_ned[j]/plant.mass+(j==2?plant.gravity:0))*dt;
  s.height_m-=s.velocity_ned[2]*dt;
  finalspeed=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
  double tilt=std::acos(clamp(verticalProjection(s.q_body_to_ned),-1.,1.))*180/pi;
  maxh=std::max(maxh,std::abs(s.height_m-20));maxv=std::max(maxv,std::abs(s.velocity_ned[2]));maxspeed=std::max(maxspeed,finalspeed);maxpitch=std::max(maxpitch,tilt);
  maxobserver=std::max(maxobserver,o.horizontal_disturbance_mps2);
  if(!recovering){
   maxspeed_active=std::max(maxspeed_active,finalspeed);
   if(finalspeed*3.6>=300)over300+=dt;
   if(o.equilibrium_limited)eq_active+=dt;
   if(o.phase==Phase::Holding){fixed_s+=dt;if(firstfixed<0)firstfixed=s.time_s;}
   if(s.time_s>=30){upsum+=-f.aero_ned[2];upsamples+=1;}
  }else{minvx=std::min(minvx,s.velocity_ned[0]);if(o.equilibrium_limited)eq_recovery+=dt;}
  csv<<s.time_s<<','<<s.height_m<<','<<-s.velocity_ned[2]<<','<<finalspeed<<','<<u<<','<<tilt<<','<<int(o.phase)<<','<<o.equilibrium_limited<<','<<-f.aero_ned[2]<<','<<f.thrust*verticalProjection(s.q_body_to_ned)<<','<<o.horizontal_disturbance_mps2<<'\n';
  if(o.handover_ready){done=s.time_s;break;}
 }
 bool control_pass=ok&&done>0&&rec==trial&&firstfixed>0&&fixed_s>=3&&maxh<soft_h&&minvx>-.05&&eq_active==0&&eq_recovery==0;
 bool goal=control_pass&&over300>=1;
 std::cout<<test<<','<<std::setprecision(9)<<target<<','<<drag_scale<<','<<kind<<','<<factor<<','<<matched<<','<<lag<<','<<control_pass<<','<<goal<<','<<maxspeed_active*3.6<<','<<over300<<','<<maxh<<','<<maxv<<','<<maxpitch<<','<<firstfixed<<','<<fixed_s<<','<<rec<<','<<done<<','<<minvx<<','<<eq_active<<','<<eq_recovery<<','<<maxobserver<<','<<(upsamples?upsum/upsamples:0)<<','<<finalspeed<<','<<fault<<','<<reason<<'\n';
}
int main(){
 std::cout<<"test,target,drag_scale,kind,factor,model_matched,lag_s,control_pass,goal_300_pass,active_max_kmh,seconds_over300,max_h_error,max_vup,max_tilt,first_fixed,fixed_s,recovery_start,handover_s,min_forward,eq_active_s,eq_recovery_s,max_observer,aero_up_mean_last10s,final_speed,fault,reason\n";
 for(std::string t:{"baseline","transition15","faster_transition"})
  for(double lag:{.25,.5})simulate("perpendicular",.25,true,lag,.80,1,t);
}
