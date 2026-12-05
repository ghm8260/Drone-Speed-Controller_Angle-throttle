#include "diagnostic_controller.hpp"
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
void simulate(const std::string &kind,double factor,bool matched,double lag){
 FlightConfig c;c.vertical.hover_thrust=.188;c.vertical.gravity=c.aero.gravity;
 c.vertical.vertical_speed_i=.4;c.vertical.transition_duration_s=20;
 c.vertical.tilt_max_rad=radians(78.5);c.recovery_timeout=70;
 AeroConfig plant=variant(kind,factor);if(matched)c.aero=plant;
 AeroController ctrl(c);FlightState s;s.height_m=20.4;Request req;req.height_m=20;req.thrust_body[2]=-.83;
 bool ok=ctrl.reset(s,.188),recovering=false;double motor=.188,firstfixed=-1,done=-1,rec=-1,maxh=0,maxv=0,maxspeed=0,maxspeed_active=0,maxpitch=0,minvx=0,fixed_s=0,over300=0,eq_active=0,eq_recovery=0,maxobserver=0;
 double upsum=0,upsamples=0,last_u=.188,finalspeed=0;int fault=0;std::string reason="trial";
 const std::string name=kind+"_f"+std::to_string(int(factor*100))+(matched?"_matched":"_unchanged")+"_lag"+std::to_string(int(lag*100));
 std::ofstream csv(name+".csv");csv<<"t,h,vup,speed,u,tilt_deg,phase,eq_limited,aero_up_N,thrust_up_N,observer\n";
 Quaternion lastq=s.q_body_to_ned;
 for(int i=1;i<=11100&&ok;++i){
  const double dt=.01;s.time_s=s.sample_time_s=i*dt;s.vertical_speed_mps=-s.velocity_ned[2];
  if(std::abs(s.height_m-20)>3||std::abs(s.vertical_speed_mps)>3){ok=false;reason="hard_envelope";break;}
  if(!recovering&&(i>=4000||std::abs(s.height_m-20)>1.5||std::abs(s.vertical_speed_mps)>1)){
   recovering=true;rec=s.time_s;if(i<4000)reason="early_envelope";ctrl.beginRecovery(s);
  }
  auto o=ctrl.step(s,req);if(!o.valid){ok=false;fault=int(o.error);reason="controller_fault";break;}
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
 bool control_pass=ok&&done>0&&rec==40&&firstfixed>0&&fixed_s>=3&&maxh<1.5&&minvx>-.05&&eq_active==0&&eq_recovery==0;
 bool goal=control_pass&&over300>=1;
 std::cout<<std::setprecision(9)<<kind<<','<<factor<<','<<matched<<','<<lag<<','<<control_pass<<','<<goal<<','<<maxspeed_active*3.6<<','<<over300<<','<<maxh<<','<<maxv<<','<<maxpitch<<','<<firstfixed<<','<<fixed_s<<','<<rec<<','<<done<<','<<minvx<<','<<eq_active<<','<<eq_recovery<<','<<maxobserver<<','<<(upsamples?upsum/upsamples:0)<<','<<finalspeed<<','<<fault<<','<<reason<<'\n';
}
void trim(const std::string &kind,double factor){
 AeroConfig a=variant(kind,factor);Vector3 v{300/3.6,0,0};
 for(double u:{.83,.9}){
  double previous=0,fp=-forces(a,attitude(0,0),u,v).total_ned[2]/a.mass-a.gravity;
  double bestax=-1e9,besttilt=0,bestup=0;int roots=0;
  for(int i=1;i<=400;++i){
   double p=-radians(78.5)*i/400;auto f=forces(a,attitude(p,0),u,v);
   double fz=-f.total_ned[2]/a.mass-a.gravity;
   if(fp*fz<=0){
    double lo=previous,hi=p,fl=fp;
    for(int j=0;j<40;++j){double mid=(lo+hi)/2,err=-forces(a,attitude(mid,0),u,v).total_ned[2]/a.mass-a.gravity;if(fl*err<=0)hi=mid;else{lo=mid;fl=err;}}
    double root=(lo+hi)/2;auto froot=forces(a,attitude(root,0),u,v);
    ++roots;if(froot.total_ned[0]/a.mass>bestax){bestax=froot.total_ned[0]/a.mass;besttilt=-root*180/pi;bestup=-froot.aero_ned[2];}
   }
   previous=p;fp=fz;
  }
  std::cout<<kind<<','<<factor<<','<<u<<','<<roots<<','<<bestax<<','<<besttilt<<','<<bestup<<'\n';
 }
}
int main(int argc,char**argv){
 if(argc>1&&std::string(argv[1])=="trim"){
  std::cout<<"kind,factor,u,vertical_trim_roots,best_forward_acc_mps2,tilt_deg,aero_up_N\n";
  trim("baseline",1);
  for(std::string k:{"all_drag","normal_coeff","perpendicular"})for(double f:{.75,.5,.25,0.})trim(k,f);
  return 0;
 }
 std::cout<<"kind,factor,model_matched,lag_s,control_pass,goal_300_pass,active_max_kmh,seconds_over300,max_h_error,max_vup,max_tilt,first_fixed,fixed_s,recovery_start,handover_s,min_forward,eq_active_s,eq_recovery_s,max_observer,aero_up_mean_last10s,final_speed,fault,reason\n";
 for(double lag:{.25,.5})simulate("baseline",1,false,lag);
 for(std::string k:{"all_drag","normal_coeff","perpendicular"})
  for(double f:{.75,.5,.25,0.})for(bool matched:{false,true})for(double lag:{.25,.5})simulate(k,f,matched,lag);
}
