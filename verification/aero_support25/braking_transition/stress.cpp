#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <deque>
using namespace thrust_altitude;
void run(std::string mode,double lag,double drag=1,double support=.25,bool distance_limit=true,double budget=4.5,double response=2,double margin=50,double delay=0,double motor_tau=.025,double brake=6,double slew=.15,double rate=20,double lead=1){
 FlightConfig c;c.vertical.thrust_max=.8;c.vertical.hover_thrust=.188;c.vertical.gravity=c.aero.gravity;
 c.vertical.vertical_speed_i=.4;c.vertical.transition_duration_s=10;c.vertical.tilt_max_rad=radians(78.5);
 c.recovery_timeout=70;c.speed_priority=true;c.efficiency_gate=true;c.speed_height_band=5;
 c.forward_distance_limit=distance_limit?2000:0;
 if(mode.find("brake4")!=std::string::npos){c.recovery_deceleration=4;c.recovery_acceleration_limit=6;c.distance_braking_deceleration=3;}
 if(mode.find("brake6")!=std::string::npos){c.recovery_deceleration=6;c.recovery_acceleration_limit=8;c.distance_braking_deceleration=4.5;}
 if(mode.find("fast8")!=std::string::npos){c.vertical.transition_duration_s=8;c.vertical.attitude_rate_rad_s=radians(20);c.vertical.thrust_slew_per_s=.15;}
 if(mode.find("fast6")!=std::string::npos){c.vertical.transition_duration_s=6;c.vertical.attitude_rate_rad_s=radians(25);c.vertical.thrust_slew_per_s=.2;}
 c.recovery_thrust_slew=slew;c.recovery_attitude_rate=radians(rate);c.recovery_lead_max=lead;
 c.recovery_deceleration=brake;c.recovery_acceleration_limit=brake+2;
 c.distance_tracking_guard=true;
 c.distance_braking_deceleration=budget;c.distance_response_time=response;c.distance_margin=margin;
 AeroConfig plant=c.aero;plant.cda_xy*=drag;plant.cda_z*=drag;plant.rotor_drag*=drag;plant.perpendicular_force_scale=support;
 FlightState s;s.height_m=60;Request r;r.height_m=60;r.thrust_body[2]=-.8;AeroController ctrl(c);
 bool ok=ctrl.reset(s,.188),rec=false;double motor=.188,start_rec=-1,stop=-1,maxh=0,maxv=0,maxspeed=0,maxx=0,peakx=0,at80=-1,at280=-1,minforward=0,maxcpu=0,maxgain=-1e9,desc_s=0,maxlag=0;
 std::string reason="";double last_u=.188;Quaternion lastq=s.q_body_to_ned;int eq=0;
 std::deque<Quaternion> qqueue;std::deque<double> uqueue;
 const std::string name=mode+"_lag"+std::to_string(int(lag*100))+"_drag"+std::to_string(int(drag*100))+"_support"+std::to_string(int(support*100))+(distance_limit?"":"_unlimited");
 std::ofstream trace;
 if(delay==0&&motor_tau==.025&&drag==1&&support==.25&&lag==.25){trace.open(name+".csv");}
 trace<<"t,x,h,vup,speed,u,phase,descent,gain_kmh,stopping,remaining\n";
 for(int i=1;i<=12000&&ok;++i){
  s.time_s=s.sample_time_s=i*.01;s.vertical_speed_mps=-s.velocity_ned[2];
  if(std::abs(s.height_m-60)>=10||std::abs(s.vertical_speed_mps)>3||(distance_limit&&s.forward_distance_m>=2000)){ok=false;reason="hard";break;}
  if(!rec&&(s.time_s>=40||std::abs(s.height_m-60)>=5||std::abs(s.vertical_speed_mps)>1)){
   rec=true;start_rec=s.time_s;reason=s.time_s>=40?"time":"soft";ctrl.beginRecovery(s);
  }
  auto t=std::chrono::steady_clock::now();auto o=ctrl.step(s,r);
  maxcpu=std::max(maxcpu,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count());
  if(!o.valid){ok=false;reason="fault_"+std::to_string(int(o.error));break;}
  if(!rec&&(s.forward_distance_m>=1500||o.recovery_requested)){
   rec=true;start_rec=s.time_s;reason=s.forward_distance_m>=1500?"planned_1500":"height_prediction";ctrl.beginRecovery(s);
  }
  double u=-o.thrust_body[2];
  if(u>.8+1e-9||std::abs(u-last_u)>(o.phase==Phase::Recovering?slew:c.vertical.thrust_slew_per_s)*.01+1e-8||distance(lastq,o.q_d)>(o.phase==Phase::Recovering?radians(rate):c.vertical.attitude_rate_rad_s)*.01+1e-7){ok=false;reason="slew_cap";break;}
  last_u=u;lastq=o.q_d;
  if(at80<0&&std::abs(u-.8)<1e-8)at80=s.time_s;
  if(o.descent_allowed)desc_s+=.01;
  if(o.speed_priority_active)maxgain=std::max(maxgain,o.predicted_speed_gain_mps*3.6);
  maxlag=std::max(maxlag,o.tracking_lag_s);
  eq+=o.equilibrium_limited;
  qqueue.push_back(o.q_d);uqueue.push_back(u);
  Quaternion applied=qqueue.front();double applied_u=uqueue.front();
  if(int(qqueue.size())>int(delay/.01)){qqueue.pop_front();uqueue.pop_front();}
  s.q_body_to_ned=slerp(s.q_body_to_ned,applied,-std::expm1(-.01/lag));
  motor+=(applied_u-motor)*(-std::expm1(-.01/motor_tau));auto f=forces(plant,s.q_body_to_ned,motor,s.velocity_ned);
  for(int j=0;j<3;++j)s.velocity_ned[j]+=(f.total_ned[j]/plant.mass+(j==2?plant.gravity:0))*.01;
  s.height_m-=s.velocity_ned[2]*.01;s.forward_distance_m+=s.velocity_ned[0]*.01;
  double speed=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
  if(speed>maxspeed){maxspeed=speed;peakx=s.forward_distance_m;}
  if(speed*3.6>=280&&at280<0)at280=s.time_s;
  if(rec)minforward=std::min(minforward,s.velocity_ned[0]);
  maxh=std::max(maxh,std::abs(s.height_m-60));maxv=std::max(maxv,std::abs(s.velocity_ned[2]));maxx=std::max(maxx,s.forward_distance_m);
  trace<<s.time_s<<','<<s.forward_distance_m<<','<<s.height_m<<','<<-s.velocity_ned[2]<<','<<speed<<','<<u<<','<<int(o.phase)<<','<<o.descent_allowed<<','<<o.predicted_speed_gain_mps*3.6<<','<<o.stopping_distance_m<<','<<o.remaining_distance_m<<'\n';
  if(o.handover_ready){stop=s.time_s;break;}
 }
 bool pass=ok&&stop>0&&maxh<5&&minforward>-.05&&(!distance_limit||maxx<2000);
 std::cout<<std::setprecision(9)<<mode<<','<<lag<<','<<drag<<','<<support<<','<<distance_limit<<','<<pass<<','<<maxspeed*3.6<<','<<maxh<<','<<maxv<<','<<maxx<<','<<peakx<<','<<at80<<','<<at280<<','<<start_rec<<','<<stop<<','<<minforward<<','<<eq<<','<<desc_s<<','<<maxgain<<','<<maxcpu<<','<<budget<<','<<response<<','<<margin<<','<<delay<<','<<motor_tau<<','<<maxlag<<','<<brake<<','<<slew<<','<<rate<<','<<lead<<','<<reason<<'\n';
}
int main(){
 std::cout<<"mode,lag,drag,support,distance_limit,pass,max_kmh,max_h_error,max_vup,total_m,peak_distance_m,first80_s,first280_s,recovery_s,handover_s,min_forward,eq_limited,descent_s,max_gain_kmh,max_step_ms,budget,response,margin,delay,motor_tau,estimated_lag,brake,slew,rate,lead,reason\n";
 for(double lag:{.25,.5,.75,1.,1.25})run("fast8_brake6_new",lag,1,.25,true,5.5,2,50,0,.025,12,.6,60,2);
 for(double lag:{.25,.5,.75})for(double drag:{.9,1.1})run("fast8_brake6_new",lag,drag,.25,true,5.5,2,50,0,.025,12,.6,60,2);
 for(double lag:{.25,.5})for(double support:{.225,.275})run("fast8_brake6_new",lag,1,support,true,5.5,2,50,0,.025,12,.6,60,2);
 for(double lag:{.5,.75})for(double delay:{.1,.2})run("fast8_brake6_new",lag,1,.25,true,5.5,2,50,delay,.05,12,.6,60,2);
 for(double drag:{.8,1.2})run("fast8_brake6_new",.75,drag,.25,true,5.5,2,50,.1,.05,12,.6,60,2);
}
