#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <deque>
#include "../braking_transition/generated_profile.hpp"
#include <random>
using namespace thrust_altitude;
void run(std::string mode,double lag,double drag=1,double support=.25,bool distance_limit=true,double budget=4.5,double response=2,double margin=50,double delay=0,double motor_tau=.025,double brake=6,double slew=.15,double rate=20,double lead=1,double dt=.01,int disturbance=0,double noise=0){
 FlightConfig c=verifiedConfig();
 if(mode=="legacy")c.braking_coordination=false;
 if(mode=="prior")c.braking_thrust_coordination=false;
 brake=c.recovery_deceleration;slew=c.recovery_thrust_slew;rate=c.recovery_attitude_rate*180/pi;
 lead=c.recovery_lead_max;budget=c.distance_braking_deceleration;response=c.distance_response_time;margin=c.distance_margin;
 AeroConfig plant=c.aero;plant.cda_xy*=drag;plant.cda_z*=drag;plant.rotor_drag*=drag;plant.perpendicular_force_scale=support;
 FlightState s;s.height_m=60;Request r;r.height_m=60;r.thrust_body[2]=-c.vertical.thrust_max;s.actuator_feedback_valid=true;s.motor_control.fill(.188);AeroController ctrl(c);
 bool ok=ctrl.reset(s,.188),rec=false;double motor=.188,start_rec=-1,stop=-1,maxh=0,maxv=0,maxspeed=0,maxx=0,peakx=0,at80=-1,at280=-1,minforward=0,maxcpu=0,maxgain=-1e9,desc_s=0,maxlag=0;
 std::mt19937 rng(12345);std::normal_distribution<double> normal(0,1);
 double at250=-1,x280=-1,maxh_active=0,maxh_recovery=0,maxdob=0,dob_error_sum=0;int dob_samples=0;
 int coordinated_limited=0;double recovery_x=-1,recovery_budget=0;std::string reason="";double last_u=.188;Quaternion lastq=s.q_body_to_ned;int eq=0;
 std::deque<Quaternion> qqueue;std::deque<double> uqueue;
 const std::string name=mode+"_lag"+std::to_string(int(lag*100))+"_drag"+std::to_string(int(drag*100))+"_support"+std::to_string(int(support*100))+(distance_limit?"":"_unlimited");
 std::ofstream trace;
 if(delay==0&&motor_tau==.025&&drag==1&&support==.25&&lag==.25&&disturbance==0&&noise==0){trace.open(name+".csv");}
 trace<<"t,x,h,vup,speed,u,phase,descent,gain_kmh,stopping,remaining,dob,coord_scale,coord_prediction,floor,authority\n";
 for(int i=1;i<=12000&&ok;++i){
  s.time_s=s.sample_time_s=i*dt;s.vertical_speed_mps=-s.velocity_ned[2];
  if(std::abs(s.height_m-60)>=10||std::abs(s.vertical_speed_mps)>3||(distance_limit&&s.forward_distance_m>=2000)){ok=false;reason="hard";break;}
  if(!rec&&(s.time_s>=40||std::abs(s.height_m-60)>=5||std::abs(s.vertical_speed_mps)>1)){
   rec=true;start_rec=s.time_s;reason=s.time_s>=40?"time":"soft";ctrl.beginRecovery(s);
  }
  auto measurement=s;
  if(noise>0){measurement.height_m+=noise*normal(rng);for(auto &v:measurement.velocity_ned)v+=noise*normal(rng);measurement.vertical_speed_mps=-measurement.velocity_ned[2];}
  auto t=std::chrono::steady_clock::now();auto o=ctrl.step(measurement,r);
  maxcpu=std::max(maxcpu,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count());
  if(!o.valid){ok=false;reason="fault_"+std::to_string(int(o.error));break;}
  if(!rec&&(o.planned_recovery_requested||o.distance_recovery_requested||o.recovery_requested)){
   rec=true;start_rec=s.time_s;reason=o.planned_recovery_requested?"planned_1700":(o.distance_recovery_requested?"distance_budget":"height_prediction");recovery_x=s.forward_distance_m;recovery_budget=o.stopping_distance_m;ctrl.beginRecovery(s);
  }
  double u=-o.thrust_body[2];
  if(u>c.vertical.thrust_max+1e-9||verticalProjection(o.q_d)<std::cos(c.vertical.tilt_max_rad)-1e-8||std::abs(u-last_u)>(o.phase==Phase::Recovering?slew:c.vertical.thrust_slew_per_s)*dt+1e-8||distance(lastq,o.q_d)>(o.phase==Phase::Recovering?radians(rate):c.vertical.attitude_rate_rad_s)*dt+1e-7){ok=false;reason="slew_cap";break;}
  last_u=u;lastq=o.q_d;
  if(at80<0&&std::abs(u-c.vertical.thrust_max)<1e-8)at80=s.time_s;
  if(o.descent_allowed)desc_s+=dt;
  if(o.speed_priority_active)maxgain=std::max(maxgain,o.predicted_speed_gain_mps*3.6);
  maxlag=std::max(maxlag,o.tracking_lag_s);
  eq+=o.equilibrium_limited;
  qqueue.push_back(o.q_d);uqueue.push_back(u);
  Quaternion applied=qqueue.front();double applied_u=uqueue.front();
  if(int(qqueue.size())>int(delay/dt)){qqueue.pop_front();uqueue.pop_front();}
  const auto previous=s.q_body_to_ned;
  s.q_body_to_ned=slerp(s.q_body_to_ned,applied,-std::expm1(-dt/lag));
  const auto next=s.q_body_to_ned;
  Quaternion dq{
   previous[0]*next[0]+previous[1]*next[1]+previous[2]*next[2]+previous[3]*next[3],
   previous[0]*next[1]-previous[1]*next[0]-previous[2]*next[3]+previous[3]*next[2],
   previous[0]*next[2]+previous[1]*next[3]-previous[2]*next[0]-previous[3]*next[1],
   previous[0]*next[3]-previous[1]*next[2]+previous[2]*next[1]-previous[3]*next[0]};
  for(int j=0;j<3;++j)s.body_rates[j]=2*dq[j+1]/dt;
  s.motor_control.fill(applied_u);s.torque_achieved=true;
  motor+=(applied_u-motor)*(-std::expm1(-dt/motor_tau));auto f=forces(plant,s.q_body_to_ned,motor,s.velocity_ned);
  double vertical_force_acc=0,forward_force_acc=0;
  if(disturbance==1&&s.time_s>=2&&s.time_s<16)vertical_force_acc=-.5;
  if(disturbance==2&&s.time_s>=2&&s.time_s<16)vertical_force_acc=.5;
  if(disturbance==3&&s.time_s>=6&&s.time_s<8)vertical_force_acc=.75*std::sin(pi*(s.time_s-6));
  if(disturbance==4&&s.time_s>=16&&s.time_s<31)vertical_force_acc=-.5;
  if(disturbance==5&&s.time_s>=6&&s.time_s<18)forward_force_acc=-1;
  s.velocity_ned[2]-=vertical_force_acc*dt;s.velocity_ned[0]+=forward_force_acc*dt;
  for(int j=0;j<3;++j)s.velocity_ned[j]+=(f.total_ned[j]/plant.mass+(j==2?plant.gravity:0))*dt;
  s.height_m-=s.velocity_ned[2]*dt;s.forward_distance_m+=s.velocity_ned[0]*dt;
  double speed=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
  if(speed>maxspeed){maxspeed=speed;peakx=s.forward_distance_m;}
  if(speed*3.6>=250&&at250<0)at250=s.time_s;
  if(speed*3.6>=280&&at280<0){at280=s.time_s;x280=s.forward_distance_m;}
  if(rec)maxh_recovery=std::max(maxh_recovery,std::abs(s.height_m-60));
  else maxh_active=std::max(maxh_active,std::abs(s.height_m-60));
  maxdob=std::max(maxdob,std::abs(o.vertical_disturbance_mps2));
  coordinated_limited+=o.coordination_limited;
  if((disturbance==1||disturbance==2)&&s.time_s>8&&s.time_s<15){dob_error_sum+=std::abs(o.vertical_disturbance_mps2-vertical_force_acc);++dob_samples;}
  if(rec)minforward=std::min(minforward,s.velocity_ned[0]);
  maxh=std::max(maxh,std::abs(s.height_m-60));maxv=std::max(maxv,std::abs(s.velocity_ned[2]));maxx=std::max(maxx,s.forward_distance_m);
  trace<<s.time_s<<','<<s.forward_distance_m<<','<<s.height_m<<','<<-s.velocity_ned[2]<<','<<speed<<','<<u<<','<<int(o.phase)<<','<<o.descent_allowed<<','<<o.predicted_speed_gain_mps*3.6<<','<<o.stopping_distance_m<<','<<o.remaining_distance_m<<','<<o.vertical_disturbance_mps2<<','<<o.coordination_scale<<','<<o.predicted_transition_height_error<<','<<o.braking_floor<<','<<o.braking_authority_scale<<'\n';
  if(o.handover_ready){stop=s.time_s;break;}
 }
 bool pass=ok&&stop>0&&maxh<5&&minforward>=-1e-6&&(!distance_limit||maxx<2000);
 std::cout<<std::setprecision(9)<<mode<<','<<lag<<','<<drag<<','<<support<<','<<distance_limit<<','<<pass<<','<<maxspeed*3.6<<','<<maxh<<','<<maxv<<','<<maxx<<','<<peakx<<','<<at80<<','<<at280<<','<<start_rec<<','<<stop<<','<<minforward<<','<<eq<<','<<desc_s<<','<<maxgain<<','<<maxcpu<<','<<budget<<','<<response<<','<<margin<<','<<delay<<','<<motor_tau<<','<<maxlag<<','<<brake<<','<<slew<<','<<rate<<','<<lead<<','<<reason<<','<<recovery_x<<','<<recovery_budget<<','<<recovery_budget-(maxx-recovery_x)<<','<<s.height_m-60<<','<<-s.velocity_ned[2]<<','<<std::hypot(s.velocity_ned[0],s.velocity_ned[1])<<','<<dt<<','<<disturbance<<','<<noise<<','<<at250<<','<<x280<<','<<maxh_active<<','<<maxh_recovery<<','<<maxdob<<','<<(dob_samples?dob_error_sum/dob_samples:0)<<','<<coordinated_limited<<'\n';
}
int main(){
 std::cout<<"mode,lag,drag,support,distance_limit,pass,max_kmh,max_h_error,max_vup,total_m,peak_distance_m,first80_s,first280_s,recovery_s,handover_s,min_forward,eq_limited,descent_s,max_gain_kmh,max_step_ms,budget,response,margin,delay,motor_tau,estimated_lag,brake,slew,rate,lead,reason,recovery_x,recovery_budget,budget_slack,final_height_error,final_vup,final_speed,dt,disturbance,noise,first250_s,x280,maxh_active,maxh_recovery,maxdob,dob_error,coordinated_limited\n";
 for(double lag:{.15,.25,.4,.5,.75})for(auto mode:{"legacy","prior","full"})
  run(mode,lag,1,.25,true,18,.4,50,0,.025,20,.6,60,2);
 for(double delay:{.05,.1,.2})
  run("delay"+std::to_string(int(delay*100)),.25,1,.25,true,18,.4,50,delay,.05,20,.6,60,2);
 for(int d:{1,2,3,4,5})
  run("force"+std::to_string(d),.25,1,.25,true,18,.4,50,0,.025,20,.6,60,2,.01,d);
 for(double noise:{.01,.02})
  run("noise"+std::to_string(int(noise*100)),.25,1,.25,true,18,.4,50,0,.025,20,.6,60,2,.01,0,noise);
}
