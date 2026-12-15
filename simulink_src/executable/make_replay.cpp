#include "reduced_plant.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>
#include <sstream>
#include <filesystem>
int main(int argc,char**argv){
 if(argc!=3)return 2;
 std::ifstream cf(argv[1]);std::vector<double> values(CONFIG_COUNT);for(auto&v:values)cf>>v;
 SimProfile profile{values.data()};auto cfg=profile.config();
 std::filesystem::create_directories(argv[2]);std::string folder=argv[2];
 std::ofstream inputs(folder+"/replay_inputs.csv"),expected(folder+"/replay_expected.csv"),cases(folder+"/replay_cases.csv");
 inputs<<std::setprecision(17);expected<<std::setprecision(17);cases<<"case,start_row,end_row\n";
 int row=0;
 auto emit=[&](const FlightState&s,const Request&r,const double*e,const FlightOutput&o){
  double st[22],out[OUTPUT_COUNT];encodeState(s,st);pack(o,out);inputs<<row*profile.number("control_period_s",.01);
  for(double v:st)inputs<<','<<v;for(double v:r.thrust_body)inputs<<','<<v;inputs<<','<<r.height_m<<','<<r.yaw_rad;
  for(int i=0;i<4;++i)inputs<<','<<e[i];inputs<<'\n';
  for(int i=0;i<OUTPUT_COUNT;++i)expected<<(i?",":"")<<out[i];expected<<'\n';++row;
 };
 auto initial=[&](AeroController&ctrl,FlightState&s,Request&r,double*u){
   FlightOutput o;bool ok=ctrl.reset(s,u[2]);o.valid=ok;
   if(ok){o.q_d=s.q_body_to_ned;o.thrust_body={0,0,-u[2]};}
   else{o.phase=Phase::Fault;o.error=Error::Configuration;o.q_d.fill(NAN);o.thrust_body.fill(NAN);}
   emit(s,r,u,o);
 };
 for(int scenario=0;scenario<3;++scenario){
  const int first=row;double yaw=scenario==2?.7:0;
  ReducedPlant plant(profile,60,yaw,.25);Request req;req.height_m=60;req.yaw_rad=yaw;req.thrust_body={0,0,-profile.number("target_collective",.85)};
  AeroController ctrl(cfg);double event[4]={1,0,profile.number("initial_collective",.188),0};
  initial(ctrl,plant.s,req,event);bool rec=false;double dt=profile.number("control_period_s",.01);
  double maxspeed=0,maxh=0,startrec=-1;bool ready=false;
  bool requested=false;
  for(int i=1;i<=9000;++i){
   auto&s=plant.s;s.time_s=s.sample_time_s=i*dt;event[0]=event[1]=0;
   if(!rec&&(requested||s.time_s>=profile.number("trial_duration_s",40)||std::abs(s.height_m-req.height_m)>=5||std::abs(s.vertical_speed_mps)>1)){
    ctrl.beginRecovery(s);event[1]=1;rec=true;startrec=s.forward_distance_m;
   }
   auto out=ctrl.step(s,req);emit(s,req,event,out);
   requested=out.planned_recovery_requested||out.distance_recovery_requested||out.recovery_requested;
   if(!out.valid)break;
   maxspeed=std::max(maxspeed,std::hypot(s.velocity_ned[0],s.velocity_ned[1])*3.6);maxh=std::max(maxh,std::abs(s.height_m-60));
   if(out.handover_ready){ready=true;break;}
   double packed[OUTPUT_COUNT];pack(out,packed);plant.advance(packed,scenario==1&&s.time_s>=6&&s.time_s<14?.5:0);
  }
  cases<<(scenario==0?"nominal":scenario==1?"vertical_gust":"yaw_offset")<<','<<first+1<<','<<row<<'\n';
  std::cout<<"case "<<scenario<<" samples "<<row-first<<" ready "<<ready<<" maxkmh "<<maxspeed<<" maxheight "<<maxh<<" brake "<<startrec<<"\n";
 }
 // Focused interface/fault/recovery/actuator cases. Fault persistence and reset are included.
 const std::vector<std::string> tests={"clock_jump","stale","invalid_quaternion","tilt_envelope","bad_request","invalid_feedback","motor_invalid","actuator_authority","recovery_dwell","timeout","reset_rejected"};
 for(const auto&name:tests){
  const int first=row;FlightState s;s.height_m=60;s.actuator_feedback_valid=true;s.motor_control.fill(.188);
  Request r;r.height_m=60;r.thrust_body={0,0,-.85};
  AeroController ctrl(cfg);double e[4]={1,0,.188,0};
  if(name=="reset_rejected")e[2]=1.1;
  initial(ctrl,s,r,e);
  for(int i=1;i<=(name=="timeout"?4100:250);++i){
   e[0]=0;e[1]=name=="actuator_authority"||name=="recovery_dwell";s.time_s=s.sample_time_s=i*.01;
   if(name=="clock_jump"&&i>=3)s.time_s=s.sample_time_s+=.2;
   if(name=="stale"&&i>=3)s.sample_time_s-=.2;
   if(name=="invalid_quaternion"&&i>=3)s.q_body_to_ned={2,0,0,0};
   if(name=="tilt_envelope"&&i>=3)s.q_body_to_ned=attitude(radians(81),0);
   if(name=="bad_request"&&i>=3)r.thrust_body[0]=.1;
   if(name=="invalid_feedback"&&i>=3)s.estimate_valid=false;
   if(name=="motor_invalid"&&i>=3)s.motor_control[0]=-1;
   if(name=="actuator_authority"){s.velocity_ned={70,0,0};s.motor_control={.005,.3,.3,.3};s.body_rates={0,2,0};s.torque_achieved=false;}
   if(name=="timeout"){r.thrust_body[2]=-.85;s.time_s=s.sample_time_s=i*.01;}
   if(name=="recovery_dwell")r.thrust_body[2]=-.188;
   if(e[1])ctrl.beginRecovery(s);
   const auto out=ctrl.step(s,r);emit(s,r,e,out);
  }
  cases<<name<<','<<first+1<<','<<row<<'\n';
 }
 std::cout<<"total_samples "<<row<<'\n';
}
