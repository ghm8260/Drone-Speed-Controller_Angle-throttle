#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <cstdlib>
using namespace thrust_altitude;
static void require(bool ok,const char *what){if(!ok){std::cerr<<"FAIL: "<<what<<'\n';std::exit(1);}}
static void simulate(const char *name,double drag_scale,double lag) {
 FlightConfig c;c.vertical.hover_thrust=.188;c.vertical.gravity=c.aero.gravity;c.vertical.vertical_speed_i=.4;
 AeroController ctrl(c);FlightState s;s.height_m=20;Request r;r.height_m=20;r.thrust_body[2]=-.25;
 require(ctrl.reset(s,.188),"reset");double motor=.188;Quaternion prevq=s.q_body_to_ned;double prevu=motor;
 AeroConfig plant=c.aero;plant.cda_xy*=drag_scale;plant.cda_z*=drag_scale;plant.rotor_drag*=drag_scale;
 double maxh=0,maxv=0,maxspeed=0,hold=-1,recovered=-1, recoveryh=0;
 std::ofstream file(std::string(name)+".csv");
 file<<"t,h,vup,speed,u,pitch,phase,progress,aero_up,ct,acc,force_error\n";
 constexpr double dt=.01;
 for(int i=1;i<=7500;++i){
  s.time_s=s.sample_time_s=i*dt;s.vertical_speed_mps=-s.velocity_ned[2];
  if(i==3000)ctrl.beginRecovery(s);
  auto o=ctrl.step(s,r);
  if(!o.valid){std::cerr<<name<<" fault t="<<s.time_s<<" error="<<int(o.error)<<" h="<<s.height_m<<"\n";require(false,"valid throughout model simulation");}
  const double u=-o.thrust_body[2];
  require(distance(prevq,o.q_d)<=c.vertical.attitude_rate_rad_s*dt+1e-7,"quaternion slew");
  require(std::abs(prevu-u)<=c.vertical.thrust_slew_per_s*dt+1e-9,"collective slew");
  s.q_body_to_ned=slerp(s.q_body_to_ned,o.q_d,1-std::exp(-dt/lag));
  motor+=(u-motor)*(1-std::exp(-dt/.025));
  auto f=forces(plant,s.q_body_to_ned,motor,s.velocity_ned);
  for(int j=0;j<3;++j)s.velocity_ned[j]+=(f.total_ned[j]/plant.mass+(j==2?plant.gravity:0))*dt;
  s.height_m-=s.velocity_ned[2]*dt;
  const double speed=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
  maxh=std::max(maxh,std::abs(s.height_m-20));maxv=std::max(maxv,std::abs(s.velocity_ned[2]));maxspeed=std::max(maxspeed,speed);
  if(i>=3000)recoveryh=std::max(recoveryh,std::abs(s.height_m-20));
  if(o.phase==Phase::Holding&&hold<0)hold=s.time_s;
  file<<s.time_s<<','<<s.height_m<<','<<-s.velocity_ned[2]<<','<<speed<<','<<u<<','<<o.requested_pitch_rad*180/pi<<','<<int(o.phase)<<','<<o.transition_fraction<<','<<o.aero_up_N<<','<<o.ct_ratio<<','<<o.acceleration_up_sp<<','<<o.force_error_mps2<<'\n';
  prevq=o.q_d;prevu=u;
  if(o.handover_ready){recovered=s.time_s;break;}
 }
 std::cout<<name<<",max_height_error="<<maxh<<",max_vup="<<maxv<<",max_speed="<<maxspeed<<",holding_s="<<hold<<",hold_ready_s="<<recovered<<",recovery_height_error="<<recoveryh<<'\n';
 require(hold>10&&hold<30,"qualified fixed thrust reached");
 require(maxh<1.5,"altitude bounded including braking");
 require(recovered>30&&recovered<75,"slow level handover reached");
}
int main(){
 simulate("aero_nominal",1,.25);
 simulate("aero_drag_plus20",1.2,.25);
 simulate("aero_drag_minus20",.8,.25);
 simulate("aero_attitude_lag",1,.5);
 FlightConfig c;c.vertical.hover_thrust=.188;AeroController ctrl(c);FlightState s;s.height_m=20;
 Request uninit_request;uninit_request.height_m=20;uninit_request.thrust_body[2]=-.25;
 s.time_s=s.sample_time_s=.01;require(!ctrl.step(s,uninit_request).valid,"explicit reset required");
 s.time_s=s.sample_time_s=0;
 require(ctrl.reset(s,.188),"fault reset");Request r;r.height_m=20;r.thrust_body[2]=-.25;
 s.time_s=s.sample_time_s=.01;s.velocity_ned[0]=std::numeric_limits<double>::quiet_NaN();
 require(!ctrl.step(s,r).valid,"nonfinite airspeed rejected");
 s.velocity_ned[0]=0;s.time_s=s.sample_time_s=.02;require(!ctrl.step(s,r).valid,"fault latch");
 require(ctrl.reset(s,.188),"reset clears fault");
 s.time_s+=.01;s.sample_time_s=s.time_s-.4;require(!ctrl.step(s,r).valid,"stale sample rejected");
 s=FlightState{};s.height_m=20;require(ctrl.reset(s,.188),"infeasible reset");
 r.thrust_body[2]=-.8;bool released=false;FlightOutput o;
 for(int i=1;i<=4010;++i){s.time_s=s.sample_time_s=i*.01;o=ctrl.step(s,r);released|=o.phase==Phase::Holding;if(!o.valid)break;}
 require(!released&&!o.valid,"infeasible target cannot release fixed thrust");
 for(double bad:{0.,-1.,std::numeric_limits<double>::quiet_NaN()}) {
  FlightConfig bad_config;bad_config.recovery_stop_time=bad;
  AeroController bad_ctrl(bad_config);
  require(!bad_ctrl.reset(s,.188),"invalid recovery taper time rejected");
 }
 for(double bad:{0.,-1.,std::numeric_limits<double>::quiet_NaN()}) {
  FlightConfig bad_tau;bad_tau.horizontal_disturbance_tau=bad;
  AeroController tau_ctrl(bad_tau);
  require(!tau_ctrl.reset(s,.188),"invalid horizontal observer time constant rejected");
  FlightConfig bad_bound;bad_bound.horizontal_disturbance_limit=bad;
  AeroController bound_ctrl(bad_bound);
  require(!bound_ctrl.reset(s,.188),"invalid horizontal observer bound rejected");
 }
 std::cout<<"AERO TESTS PASSED\n";
}
