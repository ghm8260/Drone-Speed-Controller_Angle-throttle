#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <iomanip>
using namespace thrust_altitude;
struct Point {double pitch=0,ax=-1e9,up=0;Forces f;};
Point eval(AeroConfig a,double v,double p,double gain=1){
 auto q=attitude(p,0);auto f=forces(a,q,.8,{v/3.6,0,0});
 auto R=rotation(q);double thrust=f.thrust*gain;
 for(int i=0;i<3;++i)f.total_ned[i]=f.aero_ned[i]-R[i][2]*thrust;
 f.thrust=thrust;return {p,f.total_ned[0]/a.mass,-f.total_ned[2]/a.mass-a.gravity,f};
}
Point level(AeroConfig a,double v,double gain=1){
 auto prev=eval(a,v,0,gain);Point best;
 for(int i=1;i<=785;++i){
  auto now=eval(a,v,-radians(.1*i),gain);
  if(prev.up*now.up<=0){
   double lo=prev.pitch,hi=now.pitch;
   for(int j=0;j<40;++j){auto mid=eval(a,v,(lo+hi)/2,gain);if(prev.up*mid.up<=0)hi=mid.pitch;else lo=mid.pitch;}
   auto root=eval(a,v,(lo+hi)/2,gain);if(root.ax>best.ax)best=root;
  }
  prev=now;
 }
 return best;
}
int main(){
 std::cout<<"kmh,pitch_deg,thrust_N,horizontal_thrust_N,horizontal_aero_N,net_N,ax,ct_ratio,J,up_aero_N,all_drag_scale_for_equilibrium,ideal_thrust_gain_for_equilibrium\n";
 for(double v:{289.3,300.,325.,350.}){
  AeroConfig a;auto point=level(a,v);
  double lo=0.1,hi=1.;
  for(int j=0;j<40;++j){double mid=(lo+hi)/2;auto b=a;b.cda_xy*=mid;b.cda_z*=mid;b.rotor_drag*=mid;auto q=level(b,v);if(q.ax>0)lo=mid;else hi=mid;}
  double lower=1,upper=1;
  for(int k=1;k<=400;++k){upper=1+k*.01;if(level(a,v,upper).ax>=0)break;lower=upper;}
  for(int j=0;j<40;++j){double mid=(lower+upper)/2;if(level(a,v,mid).ax<0)lower=mid;else upper=mid;}
  std::cout<<std::setprecision(10)<<v<<','<<point.pitch*180/pi<<','<<point.f.thrust<<','<<-std::sin(point.pitch)*point.f.thrust<<','<<point.f.aero_ned[0]<<','<<point.ax*a.mass<<','<<point.ax<<','<<point.f.ct_ratio<<','<<point.f.advance_ratio<<','<<-point.f.aero_ned[2]<<','<<(lo+hi)/2<<','<<(lower+upper)/2<<'\n';
 }
}
