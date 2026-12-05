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

Point levelU(AeroConfig a,double v,double u){
 auto ev=[&](double p){auto f=forces(a,attitude(p,0),u,{v/3.6,0,0});return Point{p,f.total_ned[0]/a.mass,-f.total_ned[2]/a.mass-a.gravity,f};};
 auto prev=ev(0.);Point best;
 for(int i=1;i<=785;++i){
  auto now=ev(-radians(i*.1));
  if(prev.up*now.up<=0){
   double lo=prev.pitch,hi=now.pitch;
   for(int j=0;j<40;++j){auto mid=ev((lo+hi)/2);if(prev.up*mid.up<=0)hi=mid.pitch;else lo=mid.pitch;}
   auto root=ev((lo+hi)/2);if(root.ax>best.ax)best=root;
  }prev=now;
 }return best;
}
int main(){
 AeroConfig a;std::cout<<std::setprecision(10);
 for(double v:{289.3,300.,325.,350.}){
  auto f=level(a,v);Point best;
  for(int i=0;i<=785;++i){auto z=eval(a,v,-radians(i*.1));if(z.ax>best.ax)best=z;}
  std::cout<<"speed="<<v<<" level_pitch="<<f.pitch*180/pi<<" thrust_x="<<-sin(f.pitch)*f.f.thrust<<" aero_x="<<f.f.aero_ned[0]<<" ax="<<f.ax<<" ct="<<f.f.ct_ratio<<" J="<<f.f.advance_ratio;
  std::cout<<" best_pitch_any_vertical="<<best.pitch*180/pi<<" best_ax="<<best.ax<<" resulting_up_acc="<<best.up;
  if(levelU(a,v,1.).ax>=0){double lo=.8,hi=1.;for(int j=0;j<40;++j){double m=(lo+hi)/2;if(levelU(a,v,m).ax<0)lo=m;else hi=m;}std::cout<<" collective_for_level="<<(lo+hi)/2;}
  else std::cout<<" collective_for_level=above_1";
  std::cout<<"\n";
 }
 for(double u:{.8,.85,1.}){double lo=200,hi=400;for(int j=0;j<40;++j){double m=(lo+hi)/2;if(levelU(a,m,u).ax>0)lo=m;else hi=m;}std::cout<<"u="<<u<<" equilibrium_kmh="<<(lo+hi)/2<<"\n";}
 double omega=sqrt(.8*a.mass*a.scheduler_gravity/(4*a.hover*a.motor_constant));
 std::cout<<"pre_CT_rad_s="<<omega<<" pre_CT_rpm="<<omega*60/(2*pi)<<"\n";
}
