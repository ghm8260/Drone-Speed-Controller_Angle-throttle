#include "trial_force_model.hpp"
#include <iostream>
#include <iomanip>
using namespace thrust_altitude;
struct Point {double pitch,ax,aup;Forces f;};
Point eval(AeroConfig a,double speed,double down,double pitch,double gain=1){
 auto f=trialForces(a,attitude(radians(pitch),0),.8,{speed/3.6,0,down},gain);
 return {pitch,f.total_ned[0]/a.mass,-f.total_ned[2]/a.mass-a.gravity,f};
}
Point level(AeroConfig a,double gain=1){
 auto last=eval(a,300,0,0,gain);Point best{};best.ax=-1e30;
 for(int i=1;i<=785;++i){
  auto next=eval(a,300,0,-i*.1,gain);
  if(last.aup*next.aup<=0){
   double lo=last.pitch,hi=next.pitch;
   for(int k=0;k<45;++k){double mid=(lo+hi)/2;auto m=eval(a,300,0,mid,gain);if(m.aup*last.aup<=0)hi=mid;else lo=mid;}
   auto root=eval(a,300,0,(lo+hi)/2,gain);if(root.ax>best.ax)best=root;
  }
  last=next;
 }
 return best;
}
int main(){
 std::cout<<std::setprecision(12);
 AeroConfig a;auto l=level(a);
 std::cout<<"BASE pitch="<<l.pitch<<" ax="<<l.ax<<" horizontal_net_N="<<l.ax*a.mass<<" ct="<<l.f.ct_ratio<<" thrust="<<l.f.thrust<<" drag="<<-l.f.aero_ned[0]<<"\n";
 for(int type=0;type<4;++type){
  double lo=type==3?1:.1,hi=type==3?2:1;
  for(int k=0;k<45;++k){
   double mid=(lo+hi)/2;AeroConfig b=a;
   if(type==0||type==1){b.cda_xy*=mid;b.cda_z*=mid;}
   if(type==0||type==2)b.rotor_drag*=mid;
   auto q=level(b,type==3?mid:1);
   if(type==3){if(q.ax<0)lo=mid;else hi=mid;}
   else{if(q.ax>0)lo=mid;else hi=mid;}
  }
  double scale=(lo+hi)/2;AeroConfig b=a;
  if(type==0||type==1){b.cda_xy*=scale;b.cda_z*=scale;}
  if(type==0||type==2)b.rotor_drag*=scale;
  auto q=level(b,type==3?scale:1);
  std::cout<<"MOD type="<<type<<" scale="<<scale<<" pitch="<<q.pitch<<" ax="<<q.ax<<" thrust="<<q.f.thrust<<" ct="<<q.f.ct_ratio<<"\n";
 }
 Point best{};best.ax=-1e30;double bestdown=0;
 for(int j=-300;j<=300;++j)for(int i=0;i<=785;++i){
  double down=j*.01;auto q=eval(a,300,down,-i*.1);
  if(q.ax>best.ax){best=q;bestdown=down;}
 }
 std::cout<<"ALL_ALLOWED max_ax="<<best.ax<<" pitch="<<best.pitch<<" down="<<bestdown<<" aup="<<best.aup<<"\n";
 double loss=5*a.gravity*8,need=.5*5*(std::pow(300/3.6,2)-std::pow(289.3/3.6,2));
 std::cout<<"ENERGY altitude8m_J="<<loss<<" delta_horizontal_kinetic_J="<<need<<" ideal_height_m="<<need/(5*a.gravity)<<"\n";
}
