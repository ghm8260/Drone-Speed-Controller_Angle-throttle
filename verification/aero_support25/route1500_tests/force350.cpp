#include "../feasibility300_cap80/trial_force_model.hpp"
#include <iostream>
#include <iomanip>
using namespace thrust_altitude;
struct Point {double pitch,ax,aup;Forces f;};
Point eval(AeroConfig a,double speed,double down,double pitch,double gain=1){
 auto f=trialForces(a,attitude(radians(pitch),0),.8,{speed/3.6,0,down},gain);
 return {pitch,f.total_ned[0]/a.mass,-f.total_ned[2]/a.mass-a.gravity,f};
}
Point level(AeroConfig a,double gain=1){
 auto last=eval(a,350,0,0,gain);Point best{};best.ax=-1e30;
 for(int i=1;i<=785;++i){
  auto next=eval(a,350,0,-i*.1,gain);
  if(last.aup*next.aup<=0){
   double lo=last.pitch,hi=next.pitch;
   for(int k=0;k<45;++k){double mid=(lo+hi)/2;auto m=eval(a,350,0,mid,gain);if(m.aup*last.aup<=0)hi=mid;else lo=mid;}
   auto root=eval(a,350,0,(lo+hi)/2,gain);if(root.ax>best.ax)best=root;
  }
  last=next;
 }
 return best;
}
int main(){
 AeroConfig a;auto l=level(a);
 Point best{};best.ax=-1e30;double bd=0;
 for(int j=-30;j<=30;++j)for(int i=0;i<=785;++i){auto q=eval(a,350,j*.1,-i*.1);if(q.ax>best.ax){best=q;bd=j*.1;}}
 std::cout<<std::setprecision(10)<<"350kmh level: pitch="<<l.pitch<<" net_horizontal_N="<<l.ax*5<<" ax="<<l.ax<<"\n";
 std::cout<<"350kmh generous tilt/vertical scan: ax="<<best.ax<<" pitch="<<best.pitch<<" down="<<bd<<" aup="<<best.aup<<"\n";
}
