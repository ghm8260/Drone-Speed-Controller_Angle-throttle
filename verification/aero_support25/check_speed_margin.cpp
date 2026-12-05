#include "controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <iomanip>
using namespace thrust_altitude;
int main(){
 AeroConfig a;
 std::cout<<"speed_kmh,collective,vertical_roots,best_forward_acc_mps2,tilt_deg,rotor_thrust_N,aero_up_N\n";
 for(double speed:{300.,310.,350.}) for(double u:{.86,.88,.89,.90}){
  Vector3 v{speed/3.6,0,0};
  double prev=0,fp=-forces(a,attitude(0,0),u,v).total_ned[2]-a.mass*a.gravity;
  double best=-1e9,tilt=0,thrust=0,up=0;int count=0;
  for(int i=1;i<=1000;++i){
   double p=-radians(78.5)*i/1000;double fz=-forces(a,attitude(p,0),u,v).total_ned[2]-a.mass*a.gravity;
   if(fp*fz<=0){
    double lo=prev,hi=p,fl=fp;
    for(int k=0;k<45;++k){double mid=(lo+hi)/2,err=-forces(a,attitude(mid,0),u,v).total_ned[2]-a.mass*a.gravity;if(fl*err<=0)hi=mid;else{lo=mid;fl=err;}}
    auto f=forces(a,attitude((lo+hi)/2,0),u,v);++count;
    if(f.total_ned[0]/a.mass>best){best=f.total_ned[0]/a.mass;tilt=-(lo+hi)/2*180/pi;thrust=f.thrust;up=-f.aero_ned[2];}
   }
   prev=p;fp=fz;
  }
  std::cout<<std::setprecision(10)<<speed<<','<<u<<','<<count<<','<<best<<','<<tilt<<','<<thrust<<','<<up<<'\n';
 }
}
