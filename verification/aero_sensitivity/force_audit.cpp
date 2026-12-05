#ifdef PRODUCTION
#include "../../controller/aero_thrust_altitude_controller.hpp"
#else
#include "diagnostic_controller.hpp"
#endif
#include <iostream>
#include <iomanip>
#include <cassert>
using namespace thrust_altitude;
double power(const Forces&f,const Vector3&v){double out=0;for(int i=0;i<3;++i)out+=f.aero_ned[i]*v[i];return out;}
int main(){
 std::cout<<std::setprecision(17);
 for(double pitch:{-78.,-45.,0.,45.})for(double yaw:{0.,60.})for(double speed:{0.,10.,83.3333333333333})for(double vz:{-3.,0.,3.})for(double u:{.188,.83}){
  AeroConfig a;Vector3 v{speed,2.,vz};auto q=attitude(radians(pitch),radians(yaw));auto f=forces(a,q,u,v);
  assert(power(f,v)<=1e-7);
  for(double x:f.total_ned)std::cout<<x<<',';
  std::cout<<power(f,v)<<'\n';
#ifndef PRODUCTION
  for(double factor:{0.,.25,.5,.75,1.}){
   a.perpendicular_force_scale=factor;auto reduced=forces(a,q,u,v);
   assert(std::abs(power(f,v)-power(reduced,v))<1e-7);
   assert(reduced.thrust==f.thrust);
  }
#endif
 }
}
