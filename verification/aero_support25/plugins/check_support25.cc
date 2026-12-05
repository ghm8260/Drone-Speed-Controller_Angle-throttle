#include "AeroSupport25.hh"
#include <gz/math/Vector3.hh>
#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <stdexcept>
using namespace thrust_altitude;
int main(){
 int checked=0;
 for(double p:{-78.,-45.,0.,45.}) for(double yaw:{0.,60.})
 for(double speed:{0.,10.,83.333333333}) for(double vz:{-3.,0.,3.})
 for(double u:{.188,.83}){
  AeroConfig a;a.perpendicular_force_scale=1;Vector3 v{speed,2,vz};
  auto q=attitude(radians(p),radians(yaw));auto base=forces(a,q,u,v);
  a.perpendicular_force_scale=.25;auto reduced=forces(a,q,u,v);
  gz::math::Vector3d vv(v[0],v[1],v[2]), ff(base.aero_ned[0],base.aero_ned[1],base.aero_ned[2]);
  auto overlay=t022_support25::apply(ff,vv);
  if(std::abs(ff.Dot(vv)-overlay.Dot(vv))>1e-7)throw std::runtime_error("aerodynamic work changed");
  for(int j=0;j<3;++j)if(std::abs(overlay[j]-reduced.aero_ned[j])>1e-9)throw std::runtime_error("controller/plugin mismatch");
  if(base.thrust!=reduced.thrust)throw std::runtime_error("rotor thrust changed");
  ++checked;
 }
 std::cout<<"PASS: "<<checked<<" force cases, unchanged aerodynamic work/rotor thrust, matching controller and overlay\n";
}
