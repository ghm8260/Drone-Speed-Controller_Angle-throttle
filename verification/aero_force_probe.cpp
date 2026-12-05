#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <iomanip>
int main(){
 using namespace thrust_altitude;AeroConfig c;double t,u;Quaternion q;Vector3 v;
 std::cout<<std::setprecision(12);
 while(std::cin>>t>>q[0]>>q[1]>>q[2]>>q[3]>>u>>v[0]>>v[1]>>v[2]){
  auto f=forces(c,normalized(q),u,v);
  std::cout<<t<<' '<<-f.aero_ned[2]<<' '<<-f.total_ned[2]<<' '<<f.ct_ratio<<'\n';
 }
}
