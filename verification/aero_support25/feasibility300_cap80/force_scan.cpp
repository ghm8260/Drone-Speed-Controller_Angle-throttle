#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
#include <iomanip>
using namespace thrust_altitude;
int main(){
 AeroConfig a;
 std::cout<<"speed_kmh,down_mps,pitch_deg,ax,aup,thrust_N,aero_x_N,aero_up_N,ct_ratio,J\n";
 for(double speed:{289.3,300.}) for(double down:{0.,.7,1.,2.,3.,5.,10.})
 for(int i=0;i<=900;++i){
  double pitch=-i*.1;auto f=forces(a,attitude(radians(pitch),0),.8,{speed/3.6,0,down});
  std::cout<<std::setprecision(12)<<speed<<','<<down<<','<<pitch<<','<<f.total_ned[0]/a.mass<<','<<-f.total_ned[2]/a.mass-a.gravity<<','<<f.thrust<<','<<f.aero_ned[0]<<','<<-f.aero_ned[2]<<','<<f.ct_ratio<<','<<f.advance_ratio<<'\n';
 }
}
