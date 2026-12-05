#include "../controller/aero_thrust_altitude_controller.hpp"
#include <iostream>
using namespace thrust_altitude;
int main(){double speed,u,tilt;while(std::cin>>speed>>u>>tilt){
 AeroConfig model,plant;plant.cda_xy*=.8;plant.cda_z*=.8;plant.rotor_drag*=.8;
 auto q=attitude(-radians(tilt),0);Vector3 v{speed,0,0};
 auto fm=forces(model,q,u,v),fp=forces(plant,q,u,v);
 std::cout<<speed<<","<<u<<","<<tilt<<","<<fm.total_ned[0]/model.mass<<","<<fp.total_ned[0]/plant.mass<<"\n";
}}
