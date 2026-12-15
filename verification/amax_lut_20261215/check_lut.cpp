#include <cassert>
#include <iostream>
#include "../aero_support25/controller/aero_thrust_altitude_controller.hpp"
using namespace thrust_altitude;
int main() {
    const AeroConfig config;
    const Quaternion level{1,0,0,0};
    const auto eval=[&](double u, double v){
        return forces(config,level,u,{0.,0.,-v}).thrust;
    };
    for(int j=0;j<=100;++j) {
        double last=-1;
        for(int i=0;i<=200;++i) {
            const double u=i/200., thrust=eval(u,j);
            assert(std::isfinite(thrust) && thrust>=0 && thrust>=last-1e-9);
            if(i%2==0) assert(std::abs(thrust-amax_lut::thrust_N[j][i/2])<1e-6);
            last=thrust;
        }
    }
    assert(eval(0,0)==0 && eval(1,120)==0);
    assert(eval(.3,-5)==eval(.3,0));
    assert(std::abs(eval(.1376692547621887,0)-5*config.gravity)<.02);
    assert(std::abs(eval(.679,49.75)-72.9)<.2);
    assert(std::abs(eval(.85,0)-229.006)<.01);
    std::cout<<"PASS: nodes, monotonicity, bounds, hover, static and forward anchors\n";
}
