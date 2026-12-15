// Test the causal resampler and frozen candidate evaluation against an independent 8 ms stream.
#include "aero_thrust_altitude_controller.hpp"
#include <cassert>
#include <iostream>
#include <cmath>
using namespace thrust_altitude;
int main(){
    const AeroConfig cfg{};
    Feedback fit;
    force_shadow::Estimator oracle;
    force_shadow::Motor motor;
    Vector3 v{0.,0.,0.};
    Quaternion q{1.,0.,0.,0.};
    const double origin=20.0;
    double u=.138;
    motor.push(0,u);
    fit.reset(origin,v,q,u);
    unsigned ticks=0,updates=0;
    double maxChange=0,maxDiff=0;
    for(int j=1;j<=1500;++j){
        const double time=origin+.020*j+.0007*std::sin(j*.6);
        const double t=time-origin;
        while(ticks*.008<t) {
            const double tick=ticks++*.008;
            oracle.sample(tick,v,q,motor.at(tick));
        }
        double ang=-.5*(1.02+.2*std::cos(t/2));
        q={std::cos(ang),0.,std::sin(ang),0.};
        v={37+12*std::sin(t/2),.4,1.2*std::sin(t)};
        auto y=fit.sample(time,v,q,motor.at(t),u);
        updates+=y.updated;
        assert(std::abs(y.gain-oracle.gain())<1.e-9);
        for(double z : {.12,.4,.63,.85}){
            const auto f0=forces(cfg,q,z,v);
            const auto f=fit.evaluate(cfg,q,z,v);
            const auto R=rotation(q);
            double axial=0;
            for(int i=0;i<3;++i)axial-=R[i][2]*v[i];
            const auto thrust=oracle.predict(z,std::max(0.,axial),f0.thrust);
            maxDiff=std::max(maxDiff,std::abs(thrust-f.thrust));
            maxChange=std::max(maxChange,std::abs(f0.thrust-f.thrust));
            for(int i=0;i<3;++i){
                const double diff=f.total_ned[i]-(f0.aero_ned[i]*oracle.gain()-R[i][2]*thrust);
                assert(std::abs(diff)<1.e-8);
            }
        }
        u=.50+.32*std::sin(t*.4);motor.push(t,u);
    }
    assert(maxChange>1 && maxDiff<1.e-8 && updates>1490);
    fit.reset(origin,v,q,u);
    assert(fit.evaluate(cfg,q,u,v).total_ned==forces(cfg,q,u,v).total_ned);
    std::cout<<"PASS 20 ms input + jitter / 8 ms estimation: "<<updates<<" updates in 1500, max prediction difference "<<maxDiff<<" N, reset nominal\n";
}

