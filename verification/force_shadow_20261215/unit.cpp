#include "adaptive_force_estimator.hpp"
#include <limits>
#include <cassert>
#include <iostream>
using namespace force_shadow;
template<class F> void reject(F f){
    try {f();}catch(const std::invalid_argument&){return;}
    throw std::logic_error("invalid sample accepted");
}
int main(){
    Motor cmd;
    reject([&](){cmd.at(0);});
    cmd.push(0,.1);
    cmd.push(.05,.5);
    assert(std::abs(cmd.at(.075)-(.5-.4*std::exp(-1.)))<1e-12);
    reject([&](){cmd.push(.04,.4);});
    reject([&](){cmd.push(.1,std::numeric_limits<double>::quiet_NaN());});
    Estimator e;
    const V v{0,0,0};const Q q{1,0,0,0};
    auto first=e.sample(0,v,q,.15);
    assert(!first.updated && first.gain==1 && first.force==first.lut);
    reject([&](){e.sample(0,v,q,.5);});
    reject([&](){e.sample(.008,v,Q{},.5);});
    reject([&](){e.sample(.008,V{std::numeric_limits<double>::infinity(),0,0},q,.5);});
    for(int i=1;i<=10000;++i) {
        auto y=e.sample(i*.008,V{std::sin(i*.04)*20,2,0},q,.14);
        assert(y.gain>=.5 && y.gain<=1.5 && y.force>=0 && std::isfinite(y.force));
        if(i>=9)assert(y.updated);
    }
    e.reset();
    auto reset=e.sample(0,v,q,.15);
    assert(reset.gain==first.gain && reset.force==first.force && !reset.updated);
    std::cout<<"PASS: sample validity, response, 10000 updates, coefficient bounds, reset\n";
}

