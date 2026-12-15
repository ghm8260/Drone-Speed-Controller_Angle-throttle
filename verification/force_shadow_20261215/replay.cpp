#include "adaptive_force_estimator.hpp"
#include <iomanip>
#include <iostream>
using namespace force_shadow;
int main(){
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::cout<<std::setprecision(17);
    Estimator filter;
    Motor motor;
    char kind;
    while(std::cin>>kind){
        if(kind=='R'){filter.reset();motor=Motor{};continue;}
        double t;
        if(!(std::cin>>t))return 1;
        if(kind=='U'){
            double u;
            if(!(std::cin>>u))return 2;
            motor.push(t,u);
        }else if(kind=='P'){
            V v;Q q;
            for(auto& item:v)if(!(std::cin>>item))return 3;
            for(auto& item:q)if(!(std::cin>>item))return 4;
            auto y=filter.sample(t,v,q,motor.at(t));
            std::cout<<t<<' '<<y.motor<<' '<<y.axial<<' '<<y.lut<<' '<<y.gain<<' '<<y.force<<' '
                     <<y.drag_x<<' '<<y.drag_y<<' '<<y.drag_z<<' '<<y.updated<<'\n';
        }else return 5;
    }
    return std::cin.eof()?0:6;
}

