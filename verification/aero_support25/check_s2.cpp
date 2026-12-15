// Deterministic software-only comparison for the S2 controller.
// Print round-trippable commands for comparison against the archived trial.
#include "aero_thrust_altitude_controller.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace thrust_altitude;
int main() {
    std::cout << std::hexfloat;
    int limited=0, priority=0, recovery=0;
    for (double delay : {.12,.20,.28}) {
        FlightConfig c;
        c.vertical.thrust_max=.85;
        c.vertical.thrust_slew_per_s=.30;
        c.vertical.hover_thrust=.188;
        c.vertical.tilt_max_rad=radians(78.5);
        c.vertical.attitude_rate_rad_s=radians(25);
        c.vertical.transition_duration_s=5;
        c.vertical.gravity=c.aero.gravity;
        c.vertical.vertical_speed_i=.4;
        c.coordinated_transition=c.vertical_dob=c.speed_priority=true;
        c.braking_coordination=c.braking_thrust_coordination=true;
        FlightState s;
        s.actuator_feedback_valid=true;
        s.height_m=50;
        Request r;
        r.height_m=50;
        r.thrust_body[2]=-.85;
        AeroController controller(c);
        double u=.138, motor=u;
        s.motor_control.fill(std::sqrt(u));
        if(!controller.reset(s,u))throw std::logic_error("reset");
        for(int i=1;i<=1100;++i){
            const double dt=.020+.001*std::sin(i*.42);
            if(i==901)controller.beginRecovery(s);
            s.sample_time_s=s.time_s+=dt;
            s.vertical_speed_mps=-s.velocity_ned[2];
            auto o=controller.step(s,r);
            if(!o.valid)throw std::logic_error("invalid output at "+std::to_string(i)+" error "+std::to_string(int(o.error)));
            const double cmd=-o.thrust_body[2];
            if(!(cmd>=c.vertical.thrust_min && cmd<=.85 && std::abs(cmd-u)<=.30*dt+1.e-9))
                throw std::logic_error("collective bounds");
            if(std::abs(dot(o.q_d,o.q_d)-1)>1.e-6 || !std::isfinite(dot(o.q_d,o.q_d)))
                throw std::logic_error("attitude");
            limited+=o.coordination_limited;
            priority+=o.speed_priority_active;
            recovery+=o.phase==Phase::Recovering;
            std::cout << i << ' ' << int(o.phase) << ' ' << cmd;
            for(auto q:o.q_d)std::cout << ' ' << q;
            std::cout << ' ' << o.coordination_limited << ' ' << o.coordination_scale << ' '
                      << o.predicted_transition_height_error << ' ' << o.vertical_disturbance_mps2
                      << ' ' << o.speed_priority_active << ' ' << o.transition_fraction << '\n';
            u=cmd;
            s.q_body_to_ned=slerp(s.q_body_to_ned,o.q_d,-std::expm1(-dt/delay));
            motor+=(u-motor)*-std::expm1(-dt/.025);
            s.motor_control.fill(std::sqrt(motor));
            const auto f=forces(c.aero,s.q_body_to_ned,motor,s.velocity_ned);
            for(int k=0;k<3;k++)s.velocity_ned[k]+=dt*(f.total_ned[k]/c.aero.mass+(k==2?c.aero.gravity:0.));
            s.height_m-=dt*s.velocity_ned[2];
            s.forward_distance_m+=dt*s.velocity_ned[0];
        }
    }
    std::cerr<<"S2 limited="<<limited<<" priority="<<priority<<" recovery="<<recovery<<"\n";
    return limited && priority && recovery ? 0 : 1;
}
