#include "aero_thrust_altitude_controller.hpp"
#include "hover_capture.hpp"
#include <cassert>
#include <iostream>
using namespace thrust_altitude;
int main(){
    AeroConfig nominal;
    const auto a=forces(nominal,attitude(-.5,0),.6,{35,0,0});
    for(double scale:{.7,1.,1.3}){
        auto cfg=nominal;cfg.thrust_effectiveness=scale;
        auto f=forces(cfg,attitude(-.5,0),.6,{35,0,0});
        assert(std::abs(f.thrust/a.thrust-scale)<1e-12);
        assert(f.ct_ratio==a.ct_ratio&&f.aero_ned==a.aero_ned);
        const double hover=cfg.hover*cfg.gravity/(cfg.scheduler_gravity*scale);
        f=forces(cfg,attitude(0,0),hover,{});
        assert(std::abs(-f.total_ned[2]/cfg.mass-cfg.gravity)<1e-10);
        FlightConfig c;c.aero=cfg;c.vertical.thrust_max=.85;c.recovery_dwell=.2;
        AeroController controller(c);FlightState s;s.q_body_to_ned=attitude(0,0);s.estimate_valid=true;s.height_m=50;
        s.time_s=s.sample_time_s=1;assert(controller.reset(s,hover,hover));controller.beginRecovery(s);
        Request request;request.height_m=50;request.thrust_body={0,0,-.85};
        FlightOutput out;
        for(int i=0;i<100;++i){s.time_s+=.01;s.sample_time_s=s.time_s;out=controller.step(s,request);assert(out.valid);}
        assert(out.handover_ready);assert(std::abs(out.handover_hover_collective-hover)<1e-12);
        assert(!controller.reset(s,hover,.95));
        c.aero.thrust_effectiveness=0;AeroController invalid(c);assert(!invalid.reset(s,hover));
    }
    HoverCapture capture;
    for(int i=0;i<=220;++i)capture.observe(i*.01,i+1,.268);
    assert(capture.valid(2.2));assert(std::abs(capture.latest()-.268)<1e-12);
    assert(!capture.valid(2.6));
    capture.observe(2.6,221,.268);assert(!capture.valid(2.6)); // gap forces a fresh dwell
    capture.clear();
    for(int i=0;i<=220;++i)capture.observe(i*.01,i+1,i%2?.2:.3);
    assert(!capture.valid(2.2)); // noisy Hold is not accepted
    capture.observe(2.21,222,std::numeric_limits<double>::quiet_NaN());assert(!capture.valid(2.21));
    capture.clear();
    for(int i=0;i<=220;++i)capture.observe(i*.01,1,.268);
    assert(!capture.valid(2.2)); // replayed stale samples cannot fill the window
    FlightConfig c;c.aero.thrust_effectiveness=1.3;c.vertical.thrust_max=.85;c.vertical.tilt_max_rad=radians(78.5);
    c.vertical.measured_tilt_max_rad=radians(80);c.vertical.transition_duration_s=5;
    FlightState s;s.estimate_valid=true;s.height_m=50;s.q_body_to_ned=attitude(0,0);s.time_s=s.sample_time_s=1;
    const double hover=c.aero.hover*c.aero.gravity/(c.aero.scheduler_gravity*1.3);
    AeroController strong(c);assert(strong.reset(s,hover,hover));
    Request request;request.height_m=50;request.thrust_body={0,0,-.85};FlightOutput out;
    for(int i=0;i<500;++i){s.time_s+=.01;s.sample_time_s=s.time_s;out=strong.step(s,request);assert(out.valid);s.q_body_to_ned=out.q_d;}
    assert(out.transition_fraction>.8&&out.transition_collective<.85&&out.transition_collective>hover);
    std::cout<<"PASS: propulsion-only gain, calibrated hover equilibrium/handover, invalid gain, fresh/stale/noisy/replayed capture, feasible intermediate transition\n";
}
