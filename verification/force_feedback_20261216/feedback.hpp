#pragma once
// Private to the closed-loop SITL build. The estimator sees only the uncorrected model.
// Its previous fit is used at every candidate state within one control step.
#include "adaptive_force_estimator.hpp"
#include <cstdio>
namespace thrust_altitude {
class Feedback {
    force_shadow::Estimator estimator_;
    double start_=0;
    std::FILE *log_=nullptr;
    unsigned steps_=0;
    unsigned ticks_=0;
    double last_t_=0., last_motor_=0.;
    Vector3 last_velocity_{};
    Quaternion last_q_{};
public:
    void reset(double t,const Vector3 &v,Quaternion q,double u) {
        start_=t;
        estimator_.reset();
        steps_=ticks_=0;
        last_velocity_=v;last_q_=normalized(q);last_t_=0;last_motor_=u;
        if(!log_) {
            log_=std::fopen("feedback.csv","w");
            if(!log_) throw std::runtime_error("SITL log unavailable");
            std::fputs("t,dt,recovery,motor,lut_N,corrected_N,drag_gain,updated,vertical_delta_mps2,vertical_dob,innovation,frozen,cmd,priority,progress,feasible\n",log_);
        }
    }
    Forces evaluate(const AeroConfig &cfg,const Quaternion &q,double u,const Vector3 &v) const {
        auto f=forces(cfg,q,u,v);
        const auto R=rotation(q);
        double axial=0;
        for(int i=0;i<3;++i) axial-=R[i][2]*(v[i]-cfg.wind_ned[i]);
        f.thrust=estimator_.predict(u,std::max(0.,axial),f.thrust);
        for(int i=0;i<3;++i) {
            f.aero_ned[i]*=estimator_.gain();
            f.total_ned[i]=f.aero_ned[i]-R[i][2]*f.thrust;
        }
        return f;
    }
    force_shadow::Observation sample(double time,const Vector3 &v,Quaternion q,double motor,double held_u) {
        // Latest available control sample only. Flush the elapsed 8 ms clock with
        // the held state and exact 25 ms motor response before accepting the new state.
        const double t=time-start_;
        bool updated=false;
        while(ticks_*.008<t) {
            const double tick=(ticks_++)*.008;
            const double at=held_u+(last_motor_-held_u)*std::exp(-(tick-last_t_)/.025);
            updated=estimator_.sample(tick,last_velocity_,last_q_,at).updated;
        }
        last_t_=t;last_velocity_=v;last_q_=normalized(q);last_motor_=motor;
        const AeroConfig cfg{};
        auto f=forces(cfg,last_q_,motor,v);
        auto y=evaluate(cfg,last_q_,motor,v);
        return {motor,0,f.thrust,estimator_.gain(),y.thrust,y.aero_ned[0],y.aero_ned[1],y.aero_ned[2],updated};
    }
    void log(double t,double dt,bool recovery,const force_shadow::Observation &y,
             double delta,double dob,double innovation,bool frozen,double u,bool priority,double progress,bool feasible) {
        std::fprintf(log_,"%.9f,%.9f,%d,%.10g,%.10g,%.10g,%.10g,%d,%.10g,%.10g,%.10g,%d,%.10g,%d,%.6g,%d\n",
            t-start_,dt,recovery,y.motor,y.lut,y.force,y.gain,y.updated,delta,dob,innovation,frozen,u,priority,progress,feasible);
        if(++steps_%32==0 || recovery) std::fflush(log_);
    }
};
} // namespace thrust_altitude

