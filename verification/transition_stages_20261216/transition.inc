// Inside AeroController. Compiled only into the loopback-only SITL trials.
// Preserve the 40 ms integration step. Average collective dynamics here and
// in the main controller share the same 25 ms time constant.
struct Corridor {
    double low=0,high=0,down=0,up=0;
    double h() const {return std::max(-low,high);}
    double speed() const {return std::max(-down,up);}
    double signedHeight() const {return -low>high?low:high;}
};
Corridor forecastPath(const FlightState &s,const Quaternion &command,double acc,double reference) const {
    auto q=s.q_body_to_ned; auto v=s.velocity_ned;
    double h=s.height_m,motor=modeled_collective_,u=u_;
    Corridor peaks;
    const double dt=c_.coordination_horizon/5.;
    for(int i=0;i<15;++i) {
        const auto future=slerp(q,command,-std::expm1(-c_.coordination_preview/attitudeTau()));
        bool ok=true;
        const double needed=collective(future,v,acc,ok);
        u=approach(u,needed,c_.vertical.thrust_slew_per_s*dt);
        q=slerp(q,command,-std::expm1(-dt/attitudeTau()));
        motor+=(u-motor)*(-std::expm1(-dt/c_.vertical_dob_motor_tau));
        const auto f=feedback_.evaluate(c_.aero,q,motor,v);
        for(int j=0;j<3;++j)
            v[j]+=(f.total_ned[j]/c_.aero.mass+(j==2?c_.aero.gravity-vertical_disturbance_:horizontal_disturbance_[j]))*dt;
        h-=v[2]*dt;
        peaks.low=std::min(peaks.low,h-reference);peaks.high=std::max(peaks.high,h-reference);
        peaks.down=std::min(peaks.down,-v[2]);peaks.up=std::max(peaks.up,-v[2]);
    }
    return peaks;
}
static double pitchAngle(const Quaternion &q){
    return std::asin(clamp(2*(q[0]*q[2]-q[3]*q[1]),-1.,1.));
}
struct TrialInfo {
    double reachable=0,limit=0,scale=1;
    bool constrained=false,recoverPitch=false;
    Corridor predicted{};
    unsigned paths=0;
};
#if TRANSITION_TRIAL >= 2
Quaternion limitPitch(const FlightState &s,const Quaternion &desired,double target,
                      double yaw,double acc,TrialInfo &info) const {
    // Compute the reachable upper envelope at one short attitude preview.
    // The outer time schedule still provides the desired attitude. Only limit
    // the nose-down part of this request, never relax actuator or angle bounds.
    const double horizon=c_.coordination_horizon;
    const double dt=horizon/10.;
    double u=u_,motor=modeled_collective_;
    for(int i=0;i<10;++i) {
        u=approach(u,target,c_.vertical.thrust_slew_per_s*dt);
        motor+=(u-motor)*(-std::expm1(-dt/c_.vertical_dob_motor_tau));
    }
    info.reachable=motor;
    if(motor>=target-1e-4) return desired;
    FlightState look=s;
    for(int i=0;i<2;++i)look.velocity_ned[i]+=previous_acceleration_[i]*horizon;
    bool valid_root=false;
    auto cap=equilibrium(look,motor,yaw,acc,valid_root);
    // If no exact root exists, equilibrium returns the smallest residual
    // from its bounded scan. Keep the scheduled attitude if already shallower.
    info.limit=pitchAngle(cap);
    if(pitchAngle(desired)<info.limit-1e-8 &&
       acceleration(desired,motor,look.velocity_ned)<acc) {
        info.constrained=true;
        return cap;
    }
    return desired;
}
#endif
Quaternion chooseStep(const FlightState &s,const Quaternion &candidate,double acc,
                       const Request &request,double dt,TrialInfo &info) const {
    const double H=c_.coordination_height_guard,V=c_.coordination_vup_guard;
    auto predict=[&](const Quaternion &q){++info.paths;return forecastPath(s,q,acc,request.height_m);};
    auto safe=[&](const Corridor &p){return p.h()<=H && p.speed()<=V;};
    auto accept=[&](Quaternion q,const Corridor &p,double f) {
        info.predicted=p; info.scale=f; return q;
    };
    const auto full=predict(candidate);
    if(safe(full))return accept(candidate,full,1.);
    const auto hold=predict(q_);
    auto improving=[&](const Corridor &p){
        const double h0=std::max(hold.h(),H),v0=std::max(hold.speed(),V);
        return (hold.h()>H||hold.speed()>V)&&p.h()<=h0&&p.speed()<=v0&&
            ((p.h()<hold.h()-1e-8&&hold.h()>H) || (p.speed()<hold.speed()-1e-8&&hold.speed()>V));
    };
#if TRANSITION_TRIAL < 3
    (void)dt;
    if(improving(full))return accept(candidate,full,1.);
    auto mid=slerp(q_,candidate,.5);
    auto half=predict(mid);
    if(safe(half)||improving(half))return accept(mid,half,.5);
    return accept(q_,hold,0.);
#else
    // Search from the last safe lower bracket. Return only a trajectory
    // actually evaluated. When all violate the corridor compare both peaks.
    if(safe(hold)) {
        double lo=0,hi=1; auto best=hold;
        for(int i=0;i<8;++i) {
            const double f=(lo+hi)*.5;
            const auto p=predict(slerp(q_,candidate,f));
            if(safe(p)){lo=f;best=p;}else hi=f;
        }
        return accept(slerp(q_,candidate,lo),best,lo);
    }
    auto cost=[&](const Corridor &p){
        const double h=std::max(0.,p.h()/H-1.),v=std::max(0.,p.speed()/V-1.);
        return h*h+v*v;
    };
    Quaternion choice=q_; Corridor best=hold; double scale=0;
    auto consider=[&](const Quaternion &q,const Corridor &p,double f) {
        if(cost(p)<cost(best)-1e-9 || (std::abs(cost(p)-cost(best))<=1e-9&&f>scale&&improving(p))){
            choice=q;best=p;scale=f;
        }
    };
    consider(candidate,full,1.);
    for(double f:{.25,.5,.75}) {
        auto q=slerp(q_,candidate,f);consider(q,predict(q),f);
    }
    if(hold.low < -H || hold.down < -V) {
        const auto level=attitude(0,request.yaw_rad);
        const double angle=distance(q_,level);
        const auto back=slerp(q_,level,std::min(1.,dt*c_.vertical.attitude_rate_rad_s/std::max(1e-12,angle)));
        for(double f:{.25,.5,.75,1.}){
            auto q=slerp(q_,back,f);
            consider(q,predict(q),-f);
        }
    }
    // Refine the best forward interval even when the held command is unsafe.
    if(scale>=0) {
        double step=.125;
        for(int i=0;i<4;++i,step*=.5){
            double center=scale;
            for(double f:{center-step,center+step})if(f>0 && f<1){
                const auto q=slerp(q_,candidate,f);consider(q,predict(q),f);
            }
        }
    }
    info.recoverPitch=scale<0;
    return accept(choice,best,scale);
#endif
}

