#pragma once
#include "thrust_altitude_controller.hpp"
#include <stdexcept>

// T022 SITL feedforward model. Uses velocity relative to configured NED wind.
// Collective -> omega -> CT(J) matches the selected tracking scheduler.
// This is a symmetric four-rotor approximation, not a real-aircraft identification.
namespace thrust_altitude {
using Matrix3 = std::array<Vector3,3>;
inline Matrix3 rotation(const Quaternion &q) {
    const double w=q[0],x=q[1],y=q[2],z=q[3];
    return {{{1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)},
             {2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)},
             {2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)}}};
}
inline Vector3 rotate(const Matrix3 &m,const Vector3 &v,bool transpose=false) {
    Vector3 out{};
    for(int i=0;i<3;++i) for(int j=0;j<3;++j) out[i]+=(transpose?m[j][i]:m[i][j])*v[j];
    return out;
}
inline double length(const Vector3 &v) { return std::sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); }
struct AeroConfig {
    double mass=5, gravity=9.798261091, scheduler_gravity=9.81, hover=.188;
    double density=1.21, cda_xy=.19, cda_z=.0215, rotor_drag=8.06428e-5;
    double motor_constant=.00001781, prop_diameter=.23, max_omega=1915.85;
    // Physical thrust correction AFTER the nominal command/RPM/CT(J) mapping.
    // Keep hover and motor_constant nominal: changing both would double-correct.
    double thrust_effectiveness=1;
    Vector3 wind_ned{};
    double perpendicular_force_scale=.25; // diagnostic surrogate: retain aerodynamic work along air velocity
};
struct Forces {
    Vector3 aero_ned{}, total_ned{}; // exclude gravity; NED down positive
    double ct_ratio=1, advance_ratio=0, thrust=0;
};
inline Forces forces(const AeroConfig &c,const Quaternion &q,double u,const Vector3 &velocity) {
    const auto R=rotation(q);
    Vector3 air{}; for(int i=0;i<3;++i) air[i]=velocity[i]-c.wind_ned[i];
    const auto vb=rotate(R,air,true);
    const double omega=std::min(c.max_omega,std::sqrt(std::max(0.,u)*c.mass*c.scheduler_gravity/(4*c.hover*c.motor_constant)));
    const double axial=std::max(0.,-vb[2]);
    constexpr std::array<double,22> js{0,.1,.2,.3,.4,.5,.6,.7,.8,.9,1,1.1,1.2,1.3,1.4,1.5,1.6,1.75,1.9,2.2,3,5};
    constexpr std::array<double,22> cs{1,.974,.946,.917,.886,.853,.819,.781,.740,.695,.645,.587,.517,.427,.283,.202,.150,.110,.090,.080,.080,.080};
    Forces f;
    if(axial>.5 && omega/(2*pi)>=1) {
        f.advance_ratio=axial/(omega/(2*pi)*c.prop_diameter);
        f.ct_ratio=0; // the scheduler's actual table-end behavior
        for(size_t i=0;i+1<js.size();++i) if(f.advance_ratio<js[i+1]) {
            f.ct_ratio=cs[i]+(cs[i+1]-cs[i])*(f.advance_ratio-js[i])/(js[i+1]-js[i]); break;
        }
    }
    const double effective_omega=omega*std::sqrt(f.ct_ratio);
    const double xy=std::hypot(vb[0],vb[1]), k=.5*c.density;
    Vector3 fb{-k*c.cda_xy*xy*vb[0]-4*c.rotor_drag*effective_omega*vb[0],
               -k*c.cda_xy*xy*vb[1]-4*c.rotor_drag*effective_omega*vb[1],
               -k*c.cda_z*std::abs(vb[2])*vb[2]};
    f.aero_ned=rotate(R,fb);
    const double vv=air[0]*air[0]+air[1]*air[1]+air[2]*air[2];
    if(vv>1e-12 && c.perpendicular_force_scale!=1) {
        const double projection=(f.aero_ned[0]*air[0]+f.aero_ned[1]*air[1]+f.aero_ned[2]*air[2])/vv;
        for(int i=0;i<3;++i) {
            const double parallel=projection*air[i];
            f.aero_ned[i]=parallel+c.perpendicular_force_scale*(f.aero_ned[i]-parallel);
        }
    }
    f.thrust=c.thrust_effectiveness*4*c.motor_constant*effective_omega*effective_omega;
    for(int i=0;i<3;++i) f.total_ned[i]=f.aero_ned[i]-R[i][2]*f.thrust;
    return f;
}
struct FlightState : State { Vector3 velocity_ned{}; double forward_distance_m=0;
    bool actuator_feedback_valid=false, torque_achieved=true;
    Vector3 body_rates{};
    std::array<double,4> motor_control{};
};
struct FlightConfig {
    Config vertical;
    bool coordinated_transition=false, vertical_dob=false;
    double coordination_preview=.04, coordination_horizon=.2;
    double coordination_height_guard=.5, coordination_vup_guard=.5;
    double coordination_attitude_tau_min=.1;
    double vertical_dob_tau=.7, vertical_dob_motor_tau=.025, vertical_integral_leak_tau=5;
    bool braking_coordination=false, braking_thrust_coordination=false;
    double braking_thrust_horizon=.2, braking_velocity_preview=.2;
    double braking_floor_collective=.25, braking_floor_full_speed=60, braking_floor_release_speed=15;
    double braking_motor_margin=.08, braking_floor_release_rate=.3, braking_motor_preview=.15;
    double braking_tracking_soft=radians(6), braking_tracking_hard=radians(15);
    double braking_rate_soft=radians(60), braking_rate_hard=radians(120);
    AeroConfig aero;
    double recovery_deceleration=2, recovery_acceleration_limit=4, recovery_velocity_p=.6, recovery_timeout=45;
    double recovery_speed=.5, recovery_vup=.2, recovery_height=.3;
    double horizontal_disturbance_tau=.7, horizontal_disturbance_limit=6;
    double recovery_thrust_slew=0, recovery_attitude_rate=0; // zero inherits acceleration settings
    double recovery_tracking_time=.35, recovery_lead_max=1;
    double recovery_stop_time=3; // taper braking below deceleration * this time
    double recovery_tilt=radians(5), recovery_dwell=2;
    bool speed_priority=false;
    double speed_height_band=10, speed_height_margin=2, speed_vertical_limit=.7;
    double speed_response_time=1.5, speed_boundary_p=.4, speed_boundary_d=1.2;
    double speed_recovery_acceleration=.5, speed_recovery_delay=2;
    bool efficiency_gate=false;
    double prediction_horizon=3, prediction_period=.2, minimum_gain_mps=1./3.6;
    double vertical_disturbance_limit=1.5, recovery_height_slew=.4, recovery_vertical_slew=.5;
    double recovery_thrust_tolerance=.025;
    double prediction_step=.1, prediction_attitude_tau=.5, prediction_vertical_limit=1;
    double minimum_gain_release_ratio=.5;
    double forward_distance_limit=0, planned_brake_distance=0, distance_braking_deceleration=1.5;
    double distance_response_time=2, distance_margin=50;
    bool distance_tracking_guard=false;
    double distance_nominal_tracking_lag=.5, distance_tracking_lag_gain=4;
    double distance_tracking_rate_min=radians(2), distance_tracking_error_min=radians(.5);
    double distance_tracking_lag_cap=2.5, recovery_stop_time_lag_gain=4;


};
struct FlightOutput : Output {
    double horizontal_disturbance_mps2=0;
    double aero_up_N=0, ct_ratio=1, force_error_mps2=0, requested_pitch_rad=0;
    bool acceleration_limited=false, equilibrium_limited=false, handover_ready=false;
    bool speed_priority_active=false, recovery_requested=false;
    double braking_floor=0, braking_authority_scale=1, motor_min=0, attitude_error_rad=0;
    bool dob_frozen=false;
    bool coordination_limited=false;
    double coordination_scale=1, predicted_transition_height_error=0, modeled_collective=0;
    double transition_collective=0, handover_hover_collective=0;
    bool descent_allowed=false, distance_recovery_requested=false, planned_recovery_requested=false;
    double predicted_speed_gain_mps=0, remaining_distance_m=0, stopping_distance_m=0;
    double tracking_lag_s=0, stopping_extra_m=0, recovery_stop_time_s=0;
    double height_budget_remaining_m=0, predicted_height_excursion_m=0, vertical_disturbance_mps2=0;

};
class AeroController {
public:
    explicit AeroController(FlightConfig c):c_(c) {}
    bool reset(const FlightState &s,double u,double observed_hover=-1) {
        initialized_=false;
        const auto &a=c_.aero; const auto &b=c_.vertical;
        if(!std::isfinite(a.thrust_effectiveness)||a.thrust_effectiveness<.5||a.thrust_effectiveness>1.5) return false;
        if(!std::isfinite(observed_hover)) return false;
        handover_hover_=observed_hover<0?a.hover*a.gravity/(a.scheduler_gravity*a.thrust_effectiveness):observed_hover;
        if(handover_hover_<b.thrust_min||handover_hover_>b.thrust_max) return false;
        // Reuse legacy validation for its unchanged vertical gains and bounds.
        Controller validation(b);
        const double positive[]={a.mass,a.gravity,a.scheduler_gravity,a.hover,a.density,a.motor_constant,a.prop_diameter,a.max_omega,
          c_.recovery_deceleration,c_.recovery_acceleration_limit,c_.recovery_velocity_p,c_.recovery_timeout,c_.recovery_speed,c_.recovery_vup,
          c_.recovery_height,c_.recovery_tilt,c_.recovery_dwell,c_.recovery_stop_time,c_.horizontal_disturbance_tau,c_.horizontal_disturbance_limit,
          c_.vertical_disturbance_limit,c_.recovery_height_slew,c_.recovery_vertical_slew,c_.recovery_thrust_tolerance,
          c_.prediction_step,c_.prediction_attitude_tau,c_.prediction_vertical_limit,c_.minimum_gain_release_ratio};
        if(c_.speed_priority) {
            const double sp[]={c_.speed_height_band,c_.speed_height_margin,c_.speed_vertical_limit,
              c_.speed_response_time,c_.speed_boundary_p,c_.speed_boundary_d,
              c_.speed_recovery_acceleration,c_.speed_recovery_delay};
            for(double x:sp) if(!std::isfinite(x)||x<=0) return false;
            if(c_.speed_height_margin>=c_.speed_height_band ||
               c_.speed_vertical_limit>b.vertical_speed_limit_mps) return false;
        }
        if(!std::isfinite(c_.forward_distance_limit)||c_.forward_distance_limit<0) return false;
        if(!std::isfinite(c_.planned_brake_distance)||c_.planned_brake_distance<0 ||
           (c_.planned_brake_distance>0 && c_.planned_brake_distance>=c_.forward_distance_limit)) return false;
        if(c_.forward_distance_limit>0 && (!(c_.distance_braking_deceleration>0) ||
           !std::isfinite(c_.distance_braking_deceleration) ||
           c_.distance_braking_deceleration>c_.recovery_deceleration ||
           !(c_.distance_response_time>0)||!std::isfinite(c_.distance_response_time)||
           !(c_.distance_margin>0)||c_.distance_margin>=c_.forward_distance_limit)) return false;
        if(c_.efficiency_gate && (!(c_.prediction_horizon>0)||c_.prediction_horizon>5 ||
           !(c_.prediction_period>0)||c_.prediction_period>1||!(c_.minimum_gain_mps>0) ||
           !std::isfinite(c_.minimum_gain_mps))) return false;
        if(c_.minimum_gain_release_ratio>1 || c_.prediction_step>c_.prediction_horizon ||
           !std::isfinite(c_.prediction_horizon) || !std::isfinite(c_.prediction_period)) return false;
        if(c_.distance_tracking_guard) {
            for(double x:{c_.distance_nominal_tracking_lag,c_.distance_tracking_lag_gain,
                c_.distance_tracking_rate_min,c_.distance_tracking_error_min,c_.distance_tracking_lag_cap,
                c_.recovery_stop_time_lag_gain})
                if(!std::isfinite(x)||x<=0) return false;
            if(c_.distance_nominal_tracking_lag>c_.distance_tracking_lag_cap) return false;
        }
        if(!std::isfinite(c_.recovery_thrust_slew)||c_.recovery_thrust_slew<0 ||
           !std::isfinite(c_.recovery_attitude_rate)||c_.recovery_attitude_rate<0 ||
           !std::isfinite(c_.recovery_tracking_time)||c_.recovery_tracking_time<=0 ||
           !std::isfinite(c_.recovery_lead_max)||c_.recovery_lead_max<1) return false;
        for(double x:{c_.coordination_preview,c_.coordination_horizon,c_.coordination_height_guard,
                      c_.coordination_vup_guard,c_.coordination_attitude_tau_min,c_.vertical_dob_tau,
                      c_.vertical_dob_motor_tau,c_.vertical_integral_leak_tau})
            if(!std::isfinite(x)||x<=0) return false;
        if(c_.braking_coordination) {
            for(double x:{c_.braking_floor_collective,c_.braking_floor_full_speed,c_.braking_floor_release_speed,
                          c_.braking_motor_margin,c_.braking_floor_release_rate,c_.braking_motor_preview,c_.braking_thrust_horizon,c_.braking_velocity_preview,c_.braking_tracking_soft,
                          c_.braking_tracking_hard,c_.braking_rate_soft,c_.braking_rate_hard})
                if(!std::isfinite(x)||x<=0) return false;
            if(c_.braking_thrust_horizon>.5 || c_.braking_velocity_preview>.5 ||
               c_.braking_floor_collective>=b.thrust_max || c_.braking_floor_collective<=b.thrust_min ||
               c_.braking_floor_release_speed>=c_.braking_floor_full_speed || c_.braking_motor_margin>=.2 ||
               c_.braking_tracking_soft>=c_.braking_tracking_hard || c_.braking_rate_soft>=c_.braking_rate_hard)
                return false;
        }
        if(c_.coordination_preview>c_.coordination_horizon || c_.coordination_horizon>1) return false;
        for(double x:positive) if(!std::isfinite(x)||x<=0) return false;
        for(double x:{a.cda_xy,a.cda_z,a.rotor_drag}) if(!std::isfinite(x)||x<0) return false;
        for(double x:a.wind_ned) if(!std::isfinite(x)) return false;
        if(!std::isfinite(a.perpendicular_force_scale)||a.perpendicular_force_scale!=.25) return false;
        if(!validation.reset(s,u)||!valid(s)) return false;
        q_=normalized(s.q_body_to_ned);entry_=q_;u_=u;last_=s.time_s;
        braking_floor_=b.thrust_min;authority_scale_=1;previous_motor_differential_=0;motor_differential_rate_=0;
        tracking_previous_q_=normalized(s.q_body_to_ned);tracking_lag_=0;recovery_stop_time_=c_.recovery_stop_time;
        previous_velocity_=s.velocity_ned; horizontal_disturbance_={};
        previous_vup_=s.vertical_speed_mps;vertical_disturbance_=0;modeled_collective_=u;
        const auto initial_forces=forces(a,s.q_body_to_ned,u,s.velocity_ned);
        for(int i=0;i<2;++i) previous_acceleration_[i]=initial_forces.total_ned[i]/a.mass;
        previous_vertical_acc_=-initial_forces.total_ned[2]/a.mass-a.gravity;
        integral_=progress_=settled_=0;seen_=false;recovering_=false;faulted_=false;holding_=false;initialized_=true;priority_active_=false;descent_allowed_=false;prediction_next_=0;predicted_gain_=0;priority_height_=s.height_m;
        return true;
    }
    void beginRecovery(const FlightState &s) {
        if(!recovering_) { recovery_stop_time_=plannedStopTime(); braking_floor_=std::min(u_,c_.braking_floor_collective);
            double mean=0;for(double x:s.motor_control)mean+=x/4;
            previous_motor_differential_=mean-*std::min_element(s.motor_control.begin(),s.motor_control.end());motor_differential_rate_=0;
            recovering_=true; recovery_start_=s.time_s; settled_=0;integral_=0;priority_active_=false; recovery_height_target_=s.height_m;recovery_vertical_sp_=s.vertical_speed_mps; recovery_velocity_=s.velocity_ned; recovery_velocity_[2]=0; }
    }
    FlightOutput step(const FlightState &s,const Request &r) {
        FlightOutput out;
        auto fail=[&](Error e){faulted_=true;out.phase=Phase::Fault;out.error=e;
          out.q_d.fill(std::numeric_limits<double>::quiet_NaN());out.thrust_body.fill(std::numeric_limits<double>::quiet_NaN());return out;};
        if(!initialized_||faulted_||!valid(s)||!std::isfinite(r.height_m)||!std::isfinite(r.yaw_rad)||
           !std::isfinite(r.thrust_body[2])||r.thrust_body[0]!=0||r.thrust_body[1]!=0||
           -r.thrust_body[2]<c_.vertical.thrust_min||-r.thrust_body[2]>c_.vertical.thrust_max) return fail(Error::Input);
        const auto &b=c_.vertical;const double dt=s.time_s-last_;
        if(!(dt>0&&dt<=b.max_step_s)) return fail(Error::ClockOrStaleState);
        last_=s.time_s;
        if(verticalProjection(s.q_body_to_ned)<std::cos(b.measured_tilt_max_rad)) return fail(Error::AttitudeEnvelope);
        // For first-order attitude response, tracking error / measured rate
        // estimates lag. Latch the largest observed value before braking.
        // Low-motion samples are excluded to avoid division by near-zero rate.
        const auto tracking_q=normalized(s.q_body_to_ned);
        const double actual_rate=distance(tracking_previous_q_,tracking_q)/dt;
        const double tracking_error=distance(q_,tracking_q);
        tracking_previous_q_=tracking_q;
        if(c_.distance_tracking_guard&&!recovering_&&actual_rate>=c_.distance_tracking_rate_min&&
           tracking_error>=c_.distance_tracking_error_min) {
            tracking_lag_=std::max(tracking_lag_,
                std::min(c_.distance_tracking_lag_cap,tracking_error/actual_rate));
        }
        authority_scale_=1;
        const bool actuator_risk=c_.braking_coordination && (!s.torque_achieved ||
            tracking_error>c_.braking_tracking_soft || length(s.body_rates)>c_.braking_rate_soft);
        if(c_.braking_coordination&&recovering_) {
            const double min_motor=*std::min_element(s.motor_control.begin(),s.motor_control.end());
            double mean_motor=0;for(double m:s.motor_control)mean_motor+=m/4;
            const double speed=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
            const double f=clamp((speed-c_.braking_floor_release_speed)/
                                (c_.braking_floor_full_speed-c_.braking_floor_release_speed),0.,1.);
            const double base=b.thrust_min+(c_.braking_floor_collective-b.thrust_min)*f*f*(3-2*f);
            // Observed motor differential is a reserve proxy, not a full torque allocator.
            const double differential=mean_motor-min_motor;
            motor_differential_rate_+=(-std::expm1(-dt/.05))*
                (clamp((differential-previous_motor_differential_)/dt,-2.,2.)-motor_differential_rate_);
            previous_motor_differential_=differential;
            const double reserve=differential+c_.braking_motor_margin+
                std::max(0.,motor_differential_rate_)*c_.braking_motor_preview;
            const double error_scale=clamp((c_.braking_tracking_hard-tracking_error)/
                (c_.braking_tracking_hard-c_.braking_tracking_soft),0.,1.);
            const double rate_scale=clamp((c_.braking_rate_hard-length(s.body_rates))/
                (c_.braking_rate_hard-c_.braking_rate_soft),0.,1.);
            const double motor_scale=clamp((min_motor-c_.braking_motor_margin)/c_.braking_motor_margin,0.,1.);
            authority_scale_=std::min({error_scale,rate_scale,motor_scale});
            if(!s.torque_achieved)authority_scale_=0;
            const double required=clamp(std::max(base,reserve+.08*(1-authority_scale_)),b.thrust_min,b.thrust_max);
            braking_floor_=approach(braking_floor_,required,
                (required>braking_floor_?c_.recovery_thrust_slew:c_.braking_floor_release_rate)*dt);
            out.braking_floor=braking_floor_;out.braking_authority_scale=authority_scale_;
            out.motor_min=min_motor;out.attitude_error_rad=tracking_error;
        }
        out.tracking_lag_s=tracking_lag_;
        out.recovery_stop_time_s=recovering_?recovery_stop_time_:plannedStopTime();
        if(c_.forward_distance_limit>0){
            const double v=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
            out.remaining_distance_m=c_.forward_distance_limit-std::max(0.,s.forward_distance_m);
            if(c_.distance_tracking_guard) {
                const double extra_response=c_.distance_tracking_lag_gain*
                    std::max(0.,(c_.braking_coordination?tracking_lag_:tracking_lag_/recoveryLeadGain())-c_.distance_nominal_tracking_lag);
                const double stop_time=plannedStopTime();
                const double tail_extra=.5*c_.distance_braking_deceleration*
                    (stop_time*stop_time-c_.recovery_stop_time*c_.recovery_stop_time);
                out.stopping_extra_m=v*extra_response+std::max(0.,tail_extra);
            }
            out.stopping_distance_m=v*v/(2*c_.distance_braking_deceleration)+
                v*c_.distance_response_time+c_.distance_margin+out.stopping_extra_m;
            // Planned-route budget includes the low-speed exponential braking tail.
            // The legacy boundary-only profile retains its existing calibration.
            if(c_.planned_brake_distance>0)
                out.stopping_distance_m+=.5*c_.distance_braking_deceleration*c_.recovery_stop_time*c_.recovery_stop_time;
            out.distance_recovery_requested=!recovering_&&out.remaining_distance_m<=out.stopping_distance_m;
            out.planned_recovery_requested=!recovering_&&c_.planned_brake_distance>0&&
                s.forward_distance_m>=c_.planned_brake_distance;
        }
        // Estimate horizontal force-model error from measured velocity changes.
        // Bounded low-pass residual avoids integrating the velocity error into
        // a large braking bias when thrust/attitude are limited.
        Vector3 residual{};
        for(int i=0;i<2;++i)
            residual[i]=(s.velocity_ned[i]-previous_velocity_[i])/dt-previous_acceleration_[i];
        const double residual_norm=std::hypot(residual[0],residual[1]);
        const double residual_scale=std::min(1.,c_.horizontal_disturbance_limit/std::max(residual_norm,1e-9));
        const double alpha=-std::expm1(-dt/c_.horizontal_disturbance_tau);
        for(int i=0;i<2;++i)
            horizontal_disturbance_[i]+=alpha*(residual[i]*residual_scale-horizontal_disturbance_[i]);
        // Match the observer to measured attitude and the previous command's
        // motor response, not the new desired attitude/collective.
        modeled_collective_+=(u_-modeled_collective_)*(-std::expm1(-dt/c_.vertical_dob_motor_tau));
        const double predicted_vertical=c_.vertical_dob?
            acceleration(s.q_body_to_ned,modeled_collective_,previous_velocity_):previous_vertical_acc_;
        const double vertical_residual=(s.vertical_speed_mps-previous_vup_)/dt-predicted_vertical;
        const double vertical_alpha=c_.vertical_dob?-std::expm1(-dt/c_.vertical_dob_tau):alpha;
        out.dob_frozen=c_.vertical_dob&&actuator_risk;
        if(!out.dob_frozen) vertical_disturbance_+=vertical_alpha*(clamp(vertical_residual,-c_.vertical_disturbance_limit,c_.vertical_disturbance_limit)-vertical_disturbance_);
        if(c_.vertical_dob) integral_*=std::exp(-dt/c_.vertical_integral_leak_tau);
        const double target=-r.thrust_body[2], height_error=r.height_m-s.height_m;
        if(recovering_) recovery_height_target_=approach(recovery_height_target_,r.height_m,c_.recovery_height_slew*dt);
        const double control_height_error=(recovering_?recovery_height_target_:r.height_m)-s.height_m;
        if(!seen_||std::abs(target-last_target_)>1e-8||std::abs(std::remainder(r.yaw_rad-last_yaw_,2*pi))>1e-8) {
            seen_=true;entry_=q_;progress_=settled_=0;start_=s.time_s;holding_=false;last_target_=target;last_yaw_=r.yaw_rad;
        }
        if(recovering_ && s.time_s-recovery_start_>c_.recovery_timeout) return fail(Error::TransitionTimeout);
        if(!recovering_&&!holding_&&s.time_s-start_>b.transition_timeout_s) return fail(Error::TransitionTimeout);
        double vsp=clamp(b.height_p*control_height_error,-b.vertical_speed_limit_mps,b.vertical_speed_limit_mps);
        if(recovering_) {
            recovery_vertical_sp_=approach(recovery_vertical_sp_,vsp,c_.recovery_vertical_slew*dt);
            vsp=recovery_vertical_sp_;
        }
        const double ve=vsp-s.vertical_speed_mps, raw_acc=b.vertical_speed_p*ve+integral_;
        double acc=clamp(raw_acc,-b.acceleration_limit_mps2,b.acceleration_limit_mps2);
        // The priority helpers already subtract the observer once.
        if(c_.vertical_dob&&!priority_active_) acc-=vertical_disturbance_;
        bool feasible=true;
        Quaternion goal;
        if(recovering_) {
            const double speed=std::hypot(recovery_velocity_[0],recovery_velocity_[1]);
            // Match feedforward to the actual reference derivative. At low speed
            // decay the reference exponentially instead of braking at a constant
            // 2 m/s^2 until zero: attitude lag otherwise carries braking past stop.
            const double decay=std::min(c_.recovery_deceleration,
                                        speed/recovery_stop_time_)*authority_scale_;
            const double scale=std::max(0.,speed-decay*dt)/std::max(speed,1e-9);
            for(int i=0;i<2;++i) {
                recovery_feedforward_[i]=(scale-1)*recovery_velocity_[i]/dt;
                recovery_velocity_[i]*=scale;
            }
            goal=recoveryGoal(s,r.yaw_rad,acc,feasible);
        }
        else if(priority_active_) {
            goal=efficientGoal(s,r,target,acc,feasible);
            vsp=clamp(s.vertical_speed_mps+(acc+vertical_disturbance_)*c_.speed_response_time,
                      -c_.speed_vertical_limit,c_.speed_vertical_limit);
            const double offset=s.height_m-r.height_m, v=s.vertical_speed_mps;
            const double outward=(offset*v>0)?std::abs(v):0;
            out.predicted_height_excursion_m=std::abs(offset)+outward*c_.speed_recovery_delay+
                outward*outward/(2*c_.speed_recovery_acceleration);
            out.height_budget_remaining_m=c_.speed_height_band-std::abs(offset);
            out.recovery_requested=!feasible||out.predicted_height_excursion_m>=c_.speed_height_band;
        } else {
            goal=equilibrium(s,target,r.yaw_rad,acc,feasible);
            out.transition_collective=target;
            // A strong propulsion system may need >tilt_max at full target
            // while stationary. Accelerate at the largest feasible intermediate
            // collective instead of deadlocking the transition at zero speed.
            const auto maximum_tilt=attitude(-b.tilt_max_rad,r.yaw_rad);
            if(!feasible&&acceleration(maximum_tilt,target,s.velocity_ned)>acc) {
                bool possible=false;
                const double intermediate=collective(maximum_tilt,s.velocity_ned,acc,possible);
                if(possible&&intermediate<=target) {
                    out.transition_collective=std::max(b.thrust_min,intermediate*(1-1e-7));
                    goal=equilibrium(s,out.transition_collective,r.yaw_rad,acc,feasible);
                }
            }
        }
        const double tracking=distance(q_,s.q_body_to_ned);
        const bool progress_ok=feasible&&tracking<=b.progress_tracking_rad&&
          std::abs(height_error)<=b.progress_height_error_m&&std::abs(s.vertical_speed_mps)<=b.progress_vertical_speed_mps;
        if(!recovering_&&progress_ok) progress_=std::min(b.transition_duration_s,progress_+dt);
        const double fraction=progress_/b.transition_duration_s;
        const double smooth=fraction*fraction*fraction*(10+fraction*(-15+6*fraction));
        if(recovering_) {
            goal=recoveryLead(s.q_body_to_ned,goal,r.yaw_rad);
            if(c_.braking_coordination)goal=slerp(q_,goal,authority_scale_);
        }
        const auto desired=(!recovering_&&fraction<1)?slerp(entry_,goal,smooth):goal;
        const double angle=distance(q_,desired);
        auto candidate=slerp(q_,desired,angle>1e-12?std::min(1.,(recovering_&&c_.recovery_attitude_rate>0?c_.recovery_attitude_rate:b.attitude_rate_rad_s)*dt/angle):1.);
        if(c_.coordinated_transition&&!recovering_&&!holding_) {
            // Try the fastest step first; slow only the attitude progression if
            // the slew-limited motor cannot preserve the vertical corridor.
            double chosen_scale=0;
            const auto unchanged=transitionPrediction(s,q_,acc);
            const double old_height=std::abs(unchanged[0]-r.height_m);
            const double old_speed=std::abs(unchanged[1]);
            for(double scale:{1.,.5,0.}) {
                auto trial=slerp(q_,candidate,scale);
                const auto predicted=transitionPrediction(s,trial,acc);
                const bool safe=std::abs(predicted[0]-r.height_m)<=c_.coordination_height_guard &&
                                std::abs(predicted[1])<=c_.coordination_vup_guard;
                // Outside the narrow transition corridor, allow a correction
                // that reduces both violations; never freeze recovery merely
                // because the predicted state cannot re-enter in one step.
                const double height_violation=std::max(0.,std::abs(predicted[0]-r.height_m)-c_.coordination_height_guard);
                const double speed_violation=std::max(0.,std::abs(predicted[1])-c_.coordination_vup_guard);
                const double old_h=std::max(0.,old_height-c_.coordination_height_guard);
                const double old_v=std::max(0.,old_speed-c_.coordination_vup_guard);
                const bool improving=(old_h>0||old_v>0)&&height_violation<=old_h&&speed_violation<=old_v&&
                    (height_violation<old_h-1e-8||speed_violation<old_v-1e-8);
                out.predicted_transition_height_error=predicted[0]-r.height_m;
                if(safe||improving||scale==0){chosen_scale=scale;candidate=trial;break;}
            }
            out.coordination_scale=chosen_scale;out.coordination_limited=chosen_scale<1;
        }
        q_=candidate;
        bool compensation_feasible=true;
        Quaternion compensation_q=s.q_body_to_ned;
        Vector3 compensation_v=s.velocity_ned;
        if(c_.coordinated_transition&&!recovering_&&!holding_) {
            compensation_q=slerp(s.q_body_to_ned,q_,-std::expm1(-c_.coordination_preview/attitudeTau()));
            for(int i=0;i<2;++i) compensation_v[i]+=previous_acceleration_[i]*c_.coordination_preview;
        }
        if(c_.braking_coordination&&recovering_) {
            // Short measured-rate prediction includes angular momentum during braking.
            compensation_q=ratePrediction(s.q_body_to_ned,s.body_rates,c_.coordination_preview);
        }
        const double compensation=collective(compensation_q,compensation_v,acc,compensation_feasible);
        // Retain altitude authority if tracking/model error invalidates fixed-thrust flight.
        if(holding_&&!priority_active_&&!progress_ok) { holding_=false;settled_=0;start_=s.time_s; }
        const bool qualified=feasible&&distance(goal,s.q_body_to_ned)<=b.settle_tracking_rad&&
          std::abs(height_error)<=b.settle_height_error_m&&std::abs(s.vertical_speed_mps)<=b.settle_vertical_speed_mps&&
          std::abs(compensation-target)<=b.settle_thrust_error&&std::abs(u_-target)<=b.settle_thrust_error;
        if(!recovering_&&!holding_&&fraction>=1) {
            settled_=qualified?settled_+dt:0;
            if(settled_>=b.settle_duration_s) {
                holding_=true;
                if(c_.speed_priority){priority_active_=true;integral_=0;priority_height_=s.height_m;prediction_next_=s.time_s;}
            }
        }
        const double desired_u=(!recovering_&&holding_)?target:compensation;
        double slew=recovering_&&c_.recovery_thrust_slew>0?c_.recovery_thrust_slew:b.thrust_slew_per_s;
        if(c_.braking_coordination&&recovering_&&desired_u<u_)slew*=authority_scale_;
        u_=approach(u_,desired_u,slew*dt);
        const auto f=forces(c_.aero,s.q_body_to_ned,u_,s.velocity_ned);
        const double achieved=-f.total_ned[2]/c_.aero.mass-c_.aero.gravity;
        const bool act_limited=!compensation_feasible||std::abs(u_-desired_u)>1e-6||(!recovering_&&!feasible);
        if(!priority_active_&&(raw_acc-(acc+(c_.vertical_dob?vertical_disturbance_:0)))*ve<=1e-9 && !(act_limited&&(acc-achieved)*ve>0))
            integral_=clamp(integral_+b.vertical_speed_i*ve*dt,-b.integral_limit_mps2,b.integral_limit_mps2);
        if(recovering_) {
            const bool ready=std::hypot(s.velocity_ned[0],s.velocity_ned[1])<c_.recovery_speed&&
              std::abs(s.vertical_speed_mps)<c_.recovery_vup&&std::abs(height_error)<c_.recovery_height&&
              verticalProjection(s.q_body_to_ned)>std::cos(c_.recovery_tilt)&&
              distance(q_,s.q_body_to_ned)<b.settle_tracking_rad&&std::abs(u_-handover_hover_)<c_.recovery_thrust_tolerance;
            settled_=ready?settled_+dt:0;out.handover_ready=settled_>=c_.recovery_dwell;
        }
        out.descent_allowed=priority_active_&&!recovering_&&(!c_.efficiency_gate||descent_allowed_);
        out.handover_hover_collective=handover_hover_;
        out.predicted_speed_gain_mps=predicted_gain_;
        out.speed_priority_active=priority_active_&&!recovering_;
        out.valid=true;out.phase=recovering_?Phase::Recovering:(holding_?Phase::Holding:(fraction<1?Phase::Transition:Phase::Settling));
        out.q_d=q_;out.thrust_body={0,0,-u_};out.vertical_speed_sp=vsp;out.acceleration_up_sp=acc;
        out.compensated_collective=compensation;out.transition_fraction=fraction;
        out.progress_paused=!recovering_&&!priority_active_&&!progress_ok;out.acceleration_limited=priority_active_?std::abs(acc+vertical_disturbance_)>=b.acceleration_limit_mps2-1e-8:std::abs(raw_acc-(acc+(c_.vertical_dob?vertical_disturbance_:0)))>1e-8;
        out.equilibrium_limited=!feasible;out.angle_or_thrust_limited=act_limited;
        previous_velocity_=s.velocity_ned;previous_vup_=s.vertical_speed_mps;previous_vertical_acc_=achieved;
        for(int i=0;i<2;++i) previous_acceleration_[i]=f.total_ned[i]/c_.aero.mass;
        out.vertical_disturbance_mps2=vertical_disturbance_;out.modeled_collective=modeled_collective_;
        out.horizontal_disturbance_mps2=std::hypot(horizontal_disturbance_[0],horizontal_disturbance_[1]);
        out.aero_up_N=-f.aero_ned[2];out.ct_ratio=f.ct_ratio;out.force_error_mps2=acc-achieved;
        out.requested_pitch_rad=std::asin(clamp(2*(goal[0]*goal[2]-goal[3]*goal[1]),-1.,1.));
        return out;
    }
private:
    double modeled_collective_=0,braking_floor_=0,authority_scale_=1,previous_motor_differential_=0,motor_differential_rate_=0;
    static Quaternion ratePrediction(const Quaternion &q,const Vector3 &w,double t) {
        const double angle=length(w)*t;
        if(angle<1e-10)return q;
        const double k=std::sin(angle/2)/length(w);
        Quaternion d{std::cos(angle/2),w[0]*k,w[1]*k,w[2]*k};
        return normalized(Quaternion{
            q[0]*d[0]-q[1]*d[1]-q[2]*d[2]-q[3]*d[3],
            q[0]*d[1]+q[1]*d[0]+q[2]*d[3]-q[3]*d[2],
            q[0]*d[2]-q[1]*d[3]+q[2]*d[0]+q[3]*d[1],
            q[0]*d[3]+q[1]*d[2]-q[2]*d[1]+q[3]*d[0]});
    }
    double attitudeTau() const {
        return std::max(c_.coordination_attitude_tau_min,tracking_lag_>0?tracking_lag_:c_.prediction_attitude_tau);
    }
    std::array<double,2> transitionPrediction(const FlightState &s,const Quaternion &command,double acc) const {
        auto q=s.q_body_to_ned;auto v=s.velocity_ned;
        double h=s.height_m,motor=modeled_collective_,u=u_;
        constexpr int steps=5;
        const double dt=c_.coordination_horizon/steps;
        for(int i=0;i<steps;++i) {
            const auto future=slerp(q,command,-std::expm1(-c_.coordination_preview/attitudeTau()));
            bool ok=true;
            const double needed=collective(future,v,acc,ok);
            u=approach(u,needed,c_.vertical.thrust_slew_per_s*dt);
            q=slerp(q,command,-std::expm1(-dt/attitudeTau()));
            motor+=(u-motor)*(-std::expm1(-dt/c_.vertical_dob_motor_tau));
            const auto f=forces(c_.aero,q,motor,v);
            for(int j=0;j<3;++j)
                v[j]+=(f.total_ned[j]/c_.aero.mass+(j==2?c_.aero.gravity-vertical_disturbance_:horizontal_disturbance_[j]))*dt;
            h-=v[2]*dt;
        }
        return {h,-v[2]};
    }
    double plannedStopTime() const {
        return c_.distance_tracking_guard?
            std::max(c_.recovery_stop_time,c_.recovery_stop_time_lag_gain*(c_.braking_coordination?tracking_lag_:tracking_lag_/recoveryLeadGain())):c_.recovery_stop_time;
    }
    double recoveryLeadGain() const {
        return clamp(tracking_lag_/c_.recovery_tracking_time,1.,c_.recovery_lead_max);
    }
    Quaternion recoveryLead(const Quaternion &actual,const Quaternion &goal,double yaw) const {
        const double gain=recoveryLeadGain();
        if(gain<=1) return goal;
        auto lead=preserveYaw(slerp(normalized(actual),goal,gain),yaw);
        const double cosine=std::cos(c_.vertical.tilt_max_rad);
        if(verticalProjection(lead)<cosine){
            double lo=0,hi=1;
            for(int i=0;i<25;++i){
                double mid=(lo+hi)/2;
                if(verticalProjection(slerp(goal,lead,mid))>=cosine)lo=mid;else hi=mid;
            }
            lead=slerp(goal,lead,lo);
        }
        return lead;
    }
    bool valid(const FlightState &s) const {
        if(c_.braking_coordination) {
            if(!s.actuator_feedback_valid)return false;
            for(double x:s.body_rates)if(!std::isfinite(x))return false;
            for(double x:s.motor_control)if(!std::isfinite(x)||x<0||x>1)return false;
        }
        if(!s.estimate_valid||!std::isfinite(s.time_s)||!std::isfinite(s.sample_time_s)||
           !std::isfinite(s.height_m)||!std::isfinite(s.vertical_speed_mps)||!std::isfinite(s.forward_distance_m)||
           s.sample_time_s>s.time_s||s.time_s-s.sample_time_s>c_.vertical.max_sample_age_s) return false;
        for(double x:s.q_body_to_ned) if(!std::isfinite(x)) return false;
        for(double x:s.velocity_ned) if(!std::isfinite(x)) return false;
        return std::abs(dot(s.q_body_to_ned,s.q_body_to_ned)-1)<.02;
    }
    double acceleration(const Quaternion &q,double u,const Vector3 &v) const {
        return -forces(c_.aero,q,u,v).total_ned[2]/c_.aero.mass-c_.aero.gravity;
    }
    double collective(const Quaternion &q,const Vector3 &v,double acc,bool &feasible) const {
        double lo=c_.braking_coordination&&recovering_?braking_floor_:c_.vertical.thrust_min,hi=c_.vertical.thrust_max;
        const double alo=acceleration(q,lo,v),ahi=acceleration(q,hi,v);
        feasible=alo<=acc&&acc<=ahi;
        if(!feasible) return std::abs(alo-acc)<std::abs(ahi-acc)?lo:hi;
        for(int i=0;i<30;++i) { double mid=(lo+hi)/2; if(acceleration(q,mid,v)<acc) lo=mid;else hi=mid; }
        return (lo+hi)/2;
    }
    double predictForward(const FlightState &s,const Request &r,double u,bool descend) const {
        FlightState x=s;Quaternion command=q_;
        const double anchor=s.height_m;
        const int steps=static_cast<int>(std::ceil(c_.prediction_horizon/c_.prediction_step));
        const double dt=c_.prediction_horizon/steps;
        for(int i=0;i<steps;++i){
            bool ok=false;double acc=0;Quaternion goal;
            if(descend) goal=speedGoal(x,r,u,acc,ok);
            else {
                const double vsp=clamp(c_.vertical.height_p*(anchor-x.height_m),
                                      -c_.speed_vertical_limit,c_.speed_vertical_limit);
                acc=clamp(c_.vertical.vertical_speed_p*(vsp-x.vertical_speed_mps),
                          -c_.vertical.acceleration_limit_mps2,c_.vertical.acceleration_limit_mps2)-vertical_disturbance_;
                goal=equilibrium(x,u,r.yaw_rad,acc,ok);
            }
            if(!ok)return -1e6;
            const double angle=distance(command,goal);
            command=slerp(command,goal,angle>1e-12?std::min(1.,c_.vertical.attitude_rate_rad_s*dt/angle):1.);
            x.q_body_to_ned=slerp(x.q_body_to_ned,command,-std::expm1(-dt/c_.prediction_attitude_tau));
            const auto f=forces(c_.aero,x.q_body_to_ned,u,x.velocity_ned);
            for(int j=0;j<3;++j)x.velocity_ned[j]+=(f.total_ned[j]/c_.aero.mass+
                (j==2?c_.aero.gravity-vertical_disturbance_:horizontal_disturbance_[j]))*dt;
            x.vertical_speed_mps=-x.velocity_ned[2];
            x.height_m+=x.vertical_speed_mps*dt;
            if(std::abs(x.height_m-r.height_m)>=c_.speed_height_band ||
               std::abs(x.vertical_speed_mps)>c_.prediction_vertical_limit)return -1e6;
        }
        return x.velocity_ned[0]*std::cos(r.yaw_rad)+x.velocity_ned[1]*std::sin(r.yaw_rad);
    }
    Quaternion efficientGoal(const FlightState &s,const Request &r,double u,double &acc,bool &feasible) {
        if(!c_.efficiency_gate)return speedGoal(s,r,u,acc,feasible);
        if(s.time_s>=prediction_next_){
            const double hold=predictForward(s,r,u,false),dive=predictForward(s,r,u,true);
            predicted_gain_=(hold>-1e5&&dive>-1e5)?dive-hold:-1.;
            const bool allow=predicted_gain_>=(descent_allowed_?c_.minimum_gain_release_ratio:1.)*c_.minimum_gain_mps;
            if(descent_allowed_&&!allow)priority_height_=s.height_m;
            descent_allowed_=allow;prediction_next_=s.time_s+c_.prediction_period;
        }
        if(descent_allowed_)return speedGoal(s,r,u,acc,feasible);
        const double inner=c_.speed_height_band-c_.speed_height_margin;
        priority_height_=clamp(priority_height_,r.height_m-inner,r.height_m+inner);
        const double vsp=clamp(c_.vertical.height_p*(priority_height_-s.height_m),
                              -c_.speed_vertical_limit,c_.speed_vertical_limit);
        acc=clamp(c_.vertical.vertical_speed_p*(vsp-s.vertical_speed_mps),
                  -c_.vertical.acceleration_limit_mps2,c_.vertical.acceleration_limit_mps2)-vertical_disturbance_;
        return equilibrium(s,u,r.yaw_rad,acc,feasible);
    }
    Quaternion speedGoal(const FlightState &s,const Request &r,double u,double &acc,bool &feasible) const {
        // Maximize modelled forward acceleration at fixed collective, subject to
        // bounded vertical speed and a damped inner altitude corridor.
        const double inner=c_.speed_height_band-c_.speed_height_margin;
        const double lower=s.height_m-(r.height_m-inner);
        const double upper=(r.height_m+inner)-s.height_m;
        const double v=s.vertical_speed_mps;
        const double amin=std::max({-c_.vertical.acceleration_limit_mps2,
            (-c_.speed_vertical_limit-v)/c_.speed_response_time,
            -c_.speed_boundary_p*lower-c_.speed_boundary_d*v});
        const double amax=std::min({c_.vertical.acceleration_limit_mps2,
            (c_.speed_vertical_limit-v)/c_.speed_response_time,
            c_.speed_boundary_p*upper-c_.speed_boundary_d*v});
        feasible=false;double best=-1e30;Quaternion chosen=q_;
        if(amin>amax) return chosen;
        for(int i=0;i<=6;++i) {
            const double candidate=amin+(amax-amin)*i/6;
            bool ok=false;const auto q=equilibrium(s,u,r.yaw_rad,candidate-vertical_disturbance_,ok);
            if(!ok) continue;
            const auto f=forces(c_.aero,q,u,s.velocity_ned);
            const double forward=(f.total_ned[0]*std::cos(r.yaw_rad)+f.total_ned[1]*std::sin(r.yaw_rad))/c_.aero.mass;
            if(forward>best){best=forward;chosen=q;acc=candidate-vertical_disturbance_;feasible=true;}
        }
        return chosen;
    }
    Quaternion equilibrium(const FlightState &s,double u,double yaw,double acc,bool &feasible) const {
        // Scan avoids assuming monotone pitch response when aerodynamic lift is present.
        double previous=0,fp=acceleration(attitude(0,yaw),u,s.velocity_ned)-acc;
        double best=0,error=std::abs(fp),chosen=0,distance_best=1e9;feasible=false;
        const double current=std::asin(clamp(2*(q_[0]*q_[2]-q_[3]*q_[1]),-1.,1.));
        for(int i=1;i<=70;++i) {
            double pitch=-c_.vertical.tilt_max_rad*i/70, f=acceleration(attitude(pitch,yaw),u,s.velocity_ned)-acc;
            if(std::abs(f)<error){error=std::abs(f);best=pitch;}
            if(fp*f<=0) {
                double lo=previous,hi=pitch,fl=fp;
                for(int j=0;j<25;++j){double mid=(lo+hi)/2,fm=acceleration(attitude(mid,yaw),u,s.velocity_ned)-acc;
                  if(fl*fm<=0)hi=mid;else{lo=mid;fl=fm;}}
                const double root=(lo+hi)/2;
                if(std::abs(root-current)<distance_best){chosen=root;distance_best=std::abs(root-current);feasible=true;}
            }
            previous=pitch;fp=f;
        }
        return attitude(feasible?chosen:best,yaw);
    }
    static Quaternion preserveYaw(const Quaternion &tilted,double yaw) {
        const auto R=rotation(tilted);
        const double x=std::cos(yaw)*R[0][2]+std::sin(yaw)*R[1][2];
        const double y=-std::sin(yaw)*R[0][2]+std::cos(yaw)*R[1][2];
        const double roll=-std::asin(clamp(y,-1.,1.)),pitch=std::atan2(x,R[2][2]);
        const double cr=std::cos(roll/2),sr=std::sin(roll/2),cp=std::cos(pitch/2),sp=std::sin(pitch/2),cy=std::cos(yaw/2),sy=std::sin(yaw/2);
        return {cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy};
    }
    Quaternion recoveryGoal(const FlightState &s,double yaw,double acc,bool &feasible) const {
        const double speed=std::hypot(s.velocity_ned[0],s.velocity_ned[1]);
        const double heading=speed>c_.recovery_speed?std::atan2(s.velocity_ned[1],s.velocity_ned[0]):yaw;
        const double forward=s.velocity_ned[0]*std::cos(heading)+s.velocity_ned[1]*std::sin(heading);
        const double ref=recovery_velocity_[0]*std::cos(heading)+recovery_velocity_[1]*std::sin(heading);
        const double feedforward=recovery_feedforward_[0]*std::cos(heading)+
                                 recovery_feedforward_[1]*std::sin(heading);
        const double disturbance=horizontal_disturbance_[0]*std::cos(heading)+horizontal_disturbance_[1]*std::sin(heading);
        const double desired_acc=clamp(feedforward+c_.recovery_velocity_p*(ref-forward),
                                      -c_.recovery_acceleration_limit,c_.recovery_acceleration_limit);
        Vector3 goal_velocity=s.velocity_ned;
        if(c_.braking_coordination&&c_.braking_thrust_coordination) {
            // The attitude loop reaches its target after speed has already changed.
            // Preview air-relative force evaluation with model acceleration plus
            // the bounded horizontal residual; taper out before the stop.
            const double blend=clamp((speed-c_.braking_floor_release_speed)/
                (c_.braking_floor_full_speed-c_.braking_floor_release_speed),0.,1.);
            const double preview=c_.braking_velocity_preview*blend*blend*(3-2*blend);
            for(int i=0;i<2;++i)goal_velocity[i]+=preview*clamp(
                previous_acceleration_[i]+horizontal_disturbance_[i],
                -c_.recovery_acceleration_limit,c_.recovery_acceleration_limit);
        }
        auto eval=[&](double pitch,bool &feasible) {
            const auto q=attitude(pitch,heading);
            if(c_.braking_coordination&&distance(s.q_body_to_ned,preserveYaw(q,yaw))>c_.braking_tracking_hard) {
                feasible=false;return 1e6;
            }
            const double u=collective(q,goal_velocity,acc,feasible);
            if(c_.braking_coordination&&c_.braking_thrust_coordination) {
                // A vertical equilibrium that needs an unreachable collective cannot
                // be commanded immediately: motor/collective slew precedes pitch.
                const double reach=c_.recovery_thrust_slew*c_.braking_thrust_horizon;
                if(u<u_-reach||u>u_+reach){feasible=false;return 1e6;}
            }
            const auto f=forces(c_.aero,q,u,goal_velocity);
            return (f.total_ned[0]*std::cos(heading)+f.total_ned[1]*std::sin(heading))/c_.aero.mass+disturbance-desired_acc;
        };
        double best=std::asin(clamp(2*(s.q_body_to_ned[0]*s.q_body_to_ned[2]-s.q_body_to_ned[3]*s.q_body_to_ned[1]),-1.,1.)),error=1e9,chosen=0,distance_best=1e9;bool found=false;
        const auto scan=[&](int steps) {
            double previous=-c_.vertical.tilt_max_rad,fp=0;bool previous_ok=false;
            for(int i=0;i<=steps;++i) {
                const double pitch=-c_.vertical.tilt_max_rad+2*c_.vertical.tilt_max_rad*i/steps;
                bool ok=true;const double f=eval(pitch,ok);
                if(ok&&std::abs(f)<error){best=pitch;error=std::abs(f);}
                if(ok&&previous_ok&&fp*f<=0) {
                    double lo=previous,hi=pitch,fl=fp;bool bracket_ok=true;
                    for(int j=0;j<20;++j){
                        const double mid=(lo+hi)/2;bool possible=true;const double fm=eval(mid,possible);
                        if(!possible){bracket_ok=false;break;}
                        if(fl*fm<=0)hi=mid;else{lo=mid;fl=fm;}
                    }
                    const double root=(lo+hi)/2;
                    bool root_ok=true;const double residual=eval(root,root_ok);
                    const double dist=distance(q_,preserveYaw(attitude(root,heading),yaw));
                    if(bracket_ok&&root_ok&&std::abs(residual)<.01&&dist<distance_best){
                        chosen=root;distance_best=dist;found=true;
                    }
                }
                previous=pitch;fp=f;previous_ok=ok;
            }
        };
        scan(100);
        // Narrow feasible intervals at high speed can lie between coarse samples.
        // Refine only when the coarse search failed, keeping the normal path cheap.
        if(!found&&error>=.05) scan(400);
        feasible=found||error<.05;
        return preserveYaw(attitude(found?chosen:best,heading),yaw);
    }
    Quaternion tracking_previous_q_{1,0,0,0};
    double tracking_lag_=0,recovery_stop_time_=3;
    Vector3 recovery_velocity_{},recovery_feedforward_{};
    Vector3 previous_velocity_{},previous_acceleration_{},horizontal_disturbance_{};
    FlightConfig c_;Quaternion q_{1,0,0,0},entry_{1,0,0,0};
    double u_=0,last_=0,integral_=0,progress_=0,settled_=0,start_=0,recovery_start_=0,last_target_=0,last_yaw_=0;
    double handover_hover_=0;
    double previous_vup_=0,previous_vertical_acc_=0,vertical_disturbance_=0,recovery_height_target_=0,recovery_vertical_sp_=0;
    bool descent_allowed_=false;
    double priority_height_=0,prediction_next_=0,predicted_gain_=0;
    bool priority_active_=false;
    bool initialized_=false,seen_=false,recovering_=false,faulted_=false,holding_=false;
};
} // namespace thrust_altitude
