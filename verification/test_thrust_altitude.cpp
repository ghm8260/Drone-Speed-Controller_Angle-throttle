#include "../controller/thrust_altitude_controller.hpp"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <string>

using namespace thrust_altitude;
static void require(bool condition, const char *message) {
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}

struct Simulation {
    double attitude_tau_s = 0.25;
    double motor_tau_s = 0.08;
    double actual_hover = 0.5;
    double duration_s = 45.0;
    double initial_pitch_deg = 0.0;
    double yaw_deg = 0.0;
    double target_collective = 0.8;
    bool freeze_attitude = false;
    bool height_step = false;
    bool thrust_step_down = false;
};
struct Metrics {
    double max_height_error = 0.0;
    double max_vertical_speed = 0.0;
    double first_hold_time = -1.0;
    double last_transition_time = -1.0;
    double final_height_error = 0.0;
    double final_collective = 0.0;
    Phase final_phase = Phase::Uninitialized;
    Error final_error = Error::None;
};

static Metrics simulate(const std::string &name, const Config &c, const Simulation &sim) {
    Controller ctrl(c);
    State state;
    Request req;
    state.q_body_to_ned = attitude(radians(sim.initial_pitch_deg), radians(sim.yaw_deg));
    req.yaw_rad = radians(sim.yaw_deg);
    req.thrust_body[2] = -sim.target_collective;
    double motor = sim.actual_hover / verticalProjection(state.q_body_to_ned);
    require(ctrl.reset(state, motor), "simulation reset");
    Quaternion previous_q = state.q_body_to_ned;
    double previous_u = motor;
    Phase previous_phase = Phase::Transition;
    Metrics m;
    std::ofstream csv(name + ".csv");
    std::ofstream replay(name + "_replay.csv");
    replay << std::setprecision(17);
    replay << "time,sample_time,h,v_up,qw,qx,qy,qz,estimate_valid,req_tx,req_ty,req_tz,h_sp,yaw_sp,valid,phase,error,out_qw,out_qx,out_qy,out_qz,out_tx,out_ty,out_tz,v_sp,a_sp,u_vertical,u_comp,fraction,limited,paused\n";
    std::ofstream metadata(name + "_config.csv");
    metadata << std::setprecision(17) << "name,value\n";
#define EXPORT_CONFIG(field) metadata << #field << ',' << c.field << '\n'
    EXPORT_CONFIG(gravity); EXPORT_CONFIG(hover_thrust); EXPORT_CONFIG(thrust_min); EXPORT_CONFIG(thrust_max);
    EXPORT_CONFIG(tilt_max_rad); EXPORT_CONFIG(measured_tilt_max_rad); EXPORT_CONFIG(attitude_rate_rad_s);
    EXPORT_CONFIG(thrust_slew_per_s); EXPORT_CONFIG(transition_duration_s); EXPORT_CONFIG(transition_timeout_s);
    EXPORT_CONFIG(settle_duration_s); EXPORT_CONFIG(progress_tracking_rad); EXPORT_CONFIG(progress_height_error_m);
    EXPORT_CONFIG(progress_vertical_speed_mps); EXPORT_CONFIG(settle_tracking_rad); EXPORT_CONFIG(settle_height_error_m);
    EXPORT_CONFIG(settle_vertical_speed_mps); EXPORT_CONFIG(settle_thrust_error); EXPORT_CONFIG(height_p);
    EXPORT_CONFIG(vertical_speed_p); EXPORT_CONFIG(vertical_speed_i); EXPORT_CONFIG(vertical_speed_limit_mps);
    EXPORT_CONFIG(acceleration_limit_mps2); EXPORT_CONFIG(integral_limit_mps2); EXPORT_CONFIG(max_sample_age_s); EXPORT_CONFIG(max_step_s);
#undef EXPORT_CONFIG
    metadata << "initial_collective," << motor << '\n';
    for (int j = 0; j < 4; ++j) { metadata << "initial_q" << j << ',' << state.q_body_to_ned[j] << '\n'; }
    require(csv.good(), "trace file opens");
    csv << "time_s,height_m,target_height_m,vertical_speed_mps,tilt_deg,command_tilt_deg,requested_collective,command_collective,actual_collective,phase,progress,limited\n";
    constexpr double dt = 0.01;
    for (int i = 1; i <= static_cast<int>(sim.duration_s / dt); ++i) {
        state.time_s = state.sample_time_s = i * dt;
        if (sim.height_step && state.time_s >= 20.0) { req.height_m = 1.0; }
        if (sim.thrust_step_down && state.time_s >= 25.0) { req.thrust_body[2] = -0.65; }
        const auto out = ctrl.step(state, req);
        replay << state.time_s << ',' << state.sample_time_s << ',' << state.height_m << ',' << state.vertical_speed_mps;
        for (double x : state.q_body_to_ned) { replay << ',' << x; }
        replay << ',' << state.estimate_valid;
        for (double x : req.thrust_body) { replay << ',' << x; }
        replay << ',' << req.height_m << ',' << req.yaw_rad << ',' << out.valid << ',' << static_cast<int>(out.phase) << ',' << static_cast<int>(out.error);
        for (double x : out.q_d) { replay << ',' << x; }
        for (double x : out.thrust_body) { replay << ',' << x; }
        replay << ',' << out.vertical_speed_sp << ',' << out.acceleration_up_sp << ',' << out.vertical_thrust_needed
               << ',' << out.compensated_collective << ',' << out.transition_fraction << ',' << out.angle_or_thrust_limited << ',' << out.progress_paused << '\n';
        if (!out.valid) { m.final_phase = out.phase; m.final_error = out.error; break; }
        const double u = -out.thrust_body[2];
        require(std::abs(dot(out.q_d, out.q_d) - 1.0) < 1e-10, "unit quaternion");
        require(distance(previous_q, out.q_d) <= c.attitude_rate_rad_s * dt + 1e-7, "attitude slew bound");
        require(std::abs(previous_u - u) <= c.thrust_slew_per_s * dt + 1e-10, "thrust slew bound");
        require(u >= c.thrust_min - 1e-10 && u <= c.thrust_max + 1e-10, "collective bounds");
        require(verticalProjection(out.q_d) >= std::cos(c.tilt_max_rad) - 1e-8, "command tilt bound");
        if (out.phase == Phase::Holding && m.first_hold_time < 0.0) { m.first_hold_time = state.time_s; }
        if (previous_phase == Phase::Holding && out.phase == Phase::Transition) { m.last_transition_time = state.time_s; }
        if (out.phase == Phase::Holding) { require(std::abs(u + req.thrust_body[2]) <= c.settle_thrust_error + 1e-8, "holding requested collective"); }
        if (!sim.freeze_attitude) {
            state.q_body_to_ned = slerp(state.q_body_to_ned, out.q_d, 1.0 - std::exp(-dt / sim.attitude_tau_s));
        }
        motor += (u - motor) * (1.0 - std::exp(-dt / sim.motor_tau_s));
        const double acc_up = c.gravity * (motor * verticalProjection(state.q_body_to_ned) / sim.actual_hover - 1.0);
        state.vertical_speed_mps += acc_up * dt;
        state.height_m += state.vertical_speed_mps * dt;
        const double error = req.height_m - state.height_m;
        m.max_height_error = std::max(m.max_height_error, std::abs(error));
        m.max_vertical_speed = std::max(m.max_vertical_speed, std::abs(state.vertical_speed_mps));
        m.final_height_error = error;
        m.final_collective = u;
        m.final_phase = out.phase;
        csv << state.time_s << ',' << state.height_m << ',' << req.height_m << ',' << state.vertical_speed_mps
            << ',' << std::acos(clamp(verticalProjection(state.q_body_to_ned), -1.0, 1.0)) * 180.0 / pi
            << ',' << std::acos(clamp(verticalProjection(out.q_d), -1.0, 1.0)) * 180.0 / pi
            << ',' << -req.thrust_body[2] << ',' << u << ',' << motor << ',' << static_cast<int>(out.phase)
            << ',' << out.transition_fraction << ',' << out.angle_or_thrust_limited << '\n';
        previous_q = out.q_d;
        previous_u = u;
        previous_phase = out.phase;
    }
    std::cout << name << ',' << m.max_height_error << ',' << m.max_vertical_speed << ',' << m.first_hold_time
              << ',' << m.final_height_error << ',' << m.final_collective << ',' << static_cast<int>(m.final_phase) << '\n';
    return m;
}

static void invalidInputChecks() {
    const Config c;
    State state;
    Request request;
    Controller uninitialized(c);
    require(!uninitialized.step(state, request).valid, "explicit initialization required");
    for (int test = 0; test < 11; ++test) {
        Controller ctrl(c);
        state = State{}; request = Request{};
        require(ctrl.reset(state, c.hover_thrust), "validation reset");
        state.time_s = state.sample_time_s = 0.01;
        switch (test) {
        case 0: state.sample_time_s = -1.0; break;
        case 1: state.sample_time_s = 1.0; break;
        case 2: state.q_body_to_ned = {0.0, 0.0, 0.0, 0.0}; break;
        case 3: state.height_m = std::numeric_limits<double>::quiet_NaN(); break;
        case 4: request.thrust_body[0] = 0.1; break;
        case 5: request.thrust_body[2] = 0.8; break;
        case 6: state.time_s = state.sample_time_s = 1.0; break;
        case 7: state.q_body_to_ned = attitude(-radians(89.0), 0.0); break;
        case 8: state.estimate_valid = false; break;
        case 9: state.time_s = state.sample_time_s = 0.0; break;
        case 10: request.thrust_body[2] = -1.1; break;
        }
        auto bad = ctrl.step(state, request);
        require(!bad.valid && bad.phase == Phase::Fault && std::isnan(bad.thrust_body[2]), "invalid input fails closed without zero command");
        state = State{}; state.time_s = state.sample_time_s = 0.02;
        require(!ctrl.step(state, Request{}).valid, "fault is latched until explicit reset");
    }
    Config invalid;
    invalid.hover_thrust = 0.0;
    Controller bad_config(invalid);
    require(!bad_config.reset(State{}, 0.5), "invalid config rejected");
    Controller entry_limit;
    State tilted;
    tilted.q_body_to_ned = attitude(-radians(75.0), 0.0);
    require(!entry_limit.reset(tilted, 0.8), "entry outside command tilt envelope rejected");
    std::cout << "input_validation,14_checks,PASS\n";
}

int main() {
    invalidInputChecks();
    const auto q = attitude(-radians(60.0), 0.0);
    const double ned_force_x = -0.8 * 2.0 * (q[1] * q[3] + q[0] * q[2]);
    require(ned_force_x > 0.0 && std::abs(verticalProjection(q) - 0.5) < 1e-12, "negative pitch produces forward force in NED");
    Config c;
    std::cout << "scenario,max_height_error_m,max_vertical_speed_mps,first_hold_s,final_height_error_m,final_collective,final_phase\n";
    auto nominal = simulate("nominal", c, Simulation{});
    require(nominal.final_phase == Phase::Holding && nominal.first_hold_time >= 11.0, "nominal reaches qualified hold after ramp and dwell");
    require(nominal.max_height_error < 0.25 && std::abs(nominal.final_height_error) < 0.05, "nominal altitude bounded");

    Simulation lag;
    lag.attitude_tau_s = 1.0;
    auto delayed = simulate("attitude_lag", c, lag);
    require(delayed.final_phase == Phase::Holding && delayed.first_hold_time > nominal.first_hold_time, "lag delays release");
    require(delayed.max_height_error < 0.3, "measured-attitude compensation under lag");

    Simulation frozen;
    frozen.freeze_attitude = true;
    auto stalled = simulate("frozen_attitude", c, frozen);
    require(stalled.first_hold_time < 0.0 && stalled.final_phase == Phase::Fault
        && stalled.final_error == Error::TransitionTimeout, "ten seconds alone never releases fixed thrust");
    require(stalled.max_height_error < 0.01 && stalled.final_collective < 0.51, "unresponsive attitude never receives high collective");

    Simulation step;
    step.height_step = true;
    auto altitude = simulate("height_step", c, step);
    require(altitude.final_phase == Phase::Holding && std::abs(altitude.final_height_error) < 0.15, "altitude step controlled by pitch at fixed collective");
    require(std::abs(altitude.final_collective - 0.8) < 1e-8, "height step retains fixed collective");

    Simulation decrease;
    decrease.thrust_step_down = true;
    auto lowered = simulate("collective_decrease", c, decrease);
    require(lowered.last_transition_time >= 25.0 && lowered.final_phase == Phase::Holding,
            "lower collective re-enters coordinated transition");
    require(lowered.max_height_error < 0.3 && std::abs(lowered.final_collective - 0.65) < 1e-8, "coordinated reduction settles");

    Simulation mismatch;
    mismatch.actual_hover = 0.52;
    auto uncertain = simulate("hover_model_mismatch", c, mismatch);
    require(uncertain.final_phase == Phase::Holding && std::abs(uncertain.final_height_error) < 0.15, "small hover-model mismatch rejected by feedback");

    Config angle_limited = c;
    angle_limited.tilt_max_rad = radians(20.0);
    auto impossible = simulate("infeasible_tilt_limit", angle_limited, Simulation{});
    require(impossible.first_hold_time < 0.0 && impossible.final_phase == Phase::Fault,
            "infeasible fixed-thrust altitude condition does not release");

    Simulation too_low;
    too_low.target_collective = 0.3;
    auto insufficient = simulate("insufficient_collective", c, too_low);
    require(insufficient.first_hold_time < 0.0 && insufficient.final_phase == Phase::Fault,
            "below-hover collective never qualified as level flight");

    Simulation already_tilted;
    already_tilted.initial_pitch_deg = -30.0;
    already_tilted.yaw_deg = 90.0;
    auto entry = simulate("tilted_entry_east", c, already_tilted);
    require(entry.final_phase == Phase::Holding && entry.max_height_error < 0.25,
            "tilted entry preserves slew limits and non-north heading");

    std::cout << "ALL TESTS PASSED\n";
}
