#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

// OFFLINE PROTOTYPE. No PX4 transport, arming, or flight-mode management.
// q: Hamilton [w,x,y,z], body FRD -> world NED. h and vertical velocity: UP positive.
namespace thrust_altitude {
constexpr double pi = 3.14159265358979323846;
using Quaternion = std::array<double, 4>;
using Vector3 = std::array<double, 3>;
inline double radians(double deg) { return deg * pi / 180.0; }
inline double clamp(double x, double lo, double hi) { return std::clamp(x, lo, hi); }
inline double approach(double x, double target, double step) {
    return x + clamp(target - x, -step, step);
}
inline double dot(const Quaternion &a, const Quaternion &b) {
    double d = 0.0;
    for (int i = 0; i < 4; ++i) { d += a[i] * b[i]; }
    return d;
}
inline Quaternion normalized(Quaternion q) {
    const double n = std::sqrt(dot(q, q));
    for (auto &v : q) { v /= n; }
    return q;
}
inline double distance(const Quaternion &a, const Quaternion &b) {
    return 2.0 * std::acos(clamp(std::abs(dot(a, b)), 0.0, 1.0));
}
inline Quaternion slerp(const Quaternion &a, Quaternion b, double fraction) {
    double d = dot(a, b);
    if (d < 0.0) { for (auto &v : b) { v = -v; } d = -d; }
    d = clamp(d, 0.0, 1.0);
    Quaternion q{};
    if (d > 0.9995) {
        for (int i = 0; i < 4; ++i) { q[i] = a[i] + fraction * (b[i] - a[i]); }
    } else {
        const double angle = std::acos(d);
        const double s0 = std::sin((1.0 - fraction) * angle) / std::sin(angle);
        const double s1 = std::sin(fraction * angle) / std::sin(angle);
        for (int i = 0; i < 4; ++i) { q[i] = s0 * a[i] + s1 * b[i]; }
    }
    return normalized(q);
}
inline Quaternion attitude(double pitch, double yaw) {
    const double cp = std::cos(pitch / 2.0), sp = std::sin(pitch / 2.0);
    const double cy = std::cos(yaw / 2.0), sy = std::sin(yaw / 2.0);
    return {cp * cy, -sp * sy, sp * cy, cp * sy}; // roll = 0
}
inline double verticalProjection(const Quaternion &q) {
    return 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]); // R_NED_from_FRD(2,2)
}

// ALL defaults are illustrative simulation values, not flight tuning.
struct Config {
    double gravity = 9.80665;
    double hover_thrust = 0.5;      // normalized collective required for level hover
    double thrust_min = 0.05;
    double thrust_max = 0.9;       // illustrative collective ceiling, not proven torque reserve
    double tilt_max_rad = radians(70.0);
    double measured_tilt_max_rad = radians(80.0);
    double attitude_rate_rad_s = radians(15.0);
    double thrust_slew_per_s = 0.10;
    double transition_duration_s = 10.0; // qualified progress time, not forced release
    double transition_timeout_s = 40.0;
    double settle_duration_s = 1.0;
    double progress_tracking_rad = radians(6.0);
    double progress_height_error_m = 1.0;
    double progress_vertical_speed_mps = 0.6;
    double settle_tracking_rad = radians(1.5);
    double settle_height_error_m = 0.25;
    double settle_vertical_speed_mps = 0.15;
    double settle_thrust_error = 0.015;
    double height_p = 0.7;
    double vertical_speed_p = 2.0;
    double vertical_speed_i = 0.15;
    double vertical_speed_limit_mps = 1.5;
    double acceleration_limit_mps2 = 2.5;
    double integral_limit_mps2 = 1.5;
    double max_sample_age_s = 0.10;
    double max_step_s = 0.05;
};

struct State {
    double time_s = 0.0;           // caller's monotonic clock
    double sample_time_s = 0.0;    // newest coherent state sample, SAME clock
    double height_m = 0.0;         // h = -local_position.z, fixed local reference
    double vertical_speed_mps = 0.0; // v_up = -local_position.vz
    Quaternion q_body_to_ned{1.0, 0.0, 0.0, 0.0};
    bool estimate_valid = true;
};
struct Request {
    Vector3 thrust_body{0.0, 0.0, -0.8}; // conventional copter: ONLY negative body Z
    double height_m = 0.0;
    double yaw_rad = 0.0;
};
enum class Phase { Uninitialized, Transition, Settling, Holding, Fault, Recovering };
enum class Error { None, Configuration, Input, ClockOrStaleState, AttitudeEnvelope, TransitionTimeout };
struct Output {
    bool valid = false; // false => do NOT publish; never interpreted as a zero-thrust command
    Phase phase = Phase::Uninitialized;
    Error error = Error::None;
    Quaternion q_d{};
    Vector3 thrust_body{};
    double vertical_speed_sp = 0.0;
    double acceleration_up_sp = 0.0;
    double vertical_thrust_needed = 0.0;
    double compensated_collective = 0.0;
    double transition_fraction = 0.0;
    bool angle_or_thrust_limited = false;
    bool progress_paused = false;
};

class Controller {
public:
    explicit Controller(Config config = {}) : c_(config) {}

    // Explicit initialization from the preceding controller's current collective.
    // Intended entry: already airborne, approximately steady, forward-flight branch.
    bool reset(const State &s, double initial_collective) {
        phase_ = Phase::Uninitialized;
        error_ = Error::None;
        if (!configValid()) { fault(Error::Configuration); return false; }
        if (!stateValid(s) || !std::isfinite(initial_collective)
            || initial_collective < c_.thrust_min || initial_collective > c_.thrust_max) {
            fault(Error::Input); return false;
        }
        q_cmd_ = normalized(s.q_body_to_ned);
        if (verticalProjection(q_cmd_) < std::cos(c_.tilt_max_rad)) {
            fault(Error::AttitudeEnvelope); return false;
        }
        u_cmd_ = initial_collective;
        last_time_ = s.time_s;
        integral_ = 0.0;
        request_seen_ = false;
        phase_ = Phase::Transition;
        return true;
    }

    Output step(const State &s, const Request &r) {
        if (phase_ == Phase::Fault || phase_ == Phase::Uninitialized) { return invalid(); }
        if (!requestValid(r) || !stateValid(s)) { fault(Error::Input); return invalid(); }
        const double dt = s.time_s - last_time_;
        if (!(dt > 0.0 && dt <= c_.max_step_s)) {
            fault(Error::ClockOrStaleState); return invalid();
        }
        last_time_ = s.time_s;
        const Quaternion actual_q = normalized(s.q_body_to_ned);
        const double cosine = verticalProjection(actual_q);
        if (cosine < std::cos(c_.measured_tilt_max_rad)) {
            fault(Error::AttitudeEnvelope); return invalid();
        }
        const double requested_u = -r.thrust_body[2];
        if (!request_seen_ || std::abs(requested_u - previous_requested_u_) > 1e-9
            || std::abs(std::remainder(r.yaw_rad - previous_yaw_, 2.0 * pi)) > 1e-9) {
            // A new collective or heading requires a fresh coordinated transition.
            entry_q_ = q_cmd_;
            transition_start_ = s.time_s;
            progress_s_ = 0.0;
            settled_s_ = 0.0;
            phase_ = Phase::Transition;
            previous_requested_u_ = requested_u;
            previous_yaw_ = r.yaw_rad;
            request_seen_ = true;
        }
        if (phase_ != Phase::Holding && s.time_s - transition_start_ > c_.transition_timeout_s) {
            fault(Error::TransitionTimeout); return invalid();
        }

        const double height_error = r.height_m - s.height_m;
        const double vz_sp = clamp(c_.height_p * height_error,
                                   -c_.vertical_speed_limit_mps, c_.vertical_speed_limit_mps);
        const double vz_error = vz_sp - s.vertical_speed_mps;
        const double raw_acc = c_.vertical_speed_p * vz_error + integral_;
        const double acc = clamp(raw_acc, -c_.acceleration_limit_mps2, c_.acceleration_limit_mps2);
        const double vertical_u = c_.hover_thrust * (1.0 + acc / c_.gravity);
        const double ratio = vertical_u / requested_u;
        const double bounded_ratio = clamp(ratio, std::cos(c_.tilt_max_rad), 1.0);
        const bool angle_limited = std::abs(ratio - bounded_ratio) > 1e-8;
        const Quaternion goal_q = attitude(-std::acos(bounded_ratio), r.yaw_rad);
        const double compensation = vertical_u / cosine; // ACTUAL attitude, includes roll

        const bool may_progress = distance(q_cmd_, actual_q) <= c_.progress_tracking_rad
            && std::abs(height_error) <= c_.progress_height_error_m
            && std::abs(s.vertical_speed_mps) <= c_.progress_vertical_speed_mps;
        if (phase_ == Phase::Transition && may_progress) {
            progress_s_ = std::min(c_.transition_duration_s, progress_s_ + dt);
        }
        const double fraction = clamp(progress_s_ / c_.transition_duration_s, 0.0, 1.0);
        const double smooth = fraction * fraction * fraction * (10.0 + fraction * (-15.0 + 6.0 * fraction));
        const Quaternion desired = phase_ == Phase::Transition ? slerp(entry_q_, goal_q, smooth) : goal_q;
        const double angle = distance(q_cmd_, desired);
        q_cmd_ = slerp(q_cmd_, desired, angle > 1e-12 ? std::min(1.0, c_.attitude_rate_rad_s * dt / angle) : 1.0);

        const bool entered_settling = phase_ == Phase::Transition && fraction >= 1.0;
        if (entered_settling) { phase_ = Phase::Settling; }
        if (phase_ == Phase::Settling) {
            const bool ready = !angle_limited
                && distance(goal_q, actual_q) <= c_.settle_tracking_rad
                && std::abs(height_error) <= c_.settle_height_error_m
                && std::abs(s.vertical_speed_mps) <= c_.settle_vertical_speed_mps
                && std::abs(compensation - requested_u) <= c_.settle_thrust_error
                && std::abs(u_cmd_ - requested_u) <= c_.settle_thrust_error;
            // Do not count the last ramp interval again as a settled interval.
            settled_s_ = ready && !entered_settling ? settled_s_ + dt : 0.0;
            if (settled_s_ >= c_.settle_duration_s) { phase_ = Phase::Holding; }
        }

        const double raw_u = phase_ == Phase::Holding ? requested_u : compensation;
        const double bounded_u = clamp(raw_u, c_.thrust_min, c_.thrust_max);
        u_cmd_ = approach(u_cmd_, bounded_u, c_.thrust_slew_per_s * dt);
        const bool u_limited = std::abs(raw_u - u_cmd_) > 1e-8;
        // Conditional integral: do not integrate into acceleration, tilt, or transition-thrust limits.
        const bool pushing_acc_limit = (raw_acc - acc) * vz_error > 0.0;
        const bool pushing_angle_limit = (ratio - bounded_ratio) * vz_error > 0.0;
        const bool pushing_thrust_limit = phase_ != Phase::Holding && u_limited
            && (vertical_u - u_cmd_ * cosine) * vz_error > 0.0;
        if (!pushing_acc_limit && !pushing_angle_limit && !pushing_thrust_limit) {
            integral_ = clamp(integral_ + c_.vertical_speed_i * vz_error * dt,
                              -c_.integral_limit_mps2, c_.integral_limit_mps2);
        }

        Output out;
        out.valid = true;
        out.phase = phase_;
        out.q_d = q_cmd_;
        out.thrust_body = {0.0, 0.0, -u_cmd_};
        out.vertical_speed_sp = vz_sp;
        out.acceleration_up_sp = acc;
        out.vertical_thrust_needed = vertical_u;
        out.compensated_collective = compensation;
        out.transition_fraction = fraction;
        out.angle_or_thrust_limited = angle_limited || u_limited;
        out.progress_paused = phase_ == Phase::Transition && !may_progress;
        return out;
    }

private:
    bool configValid() const {
        const double values[] = {c_.gravity, c_.hover_thrust, c_.thrust_min, c_.thrust_max,
            c_.tilt_max_rad, c_.measured_tilt_max_rad, c_.attitude_rate_rad_s, c_.thrust_slew_per_s,
            c_.transition_duration_s, c_.transition_timeout_s, c_.settle_duration_s,
            c_.progress_tracking_rad, c_.progress_height_error_m, c_.progress_vertical_speed_mps,
            c_.settle_tracking_rad, c_.settle_height_error_m, c_.settle_vertical_speed_mps,
            c_.settle_thrust_error, c_.height_p, c_.vertical_speed_p,
            c_.vertical_speed_limit_mps, c_.acceleration_limit_mps2, c_.integral_limit_mps2,
            c_.max_sample_age_s, c_.max_step_s};
        for (double x : values) { if (!std::isfinite(x) || x <= 0.0) { return false; } }
        return std::isfinite(c_.vertical_speed_i) && c_.vertical_speed_i >= 0.0
            && c_.thrust_min < c_.hover_thrust && c_.hover_thrust < c_.thrust_max && c_.thrust_max <= 1.0
            && c_.tilt_max_rad < c_.measured_tilt_max_rad && c_.measured_tilt_max_rad < radians(85.0)
            && c_.acceleration_limit_mps2 < c_.gravity
            && c_.transition_timeout_s > c_.transition_duration_s + c_.settle_duration_s;
    }
    bool stateValid(const State &s) const {
        if (!s.estimate_valid || !std::isfinite(s.time_s) || !std::isfinite(s.sample_time_s)
            || !std::isfinite(s.height_m) || !std::isfinite(s.vertical_speed_mps)
            || s.sample_time_s > s.time_s || s.time_s - s.sample_time_s > c_.max_sample_age_s) { return false; }
        for (double v : s.q_body_to_ned) { if (!std::isfinite(v)) { return false; } }
        return std::abs(dot(s.q_body_to_ned, s.q_body_to_ned) - 1.0) <= 0.02;
    }
    bool requestValid(const Request &r) const {
        return std::isfinite(r.thrust_body[0]) && std::isfinite(r.thrust_body[1])
            && std::isfinite(r.thrust_body[2]) && std::isfinite(r.height_m) && std::isfinite(r.yaw_rad)
            && r.thrust_body[0] == 0.0 && r.thrust_body[1] == 0.0
            && -r.thrust_body[2] >= c_.thrust_min && -r.thrust_body[2] <= c_.thrust_max;
    }
    void fault(Error error) { phase_ = Phase::Fault; error_ = error; }
    Output invalid() const {
        Output out;
        out.phase = phase_; out.error = error_;
        out.q_d.fill(std::numeric_limits<double>::quiet_NaN());
        out.thrust_body.fill(std::numeric_limits<double>::quiet_NaN());
        return out;
    }
    Config c_;
    Phase phase_ = Phase::Uninitialized;
    Error error_ = Error::None;
    Quaternion q_cmd_{1.0, 0.0, 0.0, 0.0}, entry_q_{1.0, 0.0, 0.0, 0.0};
    double u_cmd_ = 0.0, last_time_ = 0.0, integral_ = 0.0;
    double transition_start_ = 0.0, progress_s_ = 0.0, settled_s_ = 0.0;
    double previous_requested_u_ = 0.0, previous_yaw_ = 0.0;
    bool request_seen_ = false;
};
} // namespace thrust_altitude
