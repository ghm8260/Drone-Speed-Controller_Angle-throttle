// Offline call-level probe of the existing PX4 PositionControl sources.
// No vehicle connection, physics simulation, parameter upload, or flight.
#include <PositionControl.hpp>
#include <cmath>
#include <cstdio>

struct Case {
    const char *name;
    float vx, vy, limit, tilt_deg, expected_speed, expected_tilt;
    bool altitude_position;
};

int main()
{
    constexpr float rad = 0.017453292519943295f;
    const Case cases[] = {
        {"velocity_limit_12", 100, 0, 12, 45, 12, 45, false},
        {"velocity_limit_35", 100, 0, 35, 45, 35, 45, false},
        {"velocity_limit_120", 100, 0, 120, 45, 100, 45, false},
        {"diagonal_norm_limit", 100, 100, 100, 45, 100, 45, false},
        {"xy_velocity_z_position", 100, 0, 120, 45, 100, 45, true},
        {"thrust_budget_after_tilt_80", 100, 0, 120, 80, 100, 60, true},
    };
    int failures = 0;
    std::puts("case,request_vx,request_vy,configured_limit,tilt_limit_deg,output_vx,output_vy,output_speed,output_tilt_deg,thrust_norm,thrust_z,result");
    for (const auto &c : cases) {
        PositionControl control;
        control.setPositionGains(matrix::Vector3f(0.95f, 0.95f, 1.f));
        control.setVelocityGains(matrix::Vector3f(1.8f, 1.8f, 4.f),
                                matrix::Vector3f(0.4f, 0.4f, 2.f),
                                matrix::Vector3f(0.2f, 0.2f, 0.f));
        control.setVelocityLimits(c.limit, 3.f, 1.5f);
        control.setThrustLimits(0.12f, 1.f);
        control.setHorizontalThrustMargin(0.3f);
        control.setHoverThrust(0.5f);
        control.setTiltLimit(c.tilt_deg * rad);
        PositionControlStates state{};
        state.position = matrix::Vector3f(0.f, 0.f, 0.f);
        state.velocity = matrix::Vector3f(0.f, 0.f, 0.f);
        state.acceleration = matrix::Vector3f(0.f, 0.f, 0.f);
        state.yaw = 0.f;
        control.setState(state);
        auto setpoint = PositionControl::empty_trajectory_setpoint;
        setpoint.velocity[0] = c.vx;
        setpoint.velocity[1] = c.vy;
        if (c.altitude_position) { setpoint.position[2] = 0.f; }
        else { setpoint.velocity[2] = 0.f; }
        setpoint.yaw = 0.f;
        control.setInputSetpoint(setpoint);
        const bool valid = control.update(0.004f);
        vehicle_local_position_setpoint_s output{};
        control.getLocalPositionSetpoint(output);
        const float speed = std::hypot(output.vx, output.vy);
        const float horizontal_thrust = std::hypot(output.thrust[0], output.thrust[1]);
        const float tilt = std::atan2(horizontal_thrust, -output.thrust[2]) / rad;
        const float thrust_norm = std::hypot(horizontal_thrust, output.thrust[2]);
        const bool ok = valid && std::abs(speed - c.expected_speed) < 0.001f
            && std::abs(tilt - c.expected_tilt) < 0.01f
            && thrust_norm <= 1.00001f && std::abs(output.thrust[2] + 0.5f) < 0.0001f;
        std::printf("%s,%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n",
            c.name, c.vx, c.vy, c.limit, c.tilt_deg, output.vx, output.vy,
            speed, tilt, thrust_norm, output.thrust[2], ok ? "PASS" : "FAIL");
        failures += !ok;
    }
    return failures ? 1 : 0;
}
