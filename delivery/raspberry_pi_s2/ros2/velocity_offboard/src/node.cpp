#include "aero_thrust_altitude_controller.hpp"
#include "hover_capture.hpp"
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/control_allocator_status.hpp>
#include <px4_msgs/msg/input_rc.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <memory>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace ta = thrust_altitude;
namespace pm = px4_msgs::msg;
using Clock = std::chrono::steady_clock;
static double steady() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
template<class M> std::string topic(const std::string &base) {
    if constexpr (M::MESSAGE_VERSION > 0) { return base + "_v" + std::to_string(M::MESSAGE_VERSION); }
    return base;
}

// Attitude Offboard adapter. RC entry or explicit service entry; never arms/takes off.
class Node : public rclcpp::Node {
public:
    Node() : rclcpp::Node("velocity_offboard") {
        ta::Config c;
#define PARAM(name) c.name = number(#name, c.name)
        PARAM(gravity); PARAM(hover_thrust); PARAM(thrust_min); PARAM(thrust_max);
        PARAM(thrust_slew_per_s); PARAM(transition_duration_s); PARAM(transition_timeout_s);
        PARAM(settle_duration_s); PARAM(progress_height_error_m); PARAM(progress_vertical_speed_mps);
        PARAM(settle_height_error_m); PARAM(settle_vertical_speed_mps); PARAM(settle_thrust_error);
        PARAM(height_p); PARAM(vertical_speed_p); PARAM(vertical_speed_i);
        PARAM(vertical_speed_limit_mps); PARAM(acceleration_limit_mps2); PARAM(integral_limit_mps2);
        PARAM(max_sample_age_s); PARAM(max_step_s);
#undef PARAM
        c.tilt_max_rad = ta::radians(number("tilt_max_deg", 70));
        c.measured_tilt_max_rad = ta::radians(number("measured_tilt_max_deg", 80));
        c.attitude_rate_rad_s = ta::radians(number("attitude_rate_deg_s", 15));
        c.progress_tracking_rad = ta::radians(number("progress_tracking_deg", 6));
        c.settle_tracking_rad = ta::radians(number("settle_tracking_deg", 1.5));
        ta::FlightConfig fc; fc.vertical=c;
        fc.coordinated_transition=parameter<bool>("coordinated_transition_enabled",false);
        fc.vertical_dob=parameter<bool>("vertical_dob_enabled",false);
        fc.coordination_preview=number("coordination_preview_s",.04);
        fc.coordination_horizon=number("coordination_horizon_s",.2);
        fc.coordination_height_guard=number("coordination_height_guard_m",.5);
        fc.coordination_vup_guard=number("coordination_vertical_guard_mps",.5);
        fc.coordination_attitude_tau_min=number("coordination_attitude_tau_min_s",.1);
        fc.vertical_dob_tau=number("vertical_dob_tau_s",.7);
        fc.vertical_dob_motor_tau=number("vertical_dob_motor_tau_s",.025);
        fc.vertical_integral_leak_tau=number("vertical_integral_leak_tau_s",5);
        fc.braking_coordination=parameter<bool>("braking_coordination_enabled",true);
        fc.braking_thrust_coordination=parameter<bool>("braking_thrust_coordination_enabled",true);
        fc.braking_thrust_horizon=number("braking_thrust_horizon_s",.2);
        fc.braking_velocity_preview=number("braking_velocity_preview_s",.2);
        fc.braking_floor_collective=number("braking_floor_collective",.25);
        fc.braking_floor_full_speed=number("braking_floor_full_speed_mps",60);
        fc.braking_floor_release_speed=number("braking_floor_release_speed_mps",15);
        fc.braking_motor_margin=number("braking_motor_margin",.08);
        fc.braking_motor_preview=number("braking_motor_preview_s",.15);
        fc.braking_floor_release_rate=number("braking_floor_release_per_s",.1);
        fc.braking_tracking_soft=ta::radians(number("braking_tracking_soft_deg",6));
        fc.braking_tracking_hard=ta::radians(number("braking_tracking_hard_deg",15));
        fc.braking_rate_soft=ta::radians(number("braking_rate_soft_deg_s",60));
        fc.braking_rate_hard=ta::radians(number("braking_rate_hard_deg_s",120));
        fc.aero.hover=c.hover_thrust; fc.aero.gravity=c.gravity;
        fc.aero.mass=number("aero_mass_kg",5);
        fc.aero.scheduler_gravity=number("aero_scheduler_gravity",9.81);
        fc.aero.density=number("aero_air_density",1.21);
        fc.aero.cda_xy=number("aero_cda_xy",.19);fc.aero.cda_z=number("aero_cda_z",.0215);
        fc.aero.rotor_drag=number("aero_rotor_drag",8.06428e-5);
        fc.aero.perpendicular_force_scale=number("aero_perpendicular_force_scale",.25);
        if(fc.aero.perpendicular_force_scale!=.25) throw std::runtime_error("support25 controller requires aero_perpendicular_force_scale=0.25");
        fc.aero.motor_constant=number("aero_motor_constant",.00001781);
        thrust_effectiveness_=number("thrust_effectiveness_scale",1.0);
        if(thrust_effectiveness_<.5||thrust_effectiveness_>1.5) throw std::runtime_error("thrust_effectiveness_scale must be in [0.5, 1.5]");
        fc.aero.thrust_effectiveness=thrust_effectiveness_;
        fc.aero.prop_diameter=number("aero_prop_diameter",.23);fc.aero.max_omega=number("aero_max_omega",1915.85);
        fc.aero.wind_ned={number("wind_north_mps",0),number("wind_east_mps",0),number("wind_down_mps",0)};
        fc.recovery_thrust_slew=number("recovery_thrust_slew_per_s",.6);
        fc.recovery_attitude_rate=ta::radians(number("recovery_attitude_rate_deg_s",60));
        fc.recovery_tracking_time=number("recovery_tracking_time_s",.35);
        fc.recovery_lead_max=number("recovery_lead_max",2);
        fc.recovery_deceleration=number("recovery_deceleration_mps2",2);
        fc.recovery_acceleration_limit=number("recovery_acceleration_limit_mps2",4);
        fc.recovery_velocity_p=number("recovery_velocity_p",.6);
        fc.recovery_timeout=number("recovery_timeout_s",45);
        fc.recovery_speed=number("recovery_speed_mps",.5);
        fc.recovery_vup=number("recovery_vertical_speed_mps",.2);
        fc.recovery_height=number("recovery_height_error_m",.3);
        fc.recovery_tilt=ta::radians(number("recovery_tilt_deg",5));
        fc.recovery_dwell=number("recovery_dwell_s",2);
        fc.recovery_stop_time=number("recovery_stop_time_s",3);
        fc.horizontal_disturbance_tau=number("horizontal_disturbance_tau_s",.7);
        fc.horizontal_disturbance_limit=number("horizontal_disturbance_limit_mps2",6);
        fc.speed_priority=parameter<bool>("speed_priority_enabled",false);
        fc.speed_height_band=number("recovery_height_trigger_m",10);
        fc.speed_height_margin=number("speed_height_margin_m",2);
        fc.speed_vertical_limit=number("speed_vertical_limit_mps",.7);
        fc.efficiency_gate=parameter<bool>("speed_efficiency_gate",true);
        fc.prediction_horizon=number("speed_prediction_horizon_s",3);
        fc.minimum_gain_mps=number("speed_minimum_gain_kmh",1)/3.6;
        fc.forward_distance_limit=number("forward_distance_limit_m",2000);
        fc.planned_brake_distance=number("planned_brake_distance_m",1500);
        fc.distance_braking_deceleration=number("distance_braking_deceleration_mps2",1.5);
        fc.distance_response_time=number("distance_response_time_s",2);
        fc.distance_margin=number("distance_margin_m",50);
        fc.speed_response_time=number("speed_response_time_s",1.5);
        fc.speed_boundary_p=number("speed_boundary_p",0.4);
        fc.speed_boundary_d=number("speed_boundary_d",1.2);
        fc.speed_recovery_acceleration=number("speed_recovery_acceleration_mps2",0.5);
        fc.speed_recovery_delay=number("speed_recovery_delay_s",2.0);
        fc.prediction_period=number("speed_prediction_period_s",0.2);
        fc.vertical_disturbance_limit=number("vertical_disturbance_limit_mps2",1.5);
        fc.recovery_height_slew=number("recovery_height_slew_mps",0.4);
        fc.recovery_vertical_slew=number("recovery_vertical_slew_mps2",0.5);
        fc.recovery_thrust_tolerance=number("recovery_thrust_tolerance",0.025);
        fc.prediction_step=number("speed_prediction_step_s",0.1);
        fc.prediction_attitude_tau=number("speed_prediction_attitude_tau_s",0.5);
        fc.prediction_vertical_limit=number("speed_prediction_vertical_limit_mps",1.0);
        fc.minimum_gain_release_ratio=number("speed_gain_release_ratio",0.5);
        fc.distance_tracking_guard=parameter<bool>("distance_tracking_guard",false);
        fc.distance_nominal_tracking_lag=number("distance_nominal_tracking_lag_s",.5);
        fc.distance_tracking_lag_gain=number("distance_tracking_lag_gain",4);
        fc.distance_tracking_rate_min=ta::radians(number("distance_tracking_rate_min_deg_s",2));
        fc.distance_tracking_error_min=ta::radians(number("distance_tracking_error_min_deg",.5));
        fc.distance_tracking_lag_cap=number("distance_tracking_lag_cap_s",2.5);
        fc.recovery_stop_time_lag_gain=number("recovery_stop_time_lag_gain",4);
        actuator_feedback_required_=fc.braking_coordination;
        actuator_timeout_=number("actuator_feedback_timeout_s",.15);
        forward_limit_=fc.forward_distance_limit;
        planned_brake_distance_=fc.planned_brake_distance;
        controller_ = std::make_unique<ta::AeroController>(fc);
        request_.height_m = number("target_height_m", 20);
        request_.thrust_body = {0,0,-number("target_collective", .25)};
        request_.yaw_rad = ta::radians(number("target_yaw_deg", 0));
        capture_height_=parameter<bool>("capture_height_on_start",true);
        capture_yaw_ = parameter<bool>("capture_yaw_on_start", true);
        initial_u_ = number("initial_collective", .188);
        capture_hover_=parameter<bool>("capture_hover_collective",true);
        hover_capture_.duration=number("hover_capture_duration_s",2);
        hover_capture_.timeout=number("hover_capture_timeout_s",.3);
        hover_capture_.spread=number("hover_capture_max_spread",.02);
        hover_capture_.minimum=c.thrust_min;hover_capture_.maximum=c.thrust_max;
        captured_hover_=fc.aero.hover*fc.aero.gravity/(fc.aero.scheduler_gravity*thrust_effectiveness_);
        timeout_ = number("feedback_timeout_s", .3);
        if(hover_capture_.duration<1||hover_capture_.timeout<=0||hover_capture_.timeout>timeout_||
           hover_capture_.spread<=0||hover_capture_.spread>.1) throw std::runtime_error("Invalid hover capture settings");
        // LandDetector publishes on changes or at 1 Hz; DDS rate_limit is only a ceiling.
        land_timeout_ = number("land_feedback_timeout_s", 1.5);
        height_limit_ = number("maximum_height_error_m", 3);
        vertical_limit_ = number("maximum_vertical_speed_mps", 3);
        duration_ = number("trial_duration_s", 30);
        soft_height_=fc.speed_height_band;
        soft_vertical_=number("recovery_vertical_trigger_mps",1.0);
        entry_h_ = number("initial_height_error_m", .5);
        entry_v_ = number("initial_speed_mps", .5);
        entry_tilt_ = ta::radians(number("initial_tilt_deg", 10));
        if (!(soft_height_>0 && soft_height_<height_limit_ && soft_vertical_>0 && soft_vertical_<vertical_limit_ && timeout_>0 && land_timeout_>0 && duration_>0 && height_limit_>0 && vertical_limit_>0 && entry_h_>0 && entry_v_>0)) {
            throw std::runtime_error("Invalid supervisor limits");
        }
        status_timeout_=number("status_feedback_timeout_s",0.8);
        future_tolerance_=number("source_future_tolerance_s",0.1);
        coherence_tolerance_=number("feedback_coherence_tolerance_s",0.1);
        quaternion_tolerance_=number("feedback_quaternion_norm_tolerance",0.05);
        priming_s_=number("offboard_priming_s",2.0);
        mode_timeout_=number("mode_confirmation_timeout_s",3.0);
        control_period_=number("control_period_s",0.01);
        diagnostic_period_=number("diagnostic_period_s",1.0);
        clock_warning_=number("source_clock_warning_s",0.05);
        rc_entry_=parameter<bool>("rc_switch_entry_enabled",true);
        const double channel=number("rc_switch_channel",8);
        rc_timeout_=number("rc_feedback_timeout_s",.5);
        rc_off_pwm_=number("rc_switch_off_pwm",1200);
        rc_on_pwm_=number("rc_switch_on_pwm",1800);
        if (channel<1 || channel>18 || std::floor(channel)!=channel || rc_timeout_<=0 ||
            rc_off_pwm_<800 || rc_on_pwm_>2200 || rc_off_pwm_>=rc_on_pwm_)
            throw std::runtime_error("Invalid RC switch settings");
        rc_channel_=static_cast<size_t>(channel)-1;

        if (priming_s_<1 || control_period_<=0 || control_period_>=.5 ||
            control_period_>c.max_step_s || mode_timeout_<=0 || diagnostic_period_<=0 ||
            actuator_timeout_<=0 || actuator_timeout_>timeout_ || status_timeout_<=0 || future_tolerance_<0 || coherence_tolerance_<=0 ||
            quaternion_tolerance_<=0 || clock_warning_<=0)
            throw std::runtime_error("Invalid timing/feedback settings");
        for (const auto &entry:get_node_parameters_interface()->get_parameter_overrides())
            if (!has_parameter(entry.first)) throw std::runtime_error("Unknown controller parameter: "+entry.first);
        // Read-only parameters: change configuration only with the controller stopped.
        auto qos = rclcpp::SensorDataQoS().keep_last(1);
        hold_thrust_sub_=create_subscription<pm::VehicleAttitudeSetpoint>(topic<pm::VehicleAttitudeSetpoint>("/fmu/out/vehicle_attitude_setpoint"),qos,
            [this](pm::VehicleAttitudeSetpoint::UniquePtr m){hold_setpoint_=*m;hold_setpoint_rx_=steady();});
        att_sub_ = create_subscription<pm::VehicleAttitude>(topic<pm::VehicleAttitude>("/fmu/out/vehicle_attitude"), qos,
            [this](pm::VehicleAttitude::UniquePtr m) { att_=*m; att_rx_=steady(); });
        pos_sub_ = create_subscription<pm::VehicleLocalPosition>(topic<pm::VehicleLocalPosition>("/fmu/out/vehicle_local_position"), qos,
            [this](pm::VehicleLocalPosition::UniquePtr m) { pos_=*m; pos_rx_=steady(); });
        status_sub_ = create_subscription<pm::VehicleStatus>(topic<pm::VehicleStatus>("/fmu/out/vehicle_status"), qos,
            [this](pm::VehicleStatus::UniquePtr m) { status_=*m; status_rx_=steady(); });
        land_sub_ = create_subscription<pm::VehicleLandDetected>(topic<pm::VehicleLandDetected>("/fmu/out/vehicle_land_detected"), qos,
            [this](pm::VehicleLandDetected::UniquePtr m) { land_=*m; land_rx_=steady(); });
        rates_sub_=create_subscription<pm::VehicleAngularVelocity>("/fmu/out/vehicle_angular_velocity",qos,
            [this](pm::VehicleAngularVelocity::UniquePtr m){rates_=*m;rates_rx_=steady();});
        motors_sub_=create_subscription<pm::ActuatorMotors>("/fmu/out/actuator_motors",qos,
            [this](pm::ActuatorMotors::UniquePtr m){motors_=*m;motors_rx_=steady();});
        allocator_sub_=create_subscription<pm::ControlAllocatorStatus>("/fmu/out/control_allocator_status",qos,
            [this](pm::ControlAllocatorStatus::UniquePtr m){allocator_=*m;allocator_rx_=steady();});
        ack_sub_ = create_subscription<pm::VehicleCommandAck>(topic<pm::VehicleCommandAck>("/fmu/out/vehicle_command_ack"), qos,
            [this](pm::VehicleCommandAck::UniquePtr m) {
                if (m->command == pm::VehicleCommand::VEHICLE_CMD_DO_SET_MODE && m->target_component == 191) {
                    RCLCPP_INFO(get_logger(), "Mode ACK result=%u (verify actual nav_state too)", m->result);
                    if (stage_ == Stage::AwaitMode && m->result != pm::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED &&
                        m->result != pm::VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS) stop("Offboard rejected");
                }
            });
        rc_sub_=create_subscription<pm::InputRc>("/fmu/out/input_rc",qos,
            [this](pm::InputRc::UniquePtr m){rc_=*m;rc_rx_=steady();});
        heartbeat_ = create_publisher<pm::OffboardControlMode>("/fmu/in/offboard_control_mode", 1);
        attitude_ = create_publisher<pm::VehicleAttitudeSetpoint>(topic<pm::VehicleAttitudeSetpoint>("/fmu/in/vehicle_attitude_setpoint"), 1);
        command_ = create_publisher<pm::VehicleCommand>(topic<pm::VehicleCommand>("/fmu/in/vehicle_command"), 1);
        diagnostics_ = create_publisher<std_msgs::msg::String>("~/status", 10);
        service_ = create_service<std_srvs::srv::SetBool>("~/enable",
            [this](const std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {
                RCLCPP_INFO(get_logger(), "Operator enable request: %s", req->data ? "true" : "false");
                if (!req->data) {
                    requestRecovery("operator stop");res->success=true;
                    res->message=stage_==Stage::Recover?"Controlled braking active; Hold follows low-speed level dwell. QGC Hold or ~/hold_now bypasses braking.":"Output stopped or handover pending; verify QGC.";
                    return;
                }
                if (rc_entry_) { res->message="RC entry enabled: use the mapped transmitter switch after rc_ready=1"; return; }
                if (stage_ != Stage::Idle) { res->message="Already enabled"; return; }
                std::string why;
                if (!ready(why) || !entryReady()) { res->message="Entry rejected: " + (why.empty()?std::string("need airborne stable Hold near target height"):why); return; }
                if(!latchEntryThrust()){res->message="Entry rejected: need fresh stable PX4 Hold collective feedback";return;}
                if(capture_height_) request_.height_m=-pos_.z;
                RCLCPP_INFO(get_logger(),"Captured height reference %.3f m; recovery +/-%.1f m, stop +/-%.1f m",
                            request_.height_m,soft_height_,height_limit_);
                if (capture_yaw_) request_.yaw_rad = std::atan2(2*(att_.q[0]*att_.q[3]+att_.q[1]*att_.q[2]), 1-2*(att_.q[2]*att_.q[2]+att_.q[3]*att_.q[3]));
                entry_x_=pos_.x;entry_y_=pos_.y;
                auto s = state();
                if (!controller_->reset(s, initial_u_,captured_hover_)) { res->message="Controller reset/configuration rejected"; return; }

                reset_xy_=pos_.xy_reset_counter;reset_vxy_=pos_.vxy_reset_counter;reset_z_=pos_.z_reset_counter; reset_vz_=pos_.vz_reset_counter;
                reset_q_=att_.quat_reset_counter; reset_heading_=pos_.heading_reset_counter;
                stage_=Stage::Priming; stage_start_=steady();stop_reason_.clear();
                res->success=true; res->message="Priming heartbeat for "+std::to_string(priming_s_)+" s; reference height="+std::to_string(request_.height_m)+" m. No arm/takeoff.";
            });
        hold_now_ = create_service<std_srvs::srv::Trigger>("~/hold_now",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
                stop("operator immediate Hold");res->success=true;
                res->message="Hold requested if owned; output stopped. Verify actual QGC mode.";
            });
        timer_ = create_wall_timer(std::chrono::duration<double>(control_period_), [this] { tick(); });
        RCLCPP_INFO(get_logger(), "Controller ready, attitude output DISABLED. entry=%s height_mode=%s u=%.3f forward_limit=%.1f m.", rc_entry_?"RC_SWITCH":"SERVICE", capture_height_?"capture_on_entry":"fixed", -request_.thrust_body[2], forward_limit_);
    }
private:
    double planned_brake_distance_=0;
    enum class Stage { Idle, Priming, AwaitMode, Active, Recover, AwaitHold };
    template<class T> T parameter(const std::string &name, T value) {
        const auto &overrides=get_node_parameters_interface()->get_parameter_overrides();
        if (overrides.find(name)==overrides.end())
            throw std::runtime_error("Missing required YAML parameter: "+name);
        rcl_interfaces::msg::ParameterDescriptor desc; desc.read_only=true;
        return declare_parameter<T>(name, value, desc);
    }
    double number(const std::string &name, double value) {
        double v=parameter<double>(name,value);
        if (!std::isfinite(v)) throw std::runtime_error("Nonfinite parameter: "+name);
        return v;
    }
    uint64_t stamp() { return static_cast<uint64_t>(now().nanoseconds()/1000); }
    bool sourceFresh(uint64_t us, double limit) {
        const double age=now().seconds()-static_cast<double>(us)*1e-6;
        return us>0 && age>=-future_tolerance_ && age<=limit;
    }
    bool ready(std::string &why) {
        double t=steady();
        auto fresh = [&](const char *name, double received, uint64_t source, double limit, double source_limit=0) {
            if (received<=0 || t-received>limit || !sourceFresh(source,source_limit>0?source_limit:limit)) {
                std::ostringstream detail;
                detail<<"feedback stale: "<<name<<" rx_age="<<(t-received)
                      <<" source_age="<<(now().seconds()-static_cast<double>(source)*1e-6)
                      <<" limit="<<limit;
                why=detail.str(); return false;
            }
            return true;
        };
        if (!fresh("vehicle_local_position",pos_rx_,pos_.timestamp_sample,timeout_) ||
            !fresh("vehicle_attitude",att_rx_,att_.timestamp_sample,timeout_) ||
            !fresh("vehicle_status",status_rx_,status_.timestamp,status_timeout_) ||
            !fresh("vehicle_land_detected",land_rx_,land_.timestamp,land_timeout_)) return false;
        if(actuator_feedback_required_) {
            if(!fresh("vehicle_angular_velocity",rates_rx_,rates_.timestamp_sample,actuator_timeout_,timeout_) ||
               !fresh("actuator_motors",motors_rx_,motors_.timestamp,actuator_timeout_,timeout_) ||
               !fresh("control_allocator_status",allocator_rx_,allocator_.timestamp,actuator_timeout_,timeout_))return false;
            for(double x:rates_.xyz)if(!std::isfinite(x)){why="invalid body rate";return false;}
            // Disarmed motors can be NaN; entry and flight must have four finite outputs.
            if(airborne())for(int i=0;i<4;++i)if(!std::isfinite(motors_.control[i])||
                motors_.control[i]<0||motors_.control[i]>1){why="invalid motor feedback";return false;}
        }
        if (!pos_.z_valid || !pos_.v_z_valid || !pos_.xy_valid || !pos_.v_xy_valid || status_.failsafe ||
            !std::isfinite(pos_.x) || !std::isfinite(pos_.y) || !std::isfinite(pos_.z) || !std::isfinite(pos_.vz) || !std::isfinite(pos_.vx) || !std::isfinite(pos_.vy)) {
            why="invalid estimate/failsafe"; return false;
        }
        double n=0;
        for (auto v:att_.q) { if (!std::isfinite(v)) { why="invalid quaternion"; return false; } n+=v*v; }
        if (std::abs(n-1)>quaternion_tolerance_ || std::abs(static_cast<double>(att_.timestamp_sample)-static_cast<double>(pos_.timestamp_sample))>coherence_tolerance_*1e6) {
            why="attitude/position not coherent"; return false;
        }
        return true;
    }
    bool airborne() const { return status_.arming_state==pm::VehicleStatus::ARMING_STATE_ARMED && !land_.landed; }
    bool entryGeometryReady() const {
        return (capture_height_ || std::abs(request_.height_m+pos_.z)<=entry_h_) &&
            std::abs(pos_.vz)<=entry_v_ && std::hypot(pos_.vx,pos_.vy)<=entry_v_ &&
            1-2*(att_.q[1]*att_.q[1]+att_.q[2]*att_.q[2])>=std::cos(entry_tilt_);
    }
    bool entryReady() const {
        return airborne() && status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER && entryGeometryReady();
    }
    void updateHoverCapture(bool fresh) {
        if(!capture_hover_||(stage_!=Stage::Idle&&stage_!=Stage::Priming))return;
        // Preserve the prepared sample across asynchronous RC/nav topic ordering.
        if(status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD&&rc_ready_)return;
        const auto &v=hold_setpoint_.thrust_body;
        if(!fresh||!entryReady()||hold_setpoint_rx_<=0||steady()-hold_setpoint_rx_>hover_capture_.timeout||
           !sourceFreshConst(hold_setpoint_.timestamp,hover_capture_.timeout)||
           !std::isfinite(v[0])||!std::isfinite(v[1])||std::abs(v[0])>1e-4||std::abs(v[1])>1e-4) {
            hover_capture_.clear();return;
        }
        hover_capture_.observe(hold_setpoint_rx_,hold_setpoint_.timestamp,-v[2]);
    }
    bool hoverReady() const {return !capture_hover_||hover_capture_.valid(steady());}
    bool latchEntryThrust() {
        if(!hoverReady())return false;
        if(capture_hover_) {initial_u_=hover_capture_.latest();captured_hover_=hover_capture_.mean();}
        entry_thrust_rx_=steady();
        RCLCPP_INFO(get_logger(),"Entry collective captured: initial=%.6f hover=%.6f scale=%.3f source=%s",
                    initial_u_,captured_hover_,thrust_effectiveness_,capture_hover_?"PX4 Hold attitude setpoint":"manual/model");
        return true;
    }
    bool rcValid() const {
        return rc_rx_>0 && steady()-rc_rx_<=rc_timeout_ && sourceFreshConst(rc_.timestamp,rc_timeout_) &&
            !rc_.rc_lost && !rc_.rc_failsafe && rc_.channel_count>rc_channel_ &&
            rc_.values[rc_channel_]>=800 && rc_.values[rc_channel_]<=2200;
    }
    bool sourceFreshConst(uint64_t us,double limit) const {
        const double age=now().seconds()-static_cast<double>(us)*1e-6;
        return us>0 && age>=-future_tolerance_ && age<=limit;
    }
    int rcLevel() const {
        if(!rcValid()) return -1;
        if(rc_.values[rc_channel_]<=rc_off_pwm_) return 0;
        if(rc_.values[rc_channel_]>=rc_on_pwm_) return 1;
        return -1;
    }
    void heartbeat() {
        pm::OffboardControlMode h{};h.timestamp=stamp();h.attitude=true;heartbeat_->publish(h);
    }
    bool captureRcEntry() {
        if(capture_hover_&&steady()-entry_thrust_rx_>mode_timeout_)return false;
        if(capture_height_) request_.height_m=-pos_.z;
        if(capture_yaw_) request_.yaw_rad=std::atan2(2*(att_.q[0]*att_.q[3]+att_.q[1]*att_.q[2]),
            1-2*(att_.q[2]*att_.q[2]+att_.q[3]*att_.q[3]));
        entry_x_=pos_.x;entry_y_=pos_.y;
        reset_xy_=pos_.xy_reset_counter;reset_vxy_=pos_.vxy_reset_counter;
        reset_z_=pos_.z_reset_counter;reset_vz_=pos_.vz_reset_counter;
        reset_q_=att_.quat_reset_counter;reset_heading_=pos_.heading_reset_counter;
        if(!controller_->reset(state(),initial_u_,captured_hover_)) return false;
        stage_=Stage::Active;stage_start_=steady();last_sample_=pos_.timestamp_sample;last_control_time_=pos_rx_;
        out_={};out_.q_d=state().q_body_to_ned;out_.thrust_body={0,0,-initial_u_};out_.valid=true;
        RCLCPP_INFO(get_logger(),"RC Offboard entry confirmed; captured h=%.3f x=%.3f y=%.3f yaw=%.3f",
                    request_.height_m,entry_x_,entry_y_,request_.yaw_rad);
        return true;
    }
    void rcIdle(bool fresh) {
        const int level=rcLevel();
        if(fresh && level==0 && entryReady() && hoverReady()) {
            rc_reject_sent_=false;rc_mode_seen_=0;
            if(rc_prime_start_==0) rc_prime_start_=steady();
            const bool was_ready=rc_ready_;
            rc_ready_=steady()-rc_prime_start_>=priming_s_;
            if(rc_ready_ && !was_ready) RCLCPP_INFO(get_logger(),"RC ready: select Offboard with transmitter switch");
            heartbeat(); // No attitude/thrust setpoints while PX4 owns Hold.
            return;
        }
        // Independent DDS topics can deliver nav_state before the matching RC sample.
        // Preserve a previously primed entry for at most one RC freshness window.
        if(fresh && level==0 && rc_ready_ && airborne() && entryGeometryReady() &&
            status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
            if(rc_mode_seen_==0) rc_mode_seen_=steady();
            if(steady()-rc_mode_seen_<std::min(rc_timeout_,mode_timeout_)) {heartbeat();return;}
        }
        if(fresh && level==1 && rc_ready_ && airborne() && entryGeometryReady() &&
            (status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER ||
             status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD)) {
            if(!latchEntryThrust()){rc_ready_=false;rc_prime_start_=0;return;}
            rc_ready_=false;rc_prime_start_=0;rc_mode_seen_=0;stage_=Stage::AwaitMode;stage_start_=steady();stop_reason_.clear();
            RCLCPP_INFO(get_logger(),"RC switch ON: awaiting PX4 Offboard; no mode command sent");
            heartbeat();return;
        }
        rc_ready_=false;rc_prime_start_=0;
        // A too-early switch can satisfy PX4's shorter heartbeat priming. Reject it once.
        // Also refuses attaching to an already-running Offboard session after process restart.
        if(!rc_reject_sent_ && steady()-status_rx_<status_timeout_ &&
            status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
            mode(false);rc_reject_sent_=true;
            RCLCPP_WARN(get_logger(),"RC entry rejected: require valid feedback and stable Hold with switch OFF, then ON");
        }
    }
    ta::FlightState state() {
        ta::FlightState s;
        // DDS source timestamps include the XRCE Agent time offset, which can
        // jump during resynchronization. Never integrate using that clock.
        // Use the monotonic reception instant of the newest position sample;
        // keep the source-age, receive-age and coherence guards in ready().
        s.time_s=pos_rx_;
        s.sample_time_s=std::min(pos_rx_,att_rx_);
        s.actuator_feedback_valid=rates_rx_>0&&motors_rx_>0&&allocator_rx_>0;
        std::copy(rates_.xyz.begin(),rates_.xyz.end(),s.body_rates.begin());
        std::copy_n(motors_.control.begin(),4,s.motor_control.begin());
        s.torque_achieved=allocator_.torque_setpoint_achieved;
        for(int i=0;i<4;++i)if(allocator_.actuator_saturation[i]!=0)s.torque_achieved=false;
        s.height_m=-pos_.z; s.vertical_speed_mps=-pos_.vz;
        s.velocity_ned={pos_.vx,pos_.vy,pos_.vz};
        s.forward_distance_m=(pos_.x-entry_x_)*std::cos(request_.yaw_rad)+(pos_.y-entry_y_)*std::sin(request_.yaw_rad);
        std::copy(att_.q.begin(),att_.q.end(),s.q_body_to_ned.begin());
        return s;
    }
    void mode(bool offboard) {
        pm::VehicleCommand m{}; m.timestamp=stamp();
        m.command=pm::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
        m.param1=1; m.param2=offboard?6:4; m.param3=offboard?0:3;
        m.target_system=status_.system_id; m.target_component=status_.component_id;
        m.source_system=status_.system_id; m.source_component=191; m.from_external=true;
        command_->publish(m);
    }
    void requestRecovery(const std::string &reason) {
        if(stage_==Stage::Recover || stage_==Stage::AwaitHold) return;
        std::string why;
        if(stage_==Stage::Active && ready(why) && airborne() && status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
            controller_->beginRecovery(state());stage_=Stage::Recover;stop_reason_=reason;
            RCLCPP_WARN(get_logger(),"Controlled recovery: %s; braking before Hold.",reason.c_str());
        } else stop(reason);
    }
    void stop(const std::string &reason, bool request_hold=true) {
        const bool owned=stage_==Stage::Active || stage_==Stage::AwaitMode || stage_==Stage::Recover || stage_==Stage::AwaitHold;
        if (request_hold && owned && steady()-status_rx_<status_timeout_ && status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) mode(false);
        stage_=Stage::Idle;stop_reason_=reason;out_={};rc_ready_=false;rc_prime_start_=0;rc_mode_seen_=0;rc_reject_sent_=true;
        RCLCPP_WARN(get_logger(), "Disabled: %s. Confirm Hold in QGC; no zero-thrust command sent.", reason.c_str());
    }
    void tick() {
        std::string why;
        const bool fresh=ready(why);
        updateHoverCapture(fresh);
        if (steady()-last_diag_>=diagnostic_period_) {
            last_diag_=steady(); std::ostringstream s;
            s<<"stage="<<static_cast<int>(stage_)<<" feedback="<<fresh<<" nav="<<unsigned(status_.nav_state)
             <<" h_ref="<<request_.height_m<<" h_error="<<(-pos_.z-request_.height_m)<<" h="<<-pos_.z<<" vz_up="<<-pos_.vz<<" speed="<<std::hypot(pos_.vx,pos_.vy)
             <<" phase="<<static_cast<int>(out_.phase)<<" u="<<-out_.thrust_body[2]
             <<" thrust_scale="<<thrust_effectiveness_<<" hover_ready="<<hoverReady()<<" entry_u="<<initial_u_
             <<" captured_hover="<<captured_hover_<<" transition_u="<<out_.transition_collective<<" handover_hover="<<out_.handover_hover_collective
             <<" brake_floor="<<out_.braking_floor<<" brake_authority="<<out_.braking_authority_scale
             <<" motor_min="<<out_.motor_min<<" attitude_error_deg="<<out_.attitude_error_rad*180/ta::pi<<" dob_frozen="<<out_.dob_frozen
             <<" coordination_scale="<<out_.coordination_scale<<" coordination_limited="<<out_.coordination_limited<<" transition_h_prediction="<<out_.predicted_transition_height_error<<" modeled_u="<<out_.modeled_collective<<" planned_brake_m="<<planned_brake_distance_<<" planned_brake_reached="<<out_.planned_recovery_requested<<" forward_limit_m="<<forward_limit_<<" forward_m="<<state().forward_distance_m<<" remaining_m="<<out_.remaining_distance_m<<" stopping_m="<<out_.stopping_distance_m<<" tracking_lag_s="<<out_.tracking_lag_s<<" stopping_extra_m="<<out_.stopping_extra_m<<" brake_stop_time_s="<<out_.recovery_stop_time_s<<" descent_allowed="<<out_.descent_allowed<<" predicted_gain_kmh="<<out_.predicted_speed_gain_mps*3.6<<" speed_priority="<<out_.speed_priority_active<<" height_budget="<<out_.height_budget_remaining_m<<" predicted_excursion="<<out_.predicted_height_excursion_m<<" progress="<<out_.transition_fraction<<" limited="<<out_.angle_or_thrust_limited
             <<" acc_limited="<<out_.acceleration_limited<<" eq_limited="<<out_.equilibrium_limited
             <<" horizontal_disturbance="<<out_.horizontal_disturbance_mps2<<" paused="<<out_.progress_paused<<" aero_up_N="<<out_.aero_up_N<<" ct_ratio="<<out_.ct_ratio
             <<" vertical_disturbance="<<out_.vertical_disturbance_mps2<<" vup_sp="<<out_.vertical_speed_sp<<" acc_sp="<<out_.acceleration_up_sp<<" predicted_acc_error="<<out_.force_error_mps2
             <<" pitch_goal_deg="<<out_.requested_pitch_rad*180/ta::pi
             <<" command_active="<<(out_.valid&&(stage_==Stage::Active||stage_==Stage::Recover||stage_==Stage::AwaitHold))
             <<" rc_entry="<<rc_entry_<<" rc_valid="<<rcValid()<<" rc_switch="<<rcLevel()<<" rc_ready="<<rc_ready_
              <<" source_clock_jumps="<<source_clock_jumps_<<" reason="<<why<<" stop_reason="<<stop_reason_;
            std_msgs::msg::String m; m.data=s.str(); diagnostics_->publish(m); RCLCPP_INFO(get_logger(), "%s",m.data.c_str());
        }
        if(rc_entry_) {
            if(stage_==Stage::Idle) {rcIdle(fresh);return;}
            if(!rcValid() || rcLevel()<0) {stop("RC feedback lost/invalid switch");return;}
            if(rcLevel()==0) {stop("RC switch released; PX4 owns selected mode",false);return;}
            if(stage_==Stage::AwaitMode) {
                if(!fresh || !airborne() || !entryGeometryReady()) {stop("RC entry conditions lost");return;}
                if(status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
                    if(!captureRcEntry()) {stop("RC entry reset failed");return;}
                } else if(status_.nav_state!=pm::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER ||
                          steady()-stage_start_>mode_timeout_) {stop("RC Offboard not confirmed");return;}
                else {heartbeat();return;}
            }
        }
        if (stage_==Stage::Idle) return;
        if (!fresh || !airborne()) { stop(fresh?"not airborne":why); return; }
        if (pos_.xy_reset_counter!=reset_xy_ || pos_.vxy_reset_counter!=reset_vxy_ || pos_.z_reset_counter!=reset_z_ || pos_.vz_reset_counter!=reset_vz_ || att_.quat_reset_counter!=reset_q_ || pos_.heading_reset_counter!=reset_heading_) { stop("EKF reset"); return; }
        if (std::abs(request_.height_m+pos_.z)>=height_limit_ || std::abs(pos_.vz)>vertical_limit_) { stop("height/vertical-speed envelope"); return; }
        if(forward_limit_>0 && state().forward_distance_m>=forward_limit_){stop("forward distance boundary exceeded");return;}
        if (stage_==Stage::Priming) {
            if (!entryReady()) { stop("stable Hold entry lost"); return; }
            if (steady()-stage_start_>=priming_s_) { if(!latchEntryThrust()){stop("Hold collective feedback lost before entry");return;} mode(true); stage_=Stage::AwaitMode; stage_start_=steady(); }
        } else if (stage_==Stage::AwaitMode) {
            if (status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
                if (!controller_->reset(state(),initial_u_,captured_hover_)) { stop("reset failed"); return; }
                stage_=Stage::Active; stage_start_=steady(); last_sample_=pos_.timestamp_sample; last_control_time_=pos_rx_;
                out_={}; out_.q_d=state().q_body_to_ned; out_.thrust_body={0,0,-initial_u_}; out_.valid=true;
            } else if (status_.nav_state!=pm::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER || steady()-stage_start_>mode_timeout_) { stop("Offboard not confirmed"); return; }
        } else if (stage_==Stage::Active || stage_==Stage::Recover) {
            if (status_.nav_state!=pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) { stop("PX4/QGC mode changed"); return; }
            if(stage_==Stage::Active) {
                if(steady()-stage_start_>=duration_) requestRecovery("trial duration reached");
                else if(std::abs(request_.height_m+pos_.z)>=soft_height_ || std::abs(pos_.vz)>soft_vertical_)
                    requestRecovery("early height/vertical-speed recovery");
            }
            if (pos_.timestamp_sample!=last_sample_) {
                const double control_dt=pos_rx_-last_control_time_;
                const double source_dt=(static_cast<double>(pos_.timestamp_sample)-static_cast<double>(last_sample_))*1e-6;
                if (std::abs(source_dt-control_dt)>clock_warning_) {
                    ++source_clock_jumps_;
                    RCLCPP_WARN(get_logger(),"DDS sample clock discontinuity: source_dt=%.6f steady_dt=%.6f; using steady clock",source_dt,control_dt);
                }
                out_=controller_->step(state(),request_);
                last_sample_=pos_.timestamp_sample; last_control_time_=pos_rx_;
                if (!out_.valid) {
                    std::ostringstream detail;
                    detail<<"controller fault "<<static_cast<int>(out_.error)
                          <<" steady_dt="<<control_dt<<" source_dt="<<source_dt;
                    stop(detail.str()); return;
                }
                if(stage_==Stage::Active && out_.planned_recovery_requested)
                    requestRecovery("planned braking distance reached");
                if(stage_==Stage::Active && out_.distance_recovery_requested)
                    requestRecovery("forward distance stopping budget");
                if(stage_==Stage::Active && out_.recovery_requested)
                    requestRecovery("predicted height budget / speed-priority feasibility");
                if(stage_==Stage::Recover && out_.handover_ready) {
                    mode(false);stage_=Stage::AwaitHold;stage_start_=steady();
                    RCLCPP_INFO(get_logger(),"Low-speed level dwell complete; requesting Hold.");
                }
            }
        } else if(stage_==Stage::AwaitHold) {
            if(status_.nav_state!=pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD) { stop("Hold/mode change confirmed");return; }
            if(steady()-stage_start_>mode_timeout_) { stop("Hold handover timeout");return; }
        }
        heartbeat();
        // Do not compete with the PX4 position controller while it owns Hold.
        if (status_.nav_state==pm::VehicleStatus::NAVIGATION_STATE_OFFBOARD &&
            (stage_==Stage::Active || stage_==Stage::Recover || stage_==Stage::AwaitHold) && out_.valid) {
            pm::VehicleAttitudeSetpoint a{}; a.timestamp=stamp();
            std::copy(out_.q_d.begin(),out_.q_d.end(),a.q_d.begin());
            std::copy(out_.thrust_body.begin(),out_.thrust_body.end(),a.thrust_body.begin()); attitude_->publish(a);
        }
    }
    bool rc_entry_=true,rc_ready_=false,rc_reject_sent_=false;
    size_t rc_channel_=7;
    double rc_rx_=0,rc_timeout_=.5,rc_off_pwm_=1200,rc_on_pwm_=1800,rc_prime_start_=0,rc_mode_seen_=0;
    pm::InputRc rc_{};
    rclcpp::Subscription<pm::InputRc>::SharedPtr rc_sub_;
    bool actuator_feedback_required_=false;double actuator_timeout_=.15,rates_rx_=0,motors_rx_=0,allocator_rx_=0;
    pm::VehicleAngularVelocity rates_{};pm::ActuatorMotors motors_{};pm::ControlAllocatorStatus allocator_{};
    rclcpp::Subscription<pm::VehicleAngularVelocity>::SharedPtr rates_sub_;
    rclcpp::Subscription<pm::ActuatorMotors>::SharedPtr motors_sub_;
    rclcpp::Subscription<pm::ControlAllocatorStatus>::SharedPtr allocator_sub_;
    std::unique_ptr<ta::AeroController> controller_; ta::Request request_; ta::FlightOutput out_{};
    ta::HoverCapture hover_capture_;
    bool capture_hover_=true;
    double thrust_effectiveness_=1,captured_hover_=.188,entry_thrust_rx_=0,hold_setpoint_rx_=0;
    pm::VehicleAttitudeSetpoint hold_setpoint_{};
    rclcpp::Subscription<pm::VehicleAttitudeSetpoint>::SharedPtr hold_thrust_sub_;
    std::string stop_reason_; double soft_height_=1.5,soft_vertical_=1.;
    pm::VehicleAttitude att_{}; pm::VehicleLocalPosition pos_{}; pm::VehicleStatus status_{}; pm::VehicleLandDetected land_{};
    Stage stage_=Stage::Idle; double stage_start_=0,last_diag_=0,att_rx_=0,pos_rx_=0,status_rx_=0,land_rx_=0;
    double initial_u_,timeout_,land_timeout_,height_limit_,vertical_limit_,duration_,entry_h_,entry_v_,entry_tilt_; bool capture_yaw_,capture_height_;
    double status_timeout_,future_tolerance_,coherence_tolerance_,quaternion_tolerance_,priming_s_,mode_timeout_,control_period_,diagnostic_period_,clock_warning_;
    double entry_x_=0,entry_y_=0,forward_limit_=1500;
    uint8_t reset_xy_=0,reset_vxy_=0,reset_z_=0,reset_vz_=0,reset_q_=0,reset_heading_=0; uint64_t last_sample_=0,source_clock_jumps_=0; double last_control_time_=0;
    rclcpp::Subscription<pm::VehicleAttitude>::SharedPtr att_sub_;
    rclcpp::Subscription<pm::VehicleLocalPosition>::SharedPtr pos_sub_;
    rclcpp::Subscription<pm::VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<pm::VehicleLandDetected>::SharedPtr land_sub_;
    rclcpp::Subscription<pm::VehicleCommandAck>::SharedPtr ack_sub_;
    rclcpp::Publisher<pm::OffboardControlMode>::SharedPtr heartbeat_;
    rclcpp::Publisher<pm::VehicleAttitudeSetpoint>::SharedPtr attitude_;
    rclcpp::Publisher<pm::VehicleCommand>::SharedPtr command_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr hold_now_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_; rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    try { rclcpp::spin(std::make_shared<Node>()); }
    catch (const std::exception &e) { std::cerr<<e.what()<<'\n'; rclcpp::shutdown(); return 1; }
    rclcpp::shutdown(); return 0;
}
