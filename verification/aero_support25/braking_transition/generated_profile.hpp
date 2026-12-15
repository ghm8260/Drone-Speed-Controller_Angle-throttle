#pragma once
#include <map>
#include <string>
#include <stdexcept>
namespace ta=thrust_altitude;
static const std::map<std::string,double> profile_values={{"forward_distance_limit_m",2000.0},
{"planned_brake_distance_m",1700.0},
{"target_collective",0.85},
{"thrust_max",0.85},
{"capture_height_on_start",true},
{"target_height_m",20.0},
{"capture_yaw_on_start",true},
{"target_yaw_deg",0.0},
{"initial_collective",0.188},
{"thrust_effectiveness_scale",1.0},
{"capture_hover_collective",true},
{"hover_capture_duration_s",2.0},
{"hover_capture_timeout_s",0.3},
{"hover_capture_max_spread",0.02},
{"recovery_height_trigger_m",5.0},
{"maximum_height_error_m",10.0},
{"recovery_vertical_trigger_mps",1.0},
{"maximum_vertical_speed_mps",3.0},
{"initial_height_error_m",0.5},
{"initial_speed_mps",0.5},
{"initial_tilt_deg",10.0},
{"trial_duration_s",40.0},
{"distance_braking_deceleration_mps2",18.0},
{"distance_response_time_s",0.4},
{"distance_margin_m",50.0},
{"distance_tracking_guard",true},
{"distance_nominal_tracking_lag_s",0.4},
{"distance_tracking_lag_gain",4.0},
{"distance_tracking_rate_min_deg_s",2.0},
{"distance_tracking_error_min_deg",0.5},
{"distance_tracking_lag_cap_s",2.5},
{"recovery_stop_time_lag_gain",3.0},
{"transition_duration_s",5.0},
{"transition_timeout_s",40.0},
{"attitude_rate_deg_s",25.0},
{"thrust_slew_per_s",0.3},
{"tilt_max_deg",78.5},
{"measured_tilt_max_deg",80.0},
{"thrust_min",0.05},
{"settle_duration_s",1.0},
{"progress_tracking_deg",6.0},
{"progress_height_error_m",1.0},
{"progress_vertical_speed_mps",0.6},
{"settle_tracking_deg",1.5},
{"settle_height_error_m",0.25},
{"settle_vertical_speed_mps",0.15},
{"settle_thrust_error",0.015},
{"coordinated_transition_enabled",true},
{"vertical_dob_enabled",true},
{"coordination_preview_s",0.04},
{"coordination_horizon_s",0.2},
{"coordination_height_guard_m",0.5},
{"coordination_vertical_guard_mps",0.5},
{"coordination_attitude_tau_min_s",0.1},
{"vertical_dob_tau_s",0.7},
{"vertical_dob_motor_tau_s",0.025},
{"vertical_integral_leak_tau_s",5.0},
{"braking_coordination_enabled",true},
{"braking_thrust_coordination_enabled",true},
{"braking_thrust_horizon_s",0.2},
{"braking_velocity_preview_s",0.2},
{"braking_floor_collective",0.25},
{"braking_floor_full_speed_mps",60.0},
{"braking_floor_release_speed_mps",15.0},
{"braking_motor_margin",0.06},
{"braking_motor_preview_s",0.2},
{"braking_floor_release_per_s",0.3},
{"braking_tracking_soft_deg",6.0},
{"braking_tracking_hard_deg",15.0},
{"braking_rate_soft_deg_s",60.0},
{"braking_rate_hard_deg_s",120.0},
{"actuator_feedback_timeout_s",0.15},
{"height_p",0.7},
{"vertical_speed_p",2.0},
{"vertical_speed_i",0.4},
{"vertical_speed_limit_mps",1.5},
{"acceleration_limit_mps2",2.5},
{"integral_limit_mps2",1.5},
{"vertical_disturbance_limit_mps2",1.5},
{"speed_priority_enabled",true},
{"speed_efficiency_gate",true},
{"speed_prediction_horizon_s",3.0},
{"speed_minimum_gain_kmh",1.0},
{"speed_height_margin_m",2.0},
{"speed_vertical_limit_mps",0.7},
{"speed_response_time_s",1.5},
{"speed_boundary_p",0.4},
{"speed_boundary_d",1.2},
{"speed_recovery_acceleration_mps2",0.5},
{"speed_recovery_delay_s",2.0},
{"speed_prediction_period_s",0.2},
{"speed_prediction_step_s",0.1},
{"speed_prediction_attitude_tau_s",0.5},
{"speed_prediction_vertical_limit_mps",1.0},
{"speed_gain_release_ratio",0.5},
{"recovery_thrust_slew_per_s",0.6},
{"recovery_attitude_rate_deg_s",40.0},
{"recovery_tracking_time_s",0.35},
{"recovery_lead_max",1.1},
{"recovery_deceleration_mps2",20.0},
{"recovery_stop_time_s",1.5},
{"horizontal_disturbance_tau_s",0.7},
{"horizontal_disturbance_limit_mps2",6.0},
{"recovery_acceleration_limit_mps2",24.0},
{"recovery_velocity_p",0.6},
{"recovery_timeout_s",70.0},
{"recovery_speed_mps",0.5},
{"recovery_vertical_speed_mps",0.2},
{"recovery_height_error_m",0.3},
{"recovery_tilt_deg",5.0},
{"recovery_dwell_s",2.0},
{"recovery_height_slew_mps",0.4},
{"recovery_vertical_slew_mps2",0.5},
{"recovery_thrust_tolerance",0.025},
{"rc_switch_entry_enabled",true},
{"rc_switch_channel",8.0},
{"rc_switch_off_pwm",1200.0},
{"rc_switch_on_pwm",1800.0},
{"rc_feedback_timeout_s",0.5},
{"feedback_timeout_s",0.3},
{"land_feedback_timeout_s",1.5},
{"status_feedback_timeout_s",0.8},
{"source_future_tolerance_s",0.1},
{"feedback_coherence_tolerance_s",0.1},
{"feedback_quaternion_norm_tolerance",0.05},
{"offboard_priming_s",2.0},
{"mode_confirmation_timeout_s",3.0},
{"control_period_s",0.01},
{"diagnostic_period_s",1.0},
{"source_clock_warning_s",0.05},
{"max_sample_age_s",0.1},
{"max_step_s",0.05},
{"hover_thrust",0.188},
{"gravity",9.798261091},
{"aero_perpendicular_force_scale",0.25},
{"aero_mass_kg",5.0},
{"aero_scheduler_gravity",9.81},
{"aero_air_density",1.21},
{"aero_cda_xy",0.19},
{"aero_cda_z",0.0215},
{"aero_rotor_drag",8.06428e-05},
{"aero_motor_constant",1.781e-05},
{"aero_prop_diameter",0.23},
{"aero_max_omega",1915.85},
{"wind_north_mps",0.0},
{"wind_east_mps",0.0},
{"wind_down_mps",0.0}};
inline double number(const std::string &key,double){return profile_values.at(key); }
template<class T> T parameter(const std::string &key,T){return static_cast<T>(profile_values.at(key));}
inline ta::FlightConfig verifiedConfig(){
 double thrust_effectiveness_=1;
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

return fc; }
