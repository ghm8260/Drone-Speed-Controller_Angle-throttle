#pragma once
#include <map>
#include <string>
#include <stdexcept>
#include "aero_thrust_altitude_controller.hpp"
namespace ta=thrust_altitude;
struct SimProfile {
 const double* values;
 inline double number(const std::string& key,double) const {
  static const std::map<std::string,int> index={
{"forward_distance_limit_m",0},
{"planned_brake_distance_m",1},
{"target_collective",2},
{"thrust_max",3},
{"capture_height_on_start",4},
{"target_height_m",5},
{"capture_yaw_on_start",6},
{"target_yaw_deg",7},
{"initial_collective",8},
{"recovery_height_trigger_m",9},
{"maximum_height_error_m",10},
{"recovery_vertical_trigger_mps",11},
{"maximum_vertical_speed_mps",12},
{"initial_height_error_m",13},
{"initial_speed_mps",14},
{"initial_tilt_deg",15},
{"trial_duration_s",16},
{"distance_braking_deceleration_mps2",17},
{"distance_response_time_s",18},
{"distance_margin_m",19},
{"distance_tracking_guard",20},
{"distance_nominal_tracking_lag_s",21},
{"distance_tracking_lag_gain",22},
{"distance_tracking_rate_min_deg_s",23},
{"distance_tracking_error_min_deg",24},
{"distance_tracking_lag_cap_s",25},
{"recovery_stop_time_lag_gain",26},
{"transition_duration_s",27},
{"transition_timeout_s",28},
{"attitude_rate_deg_s",29},
{"thrust_slew_per_s",30},
{"tilt_max_deg",31},
{"measured_tilt_max_deg",32},
{"thrust_min",33},
{"settle_duration_s",34},
{"progress_tracking_deg",35},
{"progress_height_error_m",36},
{"progress_vertical_speed_mps",37},
{"settle_tracking_deg",38},
{"settle_height_error_m",39},
{"settle_vertical_speed_mps",40},
{"settle_thrust_error",41},
{"coordinated_transition_enabled",42},
{"vertical_dob_enabled",43},
{"coordination_preview_s",44},
{"coordination_horizon_s",45},
{"coordination_height_guard_m",46},
{"coordination_vertical_guard_mps",47},
{"coordination_attitude_tau_min_s",48},
{"vertical_dob_tau_s",49},
{"vertical_dob_motor_tau_s",50},
{"vertical_integral_leak_tau_s",51},
{"braking_coordination_enabled",52},
{"braking_thrust_coordination_enabled",53},
{"braking_thrust_horizon_s",54},
{"braking_velocity_preview_s",55},
{"braking_floor_collective",56},
{"braking_floor_full_speed_mps",57},
{"braking_floor_release_speed_mps",58},
{"braking_motor_margin",59},
{"braking_motor_preview_s",60},
{"braking_floor_release_per_s",61},
{"braking_tracking_soft_deg",62},
{"braking_tracking_hard_deg",63},
{"braking_rate_soft_deg_s",64},
{"braking_rate_hard_deg_s",65},
{"actuator_feedback_timeout_s",66},
{"height_p",67},
{"vertical_speed_p",68},
{"vertical_speed_i",69},
{"vertical_speed_limit_mps",70},
{"acceleration_limit_mps2",71},
{"integral_limit_mps2",72},
{"vertical_disturbance_limit_mps2",73},
{"speed_priority_enabled",74},
{"speed_efficiency_gate",75},
{"speed_prediction_horizon_s",76},
{"speed_minimum_gain_kmh",77},
{"speed_height_margin_m",78},
{"speed_vertical_limit_mps",79},
{"speed_response_time_s",80},
{"speed_boundary_p",81},
{"speed_boundary_d",82},
{"speed_recovery_acceleration_mps2",83},
{"speed_recovery_delay_s",84},
{"speed_prediction_period_s",85},
{"speed_prediction_step_s",86},
{"speed_prediction_attitude_tau_s",87},
{"speed_prediction_vertical_limit_mps",88},
{"speed_gain_release_ratio",89},
{"recovery_thrust_slew_per_s",90},
{"recovery_attitude_rate_deg_s",91},
{"recovery_tracking_time_s",92},
{"recovery_lead_max",93},
{"recovery_deceleration_mps2",94},
{"recovery_stop_time_s",95},
{"horizontal_disturbance_tau_s",96},
{"horizontal_disturbance_limit_mps2",97},
{"recovery_acceleration_limit_mps2",98},
{"recovery_velocity_p",99},
{"recovery_timeout_s",100},
{"recovery_speed_mps",101},
{"recovery_vertical_speed_mps",102},
{"recovery_height_error_m",103},
{"recovery_tilt_deg",104},
{"recovery_dwell_s",105},
{"recovery_height_slew_mps",106},
{"recovery_vertical_slew_mps2",107},
{"recovery_thrust_tolerance",108},
{"feedback_timeout_s",109},
{"land_feedback_timeout_s",110},
{"status_feedback_timeout_s",111},
{"source_future_tolerance_s",112},
{"feedback_coherence_tolerance_s",113},
{"feedback_quaternion_norm_tolerance",114},
{"offboard_priming_s",115},
{"mode_confirmation_timeout_s",116},
{"control_period_s",117},
{"diagnostic_period_s",118},
{"source_clock_warning_s",119},
{"max_sample_age_s",120},
{"max_step_s",121},
{"hover_thrust",122},
{"gravity",123},
{"aero_perpendicular_force_scale",124},
{"aero_mass_kg",125},
{"aero_scheduler_gravity",126},
{"aero_air_density",127},
{"aero_cda_xy",128},
{"aero_cda_z",129},
{"aero_rotor_drag",130},
{"aero_motor_constant",131},
{"aero_prop_diameter",132},
{"aero_max_omega",133},
{"wind_north_mps",134},
{"wind_east_mps",135},
{"wind_down_mps",136}
  };
  return values[index.at(key)];
 }
 template<class T> T parameter(const std::string& key,T) const {return static_cast<T>(number(key,0));}
 ta::FlightConfig config() const {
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

 return fc;
 }
};
constexpr int CONFIG_COUNT=137;
