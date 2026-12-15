#pragma once
#include "aero_thrust_altitude_controller.hpp"
constexpr int OUTPUT_COUNT=48;
inline void pack(const thrust_altitude::FlightOutput& o,double* y){
for(int i=0;i<4;++i)y[i]=o.q_d[i];for(int i=0;i<3;++i)y[4+i]=o.thrust_body[i];y[7]=o.valid;y[8]=int(o.phase);y[9]=int(o.error);
y[10]=o.vertical_speed_sp;
y[11]=o.acceleration_up_sp;
y[12]=o.vertical_thrust_needed;
y[13]=o.compensated_collective;
y[14]=o.transition_fraction;
y[15]=o.angle_or_thrust_limited;
y[16]=o.progress_paused;
y[17]=o.horizontal_disturbance_mps2;
y[18]=o.aero_up_N;
y[19]=o.ct_ratio;
y[20]=o.force_error_mps2;
y[21]=o.requested_pitch_rad;
y[22]=o.acceleration_limited;
y[23]=o.equilibrium_limited;
y[24]=o.handover_ready;
y[25]=o.speed_priority_active;
y[26]=o.recovery_requested;
y[27]=o.braking_floor;
y[28]=o.braking_authority_scale;
y[29]=o.motor_min;
y[30]=o.attitude_error_rad;
y[31]=o.dob_frozen;
y[32]=o.coordination_limited;
y[33]=o.coordination_scale;
y[34]=o.predicted_transition_height_error;
y[35]=o.modeled_collective;
y[36]=o.descent_allowed;
y[37]=o.distance_recovery_requested;
y[38]=o.planned_recovery_requested;
y[39]=o.predicted_speed_gain_mps;
y[40]=o.remaining_distance_m;
y[41]=o.stopping_distance_m;
y[42]=o.tracking_lag_s;
y[43]=o.stopping_extra_m;
y[44]=o.recovery_stop_time_s;
y[45]=o.height_budget_remaining_m;
y[46]=o.predicted_height_excursion_m;
y[47]=o.vertical_disturbance_mps2;
}
