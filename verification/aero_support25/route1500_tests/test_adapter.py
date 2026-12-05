#!/usr/bin/env python3
"""Synthetic DDS peers on domain 87. No PX4/Gazebo/agent, no aircraft connection."""
import json
import math
import os
from pathlib import Path
import subprocess
import time
import yaml

assert os.environ.get('ROS_DOMAIN_ID') == '87', 'Dedicated offline test domain required'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (VehicleAttitude, VehicleLocalPosition, VehicleStatus,
    VehicleLandDetected, VehicleCommand, VehicleAttitudeSetpoint, OffboardControlMode,
    VehicleAngularVelocity,ActuatorMotors,ControlAllocatorStatus)
from std_srvs.srv import SetBool, Trigger

ROOT = Path(__file__).resolve().parents[3]
PROFILE=yaml.safe_load((ROOT/'config/controller.yaml').read_text())['velocity_offboard']['ros__parameters']
def topic(cls, name):
    version = getattr(cls, 'MESSAGE_VERSION', 0)
    return name + (f'_v{version}' if version else '')

def main():
    report = {'passed': False, 'scope': 'synthetic ROS 2 peers only; no PX4, no Gazebo', 'checks': []}
    def check(name, condition):
        report['checks'].append({'name': name, 'passed': bool(condition)})
        assert condition, name
    rclpy.init()
    node = rclpy.create_node('adapter_test_peer')
    messages = [VehicleAttitude(), VehicleLocalPosition(), VehicleStatus(), VehicleLandDetected()]
    names = ['vehicle_attitude', 'vehicle_local_position', 'vehicle_status', 'vehicle_land_detected']
    pubs = [node.create_publisher(type(m), topic(type(m), '/fmu/out/'+n), qos_profile_sensor_data) for m,n in zip(messages,names)]
    att,pos,status,land = messages
    rates=VehicleAngularVelocity();motors=ActuatorMotors();allocation=ControlAllocatorStatus()
    motors.control=[.188]*len(motors.control);allocation.torque_setpoint_achieved=True;allocation.thrust_setpoint_achieved=True
    extra_messages=[rates,motors,allocation]
    extra_pubs=[node.create_publisher(type(m),'/fmu/out/'+name,qos_profile_sensor_data) for m,name in
        zip(extra_messages,['vehicle_angular_velocity','actuator_motors','control_allocator_status'])]
    actuator_enabled=True
    att.q = [1.,0.,0.,0.]
    pos.z=-60.; pos.vz=0.; pos.z_valid=pos.v_z_valid=pos.xy_valid=pos.v_xy_valid=True
    status.arming_state=VehicleStatus.ARMING_STATE_ARMED
    status.nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    status.system_id=1; status.component_id=1
    land.landed=False
    counts={'att':0,'heartbeat':0}; commands=[]; outputs=[]
    def on_command(m):
        commands.append(m)
        if m.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
            status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD if m.param2==6 else VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    def on_att(m):
        counts['att']+=1; outputs.append(m)
    def on_heartbeat(m): counts['heartbeat']+=1
    subscriptions = [
        node.create_subscription(VehicleCommand,topic(VehicleCommand,'/fmu/in/vehicle_command'),on_command,10),
        node.create_subscription(VehicleAttitudeSetpoint,topic(VehicleAttitudeSetpoint,'/fmu/in/vehicle_attitude_setpoint'),on_att,10),
        node.create_subscription(OffboardControlMode,'/fmu/in/offboard_control_mode',on_heartbeat,10)]
    client=node.create_client(SetBool,'/velocity_offboard/enable')
    hold_client=node.create_client(Trigger,'/velocity_offboard/hold_now')
    last_published=[0.]*4
    periods=[.02,.02,.5,1.]
    land_enabled=True
    source_shift_us=0
    freeze_samples=False
    def pump(seconds, feedback=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if feedback:
                stamp=node.get_clock().now().nanoseconds//1000+source_shift_us
                current=time.monotonic()
                if actuator_enabled:
                    for p,m in zip(extra_pubs,extra_messages):
                        m.timestamp=stamp
                        if hasattr(m,'timestamp_sample') and not freeze_samples:m.timestamp_sample=stamp
                        p.publish(m)
                for i,(p,m) in enumerate(zip(pubs,messages)):
                    if i==3 and not land_enabled: continue
                    if current-last_published[i]<periods[i]: continue
                    last_published[i]=current
                    m.timestamp=stamp
                    if hasattr(m,'timestamp_sample') and not freeze_samples: m.timestamp_sample=stamp
                    p.publish(m)
            # Drain output callbacks: heartbeat + attitude arrive at 200 Hz.
            # One callback per 15 ms left stale output queued across mode changes.
            for _ in range(20): rclpy.spin_once(node,timeout_sec=0)
            time.sleep(.005)
    def enable(value, feedback=True):
        req=SetBool.Request(); req.data=value
        future=client.call_async(req)
        deadline=time.monotonic()+10
        while not future.done() and time.monotonic()<deadline: pump(.025,feedback)
        if not future.done():
            pump(1)  # diagnostic: distinguish service failure from all DDS data
            raise AssertionError('service timeout')
        return future.result()
    report_name=os.environ.get('VELOCITY_TEST_REPORT','ros2_adapter_test')
    log_path=ROOT/'verification'/f'{report_name}.log'
    log=log_path.open('w')
    process=subprocess.Popen([os.environ.get('VELOCITY_TEST_CONTROLLER',str(ROOT/'verification/aero_support25/install/velocity_offboard/lib/velocity_offboard/controller')),
        '--ros-args','--params-file',str(ROOT/'verification/aero_support25/ros2/velocity_offboard/config/t022.yaml')],stdout=log,stderr=subprocess.STDOUT)
    try:
        check('service_available', client.wait_for_service(timeout_sec=10))
        pump(.4,False)
        check('no_output_at_start', counts=={'att':0,'heartbeat':0} and not commands)
        check('reject_missing_feedback', not enable(True,False).success)
        pump(.5)
        check('idle_receives_without_sending', counts=={'att':0,'heartbeat':0})
        land.landed=True; last_published[3]=0.; pump(.2)
        check('reject_landed_entry', not enable(True).success)
        land.landed=False; last_published[3]=0.; pump(.2)
        entry=enable(True)
        check('capture_60m_stable_hold', entry.success and '60.000000' in entry.message)
        pump(1)
        check('priming_heartbeat_without_attitude',counts['heartbeat']>20 and counts['att']==0)
        pump(2)
        check('offboard_mode_request',any(m.param2==6 for m in commands))
        check('active_attitude_output_with_1hz_land_and_2hz_status',counts['att']>10)
        check('finite_normalized_outputs',all(all(math.isfinite(x) for x in [*m.q_d,*m.thrust_body]) and
            abs(sum(x*x for x in m.q_d)-1)<1e-5 and -PROFILE['thrust_max']-1e-6<=m.thrust_body[2]<0 and all(x==0 for x in m.thrust_body[:2]) for m in outputs))
        check('initial_thrust_matches_profile',abs(outputs[0].thrust_body[2]+.188)<1e-6)
        # Reproduce a ~238 ms XRCE offset correction in either direction.
        # All samples remain within the original source freshness bounds.
        for shift,label in [(-238000,'backward'),(0,'forward')]:
            n=counts['att']; before=len(commands); source_shift_us=shift
            last_published[:]=[0.]*4; pump(.25)
            check('clock_jump_'+label+'_keeps_offboard',status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
            check('clock_jump_'+label+'_continues_output',counts['att']>n+5 and len(commands)==before)
        pos.z_reset_counter+=1; pump(.5)
        n=counts['att']; pump(.3)
        check('ekf_reset_stops_output',n==counts['att'])
        check('ekf_reset_requests_hold',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        check('explicit_restart',enable(True).success)
        pump(3)
        check('restart_active',counts['att']>n+10)
        # A user mode override must stop rather than demand Offboard again.
        status.nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LOITER; pump(.7)
        n=counts['att']; ncmd=len(commands); pump(.3)
        check('honors_user_mode_override',counts['att']==n and len(commands)==ncmd)
        check('restart_for_land_watchdog',enable(True).success); pump(3)
        land_enabled=False
        pump(1.9); n=counts['att']; pump(.3)
        check('missing_land_feedback_stops_output',counts['att']==n)
        check('missing_land_feedback_requests_hold',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        land_enabled=True; last_published[3]=0.; pump(.6)
        check('restart_for_watchdog',enable(True).success); pump(3)
        pump(.7,False); n=counts['att']; pump(.3,False)
        check('feedback_timeout_stops_output',counts['att']==n)
        pump(.4)
        check('no_arm_or_takeoff_commands',all(m.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE for m in commands))
        check('operator_stop_is_idempotent',enable(False).success)
        pump(.6)
        check('restart_for_controlled_stop',enable(True).success); pump(3)
        before_hold=sum(m.param2==4 for m in commands)
        check('controlled_stop_accepted',enable(False).success)
        source_shift_us=-238000;last_published[:]=[0.]*4; pump(.25)
        check('recovery_backward_jump_keeps_offboard',status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        source_shift_us=0;last_published[:]=[0.]*4; pump(.25)
        check('recovery_forward_jump_keeps_offboard',status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        check('no_immediate_hold_on_normal_stop' ,sum(m.param2==4 for m in commands)==before_hold)
        n=counts['att'];pump(.3)
        check('attitude_continues_during_braking',counts['att']>n)
        pump(3)
        check('hold_after_low_speed_dwell',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        n=counts['att'];pump(.6)
        check('no_output_after_confirmed_hold',counts['att']==n)
        check('restart_for_immediate_hold',enable(True).success);pump(3)
        check('hold_now_service_available',hold_client.wait_for_service(timeout_sec=3))
        immediate=hold_client.call_async(Trigger.Request())
        deadline=time.monotonic()+3
        while not immediate.done() and time.monotonic()<deadline:pump(.025)
        check('hold_now_accepted',immediate.done() and immediate.result().success)
        pump(.6)
        check('hold_now_bypasses_braking',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        check('restart_for_frozen_source',enable(True).success);pump(3)
        freeze_samples=True; pump(.7); n=counts['att']; pump(.3)
        check('frozen_source_stops_despite_fresh_receive',counts['att']==n and status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        freeze_samples=False;last_published[:]=[0.]*4; pump(.6)
        check('restart_for_invalid_source_clock',enable(True).success);pump(3)
        source_shift_us=-2000000;last_published[:]=[0.]*4;pump(.4);n=counts['att'];pump(.3)
        check('invalid_source_age_still_stops',counts['att']==n and status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        check('only_mode_commands_after_recovery_tests',all(m.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE for m in commands))
        text=log_path.read_text()
        check('clock_discontinuities_logged',text.count('DDS sample clock discontinuity:')>=4)
        check('no_clock_fault_on_valid_resync', 'controller fault 3' not in text)
        check('normal_hold_dwell_logged','Low-speed level dwell complete; requesting Hold.' in text)
        check('normal_hold_confirmation_logged','Disabled: Hold/mode change confirmed.' in text)
        source_shift_us=0; last_published[:]=[0.]*4; pump(.6)
        for height in [120.,35.]:
            pos.z=-height;last_published[1]=0.;pump(.2)
            entry=enable(True)
            check('recapture_'+str(height),entry.success and ('%.6f'%height) in entry.message)
            pump(3)
            check('new_height_offboard_'+str(height),status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
            stop=hold_client.call_async(Trigger.Request());pump(.6)
        for delta in [5.,-5.,10.,-10.]:
            pos.z=-60.;last_published[1]=0.;pump(.3)
            check('entry_boundary_'+str(delta),enable(True).success);pump(3)
            pos.z=-(60+delta);last_published[1]=0.;pump(.2)
            if abs(delta)==5:
                check('five_m_brakes_without_immediate_hold_'+str(delta),status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
                stop=hold_client.call_async(Trigger.Request());pump(.6)
            else:
                check('ten_m_requests_hold_'+str(delta),status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
                n=counts['att'];pump(.2);check('ten_m_stops_output_'+str(delta),counts['att']==n)
        pos.z=-60.;last_published[1]=0.;pump(.3)
        check('entry_for_priming_drift',enable(True).success)
        pos.z=-60.7;last_published[1]=0.;pump(.3)
        n=counts['heartbeat'];pump(.2)
        check('captured_reference_not_following_priming_drift',counts['heartbeat']==n and status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        text=log_path.read_text()
        check('both_five_m_cases_logged',text.count('early height/vertical-speed recovery')>=2)
        check('both_ten_m_cases_logged',text.count('Disabled: height/vertical-speed envelope')>=2)
        check('no_arm_takeoff_in_height_tests',all(m.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE for m in commands))
        pos.z=-60.;pos.x=0.;pos.vx=0.;last_published[1]=0.;pump(.3)
        check('entry_distance_budget',enable(True).success);pump(3)
        pos.x=PROFILE["planned_brake_distance_m"]-100.;pos.vx=110.;last_published[1]=0.;pump(.25)
        check('distance_budget_brakes',status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        stop=hold_client.call_async(Trigger.Request());pump(.6)
        pos.x=0.;pos.vx=0.;last_published[1]=0.;pump(.3)
        check('entry_distance_boundary',enable(True).success);pump(3)
        pos.x=PROFILE["forward_distance_limit_m"];last_published[1]=0.;pump(.3)
        check('distance_boundary_requests_hold',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        n=counts['att'];pump(.2);check('distance_boundary_stops_output',counts['att']==n)
        pos.x=100.;pos.vx=0.;last_published[1]=0.;pump(.3)
        check('entry_planned_braking',enable(True).success);pump(3)
        pos.x=100.+PROFILE["planned_brake_distance_m"];last_published[1]=0.;pump(.25)
        check('planned_point_continues_offboard_braking',status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        pump(4)
        check('planned_point_low_speed_hold',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        n=counts['att'];pump(.3);check('planned_point_output_stops_after_hold',counts['att']==n)
        pos.x=0.;last_published[1]=0.;pump(.3)
        check('entry_xy_reset',enable(True).success);pump(3)
        pos.xy_reset_counter+=1;pump(.3)
        check('xy_reset_stops_distance_control',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        text=log_path.read_text()
        check('distance_budget_logged','Controlled recovery: forward distance stopping budget' in text)
        check('distance_boundary_logged','Disabled: forward distance boundary exceeded' in text)
        check('planned_point_logged','Controlled recovery: planned braking distance reached' in text)
        pos.xy_reset_counter=0;pos.x=0.;pos.vx=0.;last_published[:]=[0.]*4;pump(.3)
        check('entry_actuator_watchdog',enable(True).success);pump(3)
        actuator_enabled=False;pump(.4);n=counts['att'];pump(.2)
        check('actuator_feedback_loss_requests_hold',status.nav_state==VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        check('actuator_feedback_loss_stops_output',counts['att']==n)
        check('entry_rejects_missing_actuator_feedback',not enable(True).success)
        actuator_enabled=True;pump(.3)
        motors.control[0]=float('nan');pump(.2)
        check('entry_rejects_invalid_motor_feedback',not enable(True).success)
        motors.control[0]=.188;pump(.3)
        check('no_arm_takeoff_after_actuator_tests',all(m.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE for m in commands))
        report['passed']=True
    finally:
        process.terminate()
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
        log.close()
        node.destroy_node(); rclpy.shutdown()
        (ROOT/'verification'/f'{report_name}.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))

if __name__=='__main__': main()
