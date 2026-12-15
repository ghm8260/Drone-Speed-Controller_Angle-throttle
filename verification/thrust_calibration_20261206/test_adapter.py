"""Synthetic ROS2 peers, isolated domain 87, no aircraft or simulator."""
from pathlib import Path
import os,time,json,subprocess,math,yaml
assert os.environ['ROS_DOMAIN_ID']=='87'
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from px4_msgs.msg import VehicleAttitude,VehicleLocalPosition,VehicleStatus,VehicleLandDetected,VehicleAngularVelocity,ActuatorMotors,ControlAllocatorStatus,InputRc,VehicleCommand,VehicleAttitudeSetpoint,OffboardControlMode
from std_msgs.msg import String
from std_srvs.srv import SetBool
ROOT=Path(__file__).resolve().parents[2];HERE=Path(__file__).parent
rclpy.init();node=rclpy.create_node('rc_adapter_peer')
def topic(cls,name):
 v=getattr(cls,'MESSAGE_VERSION',0);return '/fmu/'+name+(f'_v{v}' if v else '')
classes=[VehicleAttitude,VehicleLocalPosition,VehicleStatus,VehicleLandDetected,VehicleAngularVelocity,ActuatorMotors,ControlAllocatorStatus,InputRc]
names=['vehicle_attitude','vehicle_local_position','vehicle_status','vehicle_land_detected','vehicle_angular_velocity','actuator_motors','control_allocator_status','input_rc']
msgs=[c() for c in classes];pubs=[node.create_publisher(c,topic(c,'out/'+n),qos) for c,n in zip(classes,names)]
att,pos,status,land,rates,motors,alloc,rc=msgs
att.q=[1.,0.,0.,0.];pos.z=-20.;pos.z_valid=pos.v_z_valid=pos.xy_valid=pos.v_xy_valid=True
status.arming_state=2;status.nav_state=4;status.system_id=1;status.component_id=1
hover=.188*9.798261091/(9.81*.7)
land.landed=False;motors.control=[hover]*4+[float('nan')]*8;alloc.torque_setpoint_achieved=True
hold=VehicleAttitudeSetpoint();hold.thrust_body=[0.,0.,-hover]
msgs.append(hold);pubs.append(node.create_publisher(VehicleAttitudeSetpoint,topic(VehicleAttitudeSetpoint,'out/vehicle_attitude_setpoint'),qos))
rc.channel_count=8;rc.values=[1500]*18;rc.values[7]=1000
counts={'hb':0,'att':0};commands=[];outputs=[];diag=[''];send_rc=True;send_hover=True
subs=[]
def command(m):
 commands.append(m)
 if m.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE and m.param2==4:status.nav_state=4
subs.append(node.create_subscription(VehicleCommand,topic(VehicleCommand,'in/vehicle_command'),command,10))
def output(m):counts['att']+=1;outputs.append(m)
subs.append(node.create_subscription(VehicleAttitudeSetpoint,topic(VehicleAttitudeSetpoint,'in/vehicle_attitude_setpoint'),output,10))
subs.append(node.create_subscription(OffboardControlMode,'/fmu/in/offboard_control_mode',lambda m:counts.update(hb=counts['hb']+1),10))
subs.append(node.create_subscription(String,'/velocity_offboard/status',lambda m:diag.__setitem__(0,m.data),10))
def pump(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  stamp=node.get_clock().now().nanoseconds//1000
  for i,(pub,m) in enumerate(zip(pubs,msgs)):
   if i==7 and not send_rc:continue
   if i==8 and not send_hover:continue
   m.timestamp=stamp
   if hasattr(m,'timestamp_sample'):m.timestamp_sample=stamp
   pub.publish(m)
  for _ in range(30):rclpy.spin_once(node,timeout_sec=0)
  time.sleep(.01)
checks=[]
def check(name,ok):
 checks.append({'name':name,'passed':bool(ok)});print(name,ok,flush=True);assert ok,name
log=(HERE/'adapter.log').open('w')
profile=yaml.safe_load((ROOT/'config/controller.yaml').read_text());profile['velocity_offboard']['ros__parameters']['thrust_effectiveness_scale']=.7
(HERE/'adapter_config.yaml').write_text(yaml.safe_dump(profile,sort_keys=False))
proc=subprocess.Popen([str(ROOT/'verification/aero_support25/install/velocity_offboard/lib/velocity_offboard/controller'),'--ros-args','--params-file',str(HERE/'adapter_config.yaml')],stdout=log,stderr=subprocess.STDOUT)
passed=False
try:
 # Switch held ON at startup may not attach, even if another sender selected Offboard.
 rc.values[7]=2000;send_hover=False;pump(2)
 check('startup_on_no_heartbeat_or_attitude',counts=={'hb':0,'att':0})
 rc.values[7]=1000;send_hover=False;pump(3)
 check('missing_hold_output_blocks_ready',counts=={'hb':0,'att':0} and 'rc_ready=0' in diag[0])
 send_hover=True;pump(5.2)
 check('ready_heartbeat_without_attitude',counts['hb']>100 and counts['att']==0 and 'rc_ready=1' in diag[0])
 client=node.create_client(SetBool,'/velocity_offboard/enable');assert client.wait_for_service(timeout_sec=3)
 fut=client.call_async(SetBool.Request(data=True));pump(.3)
 check('service_cannot_bypass_rc',fut.done() and not fut.result().success)
 rc.values[7]=2000;pump(.15)
 check('on_switch_waits_actual_mode',counts['att']==0 and not commands)
 status.nav_state=14;pump(.3)
 check('actual_mode_starts_control',counts['att']>5)
 check('initial_output_matches_observed_nondefault_hover',abs(outputs[0].thrust_body[2]+hover)<1e-6)
 rc.values[7]=1000;status.nav_state=3;pump(.4);n=counts['att'];nc=len(commands);pump(.4)
 check('manual_position_override_stops_without_mode_command',counts['att']==n and len(commands)==nc and status.nav_state==3)
 status.nav_state=4;pos.z=-42.;pos.x=123.;pump(5.2)
 status.nav_state=14;pump(.15)
 check('mode_before_rc_waits_without_output',counts['att']==n and status.nav_state==14)
 rc.values[7]=2000;pump(.5)
 check('reentry_recaptures_height',counts['att']>n and 'captured h=42.000 x=123.000' in (HERE/'adapter.log').read_text())
 fut=client.call_async(SetBool.Request(data=False));pump(.3)
 check('normal_stop_accepted',fut.done() and fut.result().success)
 for _ in range(120):
  pump(.1)
  if status.nav_state==4:break
 check('controlled_braking_returns_hold',status.nav_state==4 and 'Low-speed level dwell complete' in (HERE/'adapter.log').read_text())
 pump(.4);n=counts['att'];nh=counts['hb'];pump(3)
 check('held_on_after_hold_does_not_restart',counts['att']==n and counts['hb']==nh and status.nav_state==4)
 rc.values[7]=1000;pump(5);rc.values[7]=2000;pump(.1);status.nav_state=14;pump(.3)
 check('off_on_after_normal_hold_reenters',counts['att']>n)
 send_rc=False;pump(.9);n=counts['att'];pump(.3)
 check('rc_loss_requests_hold_and_stops',status.nav_state==4 and counts['att']==n)
 send_rc=True;pump(1);check('rc_return_held_on_locked',counts['att']==n)
 rc.values[7]=1000;pump(5.2);status.nav_state=14;pump(.8)
 check('mode_without_rc_on_grace_expires',status.nav_state==4 and counts['att']==n)
 pump(5.2);rc.values[7]=2000;pump(3.8)
 check('rc_on_without_px4_confirmation_times_out',status.nav_state==4 and counts['att']==n)
 check('never_requests_offboard_or_arm',all(m.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE and m.param2==4 for m in commands))
 passed=True
finally:
 proc.terminate();proc.wait(timeout=5);log.close();node.destroy_node();rclpy.shutdown()
 (HERE/'adapter_results.json').write_text(json.dumps({'passed':passed,'scope':'synthetic DDS only','checks':checks},indent=2))
