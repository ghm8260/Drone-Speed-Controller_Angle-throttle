"""Isolated software-only PX4/Gazebo verification. Never connects a hardware FC."""
from pathlib import Path
import os,sys,time,subprocess,json,signal,hashlib,math
import pexpect
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'sitl'))
assert os.environ.get('ROS_DOMAIN_ID')=='91'
assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
PX=Path(os.environ['VELOCITY_PX4']).resolve()
binary=PX/'build/px4_sitl_default/bin/px4'
assert 'px4_sitl_default' in str(binary) and binary.is_file()
assert subprocess.run(['pgrep','-x','px4'],stdout=subprocess.DEVNULL).returncode!=0,'Stop user SITL first'
assert subprocess.run(['pgrep','-f','gz sim'],stdout=subprocess.DEVNULL).returncode!=0,'Stop user Gazebo first'
latest=ROOT/'sitl/latest_run.txt';old=latest.read_bytes()
try:
 subprocess.run(['python3',str(ROOT/'sitl/prepare.py'),'prepare'],check=True,stdout=subprocess.DEVNULL)
 run=Path(latest.read_text().strip()).resolve()
finally:latest.write_bytes(old)
assert run.parent==ROOT/'sitl/runs'
(run/'ISOLATED_SOFTWARE_TEST').write_text('Domain91 / XRCE8891 / unique Gazebo partition / no MAVLink\n')
frame=run/'etc/init.d-posix/airframes/4071_gz_velocity_t022'
takeoff=float(os.environ.get('VELOCITY_TEST_TAKEOFF_M','20'))
assert 20<=takeoff<=100 and math.isfinite(takeoff)
frame.write_text(frame.read_text()+f'\nparam set UXRCE_DDS_DOM_ID 91\nparam set UXRCE_DDS_PRT 8891\nparam set MIS_TAKEOFF_ALT {takeoff}\n')
# No telemetry/commands to QGC, serial or any network vehicle.
mav=run/'etc/init.d-posix/px4-rc.mavlink';mav.write_text('#!/bin/sh\n# Isolated software-only test: no MAVLink instances.\n')
manifest=json.loads((run/'manifest.json').read_text())
for f in [frame,mav]:manifest['files'][str(f.relative_to(run))]=hashlib.sha256(f.read_bytes()).hexdigest()
manifest['automated_validation']={'software_only':True,'domain':91,'agent_port':8891,'mavlink_disabled':True,'autonomous_sim_takeoff':True,'takeoff_m':takeoff}
(run/'manifest.json').write_text(json.dumps(manifest,indent=2))
(Path(__file__).parent/'latest_validation.txt').write_text(str(run)+'\n')
env=os.environ.copy()
for k in list(env):
 if k.startswith('PX4_'):env.pop(k)
env.update(GZ_PARTITION='velocity_brake_verify_'+str(os.getpid()),GZ_IP='127.0.0.1',
 GZ_SIM_RESOURCE_PATH=str(run/'simulation'),SDF_PATH=str(run/'simulation'),GZ_SIM_SYSTEM_PLUGIN_PATH=str(run/'plugins'),
 T022_DYNAMICS_LOG_DIR=str(run/'dynamics'),PX4_GZ_STANDALONE='1',PX4_GZ_WORLD='default',
 PX4_UXRCE_DDS_PORT='8891',PX4_GZ_MODEL_NAME='T022_0',PX4_SYS_AUTOSTART='4071',PX4_SIMULATOR='gz',PX4_SIM_MODEL='gz_velocity_t022')
procs=[];streams=[];px=None;node=None
result={'run':str(run),'passed':False,'software_only':True}
def start(args,name):
 stream=(run/name).open('w');streams.append(stream)
 proc=subprocess.Popen(args,env=env,cwd=run,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
 procs.append(proc);return proc
try:
 start([os.environ['VELOCITY_AGENT'],'udp4','-p','8891'],'agent.log')
 start(['gz','sim','-s','-r',str(run/'simulation/world.sdf')],'gazebo.log')
 time.sleep(3)
 pxlog=(run/'px4_console.log').open('w');streams.append(pxlog)
 px=pexpect.spawn(str(binary),['-w',str(run),'-s','etc/init.d-posix/rcS',str(run/'etc')],cwd=str(run),env=env,encoding='utf-8',timeout=30)
 px.logfile_read=pxlog
 import rclpy
 from rclpy.qos import qos_profile_sensor_data
 from px4_msgs.msg import VehicleStatus,VehicleLocalPosition,VehicleAttitude,VehicleAngularVelocity,ActuatorMotors,ControlAllocatorStatus
 from std_msgs.msg import String
 from std_srvs.srv import SetBool
 rclpy.init();node=rclpy.create_node('isolated_braking_validation')
 values={};subs=[]
 def receive(key):return lambda msg:values.update({key:msg})
 for key,cls,name in [('status',VehicleStatus,'vehicle_status'),('pos',VehicleLocalPosition,'vehicle_local_position'),
                       ('rates',VehicleAngularVelocity,'vehicle_angular_velocity'),('motors',ActuatorMotors,'actuator_motors'),
                       ('alloc',ControlAllocatorStatus,'control_allocator_status')]:
  version=getattr(cls,'MESSAGE_VERSION',0)
  subs.append(node.create_subscription(cls,'/fmu/out/'+name+(f'_v{version}' if version else ''),receive(key),qos_profile_sensor_data))
 subs.append(node.create_subscription(String,'/velocity_offboard/status',receive('diag'),10))
 def pump(seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   rclpy.spin_once(node,timeout_sec=.01)
   try:px.read_nonblocking(20000,timeout=0)
   except pexpect.TIMEOUT:pass
   except pexpect.EOF:raise RuntimeError('PX4 exited')
 def wait_for(pred,seconds,label):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   pump(.1)
   if pred():print(label,flush=True);return
  raise RuntimeError('Timed out: '+label)
 wait_for(lambda:all(k in values for k in ['status','pos','rates','motors','alloc']),45,'DDS actuator telemetry received')
 start([str(run/'controller'),'--ros-args','--params-file',str(run/'controller.yaml')],'controller.log')
 wait_for(lambda:'diag' in values and 'feedback=1' in values['diag'].data,15,'Controller feedback=1')
 pump(8)
 assert values['status'].arming_state!=2
 px.sendline('commander takeoff')
 wait_for(lambda:values['status'].arming_state==2 and values['status'].nav_state==4 and
  abs(values['pos'].vz)<.15 and math.hypot(values['pos'].vx,values['pos'].vy)<.15 and -values['pos'].z>takeoff-1,70,'Airborne stable Hold')
 pump(3)
 client=node.create_client(SetBool,'/velocity_offboard/enable')
 assert client.wait_for_service(timeout_sec=5)
 future=client.call_async(SetBool.Request(data=True))
 wait_for(lambda:future.done(),5,'Enable response')
 result['enable_message']=future.result().message
 assert future.result().success,result['enable_message']
 wait_for(lambda:values['status'].nav_state==14,8,'Actual Offboard')
 result['entry_px4_s']=values['pos'].timestamp_sample*1e-6
 wait_for(lambda:values['status'].nav_state!=14,100,'Offboard exit')
 result['exit_nav']=int(values['status'].nav_state);result['exit_diagnostic']=values['diag'].data
 assert result['exit_nav']==4
 hold_start=values['pos'].timestamp_sample*1e-6
 wait_for(lambda:values['pos'].timestamp_sample*1e-6>=hold_start+31,60,'31 simulation seconds Hold observation')
 result['last_height_m']=-float(values['pos'].z)
 result['last_speed_mps']=math.hypot(values['pos'].vx,values['pos'].vy)
 result['passed']=result['last_speed_mps']<.1
 result['ending']='Software test ended in stable Hold; owned simulator processes stopped'
except Exception as e:
 result['passed']=False;result['error']=repr(e);print('VALIDATION ERROR',repr(e),flush=True)
finally:
 (run/'automated_result.json').write_text(json.dumps(result,indent=2))
 # Owned test processes only. Never kill pre-existing or name-matched processes.
 for proc in reversed(procs):
  if proc.poll() is None:
   os.killpg(proc.pid,signal.SIGINT)
   try:proc.wait(timeout=5)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 if px is not None and px.isalive():
  px.sendline('shutdown')
  try:px.expect(pexpect.EOF,timeout=8)
  except pexpect.TIMEOUT:px.terminate(force=True)
 for stream in streams:stream.close()
 if node is not None:node.destroy_node();rclpy.shutdown()
result['transport_hold_observed']=result['passed']
try:
 with (run/'strict_analysis.log').open('w') as analysis_log:
  subprocess.run(['python3',str(Path(__file__).parent/'analyze_sitl.py'),str(run)],check=True,stdout=analysis_log,stderr=subprocess.STDOUT)
 strict=json.loads((run/'analysis_braking_authority/summary.json').read_text())
 result['passed']=result['passed'] and strict['passed']
 result['strict_failures']=strict['strict_pass_failure_reasons']
except Exception as error:
 result['passed']=False;result['analysis_error']=repr(error)
(run/'automated_result.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2),flush=True)
if not result['passed']:sys.exit(1)
