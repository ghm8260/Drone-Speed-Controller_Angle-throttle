"""Isolated software-only PX4/Gazebo verification. Never connects a hardware FC."""
from pathlib import Path
import os,sys,time,subprocess,json,signal,hashlib,math,re,csv
from pymavlink import mavutil
import pexpect
ROOT=Path(__file__).resolve().parents[2]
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
 subprocess.run(['python3',str(Path(__file__).parent/'prepare.py'),'--mode',os.environ.get('SCHEDULER_REDISTRIBUTION','off')],check=True,stdout=subprocess.DEVNULL)
 run=Path(latest.read_text().strip()).resolve()
finally:latest.write_bytes(old)
assert run.parent==ROOT/'sitl/runs'
(run/'ISOLATED_SOFTWARE_TEST').write_text('Domain91 / XRCE8891 / unique Gazebo partition / localhost RC link only\n')
frame=run/'etc/init.d-posix/airframes/4071_gz_velocity_t022'
takeoff=float(os.environ.get('VELOCITY_TEST_TAKEOFF_M','50'))
assert 20<=takeoff<=100 and math.isfinite(takeoff)
rc_params={'COM_RC_IN_MODE':0,'RC_MAP_ROLL':1,'RC_MAP_PITCH':2,'RC_MAP_THROTTLE':3,'RC_MAP_YAW':4,
 'RC_MAP_FLTMODE':5,'COM_FLTMODE1':4,'RC_MAP_OFFB_SW':8,'RC_OFFB_TH':.75,'RC_CHAN_CNT':8}
for i in range(1,9):
 rc_params.update({f'RC{i}_MIN':1000,f'RC{i}_MAX':2000,f'RC{i}_TRIM':1500,f'RC{i}_REV':1})
frame.write_text(frame.read_text()+f'\nparam set UXRCE_DDS_DOM_ID 91\nparam set UXRCE_DDS_PRT 8891\nparam set MIS_TAKEOFF_ALT {takeoff}\n'+''.join(f'param set {k} {v}\n' for k,v in rc_params.items()))
# No telemetry/commands to QGC, serial or any network vehicle.
mav=run/'etc/init.d-posix/px4-rc.mavlink';mav.write_text('#!/bin/sh\n# Isolated software-only test: no MAVLink instances.\n')
manifest=json.loads((run/'manifest.json').read_text())
for f in [frame,mav]:manifest['files'][str(f.relative_to(run))]=hashlib.sha256(f.read_bytes()).hexdigest()
manifest['automated_validation']={'software_only':True,'domain':91,'agent_port':8891,'default_mavlink_disabled':True,'test_mavlink_endpoint':'127.0.0.1:14591','autonomous_sim_takeoff':True,'takeoff_m':takeoff}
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
result={'run':str(run),'passed':False,'software_only':True,'checks':[], 'rc_path':'loopback MAVLink RC_CHANNELS_OVERRIDE -> input_rc -> rc_update -> manual_control -> commander'}
diagnostics=[]
samples=[];segment='setup';rc_pwm=1000;last_rc=0;link=None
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
 from px4_msgs.msg import VehicleStatus,VehicleLocalPosition,VehicleAttitude,VehicleAngularVelocity,ActuatorMotors,ControlAllocatorStatus,InputRc,VehicleCommand,VehicleAttitudeSetpoint,OffboardControlMode
 from std_msgs.msg import String
 from std_srvs.srv import SetBool
 rclpy.init();node=rclpy.create_node('isolated_braking_validation')
 values={};subs=[]
 def receive(key):
  def cb(msg):
   values[key]=msg
   if key=='diag': diagnostics.append({'wall':time.time(),'data':msg.data})
   if key=='pos':
    samples.append({'segment':segment,'t':msg.timestamp_sample*1e-6,'x':msg.x,'y':msg.y,'h':-msg.z,
      'vx':msg.vx,'vy':msg.vy,'vz':msg.vz,'nav':int(values['status'].nav_state) if 'status' in values else -1})
  return cb
 commands=[];setpoints=[];heartbeats=[];sent_collectives=[]
 def count_command(m):commands.append({'command':int(m.command),'param2':float(m.param2)})
 v=VehicleCommand.MESSAGE_VERSION
 subs.append(node.create_subscription(VehicleCommand,'/fmu/in/vehicle_command'+(f'_v{v}' if v else ''),count_command,10))
 v=VehicleAttitudeSetpoint.MESSAGE_VERSION
 subs.append(node.create_subscription(VehicleAttitudeSetpoint,'/fmu/in/vehicle_attitude_setpoint'+(f'_v{v}' if v else ''),lambda m:(setpoints.append(time.monotonic()),sent_collectives.append(-float(m.thrust_body[2]))),10))
 subs.append(node.create_subscription(OffboardControlMode,'/fmu/in/offboard_control_mode',lambda m:heartbeats.append(time.monotonic()),10))
 for key,cls,name in [('status',VehicleStatus,'vehicle_status'),('pos',VehicleLocalPosition,'vehicle_local_position'),
                       ('rates',VehicleAngularVelocity,'vehicle_angular_velocity'),('motors',ActuatorMotors,'actuator_motors'),
                       ('alloc',ControlAllocatorStatus,'control_allocator_status'),('rc',InputRc,'input_rc')]:
  version=getattr(cls,'MESSAGE_VERSION',0)
  subs.append(node.create_subscription(cls,'/fmu/out/'+name+(f'_v{version}' if version else ''),receive(key),qos_profile_sensor_data))
 subs.append(node.create_subscription(String,'/velocity_offboard/status',receive('diag'),10))
 def pump(seconds):
  global last_rc
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   if link is not None and time.monotonic()-last_rc>=.02:
    last_rc=time.monotonic()
    link.mav.rc_channels_override_send(1,1,1500,1500,1500,1500,1000,1000,1000,rc_pwm)
   rclpy.spin_once(node,timeout_sec=.005)
   try:px.read_nonblocking(20000,timeout=0)
   except pexpect.TIMEOUT:pass
   except pexpect.EOF:raise RuntimeError('PX4 exited')
 def wait_for(pred,seconds,label):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   pump(.1)
   if pred():print(label,flush=True);return
  raise RuntimeError('Timed out: '+label+'; received='+str(list(values)))
 wait_for(lambda:all(k in values for k in ['status','pos','rates','motors','alloc']),60,'DDS vehicle telemetry received')
 loaded=[]
 for maps in Path('/proc').glob('[0-9]*/maps'):
  try:
   for line in maps.read_text().splitlines():
    if 'libThrottleSchedulerPX4.so' in line:loaded.append(line.split()[-1])
  except (PermissionError,ProcessLookupError,FileNotFoundError):pass
 expected=str(run/'plugins/libThrottleSchedulerPX4.so')
 result['loaded_scheduler_paths']=sorted(set(loaded))
 assert expected in loaded, 'Unexpected scheduler plugin loaded: '+str(loaded)
 assert all(x==expected for x in loaded),'Another scheduler is loaded'
 print('Verified actual scheduler shared-library path',expected,flush=True)

 px.sendline('mavlink start -u 14591 -o 14592 -t 127.0.0.1 -m onboard -r 100000')
 link=mavutil.mavlink_connection('udpout:127.0.0.1:14591',source_system=254)
 wait_for(lambda:all(k in values for k in ['status','pos','rates','motors','alloc','rc']),45,'DDS state and RC telemetry received')
 start([str(run/'controller'),'--ros-args','--params-file',str(run/'controller.yaml')],'controller.log')
 wait_for(lambda:'diag' in values and 'feedback=1' in values['diag'].data,15,'Controller feedback=1')
 pump(8)
 assert values['status'].arming_state!=2
 px.sendline('commander takeoff')
 wait_for(lambda:values['status'].arming_state==2 and values['status'].nav_state==4 and
  abs(values['pos'].vz)<.15 and math.hypot(values['pos'].vx,values['pos'].vy)<.15 and -values['pos'].z>takeoff-1,70,'Airborne stable Hold')
 pump(3)
 def check(label,ok):
  result['checks'].append({'name':label,'passed':bool(ok)});print(label,ok,flush=True)
 def diagnostic():return values.get('diag',String()).data
 def ready():return 'rc_ready=1' in diagnostic() and 'rc_switch=0' in diagnostic()
 wait_for(ready,20,'RC ready with switch OFF')
 check('ready_without_attitude_output',len(setpoints)==0)
 segment='full';rc_pwm=2000
 wait_for(lambda:values['status'].nav_state==14 and 'stage=3 ' in diagnostic(),10,'RC entry starts full flight')
 wait_for(lambda:values['status'].nav_state!=14,180,'Full flight exits Offboard')
 check('automatic_exit_is_hold',values['status'].nav_state==4)
 hold_start=values['pos'].timestamp_sample*1e-6
 wait_for(lambda:values['pos'].timestamp_sample*1e-6>=hold_start+31,75,'31 simulation seconds stable Hold')
 text=(run/'controller.log').read_text()
 check('normal_braking_handover_logged','Low-speed level dwell complete; requesting Hold.' in text)
 result['brake_reason']=re.findall(r'Controlled recovery: (.*?);',text)
 check('distance_braking_logged',any(x in ('planned braking distance reached','forward distance stopping budget') for x in result['brake_reason']))
 check('held_on_does_not_reenter',values['status'].nav_state==4 and 'stage=0 ' in diagnostic() and 'rc_ready=0' in diagnostic())
 check('no_fault_during_full_flight','controller fault' not in text and 'RC feedback lost' not in text)
 captures=re.findall(r'RC Offboard entry confirmed; captured h=([\d.+-]+) x=([\d.+-]+) y=([\d.+-]+) yaw=([\d.+-]+)',text)
 check('one_reference_capture',len(captures)==1)
 h0,x0,y0,yaw=map(float,captures[0]);full=[r for r in samples if r['segment']=='full']
 for r in full:
  r['forward']=(r['x']-x0)*math.cos(yaw)+(r['y']-y0)*math.sin(yaw)
  r['vforward']=r['vx']*math.cos(yaw)+r['vy']*math.sin(yaw)
  r['speed']=math.hypot(r['vx'],r['vy'])
 flight=[r for r in full if r['nav']==14]
 stop_start=None;stopped=None
 # Search after automatic Hold, using <=0.1m/s maintained for >=1 second.
 for r in full:
  if r['t']<hold_start:continue
  if r['speed']<=.1:
   if stop_start is None:stop_start=r['t']
   if r['t']-stop_start>=1:stopped=r;break
  else:stop_start=None
 metrics={'reference_height_m':h0,'reference_x_m':x0,'reference_y_m':y0,
  'max_speed_kmh':max(r['speed'] for r in full)*3.6,
  'height_min_delta_m':min(r['h']-h0 for r in full),'height_max_delta_m':max(r['h']-h0 for r in full),
  'max_forward_m':max(r['forward'] for r in full),'stopped_forward_m':stopped['forward'] if stopped else None,
  'last_height_error_m':full[-1]['h']-h0,'last_speed_mps':full[-1]['speed'],
  'minimum_forward_velocity_mps':min(r['vforward'] for r in full)}
 result['full_flight_metrics']=metrics
 check('stopped_inside_2000m',stopped is not None and metrics['max_forward_m']<2000)
 check('height_within_5m',max(abs(metrics['height_min_delta_m']),abs(metrics['height_max_delta_m']))<5)
 result['no_material_reverse_motion']=metrics['minimum_forward_velocity_mps']>-.15
 check('stable_hold_height_speed',abs(metrics['last_height_error_m'])<.3 and metrics['last_speed_mps']<.1)
 check('controller_only_requests_hold',all(c['command']==176 and c['param2']==4 for c in commands))
 initial=float(re.search(r'Entry collective captured: initial=([0-9.]+)',text)[1]);result['captured_initial_collective']=initial;result['first_sent_collective']=sent_collectives[0]
 check('bumpless_entry_collective',abs(sent_collectives[0]-initial)<.005)
 result['passed']=all(c['passed'] for c in result['checks'])
 result['ending']='Owned software test ended in Hold; no external vehicle connection'
except Exception as e:
 result['passed']=False;result['error']=repr(e);print('VALIDATION ERROR',repr(e),flush=True)
finally:
 (run/'diagnostics.json').write_text(json.dumps(diagnostics))
 result['scheduler_redistribution']=os.environ.get('SCHEDULER_REDISTRIBUTION','off')
 (run/'automated_result.json').write_text(json.dumps(result,indent=2))
 if samples:
  with (run/'rc_trace.csv').open('w') as f:
   writer=csv.DictWriter(f,fieldnames=['segment','t','x','y','h','vx','vy','vz','nav'],extrasaction='ignore');writer.writeheader();writer.writerows(samples)
 if link is not None:link.close()
 # Stop PX4 before its lockstep Gazebo server, and always clean every owned process.
 if px is not None and px.isalive():
  px.sendline('shutdown')
  try:px.expect(pexpect.EOF,timeout=8)
  except (pexpect.TIMEOUT,pexpect.EOF):
   if px.isalive():px.terminate(force=True)
 for proc in reversed(procs):
  if proc.poll() is None:
   for sig in [signal.SIGINT,signal.SIGTERM,signal.SIGKILL]:
    if proc.poll() is not None:break
    try:os.killpg(proc.pid,sig)
    except ProcessLookupError:break
    try:proc.wait(timeout=5)
    except subprocess.TimeoutExpired:pass
 for stream in streams:stream.close()
 if node is not None:node.destroy_node();rclpy.shutdown()
(Path(__file__).parent/('result_'+os.environ['MISMATCH_CASE']+'.json')).write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2),flush=True)
if not result['passed']:sys.exit(1)
