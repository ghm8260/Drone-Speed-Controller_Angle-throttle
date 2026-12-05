"""Read-only DDS timing observer; never publishes aircraft commands."""
import json,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleAttitude,VehicleLocalPosition,VehicleStatus,VehicleLandDetected
rclpy.init()
node=rclpy.create_node("velocity_feedback_timing",start_parameter_services=False,enable_rosout=False)
stats={}; latest={}; subs=[]
for cls in [VehicleAttitude,VehicleLocalPosition,VehicleStatus,VehicleLandDetected]:
 name={"VehicleAttitude":"vehicle_attitude","VehicleLocalPosition":"vehicle_local_position","VehicleStatus":"vehicle_status","VehicleLandDetected":"vehicle_land_detected"}[cls.__name__]
 version=getattr(cls,"MESSAGE_VERSION",0)
 topic="/fmu/out/"+name+(f"_v{version}" if version else "")
 stats[name]={"count":0,"max_receive_gap_s":0,"max_source_age_s":0}
 def cb(m,n=name):
  t=time.monotonic()
  if n in latest: stats[n]["max_receive_gap_s"]=max(stats[n]["max_receive_gap_s"],t-latest[n][0])
  latest[n]=(t,m)
  stats[n]["count"]+=1
 subs.append(node.create_subscription(cls,topic,cb,qos_profile_sensor_data))
end=time.monotonic()+8
old_fail=set()
while time.monotonic()<end:
 rclpy.spin_once(node,timeout_sec=.005)
 for n,(received,m) in latest.items():
  age=node.get_clock().now().nanoseconds*1e-9-getattr(m,"timestamp_sample",m.timestamp)*1e-6
  stats[n]["max_source_age_s"]=max(stats[n]["max_source_age_s"],age)
  limit=.3 if n in ("vehicle_attitude","vehicle_local_position") else .8
  if age>limit or time.monotonic()-received>limit: old_fail.add(n)
report={"topics":stats,"original_watchdog_failures":sorted(old_fail),"scope":"read-only live SITL"}
print(json.dumps(report,indent=2))
(Path(__file__).parent/"feedback_timing_before_fix.json").write_text(json.dumps(report,indent=2))
node.destroy_node();rclpy.shutdown()
