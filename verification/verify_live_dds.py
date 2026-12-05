#!/usr/bin/env python3
"""Observe actual SITL DDS traffic. Does not publish vehicle commands."""
from pathlib import Path
import json
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleStatus

def versioned(cls,name):
    version=cls.MESSAGE_VERSION
    return name+(f'_v{version}' if version else '')

def main():
    root=Path(__file__).resolve().parents[1]
    rclpy.init()
    node=rclpy.create_node('velocity_dds_readonly_check',start_parameter_services=False,enable_rosout=False)
    counts={'attitude':0,'local_position':0,'vehicle_status':0}
    ages={'attitude':[],'local_position':[]}
    controller_states=[]
    nav_states=set()
    def callback(key,msg):
        counts[key]+=1
        if hasattr(msg,'timestamp_sample'):
            ages[key].append(node.get_clock().now().nanoseconds*1e-9-msg.timestamp_sample*1e-6)
        if key=='vehicle_status': nav_states.add(int(msg.nav_state))
    subscriptions=[]
    for cls,key,name in [(VehicleAttitude,'attitude','vehicle_attitude'),
                         (VehicleLocalPosition,'local_position','vehicle_local_position'),
                         (VehicleStatus,'vehicle_status','vehicle_status')]:
        subscriptions.append(node.create_subscription(cls,versioned(cls,'/fmu/out/'+name),
            lambda msg,key=key:callback(key,msg),qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(String,'/velocity_offboard/status',
        lambda msg:controller_states.append(msg.data),qos_profile_sensor_data))
    begin=time.monotonic()
    while time.monotonic()-begin<12:
        rclpy.spin_once(node,timeout_sec=.1)
    report=dict(passed=all(v>0 for v in counts.values()) and len(controller_states)>=5 and
                all('feedback=1 ' in v for v in controller_states),
                scope='live read-only subscriptions; no arming, mode or setpoint publishing',
                observation_seconds=time.monotonic()-begin,counts=counts,
                controller_status_samples=len(controller_states),
                controller_feedback_all_one=bool(controller_states) and all('feedback=1 ' in v for v in controller_states),
                controller_states=controller_states,nav_states=sorted(nav_states),
                source_age_s={k:{'min':min(v),'max':max(v)} for k,v in ages.items() if v})
    (root/'verification/dds_live_verification.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    node.destroy_node();rclpy.shutdown()
    if not report['passed']: raise SystemExit(1)
if __name__=='__main__': main()
