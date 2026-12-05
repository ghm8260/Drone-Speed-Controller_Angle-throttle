from pathlib import Path
import os
here=Path(__file__).resolve().parent
px=Path(os.environ.get('VELOCITY_PX4',str(Path.home()/'PX4-Autopilot')))
target=px/'src/modules/uxrce_dds_client/dds_topics.yaml'
before=(here/'dds_topics.before.yaml').read_text()
after=(here/'dds_topics.after.yaml').read_text()
old=target.read_text()
block_old='  # - topic: /fmu/out/vehicle_angular_velocity\n  #   type: px4_msgs::msg::VehicleAngularVelocity'
start=after.index('  - topic: /fmu/out/vehicle_angular_velocity')
end=after.index('  - topic: /fmu/out/vehicle_land_detected',start)
block_new=after[start:end].rstrip()
if block_new in old:print('Actuator DDS publications already present')
elif block_old in old:
 target.write_text(old.replace(block_old,block_new));print('Added actuator DDS publications')
else:raise RuntimeError('DDS file differs; inspect before patching')
