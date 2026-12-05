from pathlib import Path
import json
import numpy as np
from pyulog import ULog
ROOT=Path(__file__).resolve().parents[1]
RUN=Path((ROOT/"sitl/latest_run.txt").read_text().strip())
OUT=RUN/"analysis_offboard";OUT.mkdir(exist_ok=True)
path=sorted(RUN.glob("log/**/*.ulg"))[-1]
names=["vehicle_status","vehicle_local_position","vehicle_attitude","vehicle_attitude_setpoint","vehicle_thrust_setpoint","actuator_motors","vehicle_command","vehicle_command_ack","timesync_status","vehicle_angular_velocity","vehicle_rates_setpoint"]
u=ULog(str(path),message_name_filter_list=names)
print("ulog",path,"start",u.start_timestamp,"end",u.last_timestamp)
for d in u.data_list:
 print(d.name,d.multi_id,len(d.data["timestamp"]),list(d.data)[:60])
status=u.get_dataset("vehicle_status").data
nav=status["nav_state"]; t=status["timestamp"]*1e-6
changes=np.r_[0,np.where(nav[1:]!=nav[:-1])[0]+1]
print("NAV",[(float(t[i]),int(nav[i])) for i in changes])
off=np.where(nav==14)[0]
assert len(off),"No actual Offboard samples"
end_i=off[-1]+1
end=float(t[end_i]) if end_i<len(t) else float(t[off[-1]])
start_idx=off[-1]
while start_idx>0 and nav[start_idx-1]==14:start_idx-=1
start=float(t[start_idx])
print("OFFBOARD_INTERVAL",start,end,end-start)
data={}
for d in u.data_list:
 if d.multi_id!=0: continue
 mask=(d.data["timestamp"]*1e-6>=start-3)&(d.data["timestamp"]*1e-6<=end+20)
 for k,v in d.data.items(): data[d.name+"__"+k]=v[mask]
np.savez_compressed(OUT/"ulog_window.npz",**data)
(OUT/"interval.json").write_text(json.dumps({"ulog":str(path),"px4_start_s":start,"px4_end_s":end,"duration_s":end-start,"source_bytes_at_parse_end":path.stat().st_size},indent=2))
