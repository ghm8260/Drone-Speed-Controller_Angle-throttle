from pathlib import Path
import json,numpy as np
from pyulog import ULog
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).resolve().parent
data=json.loads((p/'sitl_comparison.json').read_text())
fig,axs=plt.subplots(1,2,figsize=(12,4.6),layout='constrained')
for d,label,color in [(data['baseline'],'Before','#d97706'),(data['candidates'][-2],'Predictive braking','#2563eb')]:
 run=Path(d['run']);u=ULog(str(next(run.rglob('*.ulg'))))
 rec=d['entry_s']+d['brake_after_entry_s']
 sp=u.get_dataset('vehicle_attitude_setpoint').data
 t=sp['timestamp']*1e-6-rec;mask=(t>=0)&(t<=3)
 axs[0].plot(t[mask],-sp['thrust_body[2]'][mask]*100,label=label,color=color)
 pos=u.get_dataset('vehicle_local_position').data
 t=pos['timestamp']*1e-6-rec;mask=(t>=0)&(t<=13)
 axs[1].plot(t[mask],-pos['z'][mask]-d['reference_height_m'],label=label,color=color)
axs[0].set(xlabel='After braking request (s)',ylabel='Collective command (%)',title='Initial thrust reversal')
axs[1].set(xlabel='After braking request (s)',ylabel='Height error (m)',title='Height recovery')
for ax in axs:ax.grid(alpha=.25);ax.legend()
fig.suptitle('Actual PX4/Gazebo SITL | same 85% cap, aero25 and T022 dynamics')
fig.savefig(p/'comparison.png',dpi=150)
