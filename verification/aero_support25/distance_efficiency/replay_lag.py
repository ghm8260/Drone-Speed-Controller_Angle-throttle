from pathlib import Path
import json,numpy as np
from pyulog import ULog
P=Path(__file__).resolve().parents[3]
R=P/'sitl/runs/20261205T092706339737Z'
s=json.loads((R/'analysis_route1500/summary.json').read_text())
u=ULog(str(next(R.rglob('*.ulg'))))
a=u.get_dataset('vehicle_attitude').data
b=u.get_dataset('vehicle_attitude_setpoint').data
pos=u.get_dataset('vehicle_local_position').data
ta=a['timestamp']*1e-6;tb=b['timestamp']*1e-6;t=pos['timestamp']*1e-6
q=np.column_stack([a[f'q[{i}]'] for i in range(4)]).astype(float);q/=np.linalg.norm(q,axis=1)[:,None]
c=np.column_stack([b[f'q_d[{i}]'] for i in range(4)]).astype(float);c/=np.linalg.norm(c,axis=1)[:,None]
t=t[(t>=s['px4_start_s']+.1)&(t<s['px4_start_s']+s['recovery_start_from_entry_s'])]
actual=q[np.clip(np.searchsorted(ta,t,side='right')-1,0,len(ta)-1)]
cmd=c[np.clip(np.searchsorted(tb,t,side='right')-1,0,len(tb)-1)]
rate=2*np.arccos(np.clip(np.abs(np.sum(actual[:-1]*actual[1:],axis=1)),-1,1))/np.diff(t)
err=2*np.arccos(np.clip(np.abs(np.sum(cmd[1:]*actual[1:],axis=1)),-1,1))
eligible=(rate>=np.deg2rad(2))&(err>=np.deg2rad(.5))
lag=err[eligible]/rate[eligible]
r={'scope':'retrospective ULog timestamp approximation, not new closed-loop flight',
   'eligible_samples':int(eligible.sum()),'estimated_lag_max_s':float(lag.max()),
   'estimated_lag_median_s':float(np.median(lag)),
   'capped_lag_s':float(min(2.5,lag.max())),
   'extra_response_s':float(4*max(0,min(2.5,lag.max())-.5))}
(Path(__file__).parent/'measured_lag_replay.json').write_text(json.dumps(r,indent=2))
print(json.dumps(r,indent=2))
