from pathlib import Path
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).parent
rows=list(csv.DictReader((p/'production_lag25_drag100_support25.csv').open()))
def data(k):return [float(r[k]) for r in rows]
t=data('t');x=data('x')
rec=next(float(r['t']) for r in rows if r['phase']=='5')
fig,axes=plt.subplots(4,1,figsize=(10,9),sharex=True,constrained_layout=True)
axes[0].plot(t,[v*3.6 for v in data('speed')]);axes[0].set_ylabel('Speed (km/h)')
axes[1].plot(t,x);axes[1].axhline(1500,ls='--',color='orange',label='Brake point 1500m');axes[1].axhline(2000,ls='--',color='red',label='Boundary 2000m');axes[1].set_ylabel('Forward distance (m)');axes[1].legend(loc='upper left',fontsize=8)
axes[2].plot(t,[v-60 for v in data('h')]);axes[2].axhline(0,color='gray',lw=.8);axes[2].set_ylabel('Height error (m)')
axes[3].plot(t,[v*100 for v in data('u')]);axes[3].set_ylabel('Collective command (%)');axes[3].set_xlabel('Time since controller start (s)')
for ax in axes:ax.grid(alpha=.25);ax.axvline(rec,color='orange',ls='--');ax.axvline(t[-1],color='green',ls=':')
fig.suptitle('OFFLINE core simulation — not a PX4/Gazebo flight\n80% cap / support25 / attitude lag 0.25s; orange: braking, green: handover ready')
fig.savefig(p/'nominal_result.png',dpi=150)
