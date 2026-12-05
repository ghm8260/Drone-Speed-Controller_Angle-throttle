from pathlib import Path
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).resolve().parent
fig,axes=plt.subplots(2,2,figsize=(12,7),layout='constrained')
for mode,label,color in [('baseline','Baseline (8 s, 20 deg/s, 0.15/s)','#737373'),('full','Coordinated transition + vertical DOB','#1677b8')]:
 rows=list(csv.DictReader((p/(mode+'_lag50_drag100_support25.csv')).open()))
 t=[float(r['t']) for r in rows]
 for ax,key,scale,offset in [(axes[0,0],'speed',3.6,0),(axes[0,1],'h',1,-60),(axes[1,0],'u',100,0),(axes[1,1],'x',1,0)]:
  ax.plot(t,[float(r[key])*scale+offset for r in rows],label=label,color=color,lw=1.6)
axes[0,0].axhline(280,color='#888888',ls=':',lw=1);axes[0,0].set(ylabel='Horizontal speed (km/h)',xlim=(0,16))
axes[0,1].set(ylabel='Height error (m)')
axes[1,0].set(ylabel='Collective command (%)')
axes[1,1].axhline(1500,color='#a66b00',ls='--',label='Planned braking: 1500 m')
axes[1,1].axhline(2000,color='#b53a33',ls='--',label='Forward boundary: 2000 m')
axes[1,1].set(ylabel='Forward distance (m)')
for ax in axes.flat:ax.set_xlabel('Time after control start (s)');ax.grid(alpha=.2)
axes[0,0].legend(fontsize=8,loc='lower right');axes[1,1].legend(fontsize=8,loc='lower right')
fig.suptitle('Offline comparison | attitude lag 0.5 s | cap 80% | aero 25%\nFixed T022 force model; traces end at Hold handover readiness, not actual PX4 Hold',fontsize=12)
fig.savefig(p/'comparison.png',dpi=150)
