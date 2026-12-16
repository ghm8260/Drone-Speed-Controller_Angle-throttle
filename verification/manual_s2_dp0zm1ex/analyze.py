from pathlib import Path
import sys, numpy as np, json, csv, re, hashlib, math
from pyulog import ULog
d=Path(__file__).resolve().parent
r=d.parents[1]/'sitl/runs'/d.name
b=d.parent/'v261215_vs_s2_20261216/results'
path=next(r.glob('log/*/08_19_53.ulg'))
names='vehicle_status vehicle_local_position vehicle_attitude vehicle_attitude_setpoint vehicle_local_position_groundtruth vehicle_angular_velocity vehicle_land_detected battery_status failsafe_flags manual_control_switches manual_control_setpoint event vehicle_command input_rc vehicle_control_mode'.split()
u=ULog(str(path),message_name_filter_list=names)
st,p,a,sp,g,w,land,bat,fs,sw,mc,ev,cmd,rc,cm=[u.get_dataset(k).data for k in names]
def when(x,k,val,after=0):
 return int(x['timestamp'][(x['timestamp']>after)&(x[k]==val)][0])
on=when(st,'nav_state',14)
def ts(x):return (x['timestamp'].astype('i8')-on)/1e6

m=json.loads((r/'manifest.json').read_text())
plan=json.loads((b/'plan.json').read_text())
assert m['px4_binary_sha256']==plan['px4']
for k,v0 in {**plan['files']['S2'],'simulation/t022/model.sdf':plan['sdfs']['REF'],'controller.yaml':plan['yaml']}.items():
 assert hashlib.sha256((r/k).read_bytes()).hexdigest()==v0,k
H=(when(st,'nav_state',4,on)-on)/1e6
T=(when(sw,'offboard_switch',3,on)-on)/1e6
L=(when(fs,'manual_control_signal_lost',1,on)-on)/1e6
F=(when(st,'failsafe',1,on)-on)/1e6
R=(when(st,'nav_state',5,on)-on)/1e6
raw=(r/'controller.log').read_text()
h0,x0,y0,yaw=map(float,re.search(r'captured h=([\d.-]+) x=([\d.-]+) y=([\d.-]+) yaw=([\d.-]+)',raw).groups())
t,ta,tu,tg=map(ts,(p,a,sp,g))
def pitch(m,key):
 w,x,y,z=[m[f'{key}[{k}]'].astype(float) for k in range(4)]
 return np.degrees(np.arcsin(np.clip(2*(w*y-x*z),-1,1)))
def held(t,v,q):return v[np.maximum(0,np.searchsorted(t,q,side='right')-1)]
def rms(x):return np.sqrt(np.mean(x*x))
h=-p['z'].astype(float)-h0
gh=-g['z'].astype(float);gh-=np.interp(0,tg,gh)
dist=(p['x']-x0)*math.cos(yaw)+(p['y']-y0)*math.sin(yaw)
speed=np.hypot(p['vx'],p['vy'])
U=-sp['thrust_body[2]'].astype(float)*100
P,PS=pitch(a,'q'),pitch(sp,'q_d')
reach=tu[(tu>=0)&(U>=84.99)][0]
grid=np.arange(0,t[-1],.02)
def col(z,v):return np.interp(grid,z,v)
q=col(t,h)
v=col(t,speed)
dt=col(t,dist)
ph=col(ta,P)
us=held(tu,U,grid)
win=(grid>=12)&(grid<25)
print('href,t85,speedpeak,mean12-25,pitch,throttle,rms,gtRms',h0,reach,speed[(t>=0)&(t<H)].max()*3.6,v[win].mean()*3.6,ph[win].mean(),us[win].mean(),rms(q[win]),rms(col(tg,gh)[win]))

def wall(s):
 return float(next(line for line in raw.splitlines() if s in line).split('[')[2].split(']')[0])
B=wall('Controlled recovery:')-wall('RC Offboard entry confirmed')
print('brake wall / first1700 / switch off / loss / Fail / RTL',B,t[(t>0)&(dist>=1700)][0],T,L,F,R)
D=t[(t>0)&(dist>=1700)][0]
print('85 last',tu[(tu<H)&(U>=84.99)][-1])
for a1,b1 in [(0,10),(0,D),(D,H),(0,H+31),(H,L),(R,ts(p)[-1])]:
 i=(t>=a1)&(t<b1);j=(tg>=a1)&(tg<b1);k=(ta>=a1)&(ta<b1)
 print('%.3f to %.3f h:%.4f..%.4f rms:%.4f gt:%.4f..%.4f pitch:%.3f..%.3f vupMax:%.3f'%(a1,b1,h[i].min(),h[i].max(),rms(h[i]),gh[j].min(),gh[j].max(),P[k].min(),P[k].max(),abs(p['vz'][i]).max()))

for tt in [0,reach,10,20,D,33,34,35,36,37,38,39,40,41,42,H,H+1,H+31,T,L,R,t[-1]]:
 print('%7.3f %7.2f m %7.2f km/h %7.3f h %6.2f deg %6.2f sp %6.2f %%'%(tt,np.interp(tt,t,dist),np.interp(tt,t,speed)*3.6,np.interp(tt,t,h)+h0,np.interp(tt,ta,P),held(tu,PS,tt),held(tu,U,tt)))

tw=ts(w);rate=np.rad2deg(w['xyz[1]'])
print('braking rate',np.abs(rate[(tw>D)&(tw<H)]).max())
for j in np.where((tu>H-.09)&(tu<H+.09))[0]:print('sp %.4f %.3f %.4f'%(tu[j]-H,PS[j],U[j]))
ok=(t>=H)&(speed<=.1)
stop=next(i for i in np.flatnonzero(ok) if np.all(ok[i:i+126]) and i+125<len(t))
print('stop start, confirmed', t[stop], dist[stop],t[stop+125],dist[stop+125])
print('max forward',dist.max(),t[dist.argmax()],'max speed after hold 31',speed[(t>H)&(t<H+31)].max())
print('H-spread',dist[(t>H)&(t<L)].min(),dist[(t>H)&(t<L)].max())
print('gaps',len(u.dropouts), 'clock',raw.count('controller fault'),set(re.findall(r'source_clock_jumps=(\d+)',raw)))
def dyn(k,fields):
 return np.loadtxt(r/'dynamics'/('T022_0_'+k+'.csv'),delimiter=',',skiprows=1,usecols=fields)
sc=dyn('scheduler',(0,2)); ix=(sc[1:,0]>=on/1e6)&(sc[1:,0]<=on/1e6+H)
print('Gazebo elapsed',np.percentile(np.diff(sc[:,1])[ix]*1000,[50,99,100]))
mx=[]
for k in range(4):
 z=dyn('motor'+str(k),(0,21,22))
 it=z[:,2]>0
 print('motor',k,round(z[:,1].max(),2),round(z[it,0].min()-on/1e6,2),round(z[it,0].max()-on/1e6,2))
 mx.append(col(z[:,0]-on/1e6,z[:,1]))
rpm=np.max(mx,axis=0)
nav=held(ts(st),st['nav_state'],grid)
cols=dict(time_s=grid,mode=nav,forward_m=dt,speed_kmh=v*3.6,alt_m=q+h0,dh_m=q,gazebo_dh_m=col(tg,gh),vup_mps=col(t,-p['vz']),pitch_deg=ph,pitch_sp_deg=held(tu,PS,grid),throttle_pct=us,max_rpm=rpm)
np.savetxt(d/'flight.csv',np.column_stack(list(cols.values())),header=','.join(cols.keys()),fmt='%.5f',delimiter=',',comments='')

s=dyn('scheduler',(0,4,5,6,7,23))
tz=s[:,0]-on/1e6
end=(u.last_timestamp-on)/1e6
last=np.flatnonzero(np.any(np.diff(s[:,1:5],axis=0)!=0,axis=1))[-1]+1
print('end/last change/last gz',end,tz[last],tz[-1],'tilt', s[last,-1], s[-1,-1],s[last:,-1].max())
print('RC valid loss at',ts(mc)[-1],int(mc['valid'][-1]), 'bat',bat['remaining'][-1],bat['warning'].max(),'landed and arming',land['landed'][-1],st['arming_state'][-1])
print('ULog events',[(int(i),round(float(t0),3)) for i,t0 in zip(ev['id'],ts(ev)) if i in (22400324,30481910,26528394)])
