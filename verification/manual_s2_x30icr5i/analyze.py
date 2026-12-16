from pathlib import Path
import numpy as np,json,re,csv,hashlib,math,subprocess
d=Path(__file__).resolve().parent
root=d.parents[1]
r=root/'sitl/runs'/d.name
b=d.parent/'v261215_vs_s2_20261216/results'
m=json.loads((r/'manifest.json').read_text())
plan=json.loads((b/'plan.json').read_text())
assert m['px4_binary_sha256']==plan['px4']
for k,v in {**plan['files']['S2'],'simulation/t022/model.sdf':plan['sdfs']['REF'],'controller.yaml':plan['yaml']}.items():
 assert hashlib.sha256((r/k).read_bytes()).hexdigest()==v,k
def read(s):return dict(np.load(d/(s+'0.npz')))
st,p,a,u,g,sw,fs,tr,ls=map(read,['vehicle_status','vehicle_local_position','vehicle_attitude','vehicle_attitude_setpoint','vehicle_local_position_groundtruth','manual_control_switches','failsafe_flags','trajectory_setpoint','vehicle_local_position_setpoint'])
def when(x,k,val,after=0):
 return int(x['timestamp'][(x['timestamp']>after)&(x[k]==val)][0])
on=when(st,'nav_state',14)
off=when(st,'nav_state',4,on)
rtl=when(st,'nav_state',5,off)
loss=when(fs,'manual_control_signal_lost',1,on)
fail=when(st,'failsafe',1,on)
sw_off=when(sw,'offboard_switch',3,on)
def ts(x): return (x['timestamp'].astype('i8')-on)/1e6
T,H,L,F,R=map(lambda v:(v-on)/1e6,[sw_off,off,loss,fail,rtl])
print('switch,hold,lost,failsafe,rtl',T,H,L,F,R)
raw=(r/'controller.log').read_text()
h0,x0,y0,yaw=map(float,re.search(r'captured h=([\d.-]+) x=([\d.-]+) y=([\d.-]+) yaw=([\d.-]+)',raw).groups())
t,ta,tu,tg=map(ts,(p,a,u,g))
def pitch(m,key):
 w,x,y,z=[m[f'{key}[{k}]'].astype(float) for k in range(4)]
 return np.degrees(np.arcsin(np.clip(2*(w*y-x*z),-1,1)))
def held(t,v,q):return v[np.maximum(0,np.searchsorted(t,q,side='right')-1)]
def rms(x):return np.sqrt(np.mean(x*x))
h=-p['z'].astype(float)-h0
gh=-g['z'].astype(float);gh-=np.interp(0,tg,gh)
dist=(p['x']-x0)*math.cos(yaw)+(p['y']-y0)*math.sin(yaw)
speed=np.hypot(p['vx'],p['vy'])
U=-u['thrust_body[2]'].astype(float)*100
P,PS=pitch(a,'q'),pitch(u,'q_d')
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
for a1,b1 in [(0,10),(0,H),(H,R),(0,t[-1])]:
 i=(t>=a1)&(t<b1);j=(tg>=a1)&(tg<b1);k=(ta>=a1)&(ta<b1)
 print('%.3f to %.3f h:%.4f..%.4f rms:%.4f gt:%.4f..%.4f pitch:%.3f..%.3f vupMax:%.3f'%(a1,b1,h[i].min(),h[i].max(),rms(h[i]),gh[j].min(),gh[j].max(),P[k].min(),P[k].max(),abs(p['vz'][i]).max()))
for tt in [0,3,5,reach,8,10,20,T,H,H+.25,H+.5,H+1,H+3,H+10,L,R,t[dist.argmax()],t[-1]]:
 print('%7.3f %7.2f m %7.2f km/h %7.3f h %6.2f deg %6.2f sp %6.2f %%'%(tt,np.interp(tt,t,dist),np.interp(tt,t,speed)*3.6,np.interp(tt,t,h)+h0,np.interp(tt,ta,P),held(tu,PS,tt),held(tu,U,tt)))
kt=(t>H)&(t<H+5);print('low speed',t[kt][speed[kt].argmin()],speed[kt].min())
ks=(t>H+5)&(t<R);print('reacc max',t[ks][speed[ks].argmax()],speed[ks].max())
print('dmax',dist.max(),'tmax',t[dist.argmax()],'over',dist.max()-np.interp(H,t,dist))
for x in ['warning','remaining']:print('battery',x,np.min(read('battery_status')[x]),np.max(read('battery_status')[x]))
def dyn(k,fields):
 path=r/'dynamics'/('T022_0_'+k+'.csv')
 buf=subprocess.check_output(['tail','-n','5000',str(path)]).splitlines()[1:]
 return np.loadtxt(buf,delimiter=',',usecols=fields)
sc=dyn('scheduler',(0,2)); ix=(sc[1:,0]>=on/1e6)&(sc[1:,0]<=off/1e6)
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
