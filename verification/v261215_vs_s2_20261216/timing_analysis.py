"""Read-only cross-check of the 27 archived trials. No simulator or ROS launch."""
from pathlib import Path
import numpy as np, pandas as pd, json, re
from pyulog import ULog
H=Path(__file__).resolve().parent
R=H/'results'
ROOT=H.parents[1]
dest=R/'timing'
dest.mkdir(exist_ok=True)
data=[json.loads(l) for l in (R/'runs.jsonl').read_text().splitlines()]
def stream(d,name):
    z=np.loadtxt(d/'dynamics'/('T022_0_'+name+'.csv'),delimiter=',',skiprows=1,usecols=(0,2,3))
    return pd.DataFrame({'start_s':z[:-1,0],'end_s':z[1:,0],'sim_ms':np.diff(z[:,0])*1e3,'elapsed_ms':np.diff(z[:,1])*1e3,'iter':np.diff(z[:,2]),'mono_start':z[:-1,1],'mono_end':z[1:,1]})
def diag(r):
    d=ROOT/'sitl/runs'/r['run']
    log=(d/'controller.log').read_text()
    topics=['vehicle_status','vehicle_command','vehicle_local_position','timesync_status']
    ul=ULog(str(next(d.rglob('*.ulg'))),message_name_filter_list=topics)
    st,cmd,pos,sy=[ul.get_dataset(k).data for k in topics]
    onset=np.where(st['nav_state']==14)[0][0]
    end=np.where((np.arange(len(st['nav_state']))>onset)&(st['nav_state']!=14))[0][0]
    on=st['nav_state_timestamp'][onset]*1.e-6;off=st['nav_state_timestamp'][end]*1.e-6
    hold=cmd['timestamp'][(cmd['command']==176)&(cmd['param2']==4)&(cmd['timestamp']>on*1e6)]*1e-6
    s=stream(d,'scheduler')
    active=s[(s.start_s>=on)&(s.end_s<=off)]
    near=s[(s.start_s>=on)&(s.end_s<=off+.25)]
    worst=near.loc[near.elapsed_ms.idxmax()]
    assert (abs(near.sim_ms-20)<1.e-6).all() and (near['iter']==5).all()
    t=pos['timestamp_sample']*1.e-6
    dz=np.diff(t[(t>on)&(t<off)])*1000
    row=dict(variant=r['variant'],case=r['case'],run=d.name,interrupted=bool(r['issue']),on=on,off=off,hold_cmd=hold[0] if len(hold) else np.nan,
      sim_samples=len(active),median_ms=active.elapsed_ms.median(),p99_ms=active.elapsed_ms.quantile(.99),max_ms=active.elapsed_ms.max(),max_with_250ms_ms=worst.elapsed_ms,
      peak_start=worst.start_s,over50=int((active.elapsed_ms>50).sum()),over50_with_250ms=int((near.elapsed_ms>50).sum()),
      max_position_sim_ms=dz.max(),clock_warn=log.count('DDS sample clock discontinuity:'),dropouts=len(ul.dropouts))
    if r['variant']=='S2' and r['case']=='R80':
        tmp=[]
        for name in ['scheduler','motor0','motor1','motor2','motor3','body_drag']:
            a=stream(d,name)
            frame=a[(a.start_s>=90.80-1e-7)&(a.end_s<=91.12+1e-7)].copy()
            frame['sensor']=name;frame['run']=d.name;tmp.append(frame)
        roi=pd.concat(tmp)
        roi.to_csv(dest/(d.name+'.csv'),index=False,float_format='%.9f')
        print(d.name,'same sim window, largest intervals',roi.groupby('sensor').elapsed_ms.max().round(4).to_dict())
        print('timesync (sim,remote seconds,RTT us)',[(round(x/1e6,3),round(y/1e6,6),int(z)) for x,y,z in zip(sy['timestamp'],sy['remote_timestamp'],sy['round_trip_time']) if 89.e6<x<93.e6])
        if r['issue']:
            incident=s[(s.start_s>=90.92-1e-7)&(s.end_s<=91.0+1e-7)]
            print(incident.to_string(index=False))
            print('sim,elapsed,RTF',incident.sim_ms.sum(),incident.elapsed_ms.sum(),incident.sim_ms.sum()/incident.elapsed_ms.sum())
            print('sample timestamp deltas',np.unique(np.diff(pos['timestamp_sample'][(t>90.79)&(t<91.1)]),return_counts=True))
            q=pd.read_csv(d/'rc_trace.csv')
            starti=np.where((q.t>1797383485.11)&(q.t<1797383485.4))[0]
            print('runner source intervals ms',np.round(np.diff(q.t.values[starti])*1000,3))
            print('failure',r['issue'])
    return row
if __name__=='__main__':
    out=pd.DataFrame([diag(r) for r in data])
    out.to_csv(dest/'intervals.csv',index=False,float_format='%.7f',encoding='utf-8-sig')
    print(out.sort_values('max_with_250ms_ms',ascending=False).head(6).round(4).to_string(index=False))
    print(out[out.run.str.contains('S2_R80')].round(4).to_string(index=False))
    print(out.groupby(['variant','interrupted'])[['over50','over50_with_250ms','clock_warn','dropouts','sim_samples']].sum())
    print(out.groupby(['variant','interrupted'])[['median_ms','p99_ms','max_ms','max_with_250ms_ms']].max())
