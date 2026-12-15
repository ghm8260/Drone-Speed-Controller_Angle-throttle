"""Offline X2/X4 transition audit. No simulator or controller execution."""
import sys
from pathlib import Path
P=Path(__file__).resolve().parent
sys.path.insert(0,str(P.parent))
from score import *
freeze()
m=pd.read_csv(R/'metrics.csv')
t=np.arange(0,10.0001,.004).round(6)
def at(q,v):return float(np.interp(q,t,v))
def segment(a,b):return (t>=a)&(t<b)
def best(v):return t[np.argmin(v)]
def area(v,x):return np.sum(.5*(v[1:]+v[:-1])*np.diff(x))
def read_run(k,f):
    path=RUNS/f.run
    verify(path,k,f.variant=='feedback')
    topics=['vehicle_'+j for j in ('status','local_position','attitude','attitude_setpoint','local_position_groundtruth','attitude_groundtruth')]
    ul=ULog(str(next(path.rglob('*.ulg'))),message_name_filter_list=topics)
    st,pos,att,sp,g,gq=[ul.get_dataset(n).data for n in topics]
    on=int(st['timestamp'][st['nav_state']==14][0])
    def stamp(z):return (z['timestamp'].astype(np.int64)-on)*1.e-6
    tu=stamp(sp)
    def read(z,v):return np.interp(t,stamp(z),v)
    h=-read(pos,pos['z'])-json.loads((path/'automated_result.json').read_text())['full_flight_metrics']['reference_height_m']
    hg=-read(g,g['z']);hg-=hg[0]
    gt_v=-read(g,g['vz'])
    pit=read(att,pitch(att,'q'));pit_gt=read(gq,pitch(gq,'q'))
    ps=pitch(sp,'q_d')
    u=-sp['thrust_body[2]'].astype(float)*100
    thrust=held(tu,u,t);goal=held(tu,ps,t)
    def force_data(p,cols):
        A=np.loadtxt(path/f'dynamics/T022_0_{p}.csv',delimiter=',',skiprows=1,usecols=[0]+cols)
        assert np.all(np.diff(A[:,0])>0)
        return np.stack([np.interp(t+on*1.e-6,A[:,0],v) for v in A.T[1:]])
    T,up,rot=sum(force_data('motor'+str(i),[8,11,14]) for i in range(4))
    body=force_data('body_drag',[12])[0]
    c=up/T; aero=rot+body; lift=up+aero
    assert np.isfinite(c).all() and np.max(abs(c))<=1.0001
    z=pd.DataFrame(dict(t=t,case=k,variant=f.variant,cmd_pitch=goal,pitch=pit,cmd_pct=thrust,
        h=h,vup=-read(pos,pos['vz']),speed=np.hypot(read(pos,pos['vx']),read(pos,pos['vy'])),
        gt_h=hg,gt_vup=gt_v,gt_pitch=pit_gt,T=T,up=up,cos=c,body_up=body,rotor_up=rot,aero_up=aero,support=lift,acc=lift/5-9.798261091))
    active=(tu>=0)&(tu<8)
    q=tu[active];a=u[active];p=ps[active]
    assert abs(q[np.argmax(a>=84.99)]-f.target_s)<.0001
    if f.variant=='feedback':
        y=pd.read_csv(path/'feedback.csv')
        # The internal t origin follows the controller reset, while ULog starts at PX4 Offboard.
        # Align the long, strictly increasing throttle ramp by matching recorded command values.
        choices=(q>=4.05)&(q<=5.45)
        cand=y[(y.t>3.5)&(y.t<6)]
        dist=abs(a[choices,None]-100*cand.cmd.values[None,:])
        ix=dist.argmin(axis=1);err=dist.min(axis=1)
        good=err<.0001
        off=(q[choices]-cand.t.values[ix])[good]
        assert len(off)>20
        delay=np.median(off)
        z['clock_offset']=delay;z['offset_mad']=np.median(abs(off-delay))
        for col in ['cmd','progress','vertical_delta_mps2','drag_gain','vertical_dob','motor','corrected_N','lut_N','feasible']:
            z[col]=np.interp(t,y.t+delay,y[col])
        z['adj']=z.corrected_N-z.lut_N
    selfmin=f.first10_min
    assert abs(min(z.h)-selfmin)<.001
    times=dict(case=k,variant=f.variant,pitch_cmd_min=min(p),t_cmd_min=q[p.argmin()],pitch_min=min(pit),t_pitch_min=best(pit),t85=f.target_s,
        min_v=min(z.vup),t_min_v=best(z.vup),h_min=selfmin,t_min=f.t_peak,gt_min=min(hg),t_gt_min=best(hg),recover=f.recover_s,
        slew=np.polyfit(q[(q>=4.15)&(q<5.5)],a[(q>=4.15)&(q<5.5)],1)[0],
        p5=at(5,pit),sp5=at(5,goal),p56=at(5.6,pit),sp56=at(5.6,goal),
        zero_v=t[np.where((t>=best(z.vup))&(z.vup>=0))[0][0]])
    if f.variant=='feedback':
        mask=segment(4.55,5.9)
        seq0=mask & (z.vup<-.6)
        times.update(delay=delay,offset_mad=z.offset_mad[0],start_adj=t[np.argmax(abs(z.adj)>.1)],
                     paused_first=t[seq0][0],paused_last=t[seq0][-1],prog_min=z.progress[seq0].min(),prog_max=z.progress[seq0].max())
    for upct in [40,50,55,60,65,70,75,80,84,85]:
        r=np.where(a>=upct-.01)[0][0]
        tt=q[r]
        match.append(dict(case=k,variant=f.variant,pct=upct,t=tt,actual_pct=a[r],pitch_cmd=p[r],**{col:at(tt,z[col]) for col in ['pitch','h','vup','gt_h','gt_vup','up','T','aero_up','support','speed']}))
    events.append(times)
    return z
events=[];match=[];windows=[];all_traces=[];balances=[]
for k in ['X2','X4']:
    u=m[m.case==k].set_index('variant',drop=False)
    a,b=[read_run(k,u.loc[key]) for key in ['baseline','feedback']]
    # Exact algebraic split of upward thrust differences using the mid-point identity.
    b['attitude_part']=(b.cos-a.cos)*(a['T']+b['T'])/2
    b['thrust_part']=(b['T']-a['T'])*(a.cos+b.cos)/2
    b['aero_part']=b.aero_up-a.aero_up
    b['sum_delta']=b.support-a.support
    assert abs(b.sum_delta-b.attitude_part-b.thrust_part-b.aero_part).max()<1.e-9
    b['pitch_only']=(np.cos(np.radians(b.gt_pitch))-np.cos(np.radians(a.gt_pitch)))*(a['T']+b['T'])/2
    for start,end in [(3.5,4.5),(4.5,4.9),(4.9,5.3),(5.3,5.7),(5.7,6.1),(6.1,6.5),(4.5,5.8),(5.8,6.5),(4.9,5.7),(5.7,5.9),(5.3,5.9)]:
        sl=segment(start,end)
        r=dict(case=k,start=start,end=end)
        for name in ['cmd_pitch','pitch','cmd_pct','vup','h','gt_vup','gt_h','T','up','aero_up','support']:
            r[name+'_base']=a[name][sl].mean();r[name+'_fb']=b[name][sl].mean()
            r[name+'_diff']=r[name+'_fb']-r[name+'_base']
        for col in ['pitch_only','attitude_part','thrust_part','aero_part','sum_delta','adj','vertical_delta_mps2','drag_gain','vertical_dob','progress']:
            r[col]=b[col][sl].mean()
        windows.append(r)
    for start in [3.5,4.,4.5,4.9]:
        for end in [5.8,6.,6.4]:
            ix=(t>=start)&(t<=end)
            tau=t[ix]
            h0=at(start,b.gt_h-a.gt_h)
            v0=at(start,b.gt_vup-a.gt_vup)
            terms={key:area((end-tau)*b[key].values[ix]/5,tau) for key in ['attitude_part','thrust_part','aero_part']}
            predicted=h0+v0*(end-start)+sum(terms.values())
            measured=at(end,b.gt_h-a.gt_h)
            balances.append(dict(case=k,start=start,end=end,offset=h0,initial_v_effect=v0*(end-start),**terms,predicted=predicted,groundtruth=measured,error=predicted-measured))
    all_traces.extend((a,b))
for name,rows in [('events',events),('matched',match),('windows',windows),('balance',balances)]:
    pd.DataFrame(rows).to_csv(P/(name+'.csv'),index=False,encoding='utf-8-sig')
pd.concat(all_traces).to_csv(P/'traces.csv',index=False,encoding='utf-8-sig',float_format='%.8f')
print(pd.DataFrame(events).set_index(['case','variant']).T.round(4).to_string())
print(pd.DataFrame(windows)[['case','start','end','cmd_pitch_diff','pitch_diff','cmd_pct_diff','attitude_part','thrust_part','aero_part','sum_delta','adj']].round(3).to_string(index=False))
print(pd.DataFrame(balances).query('end==6').round(4).to_string(index=False))

