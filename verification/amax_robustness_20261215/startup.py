from analyze import runs,load,ULog,span,read,np
def startup(d):
    paths=list(d.rglob('*.ulg'))
    if not paths:return {}
    log=ULog(str(paths[0]),message_name_filter_list=['vehicle_status','vehicle_local_position','vehicle_attitude_setpoint'])
    def ds(name):return log.get_dataset(name).data
    pos=ds('vehicle_local_position')
    nav=ds('vehicle_status')
    t=pos['timestamp']*1e-6
    tn=nav['timestamp']*1e-6
    vup=-pos['vz']
    h=-pos['z']
    xy=np.hypot(pos['vx'],pos['vy'])
    state=nav['nav_state'][np.clip(tn.searchsorted(t,side='right')-1,0,len(tn)-1)]
    hold=state==4
    last=t>t[-1]-15
    all_ok=hold&(h>49)&(abs(vup)<.15)&(xy<.15)
    out=dict(run=d.name,sim_duration=round(t[-1]-t[0],2),last_nav=int(state[-1]),last15_height=span(h[last]),last15_v=span(vup[last]),last15_xy=span(xy[last]),hold_seconds=float(np.sum(np.diff(t)*hold[1:])),stable_samples=int(sum(all_ok)))
    sp=ds('vehicle_attitude_setpoint')
    out['last10_command']=span(-sp['thrust_body[2]'][sp['timestamp']>sp['timestamp'][-1]-10e6])
    out['MPC_THR_MIN']=float(log.initial_parameters['MPC_THR_MIN'])
    out['log']=str(paths[0].relative_to(d))
    return out
if __name__=='__main__':
    for d in sorted(runs.glob('robust_*')):
        if not (d/'execution.json').is_file() or load(d/'execution.json')['workers']!=1:continue
        if 'Airborne stable Hold' in read(d/'automated_result.json'):
            print(startup(d))

