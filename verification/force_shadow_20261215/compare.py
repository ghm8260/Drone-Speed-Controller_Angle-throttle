"""Replay the frozen reference and C++ on identical time-ordered records."""
import sys,json,csv,subprocess,io
from pathlib import Path
import numpy as np
import pandas as pd
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
EST=HERE.parent/'thrust_estimation_20261215'
sys.path.insert(0,str(EST/'separation'))
from split import predict
from run import config,inputs,past,labels,Sensors
from analysis.inputs import RUNS,OLD,digest,jsonfile
BUILD=ROOT/'sitl/generated/shadow_build'
OUT=HERE/'results'
def reference(x):
    c=config()
    pred,drag,g=predict(x,c,1.,1.)
    from estimators.forward import model
    axis,d,u,axial,base,static=model(x,c)
    return np.column_stack([x.ts,u,axial,base,g[:,0],pred['common'],drag['common']])
def native(x):
    q=x.quaternion[past(x.tq,x.ts)]
    pos=np.c_[x.ts,x.velocity,q]
    inp=[];j=0
    for p in pos:
        while j<len(x.tu) and x.tu[j]<=p[0]:
            inp.append('U %.17g %.17g\n'%(x.tu[j],x.command[j]));j+=1
        inp.append('P '+' '.join(map(str,p.tolist()))+'\n')
    raw=subprocess.run([str(BUILD/'replay')],input=''.join(inp),text=True,capture_output=True,check=True)
    result=np.loadtxt(io.StringIO(raw.stdout))
    assert result.shape==(len(pos),10)
    return result
def compare(x):
    py=reference(x);cpp=native(x)
    e=np.abs(py-cpp[:,:9])
    assert np.max(e)<1e-7, e.max(axis=0)
    return cpp,dict(samples=len(e),max_motor=e[:,1].max(),max_flow=e[:,2].max(),max_lut_N=e[:,3].max(),max_gain=e[:,4].max(),max_thrust_N=e[:,5].max(),max_drag_N=e[:,6:].max())
def replay():
    tested=[]
    for r in jsonfile(OLD/'summary.json')['results']:
        if r['classification']!='blocked':tested.append(('initial',r['id'],r['run'],r['recovery_s']))
    for r in pd.read_csv(HERE.parent/'drag_holdout_20261215/flights.csv').itertuples():
        tested.append(('independent',r.case,r.run,r.brake_s))
    rows=[]
    for tag,key,folder,stop in tested:
        d=RUNS/folder
        x,on,off=inputs(d,next(d.rglob('*.ulg')))
        y,rec=compare(x)
        t,T,D,n,*_=labels(d,on,off)
        ii=past(np.round(x.ts,6),t)
        sel=t<stop
        mae=lambda z:np.mean(abs(z[sel]-T[sel]))
        rows.append(dict(group=tag,case=key,run=folder,**rec,lut_mae_N=mae(y[ii,3]),common_mae_N=mae(y[ii,5])))
    v=pd.DataFrame(rows)
    assert len(v)==24
    prev=pd.read_csv(HERE.parent/'drag_holdout_20261215/errors.csv').query("phase=='active' and method=='common'").set_index('case').mae
    first=pd.read_csv(EST/'separation/split.csv').query("test=='standard' and phase=='active' and method=='common'").set_index('case').mae_N
    for group,original in [('initial',first),('independent',prev)]:
        diff=v[v.group==group].set_index('case').common_mae_N-original
        assert not diff.isna().any() and abs(diff).max()<1e-7
    v.to_csv(OUT/'replay.csv',index=False,encoding='utf-8-sig')
    print('logs',len(rows),'samples',v.samples.sum(),v.filter(regex='^max_').max().to_dict())
    print(v.groupby('group')[['lut_mae_N','common_mae_N']].mean())
if __name__=='__main__':replay()

