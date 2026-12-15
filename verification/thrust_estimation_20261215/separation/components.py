"""Scoring-only attribution with simulator truth. Not used in an estimator."""
from run import *
import pandas as pd
def analyze(r):
    d=RUNS/r['run'];x,on,off=inputs(d,d/r['log']);cfg=config()
    a,drag,u,axial,base,static=model(x,cfg)
    v=x.velocity
    va=dot(v,a)
    cross=v-a*va[:,None]
    body0=-.5*1.21*(.19*norm(cross)[:,None]*cross+.0215*(va*abs(va))[:,None]*a)
    par=v*(dot(v,body0)/np.maximum(dot(v,v),1e-12))[:,None]
    body0=.25*body0+.75*par
    rotor0=drag-body0
    t,T,D,axis,body,rotor=labels(d,on,off)
    ix=past(np.round(x.ts,6),t)
    n=a[ix];drag=drag[ix];body0=body0[ix];rotor0=rotor0[ix]
    active=t<r['recovery_s']
    cross_D=norm(project(drag,n))
    out=[]
    for phase,group in [('active',active),('fast',active&(axial[ix]>=40)),('initial',active&(t<3))]:
        if not group.any():continue
        def mae(x):return float(abs(x[group]).mean())
        def avg(x):return float(x[group].mean())
        row=dict(case=r['id'],phase=phase,samples=int(group.sum()),signal_N=avg(cross_D),
                 body_vec=avg(norm(body-body0)),rotor_vec=avg(norm(rotor-rotor0)),
                 body_axial=mae(dot(body-body0,n)),rotor_axial=mae(dot(rotor-rotor0,n)),
                 body_cross=avg(norm(project(body-body0,n))),rotor_cross=avg(norm(project(rotor-rotor0,n))))
        for label,basis in [('all',drag),('rotor',rotor0),('body',body0)]:
            # Idealized projection of exact drag error onto each candidate direction separately.
            z=project(basis,n)
            scale=dot(z,D-drag)/np.maximum(dot(z,z),1e-10)
            fit=drag+basis*scale[:,None]
            sel=group&(cross_D>=3)&(norm(z)>=.05)
            row[label+'_count']=int(sel.sum())
            row[label+'_axial_mae']=float(abs(dot(fit-D,n)[sel]).mean()) if sel.any() else None
            row[label+'_cross_mae']=float(norm(project(fit-D,n))[sel].mean()) if sel.any() else None
        # Body and rotor cross components inferred from the same velocity vector are collinear.
        Z=np.stack([n,body0,rotor0],axis=-1)[group]
        Z/=np.maximum(np.linalg.norm(Z,axis=1,keepdims=True),1e-12)
        row['max_min_singular']=float(np.linalg.svd(Z,compute_uv=False)[:,-1].max())
        # Exact counterexample. Opposite changes to thrust and drag on the same axis leave the sum identical.
        force=T[:,None]*n+D
        row['axial_equivalence_max_N']=float(np.max(norm(force-((T+5)[:,None]*n+D-5*n))[group]))
        out.append(row)
    return out
if __name__=='__main__':
    rows=[]
    for r in jsonfile(OLD/'summary.json')['results']:
        if r['classification']=='blocked':continue
        rows.extend(analyze(r))
    save('components.csv',rows)
    tab=pd.DataFrame(rows)
    print(tab[tab.phase=='fast'][['case','body_vec','rotor_vec','body_axial','rotor_axial','body_cross','rotor_cross','all_axial_mae','rotor_axial_mae','body_axial_mae','max_min_singular']].round(3).to_string(index=False))
    print(tab.groupby('phase').mean(numeric_only=True)[['signal_N','body_vec','rotor_vec','body_axial','rotor_axial','body_cross','rotor_cross']].round(3))
    print(tab[['max_min_singular','axial_equivalence_max_N']].max())

