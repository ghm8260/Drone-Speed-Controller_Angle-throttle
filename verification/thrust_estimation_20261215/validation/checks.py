"""Prefix invariance and fixed synthetic perturbations (not flight trials)."""
from dataclasses import replace
import numpy as np
from estimators.forward import estimate,Sensors

def causal(x,c,y):
    peak=0.
    for f in [.17,.51,.89]:
        cut=x.ts[int(f*(len(x.ts)-1))]
        p=x.ts<=cut;q=x.tq<=cut;u=x.tu<=cut
        short=Sensors(x.ts[p],x.velocity[p],x.tq[q],x.quaternion[q],x.tu[u],x.command[u])
        z=estimate(short,c)
        for k in ['LUT','A','B','C','G']:
            peak=max(peak,float(np.max(abs(y[k][p]-z[k]))))
    assert peak<1.e-10
    return dict(cuts=3,max_error_N=peak)
def perturb(x,c,tag):
    if tag.startswith('noise_'):
        v=x.velocity+np.random.default_rng(1200+int(tag[-1])).normal(0,.05,x.velocity.shape)
        return replace(x,velocity=v),c
    if tag=='v_delay_40ms':return replace(x,ts=x.ts+.04),c
    if tag=='q_delay_40ms':return replace(x,tq=x.tq+.04),c
    if tag=='motor_65ms':return x,replace(c,motor_tau=.065)
    if tag.startswith('drag_'):return x,replace(c,drag_gain=int(tag.split('_')[1])/100)
    if tag.startswith('wind_east'):return x,replace(c,wind=(0.,-5. if 'minus' in tag else 5.,0.))
    raise ValueError(tag)

