"""Whitelist for the estimator. All timestamps are publication timestamps, not inferred DDS receipt times."""
from pathlib import Path
import re,json,hashlib,yaml
import numpy as np
from pyulog import ULog
from estimators.forward import Sensors,Settings
HERE=Path(__file__).resolve().parents[1]
ROOT=HERE.parents[1]
RUNS=ROOT/'sitl/runs'
BASE=RUNS/'lut_amax2826_hj814_tu'
OLD=HERE.parent/'amax_robustness_20261215'
def jsonfile(p):return json.loads(p.read_text())
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files=jsonfile(BASE/'manifest.json')['files']
def config():
    p=yaml.safe_load((BASE/'controller.yaml').read_text())['velocity_offboard']['ros__parameters']
    table=np.array(re.findall(r'([0-9]+\.[0-9]*)f',(BASE/'propulsion_lut.hpp').read_text()),np.float32).astype(float).reshape(101,101)
    assert p['aero_mass_kg']==5 and p['vertical_dob_motor_tau_s']==.025
    return Settings(p['aero_mass_kg'],p['gravity'],table)

def inputs(d,ulog):
    for k in ['controller','controller.yaml','propulsion_lut.hpp','aero_thrust_altitude_controller.hpp','node.cpp']:
        assert digest(d/k)==files[k]
    ul=ULog(str(ulog),message_name_filter_list=['vehicle_status','vehicle_local_position','vehicle_attitude','vehicle_attitude_setpoint'])
    st,p,q,u=[ul.get_dataset('vehicle_'+k).data for k in ['status','local_position','attitude','attitude_setpoint']]
    on=int(st['timestamp'][st['nav_state']==14][0])
    off=int(st['timestamp'][(st['timestamp']>on)&(st['nav_state']!=14)][0])
    def sec(a):return (a['timestamp'].astype(np.int64)-on)*1.e-6
    def cut(a,window):
        return (sec(a)>=-window)&(a['timestamp']<off)
    pv,qq,uu=cut(p,.3),cut(q,1.),cut(u,1.)
    x=Sensors(sec(p)[pv],np.array([p[k][pv] for k in ('vx','vy','vz')],float).T,
              sec(q)[qq],np.array([q['q[%d]'%i][qq] for i in range(4)],float).T,
              sec(u)[uu],-u['thrust_body[2]'][uu].astype(float))
    return x,on*1.e-6,(off-on)*1.e-6

