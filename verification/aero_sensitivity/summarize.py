from pathlib import Path
import csv,json,hashlib
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).resolve().parent;root=p.parents[1]
def rows(name):
 with (p/name).open() as f:return list(csv.DictReader(f))
base=rows('results.csv');margin=rows('thrust_margin.csv');uncertainty=rows('recalibrated_uncertainty.csv')
assert len(base)==50 and len(margin)==6 and len(uncertainty)==8
assert all(r['goal_300_pass']=='1' for r in uncertainty)
assert all(r['goal_300_pass']=='1' for r in base if r['kind']=='baseline')
assert all(r['goal_300_pass']=='1' for r in margin if r['factor']!='0')
assert all(r['goal_300_pass']=='0' for r in margin if r['factor']=='0')
negative=[r for r in base if r['kind']=='perpendicular' and r['factor']=='0.5' and r['model_matched']=='0']
assert all(r['reason']=='hard_envelope' for r in negative)
assert (p/'force_audit_diagnostic.csv').read_bytes()==(p/'force_audit_production.csv').read_bytes()
manifest=json.loads((p/'source_manifest.json').read_text())
unchanged={f:hashlib.sha256((root/f).read_bytes()).hexdigest()==h for f,h in manifest.items()}
assert all(unchanged.values())
allrows=base+margin+uncertainty
report={'scope':'offline 3D translation, first-order attitude and motor lag; NOT Gazebo/PX4 mode-transition validation',
 'cases':len(allrows),'control_pass':sum(r['control_pass']=='1' for r in allrows),
 'goal_300_pass':sum(r['goal_300_pass']=='1' for r in allrows),
 'negative_controls':'Expected model-mismatch/zero-drag cases included; do not interpret total pass rate as reliability.',
 'uncertainty_controller_factor':.5,'uncertainty_plant_factors':[.45,.55],
 'force_audit':{'baseline_samples':144,'perpendicular_work_preservation_samples':720,'default_output_identical_to_production':True},
 'production_files_unchanged':unchanged,
 'limitations':['No PX4 attitude/rate dynamics, estimator noise, DDS, QGC Hold acknowledgement or post-Hold flight.',
 'No real-aircraft aerodynamic calibration. Perpendicular scaling is a diagnostic force surrogate.',
 'factor is applied at the same state, not the final equilibrium upward-force ratio.',
 'hard_envelope stops integration; no emergency Hold response is simulated.',
 'min_forward is clamped above by zero: zero means no observed negative velocity.'],
 'baseline': [r for r in base if r['kind']=='baseline'],
 'perpendicular_matched_83':[r for r in base if r['kind']=='perpendicular' and r['model_matched']=='1'],
 'normal_half_matched_83':[r for r in base if r['kind']=='normal_coeff' and r['factor']=='0.5' and r['model_matched']=='1'],
 'thrust_margin':margin,'recalibrated_uncertainty':uncertainty}
(p/'summary.json').write_text(json.dumps(report,indent=2))
fig,axs=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
cases=[
 ('baseline_f100_unchanged_lag25.csv','Original model, u=0.83'),
 ('perpendicular_f50_unchanged_lag25.csv','50% support, original controller'),
 ('perpendicular_f50_matched_lag25.csv','50% support, matched, u=0.83'),
 ('u84_perpendicular_f50_matched_lag25.csv','50% support, matched, u=0.84')]
for name,label in cases:
 rr=rows(name);t=[float(x['t']) for x in rr]
 for ax,key,scale in [(axs[0,0],'speed',3.6),(axs[0,1],'h',1),(axs[1,0],'u',1),(axs[1,1],'tilt_deg',1)]:
  ax.plot(t,[float(x[key])*scale for x in rr],label=label)
for ax,title,ylabel in zip(axs.flat,['Speed','Altitude','Normalized collective','Tilt'],['km/h','m','u','deg']):
 ax.set(title=title,xlabel='Time since entry (s)',ylabel=ylabel);ax.grid(alpha=.3)
 ax.axvline(40,color='gray',ls=':',lw=1)
axs[0,0].axhline(300,color='black',ls='--',lw=1)
axs[0,1].axhline(20,color='black',ls='--',lw=1)
axs[0,0].legend(fontsize=8)
fig.suptitle('Offline force sensitivity — no Gazebo / PX4 Hold transition simulated')
fig.savefig(p/'comparison.png',dpi=150)
print(json.dumps({k:report[k] for k in ['cases','control_pass','goal_300_pass','production_files_unchanged']},indent=2))
