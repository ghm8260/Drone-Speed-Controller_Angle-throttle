from pathlib import Path
import numpy as np,json
p=Path(__file__).resolve().parent
a=np.genfromtxt(p/'force_scan.csv',delimiter=',',names=True)
def roots(x,y):
 out=[]
 for i in range(len(x)-1):
  if y[i]*y[i+1]<=0:
   frac=-y[i]/(y[i+1]-y[i]);out.append((i,frac))
 return out
results=[]
for speed in [289.3,300]:
 for down in [0,.7,1,2,3,5,10]:
  rows=a[(a['speed_kmh']==speed)&(a['down_mps']==down)&(a['pitch_deg']>=-78.5)]
  best=rows[np.argmax(rows['ax'])]
  eq=[]
  for i,f in roots(rows['pitch_deg'],rows['aup']):
   eq.append({k:float(rows[k][i]+f*(rows[k][i+1]-rows[k][i])) for k in rows.dtype.names})
  results.append({'speed':speed,'down':down,'vertical_equilibria':eq,'max_forward_candidate':{k:float(best[k]) for k in rows.dtype.names}})
(p/'scan_summary.json').write_text(json.dumps(results,indent=2))
for r in results:
 if r['speed']==300:print(json.dumps(r))
