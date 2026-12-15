"""Emit a short line on changes to a sequential test. No simulation writes."""
from pathlib import Path
import json,time
runs=Path('../../sitl/runs')
last={}
start=time.time()
while time.time()-start<5000:
    for d in sorted(runs.glob('robust_*')):
        if (d/'execution.json').is_file():
            if last.get(d)=='done':continue
            try: info=json.loads((d/'execution.json').read_text())
            except ValueError:continue
            last[d]='done'
            if info['workers']!=1:continue
            result=json.loads((d/'automated_result.json').read_text()) if (d/'automated_result.json').exists() else {}
            m=result.get('full_flight_metrics',{})
            print(d.name,result.get('passed'),result.get('brake_reason'),result.get('error','')[:70],*[round(m.get(k,0),2) for k in ['max_speed_kmh','height_min_delta_m','height_max_delta_m','max_forward_m']],flush=True)
        elif (d/'test.log').exists():
            stage=(d/'test.log').read_text().splitlines()
            if not stage:continue
            if last.get(d)==stage[-1]: continue
            last[d]=stage[-1]
            print(d.name,stage[-1][:78],flush=True)
    if (runs/'robust_REF_g2dltesr/execution.json').exists() and len([k for k in last if last[k]=='done'])>=26:break
    time.sleep(5)
