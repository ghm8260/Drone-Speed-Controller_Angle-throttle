import json,csv,sys,statistics
from pathlib import Path
for s in sys.argv[1:]:
 p=Path('results')/s/'runs.jsonl'
 if not p.is_file():continue
 for l in p.read_text().splitlines():
    a=json.loads(l)
    d=Path('../../sitl/runs')/a['run']
    def read(name):return list(csv.DictReader((d/name).open())) if (d/name).exists() else []
    q=read('feedback.csv');tr=read('transition.csv')
    us=max([float(j['us']) for j in tr] or [0])
    if a['issue']:
        fault=[line.split('Disabled:')[-1][:94] for line in (d/'controller.log').read_text().splitlines() if 'Disabled:' in line] if (d/'controller.log').exists() else []
        print(s,a['case'],'error',len(tr),len(q),round(us),fault[:1],a['issue'][:48])
    else:
        print(s,a['case'],round(max(abs(float(a['metrics'][k])) for k in ('height_min_delta_m','height_max_delta_m')),3),next((round(float(j['t']),3) for j in q if float(j['cmd'])>=.8499),'-'),next((round(float(j['t']),3) for j in q if float(j['priority'])),None),sum(int(j['cap']) for j in tr),sum(int(j['paths'])>1 for j in tr),round(us))

