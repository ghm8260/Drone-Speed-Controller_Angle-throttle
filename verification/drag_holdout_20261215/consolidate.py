"""Consolidate the first valid trial. A repeat triggered before initial-warning review is scored separately."""
from score import *
from review import reconcile
def finish():
    reconcile()
    archive=history()
    assert 'Queue complete.' in readlog(HERE/'progress.log')
    main=[]; repeated=[];repeated_metrics=[];missing=[]
    for key in CASES:
        trials=[item0 for item0 in archive if item0['case']==key and not item0['issue']]
        if not trials:
            missing.append(key);continue
        main.append(trials[0])
        for extra in trials[1:]:
            a,b,_=item(extra)
            repeated.append(a);repeated_metrics.extend(b)
    if missing:
        print('missing',missing)
        for r in archive:
            if r['case'] in missing:print(r['case'],r['folder'],r['issue'])
        return
    if repeated:
        pd.DataFrame(repeated).to_csv(HERE/'extra_flights.csv',index=False,encoding='utf-8-sig')
        pd.DataFrame(repeated_metrics).to_csv(HERE/'extra_errors.csv',index=False,encoding='utf-8-sig')
    import score as src
    src.history=lambda:main
    src.score()
    print('supplementary',[r['case'] for r in repeated])
    print(pd.read_csv(HERE/'flights.csv')[['case','auto','priority_s','max_kmh','min_h','max_h','stop_m','brake','exit']].round(2).to_string(index=False))
    print(pd.read_csv(HERE/'errors.csv').query("phase=='active'").pivot(index='case',columns='method',values='mae').round(3))
if __name__=='__main__':finish()

