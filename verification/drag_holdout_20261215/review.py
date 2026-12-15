"""Reconcile pre-ready DDS warnings only. Keep original drag_result.json in each run."""
from launch import HERE,history,ROOT,readlog,read,log
import time, json,os
def reconcile():
    path=HERE/'attempts.jsonl'
    before=path.read_bytes()
    out=[]
    changed=[]
    for r in history():
        d=ROOT/'sitl/runs'/r['folder']
        if r['issue']=='transport or clock error':
            raw=readlog(d/'controller.log')
            msg=[line for line in raw.splitlines() if any(k in line for k in ['controller fault 3','feedback stale','RC feedback lost'])]
            ready=raw.find('stage=0 feedback=1')
            if (r['metrics'] and ready>=0 and msg and 'RC Offboard entry confirmed' in raw
                and all(('stage=0 feedback=0 nav=0 ' in line or 'stage=0 feedback=0 nav=4 ' in line) and 'reason=feedback stale:' in line and raw.find(line)<ready for line in msg)
                and 'TIMEOUT!' not in readlog(d/'px4_console.log')):
                assert read(d/'drag_result.json')==r
                r['initial_issue']=r['issue']
                r['issue']=None
                r['review']='Only initial stage=0 nav=0 warning before DDS ready; no transport/clock event during flight.'
                changed.append(r['folder'])
        out.append(r)
    if not changed:return
    assert path.read_bytes()==before
    tmp=HERE/'reviewed.tmp'
    tmp.write_text(''.join(json.dumps(r)+'\n' for r in out))
    assert path.read_bytes()==before
    os.replace(tmp,path)
    for d in changed:log(d+' manual classification rule: stale only before first feedback, retained. Original drag_result.json preserved.')
if __name__=='__main__':reconcile()

