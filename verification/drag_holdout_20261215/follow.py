from review import reconcile
from launch import history,HERE,readlog,ROOT
import sys,time,subprocess
last=len(history())
for _ in range(3500):
    time.sleep(2)
    try:rows=history()
    except ValueError:continue
    if len(rows)>last:
        # A finished row becomes visible as the next trial is starting, well before Offboard.
        last=len(rows)
        reconcile()
        r=history()[-1]
        print(last,r['case'],r['checks'],r['issue'],flush=True)
        if len({k['case'] for k in history() if not k['issue']})==len([k for k in history() if not k['issue']]):
            done=subprocess.run([sys.executable,'-Bu','score.py'],capture_output=True,text=True)
            if done.returncode:print(done.stderr[-440:],flush=True)
            else:print(done.stdout[:470],flush=True)
    if 'Queue complete.' in readlog(HERE/'progress.log'):break

