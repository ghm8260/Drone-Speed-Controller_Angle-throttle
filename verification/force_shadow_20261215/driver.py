"""Launch a read-only process in the pre-existing test namespace, then run the unchanged harness as PID 1."""
import os,sys,subprocess,runpy,signal,socket,hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
d=Path(os.environ['RUN_DIR']).resolve()
assert os.getpid()==1 and {v for _,v in socket.if_nameindex()}=={'lo'}
assert d.parent==ROOT/'sitl/runs' and (d/'ISOLATED_SOFTWARE_TEST').is_file()
info=json.loads((d/'shadow_fixture.json').read_text())
assert info['mode'] in ('disabled','shadow')
proc=None
if info['mode']=='shadow':
    assert hashlib.sha256((d/'shadow').read_bytes()).hexdigest()==info['binary']
    with (d/'shadow.log').open('w') as s:
        proc=subprocess.Popen([str(d/'shadow')],cwd=d,stdout=s,stderr=subprocess.STDOUT,start_new_session=True)
try:
    runpy.run_path(str(ROOT/'verification/amax_closed_loop_20261215/closed_loop.py'),run_name='__main__')
finally:
    if proc:
        running=proc.poll() is None
        if running:proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            proc.terminate();proc.wait(timeout=4)
        (d/'shadow_exit.json').write_text(json.dumps(dict(alive_at_shutdown=running,returncode=proc.returncode)))

