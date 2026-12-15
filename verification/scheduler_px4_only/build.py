from pathlib import Path
import subprocess,json,hashlib
HERE=Path(__file__).resolve().parent
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
for args in [['cmake','-S',str(HERE/'src'),'-B',str(HERE/'build'),'-DCMAKE_BUILD_TYPE=Release'],['cmake','--build',str(HERE/'build'),'-j2']]:
 subprocess.run(args,check=True)
report={'sources':{f.name:sha(f) for f in (HERE/'src').iterdir() if f.is_file()},'libraries':{m:sha(HERE/'build'/m/'libThrottleSchedulerPX4.so') for m in ['on','off']}}
(HERE/'build_manifest.json').write_text(json.dumps(report,indent=2))
print('Built and recorded scheduler ON/OFF source and library hashes')
