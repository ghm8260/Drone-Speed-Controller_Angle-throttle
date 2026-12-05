#!/usr/bin/env python3
"""Freeze a new controller revision in the existing run; start DISABLED.
Never restart PX4/Gazebo, arm, or request a flight mode.
"""
from pathlib import Path
import datetime
import hashlib
import json
import os
import shutil
import subprocess
import yaml

ROOT=Path(__file__).resolve().parents[1]
RUN=Path((ROOT/"sitl/latest_run.txt").read_text().strip()).resolve()
assert RUN.parent == (ROOT/"sitl/runs").resolve(), "Unexpected run path"
subprocess.run(["python3",str(ROOT/"sitl/prepare.py"),"verify"],check=True)
if json.loads((RUN/"manifest.json").read_text()).get("experiment",{}).get("name")=="support25":
 raise SystemExit("Support25 run: use its frozen controller with bash sitl/run.sh controller. To update, stop the trial, rebuild verification/aero_support25/build.sh, and prepare a new run.")
BINARY=ROOT/"sitl/install/velocity_offboard/lib/velocity_offboard/controller"
assert BINARY.is_file(), "Build the updated controller first"
# Refuse a second controller belonging to this project.
for proc in Path("/proc").iterdir():
 if not proc.name.isdigit(): continue
 try:
  exe=(proc/"exe").resolve()
  if exe.name=="controller" and exe.is_relative_to(ROOT):
   raise SystemExit(f"Controller already running (PID {proc.name}). Stop terminal 4 with Ctrl+C first.")
 except (FileNotFoundError,PermissionError,ProcessLookupError): pass
from validate_aero_profile import validate
validate(RUN/"simulation/t022/model.sdf",ROOT/"ros2/velocity_offboard/config/t022.yaml")
stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
revision=RUN/"controller_revisions"/stamp
revision.mkdir(parents=True)
sources={
 "controller":BINARY,
 "node.cpp":ROOT/"ros2/velocity_offboard/src/node.cpp",
 "thrust_altitude_controller.hpp":ROOT/"controller/thrust_altitude_controller.hpp",
 "aero_thrust_altitude_controller.hpp":ROOT/"controller/aero_thrust_altitude_controller.hpp",
}
for name,src in sources.items(): shutil.copy2(src,revision/name)
# Use the reviewed current profile; preserve the old run settings in its original snapshot.
config=yaml.safe_load((ROOT/"ros2/velocity_offboard/config/t022.yaml").read_text())
config["velocity_offboard"]["ros__parameters"].setdefault("land_feedback_timeout_s",1.5)
(revision/"controller.yaml").write_text(yaml.safe_dump(config,sort_keys=False))
files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in revision.iterdir() if p.is_file()}
(revision/"manifest.json").write_text(json.dumps({
 "run":str(RUN),"reason":"T022 aerodynamic equilibrium and controlled Hold recovery",
 "files":files,"startup":"disabled; operator enable required"
},indent=2))
print(f"Controller revision: {revision}",flush=True)
print("Output starts DISABLED. Use enable service after confirming feedback=1 and stable Hold.",flush=True)
os.execv("/bin/bash",["bash","-c",
 'set -o pipefail; "$1" --ros-args --params-file "$2" 2>&1 | tee -a "$3"',
 "controller-update",str(revision/"controller"),str(revision/"controller.yaml"),str(revision/"controller.log")])
