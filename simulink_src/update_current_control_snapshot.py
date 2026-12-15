#!/usr/bin/env python3
"""Refresh diagram metadata only. Does not modify controller parameters."""
from pathlib import Path
import hashlib
import json
import subprocess
import yaml

ROOT = Path(__file__).resolve().parents[1]
SOURCES = [
    "config/controller.yaml",
    "verification/aero_support25/controller/aero_thrust_altitude_controller.hpp",
    "verification/aero_support25/ros2/velocity_offboard/src/node.cpp",
]
snapshot = {
    "purpose": "Non-executable architecture diagram; not a numerical port.",
    "git_commit": subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip(),
    "parameters": yaml.safe_load((ROOT / SOURCES[0]).read_text())[
        "velocity_offboard"
    ]["ros__parameters"],
    "source_sha256": {
        name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
        for name in SOURCES
    },
}
output = ROOT / "simulink_src/current_control_snapshot.json"
output.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2) + "\n")
print(output)
