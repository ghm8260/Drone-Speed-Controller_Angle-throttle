"""Read-only inspection of the two existing WSL T022 SDF models."""
from pathlib import Path
import hashlib
import json
import xml.etree.ElementTree as ET

paths = {
    "px4_copy": Path("/home/ghm8260/PX4-Autopilot/Tools/simulation/gz/models/T022/model.sdf"),
    "tracking_copy": Path("/home/ghm8260/tracking/project/simulation/t022/model.sdf"),
}
results = {}
for key, path in paths.items():
    raw = path.read_bytes()
    model = ET.fromstring(raw).find("model")
    results[key] = {
        "path": str(path),
        "sha256": hashlib.sha256(raw).hexdigest(),
        "total_link_mass_kg": sum(float(link.findtext("inertial/mass", "0")) for link in model.findall("link")),
        "plugins": [
            {"filename": plugin.get("filename"), "name": plugin.get("name"),
             "parameters": {child.tag: child.text.strip() if child.text else "" for child in plugin}}
            for plugin in model.findall("plugin")
        ],
    }
out = Path(__file__).resolve().parent / "t022_model_comparison.json"
out.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
print(out)
for key, value in results.items():
    print(key, "total mass kg:", value["total_link_mass_kg"], "sha256:", value["sha256"])
