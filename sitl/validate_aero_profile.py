"""Check the analytic T022 controller against the owning simulation model."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

def validate(model_path, profile_path):
    model=ET.parse(model_path).getroot().find("model")
    cfg=yaml.safe_load(Path(profile_path).read_text())["velocity_offboard"]["ros__parameters"]
    plugins=model.findall("plugin")
    scheduler=next(p for p in plugins if "ThrottleScheduler" in p.get("name",""))
    drag=next(p for p in plugins if "AnisotropicDrag" in p.get("name",""))
    motors=[p for p in plugins if p.find("motorNumber") is not None]
    assert len(motors)==4,"Analytic model expects four rotors"
    def equal(key,value):
        assert key in cfg and math.isclose(float(cfg[key]),float(value),rel_tol=1e-9,abs_tol=1e-12),f"Aero profile/model mismatch: {key}"
    for key,tag in [("aero_scheduler_gravity","gravity"),("hover_thrust","hover_thrust"),
        ("aero_motor_constant","motor_constant"),("aero_prop_diameter","prop_diameter"),("aero_max_omega","max_rot_velocity")]:
        equal(key,scheduler.findtext(tag))
    equal("aero_mass_kg",sum(float(l.findtext("inertial/mass")) for l in model.findall("link")))
    for key,tag in [("aero_air_density","air_density"),("aero_cda_xy","cda_x"),("aero_cda_xy","cda_y"),("aero_cda_z","cda_z")]:
        equal(key,drag.findtext(tag))
    for m in motors:
        equal("aero_motor_constant",m.findtext("motorConstant"))
        equal("aero_rotor_drag",m.findtext("rotorDragCoefficient"))
    expected=[(0,1),(.1,.974),(.2,.946),(.3,.917),(.4,.886),(.5,.853),(.6,.819),(.7,.781),
      (.8,.740),(.9,.695),(1,.645),(1.1,.587),(1.2,.517),(1.3,.427),(1.4,.283),(1.5,.202),
      (1.6,.150),(1.75,.110),(1.9,.090),(2.2,.080),(3,.080),(5,.080)]
    actual=[tuple(map(float,t.split(":"))) for t in scheduler.findtext("ct_j_table").split()]
    assert actual==expected,"CT(J) table changed: update analytic model"
    assert float(scheduler.findtext("zero_thrust_advance_ratio"))==1.6
    assert float(scheduler.findtext("feedforward_gain"))==0
    assert float(scheduler.findtext("thrust_model_factor"))==0
    assert scheduler.findtext("enable_advance_ratio_correction")=="true"
    assert scheduler.findtext("enable_thrust_curve_correction")=="true"
    assert float(cfg["thrust_max"])<=float(scheduler.findtext("collective_headroom_ratio"))
    print("Verified aerodynamic controller coefficients against T022 snapshot.")

if __name__=="__main__":
    import sys
    validate(sys.argv[1],sys.argv[2])
