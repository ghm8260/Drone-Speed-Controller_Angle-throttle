from pathlib import Path
import json,re,datetime,yaml
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
RUN=Path((ROOT/"sitl/latest_run.txt").read_text().strip());OUT=RUN/"analysis_offboard"
meta=json.loads((OUT/"interval.json").read_text());start=meta["px4_start_s"];end=meta["px4_end_s"]
v=np.load(OUT/"ulog_window.npz")
config=yaml.safe_load((RUN/"controller.yaml").read_text())["velocity_offboard"]["ros__parameters"]
target=float(config["target_collective"])
target_height=float(config["target_height_m"])
def data(name):return {k.split("__",1)[1]:v[k] for k in v.files if k.startswith(name+"__")}
pos=data("vehicle_local_position");att=data("vehicle_attitude");sp=data("vehicle_attitude_setpoint");status=data("vehicle_status");sync=data("timesync_status")
pt=pos["timestamp"]*1e-6;at=att["timestamp"]*1e-6;st=sp["timestamp"]*1e-6
h=-pos["z"];vz=-pos["vz"];speed=np.hypot(pos["vx"],pos["vy"])
# Map ROS wall time using measured Agent timestamps. Estimated offsets may reset
# to zero and must not be used as a monotone timeline across reconvergence.
sync_px4=sync["timestamp"]*1e-6;sync_wall=sync["remote_timestamp"]*1e-6
assert np.all(np.diff(sync_wall)>0), "Nonmonotone Agent clock: split alignment into epochs"
def wall_to_px4(w):return float(np.interp(w,sync_wall,sync_px4))
def angles(d,q):
 a=np.array([d[f"{q}[{i}]"] for i in range(4)],dtype=float)
 pitch=np.degrees(np.arcsin(np.clip(2*(a[0]*a[2]-a[3]*a[1]),-1,1)))
 tilt=np.degrees(np.arccos(np.clip(1-2*(a[1]**2+a[2]**2),-1,1)))
 yaw=np.arctan2(2*(a[0]*a[3]+a[1]*a[2]),1-2*(a[2]**2+a[3]**2))
 return pitch,tilt,yaw
pitch,tilt,yaw=angles(att,"q");pitchsp,tiltsp,_=angles(sp,"q_d")
events=[];rows=[]
for line in (RUN/"controller.log").read_text().splitlines():
 mt=re.search(r"\[(\d+\.\d+)\]",line)
 if not mt:continue
 wall=float(mt[1]);t=wall_to_px4(wall)
 if not (start-3<=t<=end+20) or wall<sync_wall[0] or wall>sync_wall[-1]:continue
 if "stage=" in line:
  row={k:float(x) for k,x in re.findall(r"(\w+)=([-\d.e+]+)",line)};row["t"]=t;rows.append(row)
 if any(x in line for x in ["Controlled recovery","Disabled:","Mode ACK","dwell complete","Operator enable"]):events.append({"t_s":t-start,"line":line})
recovery=next(start+e["t_s"] for e in events if "Controlled recovery" in e["line"])
holdrows=[x for x in rows if x.get("stage")==3 and x.get("phase")==3]
def segment(lo,hi):
 m=(pt>=lo)&(pt<hi)
 return {"duration_s":float(hi-lo),"samples":int(m.sum()),"height_min_m":float(h[m].min()),"height_max_m":float(h[m].max()),
 "height_rmse_m":float(np.sqrt(np.mean((h[m]-target_height)**2))),"max_abs_height_error_m":float(np.max(np.abs(h[m]-target_height))),
 "vup_min_mps":float(vz[m].min()),"vup_max_mps":float(vz[m].max()),"speed_max_mps":float(speed[m].max())}
segments={"active_trial":segment(start,recovery),"active_after_first_5s":segment(start+5,recovery),
 "recovery":segment(recovery,end),"hold_first_20s":segment(end,min(end+20,pt[-1]))}
entryyaw=float(np.interp(start,at,yaw));forward=pos["vx"]*np.cos(entryyaw)+pos["vy"]*np.sin(entryyaw)
rm=(pt>=recovery)&(pt<end);hm=(pt>=end)&(pt<end+20);am=(st>=start+.15)&(st<recovery)
fixed=(st>=holdrows[0]["t"])&(st<recovery-.1)
fixedu=-sp["thrust_body[2]"][fixed]
u=-sp["thrust_body[2]"]
handoff={k:float(np.interp(end,ts,x)) for k,ts,x in [
 ("height_m",pt,h),("vup_mps",pt,vz),("speed_mps",pt,speed),("tilt_deg",at,tilt),("collective",st,u)]}
off=(status["timestamp"]*1e-6>=start)&(status["timestamp"]*1e-6<end)
actual=(at>=start+.2)&(at<end-.1)
t_of_target=st[(st>=start)&(st<recovery)&(np.abs(u-target)<1e-6)][0]-start
normal_handover=any("dwell complete" in e["line"] for e in events) and any("Disabled: Hold/mode change confirmed" in e["line"] for e in events)
stop_event=next((e["line"].split("Disabled: ",1)[1].split(". Confirm",1)[0] for e in events if "Disabled:" in e["line"]),"not recorded")
profile=json.loads((RUN/"manifest.json").read_text())
report={**meta,"entry_height_m":float(np.interp(start,pt,h)),"segments":segments,
 "first_phase3_observed_s":holdrows[0]["t"]-start,"first_target_collective_logged_s":float(t_of_target),"target_collective":target,"normal_handover_completed":normal_handover,"controller_stop_reason":stop_event,
 "fixed_collective_min":float(fixedu.min()),"fixed_collective_max":float(fixedu.max()),
 "recovery_start_s":recovery-start,"recovery_duration_s":end-recovery,
 "handoff":handoff,"recovery_forward_speed_min_mps":float(forward[rm].min()),
 "maximum_horizontal_speed_kmh":float(speed[(pt>=start)&(pt<end)].max()*3.6),
 "actual_max_tilt_deg":float(tilt[actual].max()),
 "max_pitch_tracking_error_deg":float(np.max(np.abs(pitch[actual]-np.interp(at[actual],st,pitchsp)))),
 "no_px4_failsafe_in_offboard":not bool(np.any(status["failsafe"][off])),
 "all_active_status_feedback_one":all(x["feedback"]==1 for x in rows if x["stage"] in [3,4,5]),
 "active_stop_reason":next((e["line"].split("Controlled recovery: ",1)[1].split(";")[0] for e in events if "Controlled recovery:" in e["line"]),"not recorded"),
 "hold_height_change_from_handoff_max_abs_m":float(np.max(np.abs(h[hm]-handoff["height_m"]))),
 "events":events,"post_hold_observation_s":min(20.,float(pt[-1]-end)),
 "limits":f"One actual T022 SITL trial at collective {target}. SITL result only; no real-aircraft validation or validation across the entire 300–400 km/h range. Stage timestamps inferred from 1 Hz diagnostics except explicit events."}
(OUT/"summary.json").write_text(json.dumps(report,ensure_ascii=False,indent=2))
print(json.dumps({k:x for k,x in report.items() if k!="events"},ensure_ascii=False,indent=2))
fig,axs=plt.subplots(3,2,figsize=(13,10),sharex=True,constrained_layout=True)
axes=axs.flat
axes[0].plot(pt-start,h);axes[0].axhline(target_height,c="k",ls="--");axes[0].set_ylabel("Height [m]");axes[0].set_ylim(min(19.85,float(h.min())-.05),max(20.6,float(h.max())+.05))
axes[1].plot(st-start,u);axes[1].axhline(target,c="k",ls="--");axes[1].set_ylabel("Collective command")
axes[2].plot(st-start,pitchsp,label="Setpoint");axes[2].plot(at-start,pitch,label="Actual");axes[2].legend();axes[2].set_ylabel("Pitch [deg]")
axes[3].plot(pt-start,forward*3.6,label="Forward speed (signed)");axes[3].axhline(0,c="k",ls=":");axes[3].set_ylabel("Speed [km/h]");axes[3].legend()
axes[4].plot(pt-start,vz);axes[4].axhline(0,c="k",ls=":");axes[4].set_ylabel("Upward speed [m/s]")
axes[5].step([x["t"]-start for x in rows],[x["phase"] for x in rows],where="post",label="Controller phase")
axes[5].set_yticks([0,1,2,3,5],["Idle","Transition","Settling","Fixed thrust","Recovery"]);axes[5].legend()
for a in axes:
 a.axvline(recovery-start,c="orange",ls="--");a.axvline(end-start,c="green",ls="--")
 a.axvspan(recovery-start,end-start,color="orange",alpha=.08)
 a.axvspan(end-start,end-start+20,color="green",alpha=.06)
 a.set_xlim(-.2,end-start+20);a.grid(alpha=.25);a.set_xlabel("Seconds from actual Offboard entry")
outcome="normal low-speed handover" if normal_handover else "FAULT fallback to Hold"
fig.suptitle(f"T022 actual SITL, {target:.0%} collective: {outcome}\nOrange: recovery attempt | Green: PX4 Hold",fontsize=14)
fig.savefig(OUT/"offboard_review.png",dpi=150)
