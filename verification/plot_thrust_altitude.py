"""Plot the deliberately simplified offline vertical-motion tests, not flight data."""
from pathlib import Path
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent / "thrust_altitude_results"
fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, layout="constrained")
for stem, label, color in [
    ("nominal", "Attitude lag 0.25 s", "#0072B2"),
    ("attitude_lag", "Attitude lag 1.0 s", "#D55E00"),
    ("frozen_attitude", "Attitude frozen", "#777777"),
]:
    with (root / f"{stem}.csv").open(newline="", encoding="utf-8") as handle:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(handle)]
    time = [row["time_s"] for row in rows]
    axes[0].plot(time, [row["height_m"] - row["target_height_m"] for row in rows], label=label, color=color)
    axes[1].plot(time, [row["tilt_deg"] for row in rows], color=color)
    axes[2].plot(time, [row["command_collective"] for row in rows], color=color)
    holding = next((row["time_s"] for row in rows if row["phase"] == 3), None)
    if holding is not None:
        axes[2].axvline(holding, color=color, linestyle=":", alpha=0.65)
        axes[2].annotate(f"Hold at {holding:.1f} s", (holding, 0.82), color=color,
                         xytext=(4, 12 if stem == "nominal" else 0), textcoords="offset points", fontsize=9)
axes[0].set_title("Coordinated attitude / collective transition\nSynthetic vertical model only — not PX4 SITL or high-speed flight validation")
axes[0].set_ylabel("Height error (m)")
axes[0].legend(loc="upper right")
axes[1].set_ylabel("Actual tilt from vertical (deg)")
axes[2].set_ylabel("Normalized collective command")
axes[2].set_xlabel("Time (s)")
axes[2].axhline(0.8, color="#333333", linestyle="--", linewidth=1, label="Requested collective 0.8")
axes[2].legend(loc="lower right")
axes[2].set_ylim(0.45, 0.94)
for ax in axes:
    ax.axvline(10.0, color="#999999", linestyle="--", linewidth=0.7)
    ax.grid(alpha=0.25)
    ax.set_xlim(0, 20)
fig.savefig(root / "transition_comparison.png", dpi=160)
print(root / "transition_comparison.png")
