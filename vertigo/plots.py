"""Synchronized performance plots from stored simulation and control histories."""
import numpy as np
from matplotlib.figure import Figure


def performance_figure(traj, playback_rows=None):
    c, s, u = traj.config, traj.samples, traj.controls
    fig = Figure(figsize=(13, 13), constrained_layout=True)
    axes = fig.subplots(5, 2)
    t, ct = s["time"], u["time"]
    band = abs(c.end_angle_deg - c.start_angle_deg) * c.error_tolerance

    ax = axes[0, 0]
    ax.plot(t, np.degrees(s["theta"]), label="nonlinear simulation")
    ax.plot(t, np.degrees(s["ideal_theta"]), label="ideal PD", alpha=.75)
    ax.axhline(c.end_angle_deg, color="k", ls="--", label="target")
    ax.fill_between(t, c.end_angle_deg - band, c.end_angle_deg + band, alpha=.15)
    ax.axvline(c.settling_time, color="gray", ls=":", label="desired settling")
    ax.set_ylabel("chassis angle (deg)"); ax.legend(fontsize=7)

    axes[0, 1].plot(t, np.degrees(s["omega"]))
    axes[0, 1].set_ylabel("simulated angular velocity (deg/s)")
    axes[1, 0].plot(t, np.degrees(s["desired_acceleration"]), label="desired")
    axes[1, 0].plot(t, np.degrees(s["acceleration"]), label="simulated")
    axes[1, 0].set_ylabel("angular acceleration (deg/s²)"); axes[1, 0].legend(fontsize=7)
    axes[1, 1].plot(t, s["desired_torque"], label="desired")
    axes[1, 1].plot(t, s["Q"], label="simulated")
    axes[1, 1].set_ylabel("generalized torque (N m)"); axes[1, 1].legend(fontsize=7)

    ax = axes[2, 0]
    for prefix, color in (("rear", "tab:blue"), ("front", "tab:orange")):
        key = "al" if prefix == "rear" else "ar"
        ax.plot(t, np.degrees(s[f"command_{key}"]), ls="--", color=color, label=f"{prefix} commanded")
        ax.plot(t, np.degrees(s[f"actual_{key}"]), color=color, label=f"{prefix} simulated actual")
    ax.set_ylabel("physical servo angle (deg)"); ax.legend(fontsize=7)
    axes[2, 1].plot(ct[1:], np.degrees(np.diff(u["al"]) / np.diff(ct)), label="rear required") if len(ct) > 1 else None
    axes[2, 1].plot(ct[1:], np.degrees(np.diff(u["ar"]) / np.diff(ct)), label="front required") if len(ct) > 1 else None
    axes[2, 1].plot(t, np.degrees(s["servo_rate_rear"]), alpha=.6, label="rear simulated")
    axes[2, 1].plot(t, np.degrees(s["servo_rate_front"]), alpha=.6, label="front simulated")
    axes[2, 1].axhline(c.servo_speed_deg_s, color="k", ls=":")
    axes[2, 1].axhline(-c.servo_speed_deg_s, color="k", ls=":")
    axes[2, 1].set_ylabel("servo velocity (deg/s)"); axes[2, 1].legend(fontsize=7)

    ax = axes[3, 0]
    for key, color in (("fl", "tab:blue"), ("fr", "tab:orange")):
        ax.plot(t, c.F_max * s[f"command_{key}"], ls="--", color=color, label=f"{key} commanded")
        ax.plot(t, c.F_max * s[f"actual_{key}"], color=color, label=f"{key} simulated actual")
    ax.axhline(c.F_max, color="k", ls=":", label="hard max")
    ax.set_ylabel("simulated thrust (N)"); ax.legend(fontsize=7)
    axes[3, 1].plot(t, s["Fw"], label="predicted wall")
    axes[3, 1].plot(t, s["Nf"], label="predicted floor")
    axes[3, 1].axhline(c.Fw_min, ls=":", color="tab:blue")
    axes[3, 1].axhline(c.Nf_min, ls=":", color="tab:orange")
    axes[3, 1].axhline(0, color="k", lw=.8)
    axes[3, 1].set_ylabel("predicted reaction (N)"); axes[3, 1].legend(fontsize=7)

    axes[4, 0].plot(ct, u["solver_ms"], label="SLSQP runtime")
    axes[4, 0].plot(ct, u["objective"], label="objective")
    axes[4, 0].set_ylabel("solver ms / objective"); axes[4, 0].legend(fontsize=7)
    ax = axes[4, 1]
    if playback_rows:
        scheduled = np.array([r["scheduled_s"] for r in playback_rows if r["status"] == "sent"])
        transmitted = np.array([r["transmitted_s"] for r in playback_rows if r["status"] == "sent"])
        missed = np.array([r["scheduled_s"] for r in playback_rows if r["status"] == "missed"])
        ax.plot(scheduled, scheduled, color="gray", ls="--", label="scheduled time")
        ax.plot(scheduled, transmitted, color="tab:blue", label="local send completion")
        ax.set_ylabel("command timestamp (s)")
        timing = ax.twinx()
        timing.plot(scheduled, (transmitted - scheduled) * 1000, color="tab:red", label="timing error")
        if len(missed): timing.scatter(missed, np.zeros_like(missed), marker="x", color="black", label="missed")
        timing.set_ylabel("timing error (ms)")
        ax.legend(loc="upper left", fontsize=7)
        timing.legend(loc="lower right", fontsize=7)
    else:
        ax.text(.5, .5, "No hardware playback", transform=ax.transAxes, ha="center")
        ax.set_ylabel("hardware timing error (ms)")
    for a in axes.flat:
        a.grid(alpha=.25)
        a.set_xlabel("time (s)")
    return fig, axes


def save_performance_plots(traj, folder, playback_rows=None):
    fig, _ = performance_figure(traj, playback_rows)
    fig.savefig(str(folder / "plots" / "performance.png"), dpi=140)
    return fig
