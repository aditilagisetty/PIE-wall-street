"""Two side views driven only by stored simulation samples."""
import numpy as np
from .analytical_model import geometry, model


def _arrow(ax, origin, angle, length, color, label=None, style="-"):
    end = np.asarray(origin) + length * np.array([np.cos(angle), np.sin(angle)])
    ax.annotate("", xy=end, xytext=origin,
                arrowprops=dict(arrowstyle="->", lw=2 if style == "-" else 1.4,
                                color=color, linestyle=style))
    if label:
        ax.text(end[0], end[1], label, color=color, fontsize=8)


def draw_views(axes, traj, t):
    c = traj.config
    j = traj.sample_index(t)
    s = traj.samples
    theta, omega = s["theta"][j], s["omega"][j]
    actual = np.array([s[k][j] for k in ("actual_fl", "actual_al", "actual_fr", "actual_ar")])
    commanded = np.array([s[k][j] for k in ("command_fl", "command_al", "command_fr", "command_ar")])
    out = model(np.array([theta, omega]), actual, c)
    rear, front, com, rp, fp = geometry(theta, c)
    ax, ref = axes
    ax.clear(); ref.clear()
    span = c.L * 1.25
    ax.plot([-span, 0], [0, 0], color="black", lw=3)
    ax.plot([0, 0], [0, span], color="black", lw=3)
    ax.plot([rear[0], front[0]], [rear[1], front[1]], color="tab:blue", lw=5, label="simulated chassis")
    tr, tf, *_ = geometry(np.radians(c.end_angle_deg), c)
    ax.plot([tr[0], tf[0]], [tr[1], tf[1]], ls="--", color="gray", lw=2, label="target chassis")
    ax.scatter([rear[0], front[0]], [rear[1], front[1]], s=80, c="black", label="contact-assumed wheels")
    ax.scatter(*com, s=65, c="tab:purple", label="COM")
    ax.scatter([rp[0], fp[0]], [rp[1], fp[1]], c="tab:orange", s=65, label="propellers")
    for i, point in enumerate((rp, fp)):
        physical = theta + actual[1 if i == 0 else 3]
        commanded_physical = theta + commanded[1 if i == 0 else 3]
        _arrow(ax, point, physical, c.L * .16, "tab:orange")
        _arrow(ax, point, commanded_physical, c.L * .12, "tab:orange", style="--")
        _arrow(ax, point, out.beta[i], c.L * .25 * out.thrusts[i] / c.F_max,
               "green", f"{out.thrusts[i]:.1f} N thrust")
    _arrow(ax, front, 0, c.L * .25 * max(out.forces[0], 0) / (c.m*c.g),
           "tab:red", f"pred. wall {out.forces[0]:.1f} N")
    _arrow(ax, rear, np.pi/2, c.L * .25 * max(out.forces[1], 0) / (c.m*c.g),
           "tab:brown", f"pred. floor {out.forces[1]:.1f} N")
    _arrow(ax, com, -np.pi/2, c.L * .20, "tab:purple", "gravity")
    ax.set(xlim=(-span, c.L*.30), ylim=(-c.L*.15, span), aspect="equal",
           title=f"Contact-assumed simulation  t={s['time'][j]:.3f}s  θ={np.degrees(theta):.2f}°")
    ax.legend(loc="upper left", fontsize=7)
    ax.grid(alpha=.15)

    # The fixed-chassis reference is deliberately independent of simulated theta.
    r0, f0 = np.array([-c.L/2, 0]), np.array([c.L/2, 0])
    p0 = (np.array([-c.d, 0]), np.array([c.d, 0]))
    ref.plot([r0[0], f0[0]], [0, 0], color="tab:blue", lw=5)
    ref.scatter([r0[0], f0[0]], [0, 0], c="black", s=80)
    ref.scatter([-c.d, c.d], [0, 0], c="tab:orange", s=65)
    for i, point in enumerate(p0):
        a = actual[1 if i == 0 else 3]
        cmd = commanded[1 if i == 0 else 3]
        color = "tab:blue" if i == 0 else "tab:orange"
        _arrow(ref, point, a, c.L*.20, color)
        _arrow(ref, point, cmd, c.L*.15, color, style="--")
        ref.text(point[0], -.08, f"{'rear' if i == 0 else 'front'}\n"
                 f"cmd {np.degrees(cmd):.1f}°\nexpected {np.degrees(a):.1f}°",
                 ha="center", fontsize=9)
    ref.set(xlim=(-c.L*.8, c.L*.8), ylim=(-c.L*.35, c.L*.55), aspect="equal",
            title="Stationary chassis reference: solid expected, dashed commanded")
    ref.grid(alpha=.15)
    return out


def draw_imu_chassis_overlay(ax, config, chassis_angle_deg):
    """Overlay IMU-measured pitch using the same contact-assumed geometry."""
    if not np.isfinite(chassis_angle_deg) or not 0 < chassis_angle_deg < 90:
        return False
    rear, front, *_ = geometry(np.radians(chassis_angle_deg), config)
    ax.plot([rear[0], front[0]], [rear[1], front[1]], color="crimson", ls="--",
            lw=2.5, label=f"IMU pitch {chassis_angle_deg:.1f}° (contact-assumed position)")
    ax.legend(loc="upper left", fontsize=7)
    return True
