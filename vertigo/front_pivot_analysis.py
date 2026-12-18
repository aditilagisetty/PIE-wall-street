"""Offline analysis of the fixed rear axle, front propeller test.

Thrust comes from the static ESC bench curve, never from a force sensor.
Angular acceleration comes from a local fit to the IMU pitch rate.
"""
import math
import csv
from pathlib import Path

import numpy as np

from .config import Config


def local_angular_acceleration(time_s, rate_deg_s, half_window_s=0.15):
    """Return d(gyro pitch rate)/dt in rad/s² using irregular timestamps."""
    t = np.asarray(time_s, dtype=float)
    rate = np.deg2rad(np.asarray(rate_deg_s, dtype=float))
    result = np.full(t.shape, np.nan)
    if t.ndim != 1 or t.shape != rate.shape:
        raise ValueError("Time and rate must be matching one-dimensional arrays")
    for i, center in enumerate(t):
        if not math.isfinite(center):
            continue
        valid = np.isfinite(t) & np.isfinite(rate) & (np.abs(t - center) <= half_window_s)
        if np.count_nonzero(valid) < 4 or np.ptp(t[valid]) < 0.08:
            continue
        x = t[valid] - center
        result[i] = np.polyfit(x, rate[valid], 1)[0]
    return result


def analyze(samples, curve, config=None):
    """Compute plotting columns; leave invalid or insufficient estimates as NaN."""
    c = config or Config()
    t_ns = np.asarray([float(s["monotonic_ns"]) for s in samples])
    t = (t_ns - t_ns[0]) * 1e-9
    pitch_deg = np.asarray([float(s["imu_pitch_deg"]) for s in samples])
    rate_deg_s = np.asarray([float(s["imu_pitch_rate_deg_s"]) for s in samples])
    facing_deg = np.asarray([float(s["front_motor_facing_command_deg"]) for s in samples])
    esc_pct = np.asarray([float(s["front_esc_reported_pct"]) for s in samples])
    armed = np.asarray([bool(s["armed"]) for s in samples])
    # Teensy telemetry reports ESC percentage from its last commanded pulse.
    pulse_us = 1000 + 10 * np.clip(esc_pct, 0, 100)
    thrust_N = np.asarray([curve.estimated_thrust_for_pulse(float(p)) for p in pulse_us])
    thrust_N[~armed] = 0
    alpha_rad_s2 = local_angular_acceleration(t, rate_deg_s)
    # Fixed rear axle: motor torque is r F sin(delta), delta is actual
    # thrust direction relative to chassis. Gravity torque opposes +pitch.
    motor_torque_Nm = (c.L / 2 + c.d) * thrust_N * np.sin(np.deg2rad(facing_deg - 180))
    gravity_torque_Nm = c.m * c.g * c.L / 2 * np.cos(np.deg2rad(pitch_deg))
    net_torque_Nm = motor_torque_Nm - gravity_torque_Nm
    return dict(t=t, pitch_deg=pitch_deg, rate_deg_s=rate_deg_s,
                alpha_rad_s2=alpha_rad_s2, facing_deg=facing_deg,
                thrust_N=thrust_N, motor_torque_Nm=motor_torque_Nm,
                gravity_torque_Nm=gravity_torque_Nm, net_torque_Nm=net_torque_Nm)


def save_plots(samples, curve, output_path, config=None):
    """Save plots for inertia inspection. The net torque omits pivot friction."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    data = analyze(samples, curve, config)
    t = data["t"]
    alpha = data["alpha_rad_s2"]
    thrust = data["thrust_N"]
    torque = data["net_torque_Nm"]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    axes[0, 0].plot(t, thrust)
    axes[0, 0].set(xlabel="Time (s)", ylabel="Front thrust estimate (N)",
                   title="Static ESC curve estimate")
    axes[0, 1].plot(t, np.rad2deg(alpha))
    axes[0, 1].set(xlabel="Time (s)", ylabel="IMU angular acceleration estimate (°/s²)",
                   title="Local fit to gyro pitch rate")
    valid = np.isfinite(alpha) & np.isfinite(thrust) & np.isfinite(torque)
    axes[1, 0].scatter(thrust[valid], np.rad2deg(alpha[valid]), c=t[valid], s=15, cmap="viridis")
    axes[1, 0].set(xlabel="Front thrust estimate (N)",
                   ylabel="IMU angular acceleration estimate (°/s²)",
                   title="Thrust versus angular acceleration")
    axes[1, 1].scatter(alpha[valid], torque[valid], c=t[valid], s=15, cmap="viridis")
    axes[1, 1].set(xlabel="IMU angular acceleration estimate (rad/s²)",
                   ylabel="Modeled net torque (N·m)",
                   title="Slope suggests apparent rear-pivot inertia")
    for ax in axes.flat:
        ax.grid(alpha=.25)
    fig.suptitle("Front prop / fixed rear axle | thrust estimated, pivot friction omitted")
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def save_analysis_csv(samples, curve, output_path, config=None):
    """Save numeric values behind the plots for independent inertia fitting."""
    data = analyze(samples, curve, config)
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(data)
        for values in zip(*data.values()):
            writer.writerow(values)
    return path
