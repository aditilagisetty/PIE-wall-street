"""Simulation performance metrics; all force and actuator quantities are predictions."""
import numpy as np


def summarize(traj):
    c, s = traj.config, traj.samples
    theta = np.degrees(s["theta"])
    omega = np.degrees(s["omega"])
    accel = np.degrees(s["acceleration"])
    target = c.end_angle_deg
    band = abs(target - c.start_angle_deg) * c.error_tolerance
    inside = np.abs(theta - target) <= band
    settling = None
    if traj.status == "Completed" and inside[-1]:
        suffix = np.logical_and.accumulate(inside[::-1])[::-1]
        idx = np.flatnonzero(suffix)
        if len(idx):
            settling = float(s["time"][idx[0]])
    direction = 1 if target >= c.start_angle_deg else -1
    overshoot = max(0.0, float(np.max(direction * (theta - target))))
    servo_error = np.degrees(np.maximum(np.abs(s["command_al"] - s["actual_al"]),
                                        np.abs(s["command_ar"] - s["actual_ar"])))
    max_sim_rate = None
    if c.mode != "ideal":
        max_sim_rate = float(np.degrees(max(np.max(np.abs(s["servo_rate_rear"])),
                                            np.max(np.abs(s["servo_rate_front"])))))
    return {
        "status": traj.status,
        "initial_deg": float(theta[0]), "target_deg": target, "final_deg": float(theta[-1]),
        "desired_settling_s": c.settling_time, "observed_settling_s": settling,
        "tolerance_band_deg": band, "overshoot_deg": overshoot,
        "steady_state_error_deg": float(target - theta[-1]),
        "max_angular_velocity_deg_s": float(np.max(np.abs(omega))),
        "max_angular_acceleration_deg_s2": float(np.max(np.abs(accel))),
        "max_commanded_thrust_N": float(c.F_max * max(np.max(s["command_fl"]), np.max(s["command_fr"]))),
        "max_simulated_thrust_N": float(c.F_max * max(np.max(s["actual_fl"]), np.max(s["actual_fr"]))),
        "max_commanded_servo_velocity_deg_s": _command_rate(traj),
        "max_simulated_servo_velocity_deg_s": max_sim_rate,
        "max_servo_tracking_error_deg": float(np.max(servo_error)),
        "min_Fw_N": float(np.min(s["Fw"])), "max_Fw_N": float(np.max(s["Fw"])),
        "min_Nf_N": float(np.min(s["Nf"])), "max_Nf_N": float(np.max(s["Nf"])),
        "contact_margin_violations": int(np.count_nonzero((s["Fw"] < c.Fw_min - 1e-5) |
                                                          (s["Nf"] < c.Nf_min - 1e-5))),
        "optimizer_failures": int(traj.status.startswith("Optimizer failure")),
        "mean_solver_ms": float(np.mean(traj.controls["solver_ms"])),
        "max_solver_ms": float(np.max(traj.controls["solver_ms"])),
        "warnings": len(traj.warnings),
    }


def _command_rate(traj):
    u = traj.controls
    if len(u["time"]) < 2:
        return 0.0
    dt = np.diff(u["time"])
    return float(np.degrees(max(np.max(np.abs(np.diff(u["al"]) / dt)),
                                np.max(np.abs(np.diff(u["ar"]) / dt)))))


def summarize_angle_comparison(rows):
    """Measured IMU response versus stored simulation at matched monotonic times."""
    valid = [row for row in rows if np.isfinite(row.get("angle_error_deg", np.nan))]
    if not valid:
        return {"aligned_imu_samples": 0}
    error = np.asarray([row["angle_error_deg"] for row in valid], dtype=float)
    return {
        "aligned_imu_samples": len(valid),
        "final_measured_angle_deg": float(valid[-1]["chassis_angle_deg"]),
        "final_simulated_angle_deg": float(valid[-1]["simulated_angle_deg"]),
        "final_angle_error_deg": float(error[-1]),
        "angle_error_rmse_deg": float(np.sqrt(np.mean(error**2))),
        "max_abs_angle_error_deg": float(np.max(np.abs(error))),
    }
