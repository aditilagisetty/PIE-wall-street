"""The supplied PD inverse dynamics and SLSQP allocation, shared by both simulation modes."""
from dataclasses import dataclass
import time
import numpy as np
from scipy.optimize import brentq, minimize
from .analytical_model import model


class AllocationFailure(RuntimeError):
    pass


def gains(c):
    x = brentq(lambda x: (1 + x) * np.exp(-x) - c.error_tolerance, 0, 100)
    wn = x / c.settling_time
    if c.manual_gains:
        return wn, c.Kp_manual, c.Kd_manual
    return wn, wn**2, 2 * wn


def desired_acceleration(state, c, Kp, Kd):
    return Kp * (np.radians(c.end_angle_deg) - state[0]) - Kd * state[1]


def desired_torque(state, c, Kp, Kd):
    return c.I_eff * desired_acceleration(state, c, Kp, Kd) + c.m * c.g * c.L / 2 * np.cos(state[0])


def actuator_bounds(theta, c, actual_inputs=None, enforce_servo_rate=True):
    wall_lower = -np.pi / 2 - theta - c.thrust_offset
    wall_upper = np.pi / 2 - theta - c.thrust_offset
    angle_lower = max(c.servo_min, wall_lower)
    angle_upper = min(c.servo_max, wall_upper)
    lower = np.array([0.0, angle_lower, 0.0, angle_lower])
    upper = np.array([1.0, angle_upper, 1.0, angle_upper])
    if c.front_thrust_to_wall:
        # beta_front = theta + servo_angle + thrust_offset = 0.
        # The optimized variable is the physical motor-facing servo angle.
        front_angle = -theta - c.thrust_offset
        if not angle_lower - 1e-9 <= front_angle <= angle_upper + 1e-9:
            raise AllocationFailure("Front wall-facing thrust pose exceeds servo travel")
        lower[3] = upper[3] = front_angle
    if actual_inputs is not None and enforce_servo_rate:
        max_delta = c.servo_speed * c.control_dt
        lower[[1, 3]] = np.maximum(lower[[1, 3]], actual_inputs[[1, 3]] - max_delta)
        upper[[1, 3]] = np.minimum(upper[[1, 3]], actual_inputs[[1, 3]] + max_delta)
    if np.any(lower > upper):
        raise AllocationFailure("Infeasible servo angle bounds")
    return lower, upper


@dataclass
class Allocation:
    command: np.ndarray
    objective: float
    execution_ms: float
    lower: np.ndarray
    upper: np.ndarray
    force_residuals: np.ndarray


class Controller:
    def __init__(self, config):
        self.c = config
        self.wn, self.Kp, self.Kd = gains(config)
        self.previous = None

    def allocate(self, state, actual_inputs=None, enforce_servo_rate=True):
        start = time.perf_counter()
        c = self.c
        Q_des = desired_torque(state, c, self.Kp, self.Kd)
        lower, upper = actuator_bounds(state[0], c, actual_inputs, enforce_servo_rate)

        def objective(u):
            out = model(state, u, c)
            torque_error = ((out.Q - Q_des) / (c.F_max * c.L))**2
            floor_cost = ((out.forces[1] - c.Nf_min) / (c.m * c.g))**2
            return torque_error + c.floor_penalty * floor_cost

        def constraint(u):
            forces = model(state, u, c).forces
            return (forces - np.array([c.Fw_min, c.Nf_min])) / c.F_max

        if self.previous is not None:
            guesses = [self.previous]
        elif actual_inputs is not None:
            guesses = [actual_inputs]
        else:
            guesses = [lower + (upper - lower) * np.array([1.0, a, 1.0, b])
                       for a, b in ((0.25, 0.75), (0.5, 0.5), (0.75, 0.25))]
        best = None
        for guess in guesses:
            result = minimize(objective, x0=np.clip(guess, lower, upper), method="SLSQP",
                              bounds=list(zip(lower, upper)),
                              constraints=[{"type": "ineq", "fun": constraint}],
                              options={"maxiter": 80, "ftol": 1e-10})
            feasible = (result.success and np.all(np.isfinite(result.x))
                        and np.min(constraint(result.x)) >= -1e-7
                        and np.all(result.x >= lower - 1e-7)
                        and np.all(result.x <= upper + 1e-7))
            if feasible and (best is None or result.fun < best.fun):
                best = result
        if best is None:
            raise AllocationFailure("No feasible control allocation found")
        command = best.x.copy()
        command[[0, 2]] = np.clip(command[[0, 2]], 0.0, 1.0)
        self.previous = command.copy()
        return Allocation(command, float(best.fun), (time.perf_counter() - start) * 1000,
                          lower, upper, constraint(command))


def ideal_response(t, c, wn):
    theta0 = np.radians(c.start_angle_deg)
    omega0 = np.radians(c.initial_velocity_deg_s)
    target = np.radians(c.end_angle_deg)
    e0 = target - theta0
    error = (e0 + (wn * e0 - omega0) * t) * np.exp(-wn * t)
    return target - error
