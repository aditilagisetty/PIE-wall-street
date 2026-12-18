"""Simulated thrust lag and rate-limited gimbal movement."""
import numpy as np


def update_actuators(actual, command, dt, c, ideal=False):
    actual = actual.copy()
    if ideal:
        return command.copy()
    for i in (0, 2):
        target = np.clip(command[i], 0.0, 1.0)
        tau = c.motor_tau_up if target > actual[i] else c.motor_tau_down
        actual[i] = target if tau <= 0 else target + (actual[i] - target) * np.exp(-dt / tau)
        actual[i] = np.clip(actual[i], 0.0, 1.0)
    max_step = c.servo_speed * dt
    actual[[1, 3]] += np.clip(command[[1, 3]] - actual[[1, 3]], -max_step, max_step)
    actual[[1, 3]] = np.clip(actual[[1, 3]], c.servo_min, c.servo_max)
    return actual
