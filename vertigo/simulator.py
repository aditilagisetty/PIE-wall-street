"""Precompute the nonlinear two-contact trajectory with held 20 Hz commands."""
from dataclasses import dataclass
import numpy as np
from .actuator_model import update_actuators
from .analytical_model import model
from .config import Config
from .controller import AllocationFailure, Controller, desired_acceleration, desired_torque, ideal_response


@dataclass
class Trajectory:
    config: Config
    samples: dict  # one array per field, at physics frequency
    controls: dict  # one array per field, at controller frequency
    status: str
    warnings: list

    @property
    def duration(self):
        return float(self.samples["time"][-1]) if len(self.samples["time"]) else 0.0

    def sample_index(self, t):
        return int(np.clip(np.searchsorted(self.samples["time"], t, side="right") - 1,
                           0, len(self.samples["time"]) - 1))

    def control_index(self, t):
        return int(np.clip(np.searchsorted(self.controls["time"], t, side="right") - 1,
                           0, len(self.controls["time"]) - 1))


SAMPLE_FIELDS = ("time", "theta", "omega", "command_fl", "command_al", "command_fr",
                 "command_ar", "actual_fl", "actual_al", "actual_fr", "actual_ar",
                 "Q", "acceleration", "Fw", "Nf", "desired_acceleration", "desired_torque",
                 "ideal_theta", "servo_rate_rear", "servo_rate_front")
CONTROL_FIELDS = ("time", "theta", "omega", "fl", "al", "fr", "ar", "actual_fl",
                  "actual_al", "actual_fr", "actual_ar", "objective", "solver_ms",
                  "wall_residual", "floor_residual")


def _arrays(rows, fields):
    return {field: np.asarray([r[field] for r in rows], dtype=float) for field in fields}


def simulate(config=None, source=None, cancel=None):
    c = (config or Config()).validate()
    if c.mode == "replay" and source is None:
        raise ValueError("Replay mode requires an existing trajectory")
    controller = Controller(c)
    state = np.array([np.radians(c.start_angle_deg), np.radians(c.initial_velocity_deg_s)])
    if source is None:
        initial = controller.allocate(state, enforce_servo_rate=False).command
    else:
        initial = np.array([source.controls[k][0] for k in ("fl", "al", "fr", "ar")])
    actual = initial.copy()  # idealized feasible starting configuration
    command = actual.copy()
    rows, control_rows, warnings = [], [], []
    status = "Completed"
    steps_per_control = c.physics_freq // c.control_freq
    n = int(round(c.duration * c.physics_freq))
    if source is not None:
        n = min(n, int(round(source.duration * c.physics_freq)))
    prev_servo = actual[[1, 3]].copy()
    contact_warning_active = False
    thrust_warning_active = False
    for k in range(n + 1):
        if cancel is not None and cancel.is_set():
            status = "Cancelled"
            break
        t = k * c.physics_dt
        if k % steps_per_control == 0:
            if source is None:
                try:
                    allocation = controller.allocate(
                        state, actual,
                        enforce_servo_rate=(c.mode != "ideal" or not c.ideal_disable_servo_rate))
                except AllocationFailure as error:
                    status = f"Optimizer failure at {t:.3f}s: {error}"
                    break
                command = allocation.command
                objective, solver_ms = allocation.objective, allocation.execution_ms
                residuals = allocation.force_residuals
            else:
                j = source.control_index(t)
                command = np.array([source.controls[name][j] for name in ("fl", "al", "fr", "ar")])
                objective, solver_ms = np.nan, 0.0
                residuals = np.array([np.nan, np.nan])
            control_rows.append(dict(time=t, theta=state[0], omega=state[1],
                                     fl=command[0], al=command[1], fr=command[2], ar=command[3],
                                     actual_fl=actual[0], actual_al=actual[1],
                                     actual_fr=actual[2], actual_ar=actual[3],
                                     objective=objective, solver_ms=solver_ms,
                                     wall_residual=residuals[0], floor_residual=residuals[1]))
            if c.mode == "ideal":
                actual = command.copy()  # ideal mode has instantaneous actuators, even at control ticks
        out = model(state, actual, c)
        rate = (np.array([np.nan, np.nan]) if c.mode == "ideal"
                else (actual[[1, 3]] - prev_servo) / c.physics_dt if k else np.zeros(2))
        rows.append(dict(time=t, theta=state[0], omega=state[1],
                         command_fl=command[0], command_al=command[1],
                         command_fr=command[2], command_ar=command[3],
                         actual_fl=actual[0], actual_al=actual[1],
                         actual_fr=actual[2], actual_ar=actual[3],
                         Q=out.Q, acceleration=out.acceleration,
                         Fw=out.forces[0], Nf=out.forces[1],
                         desired_acceleration=desired_acceleration(state, c, controller.Kp, controller.Kd),
                         desired_torque=desired_torque(state, c, controller.Kp, controller.Kd),
                         ideal_theta=ideal_response(t, c, controller.wn),
                         servo_rate_rear=rate[0], servo_rate_front=rate[1]))
        contact_warning = out.forces[0] < c.Fw_min - 1e-5 or out.forces[1] < c.Nf_min - 1e-5
        if contact_warning and not contact_warning_active:
            warnings.append(f"{t:.3f}s: actual simulated actuator state violates contact margin "
                            f"(Fw={out.forces[0]:.2f}, Nf={out.forces[1]:.2f} N)")
        contact_warning_active = contact_warning
        if np.any(out.forces < -1e-5):
            status = f"Predicted contact loss at {t:.3f}s"
            break
        thrust_warning = bool(np.any((np.cos(out.beta) < -1e-7) & (out.thrusts > 1e-6)))
        if thrust_warning and not thrust_warning_active:
            warnings.append(f"{t:.3f}s: actual simulated thrust points away from wall")
        thrust_warning_active = thrust_warning
        if k == n:
            break
        next_state = state.copy()
        next_state[1] += out.acceleration * c.physics_dt
        next_state[0] += next_state[1] * c.physics_dt
        prev_servo = actual[[1, 3]].copy()
        actual = update_actuators(actual, command, c.physics_dt, c, ideal=c.mode == "ideal")
        if not 0 < next_state[0] < np.pi / 2:
            status = "Contact mode boundary reached"
            break
        state = next_state
    if not rows:
        # Preserve the failure message for the caller; there is no trajectory to inspect.
        raise AllocationFailure(status)
    return Trajectory(c, _arrays(rows, SAMPLE_FIELDS), _arrays(control_rows, CONTROL_FIELDS),
                      status, warnings)
