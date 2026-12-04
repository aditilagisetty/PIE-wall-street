"""Exact two-contact geometry, virtual-work torque and predicted reactions."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class ModelOutput:
    Q: float
    acceleration: float
    forces: np.ndarray  # predicted [wall, floor] reaction in N
    thrusts: np.ndarray
    beta: np.ndarray  # actual world-frame thrust directions
    Fx: np.ndarray
    Fy: np.ndarray


def geometry(theta, c):
    co, si = np.cos(theta), np.sin(theta)
    rear = np.array([-c.L * co, 0.0])
    front = np.array([0.0, c.L * si])
    com = np.array([-c.L / 2 * co, c.L / 2 * si])
    rear_prop = np.array([-(c.L / 2 + c.d) * co, (c.L / 2 - c.d) * si])
    front_prop = np.array([-(c.L / 2 - c.d) * co, (c.L / 2 + c.d) * si])
    return rear, front, com, rear_prop, front_prop


def geometry_derivatives(theta, c):
    dx = np.array([c.L / 2 + c.d, c.L / 2 - c.d]) * np.sin(theta)
    dy = np.array([c.L / 2 - c.d, c.L / 2 + c.d]) * np.cos(theta)
    return dx, dy


def model(state, u, c):
    theta, omega = state
    fl, al, fr, ar = u
    thrusts = c.F_max * np.clip(np.array([fl, fr]), 0.0, 1.0)
    beta = theta + np.array([al, ar]) + c.thrust_offset
    Fx, Fy = thrusts * np.cos(beta), thrusts * np.sin(beta)
    dx, dy = geometry_derivatives(theta, c)
    Q = float(np.dot(Fx, dx) + np.dot(Fy, dy))
    acceleration = (Q - c.m * c.g * c.L / 2 * np.cos(theta)) / c.I_eff
    xdd = c.L / 2 * (np.cos(theta) * omega**2 + np.sin(theta) * acceleration)
    ydd = c.L / 2 * (np.cos(theta) * acceleration - np.sin(theta) * omega**2)
    Fw = np.sum(Fx) - c.m * xdd
    Nf = c.m * c.g + c.m * ydd - np.sum(Fy)
    return ModelOutput(Q, float(acceleration), np.array([Fw, Nf]), thrusts, beta, Fx, Fy)
