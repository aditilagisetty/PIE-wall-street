import numpy as np
import pytest
from vertigo.config import Config
from vertigo.analytical_model import geometry, geometry_derivatives, model
from vertigo.controller import Controller, actuator_bounds, gains, ideal_response


def test_dimensions_and_inertia():
    c = Config()
    assert np.isclose(c.L, 18.937 * .0254)
    assert np.isclose(c.d, 7.112 * .0254)
    assert np.isclose(c.I_eff, .0657 + 2.63 * c.L**2 / 4)
    assert np.isclose(c.F_max, 14.715)


def test_geometry_length_motor_positions_and_finite_difference_derivatives():
    c = Config()
    for theta in np.linspace(.1, 1.4, 9):
        rear, front, com, rp, fp = geometry(theta, c)
        assert np.isclose(np.linalg.norm(front - rear), c.L)
        assert np.allclose((front + rear) / 2, com)
        assert np.isclose(np.linalg.norm(rp - com), c.d)
        assert np.isclose(np.linalg.norm(fp - com), c.d)
        eps = 1e-6
        plus, minus = geometry(theta + eps, c), geometry(theta - eps, c)
        dx, dy = geometry_derivatives(theta, c)
        for i, point in enumerate((3, 4)):
            derivative = (plus[point] - minus[point]) / (2 * eps)
            assert np.allclose(derivative, (dx[i], dy[i]), atol=1e-8)


def test_reversed_thrust_and_virtual_work_reactions():
    c = Config()
    theta = 0.0
    u = np.array([.5, np.pi, .25, np.pi])
    out = model(np.array([theta, 0.0]), u, c)
    assert np.allclose(out.beta, [0, 0])
    assert np.allclose(out.Fx, [.5*c.F_max, .25*c.F_max])
    assert np.allclose(out.Fy, 0)
    dx, dy = geometry_derivatives(theta, c)
    assert np.isclose(out.Q, np.dot(out.Fx, dx) + np.dot(out.Fy, dy))
    assert np.isclose(out.acceleration, (out.Q - c.m*c.g*c.L/2) / c.I_eff)
    ydd = c.L/2 * out.acceleration
    assert np.isclose(out.forces[0], np.sum(out.Fx))
    assert np.isclose(out.forces[1], c.m*c.g + c.m*ydd)
    # Physical orientation is +180°, actual thrust is 0° toward the wall.
    assert np.isclose(np.cos(theta + u[1] - np.pi), 1)
    assert np.isclose(np.sin(theta + u[1] - np.pi), 0, atol=1e-12)


def test_front_thrust_wall_lock_tracks_chassis_pitch():
    c = Config(front_thrust_to_wall=True)
    for chassis_deg, expected_servo_deg in ((0, 180), (40, 140), (45, 135), (80, 100)):
        lo, hi = actuator_bounds(np.radians(chassis_deg), c, enforce_servo_rate=False)
        assert np.degrees(lo[3]) == np.degrees(hi[3]) == pytest.approx(expected_servo_deg)
        assert np.isclose(np.radians(chassis_deg) + lo[3] + c.thrust_offset, 0)


def test_gains_ideal_settling_and_servo_bounds():
    c = Config()
    wn, kp, kd = gains(c)
    assert np.isclose(kp, wn**2) and np.isclose(kd, 2*wn)
    target = np.radians(c.end_angle_deg)
    initial_error = target - np.radians(c.start_angle_deg)
    assert np.isclose(abs(target - ideal_response(c.settling_time, c, wn)) / abs(initial_error), .02)
    lower, upper = actuator_bounds(np.radians(40), c)
    assert np.allclose(lower[[0, 2]], 0)
    assert np.allclose(upper[[0, 2]], 1)
    assert np.all(lower[[1, 3]] >= c.servo_min)
    assert np.all(upper[[1, 3]] <= c.servo_max)
    for angle in (lower[1], upper[1]):
        beta = np.radians(40) + angle - np.pi
        assert -np.pi/2 - 1e-12 <= beta <= np.pi/2 + 1e-12
    actual = np.array([0.5, np.radians(180), 0.5, np.radians(180)])
    lo, hi = actuator_bounds(np.radians(40), c, actual)
    assert np.all(hi[[1, 3]] - actual[[1, 3]] <= c.servo_speed*c.control_dt + 1e-12)
    assert np.all(actual[[1, 3]] - lo[[1, 3]] <= c.servo_speed*c.control_dt + 1e-12)


def test_allocator_feasible_hard_thrust_limits():
    c = Config()
    allocation = Controller(c).allocate(np.array([np.radians(40), 0.0]))
    assert np.all(allocation.command[[0, 2]] >= 0)
    assert np.all(c.F_max * allocation.command[[0, 2]] <= 14.715 + 1e-10)
    assert np.min(allocation.force_residuals) >= -1e-7
