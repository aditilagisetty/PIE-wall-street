import numpy as np
from vertigo.actuator_model import update_actuators
from vertigo.config import Config
from vertigo.simulator import simulate
from vertigo.storage import save_trajectory, load_trajectory
from vertigo.analysis import summarize
from vertigo.visualization import draw_views
from matplotlib.figure import Figure


def test_actuator_rate_and_exact_motor_lag():
    c = Config()
    actual = np.array([0.0, np.radians(100), 0.0, np.radians(100)])
    command = np.array([1.0, np.radians(270), 1.0, np.radians(0)])
    next_ = update_actuators(actual, command, .001, c)
    assert np.allclose(next_[[0, 2]], 1 - np.exp(-.001/.1))
    assert np.allclose(np.degrees(next_[[1, 3]] - actual[[1, 3]]), [.24, -.24])
    assert np.all(c.F_max * next_[[0, 2]] <= 14.715)


def test_two_frequencies_replay_has_no_optimizer_and_storage(tmp_path, monkeypatch):
    c = Config(duration=.2, physics_freq=1000, control_freq=20)
    original = simulate(c)
    assert len(original.samples["time"]) == 201
    assert len(original.controls["time"]) == 5
    folder = save_trajectory(original, tmp_path)
    loaded = load_trajectory(folder)
    assert np.allclose(loaded.controls["al"], original.controls["al"])
    from vertigo import controller
    monkeypatch.setattr(controller.Controller, "allocate", lambda *args, **kwargs: (_ for _ in ()).throw(AssertionError("optimizer ran")))
    replay = simulate(Config.from_dict({**c.to_dict(), "mode": "replay"}), source=loaded)
    assert len(replay.controls["time"]) == 5
    assert np.allclose(replay.controls["al"], loaded.controls["al"])
    fig = Figure(figsize=(8, 4))
    draw_views(fig.subplots(1, 2), loaded, .1)  # stored data only


def test_settling_is_not_first_band_crossing():
    t = simulate(Config(duration=.2))
    result = summarize(t)
    assert result["observed_settling_s"] is None  # incomplete observation interval
    assert result["tolerance_band_deg"] == .1


def test_contact_violations_are_reported():
    t = simulate(Config(duration=1.0, mode="realistic"))
    report = summarize(t)
    assert report["contact_margin_violations"] >= 0
    assert report["max_simulated_thrust_N"] <= 14.715 + 1e-8
