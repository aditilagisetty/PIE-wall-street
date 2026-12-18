"""
Make thrust_curve.csv (throttle % -> static thrust in N) for rc_server.py from a
bench ramp recorded with the thrust stand (Time (s), PWM (us), Current (A),
Voltage (V), Thrust (kgf)). Runs on the laptop (needs numpy):

    python pi_bridge/make_thrust_curve.py pi_bridge/thrust_data/motor_bundle1_raw.csv

What it does:
  1. Removes the load cell's zero offset (median thrust at 1000 us before the ramp).
  2. Finds the plateaus of the ramp up, where the PWM was held still for at least
     0.6 s, and takes the settled thrust (mean of the last 0.3 s). The samples
     while the PWM moves are not used: the thrust lags the PWM by ~0.3-0.5 s, so
     they read low.
  3. Fits a smooth cubic through the plateaus, starting where the motor started
     spinning (the first plateau), and writes it every 1 % of throttle
     (Teensy: PWM = 1000 + 10 x %). Below that the thrust is 0.
"""
import csv
import sys
from datetime import date
from pathlib import Path

import numpy as np

KGF_TO_N = 9.80665
OUT = Path(__file__).resolve().parent / "thrust_curve.csv"


def load(path):
    rows = list(csv.DictReader(open(path, newline="")))
    t = np.array([float(r["Time (s)"]) for r in rows])
    pwm = np.array([float(r["PWM (us)"]) for r in rows])
    n = np.array([float(r["Thrust (kgf)"]) for r in rows]) * KGF_TO_N
    return t, pwm, n


def plateaus(t, pwm, n, min_s=0.6, settle_s=0.3):
    """[(pwm, settled thrust)] where the PWM stayed within 1 us for min_s."""
    out, i = [], 0
    while i < len(t):
        j = i
        while j + 1 < len(t) and abs(pwm[j + 1] - pwm[i]) <= 1.0:
            j += 1
        if t[j] - t[i] >= min_s and pwm[i] > 1000:
            last = (t >= t[j] - settle_s) & (t <= t[j])
            out.append((float(pwm[i]), float(n[last].mean())))
        i = j + 1
    return out


def main(path):
    t, pwm, n = load(path)
    tare = float(np.median(n[(pwm == 1000) & (t < t[np.argmax(pwm > 1000)])]))
    n = n - tare
    top = int(np.argmax(pwm >= pwm.max()))
    while top + 1 < len(t) and pwm[top + 1] >= pwm[top] - 1:
        top += 1                                         # ramp up, including the top plateau
    steady = plateaus(t[:top + 1], pwm[:top + 1], n[:top + 1])
    pct = np.array([(p - 1000) / 10 for p, _ in steady])
    thrust = np.array([s for _, s in steady])
    start = pct[0]                                       # motor starts spinning here
    x = pct - start
    coef, *_ = np.linalg.lstsq(np.column_stack([np.ones_like(x), x, x ** 2, x ** 3]), thrust, rcond=None)

    def curve(p):
        d = p - start
        return coef[0] + coef[1] * d + coef[2] * d ** 2 + coef[3] * d ** 3

    grid = np.arange(np.ceil(start), np.floor(pct[-1]) + 1)
    values = curve(grid)
    if np.any(np.diff(np.concatenate([[curve(start)], values])) <= 0):
        raise SystemExit("fitted curve does not rise everywhere; check the plateaus")
    with open(OUT, "w", newline="") as f:
        f.write(f"# Static thrust of one motor vs throttle, made {date.today()} by make_thrust_curve.py\n")
        f.write(f"# from {Path(path).name}: zero offset {tare:+.3f} N removed; cubic fit through the\n")
        f.write(f"# settled ramp-up plateaus (PWM us: N) " +
                ", ".join(f"{p:.0f}: {s:.2f}" for p, s in steady) + ".\n")
        f.write(f"# The motor starts spinning at {start:.1f} % (thrust 0 below it).\n")
        w = csv.writer(f)
        w.writerow(["throttle_pct", "pwm_us", "thrust_n"])
        w.writerow(["0.0", "1000", "0.000"])
        for p, v in zip(np.concatenate([[start], grid]), np.concatenate([[curve(start)], values])):
            w.writerow([f"{p:.1f}", f"{1000 + 10 * p:.0f}", f"{v:.3f}"])
    print(f"zero offset {tare:+.3f} N, {len(steady)} plateaus, {len(grid) + 2} points -> {OUT}")
    for p, s in zip(pct, thrust):
        print(f"  {p:4.1f} %: settled {s:5.2f} N, curve {curve(p):5.2f} N")


if __name__ == "__main__":
    main(sys.argv[1])
