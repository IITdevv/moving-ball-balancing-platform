"""Analysis tools checked on SYNTHETIC data generated from the stated physics.
Synthetic values exist only to test the code; they are not measurements and are never reported."""
import numpy as np
import pandas as pd
import pytest

import p1_analysis as P1
import p2_analysis as P2

G, R = 9.81, 0.0125


def synthetic_incline(theta_deg, mu_s, mu_k, rng, fps=240, T=0.35, px_noise=2e-4, ang_noise=0.02):
    th = np.radians(theta_deg)
    t = np.arange(0, T, 1 / fps)
    if (2 / 7) * np.tan(th) <= mu_s:                       # pure rolling
        a = (5 / 7) * G * np.sin(th)
        al = a / R
    else:                                                    # slipping: sliding + spin-up
        a = G * (np.sin(th) - mu_k * np.cos(th))
        al = 5 * mu_k * G * np.cos(th) / (2 * R)
    x = a * t ** 2 / 2 + rng.normal(0, px_noise, t.size)
    phi = al * t ** 2 / 2 + rng.normal(0, ang_noise, t.size)
    return t, x, phi


def test_p1_recovers_slip_onset_and_kinetic_friction():
    rng = np.random.default_rng(0)
    mu_s, mu_k = 0.30, 0.25
    rows = []
    for th in np.arange(36, 58, 2.0):
        for rep in range(5):
            t, x, phi = synthetic_incline(th, mu_s, mu_k, rng)
            rows.append(dict(theta_deg=th, **P1.fit_run(t, x, phi, R)))
    s, _ = P1.analyse(pd.DataFrame(rows), R)
    true_theta = np.degrees(np.arctan(mu_s / (2 / 7)))       # 46.4 deg
    assert s["theta_last_roll_deg"] <= true_theta <= s["theta_first_slip_deg"]
    assert s["mu_s_lower_bound"] <= mu_s <= s["mu_s_upper_bound"]
    assert s["mu_k_translation_mean"] == pytest.approx(mu_k, abs=0.01)
    assert s["mu_k_rotation_mean"] == pytest.approx(mu_k, abs=0.01)
    assert s["gamma_eff_mean"] == pytest.approx(5 / 7, abs=0.01)


def test_p1_does_not_invent_a_transition():
    rng = np.random.default_rng(1)
    rows = [dict(theta_deg=th, **P1.fit_run(*synthetic_incline(th, 0.5, 0.4, rng), R)) for th in (20, 25, 30) for _ in range(3)]
    s, _ = P1.analyse(pd.DataFrame(rows), R)
    assert "mu_s" not in s and "note" in s


def synthetic_servo(steps, tau=0.035, L=0.008, deadband=0.3, dt=0.001, noise=0.01, seed=0):
    """First-order + delay with a command deadband (steps smaller than `deadband` do not move)."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, 0.5 * len(steps), dt)
    cmd = np.zeros_like(t)
    for i, c in enumerate(np.cumsum(steps)):
        cmd[t >= 0.5 * i + 0.1] = c
    y, tgt = np.zeros_like(t), 0.0
    for k in range(1, len(t)):
        d = cmd[max(0, k - int(L / dt))]
        if abs(d - tgt) >= deadband:
            tgt = d
        y[k] = y[k - 1] + dt / tau * (tgt - y[k - 1])
    return pd.DataFrame(dict(t_s=t, cmd_deg=cmd, angle_deg=y + rng.normal(0, noise, t.size)))


def test_p2_recovers_time_constant_delay_and_deadband():
    d = synthetic_servo([0.2, -0.2, 0.5, -0.5, 1.0, -1.0, 2.0, -2.0, 10.0, -10.0])
    st = P2.analyse_log(d)
    big = st[st.step_deg.abs() >= 2]
    assert big.tau_s.median() == pytest.approx(0.035, rel=0.05)
    assert big.fit_delay_s.median() == pytest.approx(0.008, abs=0.002)
    db = P2.deadband(st)
    assert db["largest_step_not_moved_deg"] == pytest.approx(0.2)
    assert db["smallest_step_moved_deg"] == pytest.approx(0.5)


def test_p3_separates_rigid_tilt_from_bending():
    import p3_analysis as P3
    rng = np.random.default_rng(2)
    g = np.array([-80, -40, 0, 40, 80.0])
    X, Y = np.meshgrid(g, g)
    x, y = X.ravel(), Y.ravel()
    flat = 0.002 * np.sin(x / 50) * np.cos(y / 60)                 # small unloaded waviness [mm]
    rows = [dict(case="L0", repeat=r, x_mm=a, y_mm=b, z_mm=z + rng.normal(0, 1e-4), load_N=0, load_x_mm=0, load_y_mm=0)
            for r in range(3) for a, b, z in zip(x, y, flat)]
    tilt = np.radians(0.04)                                        # 0.04 deg rigid tilt about y (slope in x)
    k = 2e-6                                                       # bowl-shaped bending, slope at (70, 70) known
    for r in range(3):
        for a, b, z in zip(x, y, flat):
            dz = -np.tan(tilt) * a - k * ((a - 70) ** 2 + (b - 70) ** 2)
            rows.append(dict(case="L3", repeat=r, x_mm=a, y_mm=b, z_mm=z + dz + rng.normal(0, 1e-4), load_N=0.63,
                             load_x_mm=70, load_y_mm=70))
    res = P3.analyse(pd.DataFrame(rows))
    assert res["flatness"]["peak_to_valley_mm"] < 0.01
    c = res["cases"]["L3"]
    # exact decomposition on the symmetric grid: the bowl -k((x-70)^2 + (y-70)^2) contributes the linear
    # part 140k (x + y) to the best-fit plane (rigid) and -k(x^2 + y^2) to the residual (bending)
    exp_rigid = P3.slope_deg(-np.tan(tilt) + 140 * k, 140 * k)
    exp_bend = P3.slope_deg(-2 * k * 70, -2 * k * 70)
    assert c["rigid_tilt_deg"] == pytest.approx(exp_rigid, abs=1e-3)
    assert c["bending_slope_deg"] == pytest.approx(exp_bend, abs=1e-3)
    assert c["rigid_deg_per_N"] == pytest.approx(c["rigid_tilt_deg"] / 0.63)


def test_p2_slew_speed_recovers_rate_limited_move():
    """Synthetic 80 deg move at a true slew rate of 400 deg/s after a short acceleration (synthetic only)."""
    dt = 0.001
    t = np.arange(0, 0.5, dt)
    rate, acc = 400.0, 20000.0
    ang = np.zeros_like(t)
    v = 0.0
    for k in range(1, len(t)):
        v = min(rate, v + acc * dt) if ang[k - 1] < 80 else 0.0
        ang[k] = min(80.0, ang[k - 1] + v * dt)
    ang = ang + np.random.default_rng(5).normal(0, 0.02, t.size)
    assert P2.slew_speed(t, ang) == pytest.approx(rate, rel=0.02)
