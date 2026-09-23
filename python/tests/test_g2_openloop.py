"""G2 open-loop tests: engine vs closed forms, vs adaptive ODE, carriage profiles, rim detection."""
import numpy as np
import pytest
from scipy.integrate import solve_ivp

from bbp import model as M, trajectories as T
from bbp.simulate import OpenLoop, simulate


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def const(a, b):
    return OpenLoop(lambda t, ac: [a, b])


def test_level_centered_ball_stays(p):
    log, _, info = simulate(p, const(0, 0), T.stationary(), 2.0, np.zeros(4), variant="ideal")
    assert np.max(np.abs(log[["x", "y", "vx", "vy"]].to_numpy())) == 0.0
    assert not info["failed"]


def test_constant_tilt_matches_closed_form_and_rim_time(p):
    a = np.deg2rad(2.0)
    log, _, info = simulate(p, const(a, 0), T.stationary(), 5.0, np.zeros(4), variant="ideal")
    acc = p["gamma"] * p["gravity"] * np.sin(a)
    assert np.max(np.abs(log["x"] - 0.5 * acc * log["t"] ** 2)) < 1e-12
    assert np.max(np.abs(log["y"])) == 0.0
    t_star = np.sqrt(2 * p["rim"] / acc)
    assert info["failed"] and info["fail_reason"] == "rim"
    assert t_star <= info["fail_time"] < t_star + p["simulation"]["dt_integrator"] + 1e-12


def test_carriage_acceleration_step_closed_form(p):
    prof = T.CarriageProfile([(3.0, 0.0, 0.5)], x0=0.0)
    log, _, info = simulate(p, const(0, 0), prof, 1.0, np.zeros(4), variant="ideal")
    assert np.max(np.abs(log["x"] + 0.5 * p["gamma"] * 0.5 * log["t"] ** 2)) < 1e-12
    assert np.allclose(log["Vc"], 0.5 * log["t"], atol=1e-14)


def test_exact_feedforward_tilt_cancels_constant_acceleration(p):
    prof = T.CarriageProfile([(3.0, 0.0, 1.5)], x0=0.0)
    ff = OpenLoop(lambda t, ac: [np.arctan(ac / p["gravity"]), 0.0])
    log, _, _ = simulate(p, ff, prof, 2.0, np.zeros(4), variant="ideal")
    assert np.max(np.abs(log[["x", "vx"]].to_numpy())) < 1e-12


def test_servo_first_order_step(p):
    log, _, _ = simulate(p, const(0.05, -0.03), T.stationary(), 0.5, np.zeros(6), variant="servo")
    tau = p["actuator"]["tau"]
    assert np.max(np.abs(log["alpha"] - 0.05 * (1 - np.exp(-log["t"] / tau)))) < 1e-9
    assert np.max(np.abs(log["beta"] + 0.03 * (1 - np.exp(-log["t"] / tau)))) < 1e-9


def test_servo_rate_limit_and_saturation(p):
    fast = M.load_params(overrides={"actuator.tau": 0.01})
    log, _, _ = simulate(fast, const(1.0, 0), T.stationary(), 0.2, np.zeros(6), variant="servo")
    early = log["t"] <= 0.02
    assert np.allclose(log.loc[early, "alpha"], 8.0 * log.loc[early, "t"], atol=1e-12)  # rate-limited ramp
    assert log["alpha"].max() <= fast["plate"]["tilt_limit"] + 1e-12                   # cmd saturated


def test_moving_mode_with_zero_ac_identical_to_stationary(p):
    z0 = np.array([0.01, -0.02, 0.05, 0.0, 0.0, 0.0])
    ol = OpenLoop(lambda t, ac: [0.02 * np.sin(3 * t), -0.01])
    a, _, _ = simulate(p, ol, T.stationary(), 1.0, z0)
    b, _, _ = simulate(p, ol, T.CarriageProfile([(5.0, 0.0, 0.0)], x0=0.3), 1.0, z0)
    assert np.array_equal(a[["x", "y", "vx", "vy", "alpha", "beta"]].to_numpy(),
                          b[["x", "y", "vx", "vy", "alpha", "beta"]].to_numpy())


@pytest.mark.parametrize("kind", ["trapezoid", "scurve"])
def test_carriage_profile_consistency(p, kind):
    prof = T.out_and_back(kind, p)
    t = np.arange(0, prof.duration + 0.5, 1e-4)
    X, V, A = prof.evaluate(t)
    assert np.max(np.abs(np.diff(X))) < 0.5 * 1e-4 * 1.01          # Xc continuous (|V| <= 0.5)
    assert np.max(np.abs(np.diff(V))) <= 2.0 * 1e-4 * 1.01         # Vc continuous
    assert np.max(np.abs(V)) <= p["carriage"]["v_max"] + 1e-12
    assert np.max(np.abs(A)) <= p["carriage"]["a_max"] + 1e-12
    assert X.min() >= -p["carriage"]["travel"] / 2 and X.max() <= p["carriage"]["travel"] / 2
    # integration consistency: trapezoid-rule integral of V equals X, of A equals V
    assert np.max(np.abs(X[0] + np.concatenate([[0], np.cumsum((V[1:] + V[:-1]) / 2 * 1e-4)]) - X)) < 1e-6
    assert np.max(np.abs(np.concatenate([[0], np.cumsum((A[1:] + A[:-1]) / 2 * 1e-4)]) - V)) < 1e-3
    if kind == "scurve":
        assert np.max(np.abs(np.diff(A))) <= p["carriage"]["j_max"] * 1e-4 * 1.01  # ac continuous


def test_engine_matches_adaptive_ode_under_carriage_motion(p):
    """RK4 engine vs solve_ivp (rtol 1e-10) for a smooth open-loop command held per sample."""
    prof = T.out_and_back("scurve", p, scale=0.25)
    Ts = p["sensor"]["sample_time"]
    cmd = lambda t: np.array([0.03 * np.sin(2 * t) + np.arctan(prof.ac(t) / 9.81), 0.02 * np.cos(3 * t)])
    ol = OpenLoop(lambda t, ac: cmd(t))
    Tend = 3.0
    log, _, info = simulate(p, ol, prof, Tend, np.zeros(6), stop_on_failure=False)
    z = np.zeros(6)
    for k in range(int(round(Tend / Ts))):
        u = np.clip(cmd(k * Ts), -p["plate"]["tilt_limit"], p["plate"]["tilt_limit"])
        tspan = (k * Ts, (k + 1) * Ts)
        # stop integration exactly at the S-curve breakpoints lying inside this sample
        inner = [t for t in prof.t0 if tspan[0] < t < tspan[1]]
        for a, b in zip([tspan[0]] + inner, inner + [tspan[1]]):
            sol = solve_ivp(lambda t, zz: M.f_servo(zz, u, prof.ac(t), p), (a, b), z,
                            rtol=1e-11, atol=1e-13, method="DOP853")
            z = sol.y[:, -1]
    zl = log.iloc[-1][["x", "y", "vx", "vy", "alpha", "beta"]].to_numpy(float)
    assert np.max(np.abs(zl - z)) < 1e-8
