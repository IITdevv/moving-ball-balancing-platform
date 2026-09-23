"""G3 PID tests: gains, linear consistency, decoupling, anti-windup, derivative filter."""
import numpy as np
import pytest

from bbp import model as M, trajectories as T, controllers as Ct
from bbp.simulate import simulate


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def test_pid_gains_place_continuous_poles(p):
    g = Ct.pid_gains(p)
    k = p["k"]
    roots = np.sort_complex(np.roots([1, k * g["Kd"], k * g["Kp"], k * g["Ki"]]))
    wn, z = p["pid"]["wn"], p["pid"]["zeta"]
    target = np.sort_complex(np.array([-wn, -z * wn + 1j * wn * np.sqrt(1 - z ** 2), -z * wn - 1j * wn * np.sqrt(1 - z ** 2)]))
    assert np.allclose(roots, target, atol=1e-9)


def run_linear_discrete(ctrl, p, q0, N, ref=np.zeros(2)):
    """Controller against the exact ZOH-discretised LINEAR ideal plant (reference prediction)."""
    A, B, C, _, E = M.linear_model(p)
    Ad, Bd, _ = M.c2d(A, B, E, p["sensor"]["sample_time"])
    ctrl.reset()
    q, out = np.array(q0, float), []
    for k in range(N):
        u = np.clip(ctrl.step(k * p["sensor"]["sample_time"], q[:2], ref, 0.0), -p["plate"]["tilt_limit"], p["plate"]["tilt_limit"])
        out.append(q.copy())
        q = Ad @ q + Bd @ u
    return np.array(out)


@pytest.mark.parametrize("make", [lambda p: Ct.PID(p), lambda p: Ct.LQR(p), lambda p: Ct.LQR(p, integral=True),
                                  lambda p: Ct.LQR(p, estimator="kf")])
def test_small_amplitude_nonlinear_matches_linear_discrete(p, make):
    """1 mm offset on the ideal-angle nonlinear plant == linear discrete prediction (validates plant+engine+controller)."""
    q0 = np.array([1e-3, -0.5e-3, 0, 0])
    T_end, Ts = 4.0, p["sensor"]["sample_time"]
    log, ctrl, info = simulate(p, make(p), T.stationary(), T_end, q0, variant="ideal")
    lin = run_linear_discrete(make(p), p, q0, int(round(T_end / Ts)))
    nl = log[["x", "y", "vx", "vy"]].to_numpy()[:: int(round(Ts / p["simulation"]["dt_integrator"]))][: len(lin)]
    assert np.max(np.abs(nl[:, :2] - lin[:, :2])) < 1e-3 * 1e-3 * 2   # < 0.2 % of the 1 mm offset
    assert np.max(np.abs(nl[-1, :2])) < 1e-4                        # regulated to < 10 % of the offset


def test_axes_decoupled_for_single_axis_offset(p):
    log, _, _ = simulate(p, Ct.PID(p), T.stationary(), 4.0, np.array([0.04, 0, 0, 0, 0, 0]))
    assert np.max(np.abs(log["y"])) == 0.0 and np.max(np.abs(log["beta"])) == 0.0


def test_pid_regulates_nominal_servo_plant(p):
    log, _, info = simulate(p, Ct.PID(p), T.stationary(), 6.0, np.array([0.04, 0.03, 0, 0, 0, 0]))
    assert not info["failed"]
    assert np.hypot(log["x"].iloc[-1], log["y"].iloc[-1]) < 1e-3


def test_anti_windup_limits_overshoot(p, monkeypatch):
    """Large offset with a reduced tilt limit saturates the command; conditional integration must reduce overshoot."""
    big = np.array([0.08, 0, 0, 0, 0, 0])
    pa = M.load_params(overrides={"plate.tilt_limit": 0.05})
    log, c, info = simulate(pa, Ct.PID(pa), T.stationary(), 8.0, big)
    assert (np.abs(c["alpha_cmd"]) >= pa["plate"]["tilt_limit"] - 1e-12).sum() > 0
    assert not info["failed"]
    monkeypatch.setattr(Ct, "_integrate_mask", lambda u, lim, e: np.ones_like(e, bool))  # no anti-windup
    log2, _, _ = simulate(pa, Ct.PID(pa), T.stationary(), 8.0, big, stop_on_failure=False)
    assert -log["x"].min() < -log2["x"].min()


def test_derivative_filter_step(p):
    d = Ct.DiffVelocity(p)
    d.update(np.zeros(2), None, None)
    v = d.update(np.array([0.001, 0.0]), None, None)[2]
    a = p["pid"]["deriv_filter_tau"] / (p["pid"]["deriv_filter_tau"] + p["sensor"]["sample_time"])
    assert v == pytest.approx((1 - a) * 0.001 / p["sensor"]["sample_time"])
