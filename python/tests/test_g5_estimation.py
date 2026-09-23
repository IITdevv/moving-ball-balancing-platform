"""G5 estimation tests: Kalman design, statistical consistency, convergence, noise reduction, dropped frames."""
import numpy as np
import pytest

from bbp import model as M, trajectories as T, controllers as Ct, scenarios as Sc
from bbp.simulate import simulate


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def test_kalman_dare_and_stability(p):
    d = Ct.kalman_design(p)
    A, C, Q, R, P = d["Ad"], d["C"], d["Q_proc"], d["R_meas"], d["P"]
    res = A @ P @ A.T - P - A @ P @ C.T @ np.linalg.solve(C @ P @ C.T + R, C @ P @ A.T) + Q
    assert np.max(np.abs(res)) < 1e-9 * np.max(np.abs(P))
    assert np.max(np.abs(d["eig"])) < 1.0


def test_kalman_statistical_consistency(p):
    """Linear plant driven by the ASSUMED noises: empirical a-posteriori error covariance == (I - M C) P."""
    d = Ct.kalman_design(p)
    A, C, Q, R, Mk, P = d["Ad"], d["C"], d["Q_proc"], d["R_meas"], d["Mk"], d["P"]
    Ppost = (np.eye(4) - Mk @ C) @ P
    rng = np.random.default_rng(11)
    Ts = p["sensor"]["sample_time"]
    G = p["kalman"]["accel_noise_std"] * np.vstack([Ts ** 2 / 2 * np.eye(2), Ts * np.eye(2)])   # Q = G G^T (rank 2)
    assert np.allclose(G @ G.T, Q)
    Lr = np.linalg.cholesky(R)
    x, xh, errs = np.zeros(4), np.zeros(4), []
    for k in range(60000):
        x = A @ x + G @ rng.standard_normal(2)
        y = C @ x + Lr @ rng.standard_normal(2)
        xm = A @ xh
        xh = xm + Mk @ (y - C @ xm)
        if k > 500:
            errs.append(x - xh)
    emp = np.cov(np.array(errs).T)
    assert np.allclose(np.diag(emp), np.diag(Ppost), rtol=0.05)


def test_velocity_estimate_converges_from_initial_error(p):
    """Ball launched at 0.1 m/s; KF starts with zero velocity; noise-free ideal plant."""
    q0 = np.array([0.03, 0.02, 0.10, -0.05])
    log, ctrl, _ = simulate(p, Ct.LQR(p, estimator="kf"), T.stationary(), 3.0, q0, variant="ideal")
    nsub = int(round(p["sensor"]["sample_time"] / p["simulation"]["dt_integrator"]))
    tru = log[["vx", "vy"]].to_numpy()[::nsub][: len(ctrl)]
    err = np.hypot(*(ctrl[["vx_hat", "vy_hat"]].to_numpy() - tru).T)
    assert err[0] == pytest.approx(np.hypot(0.10, -0.05))
    assert np.max(err[ctrl["t"] >= 0.5]) < 0.01 * err[0]


def test_kf_reduces_noise_relative_to_camera_and_diff(p):
    S = Sc.load()
    N = 300
    nz = Sc.noise(S, p, N)
    z0 = np.array([0.04, 0.03, 0, 0, 0, 0])
    res = {}
    for cid in ("LQR-kf", "LQR-diff"):
        log, ctrl, _ = simulate(p, Ct.make_controller(cid, p), T.stationary(), 6.0, z0, noise=nz)
        tru = log[["x", "y", "vx", "vy"]].to_numpy()[::20][: len(ctrl)]
        d = ctrl[["x_hat", "y_hat", "vx_hat", "vy_hat"]].to_numpy() - tru
        res[cid] = (np.sqrt(np.mean(np.sum(d[:, :2] ** 2, 1) / 2)), np.sqrt(np.mean(np.sum(d[:, 2:] ** 2, 1))))
    sigma = p["sensor"]["position_noise_std"]
    assert res["LQR-kf"][0] < sigma                  # per-axis position error below camera noise
    assert res["LQR-kf"][1] < res["LQR-diff"][1]     # better velocity than filtered differencing


def test_dropped_frame_is_pure_prediction(p):
    est = Ct.KalmanEstimator(p)
    est.update(np.array([0.01, 0.0]), np.zeros(2), 0.0)
    x1 = est.update(np.array([0.011, 0.0]), np.array([0.01, 0.0]), 0.2)
    x2 = est.update(np.array([np.nan, np.nan]), np.array([0.02, -0.01]), 0.3)
    assert np.allclose(x2, est.Ad @ x1 + est.Bd @ np.array([0.02, -0.01]) + est.Ed[:, 0] * 0.3, atol=1e-15)
    d = Ct.DiffVelocity(p)
    d.update(np.zeros(2), None, None)
    d.update(np.array([np.nan, np.nan]), None, None)
    v = d.update(np.array([0.002, 0.0]), None, None)[2]
    a = d.a
    assert v == pytest.approx((1 - a) * 0.002 / (2 * p["sensor"]["sample_time"]))


def test_drop_mask_pattern(p):
    m = Sc.drop_mask({"drop": {"every": 7, "offset": 3, "burst": [150, 160]}}, 300)
    assert m[3] and m[10] and not m[4] and m[150:160].all() and not m[160]
