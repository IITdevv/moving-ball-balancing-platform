"""G4 LQR/LQI tests: DARE optimality, stability, LQI disturbance rejection."""
import numpy as np
import pytest

from bbp import model as M, trajectories as T, controllers as Ct
from bbp.simulate import simulate


@pytest.fixture(scope="module")
def p():
    return M.load_params()


@pytest.mark.parametrize("integral", [False, True])
def test_dare_residual_and_stability(p, integral):
    d = Ct.lqr_design(p, integral)
    A, B, Q, R, P, K = d["Ad"], d["Bd"], d["Q"], d["R"], d["P"], d["K"]
    res = A.T @ P @ A - P - A.T @ P @ B @ np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A) + Q
    assert np.max(np.abs(res)) < 1e-6 * np.max(np.abs(P))
    assert np.all(np.linalg.eigvalsh(P) > 0)
    assert np.max(np.abs(d["eig"])) < 1.0
    # decoupled structure: no cross-axis gains
    assert np.allclose(K[0, [1, 3]], 0, atol=1e-10) and np.allclose(K[1, [0, 2]], 0, atol=1e-10)


def test_lqr_gain_is_optimal_against_perturbation(p):
    """J(K) computed via discrete Lyapunov is minimal at the DARE gain (spot check of optimality)."""
    from scipy.linalg import solve_discrete_lyapunov
    d = Ct.lqr_design(p)
    A, B, Q, R, K = d["Ad"], d["Bd"], d["Q"], d["R"], d["K"]
    x0 = np.array([0.04, 0.03, 0, 0])

    def J(Kx):
        Acl = A - B @ Kx
        if np.max(np.abs(np.linalg.eigvals(Acl))) >= 1:
            return np.inf
        Pk = solve_discrete_lyapunov(Acl.T, Q + Kx.T @ R @ Kx)
        return x0 @ Pk @ x0
    J0 = J(K)
    rng = np.random.default_rng(3)
    for _ in range(20):
        assert J0 <= J(K * (1 + 0.05 * rng.standard_normal(K.shape))) + 1e-12


def test_lqi_removes_constant_disturbance_offset_lqr_does_not(p):
    """Constant unmeasured carriage acceleration (FF off, ac not used by the diff estimator) on the ideal plant."""
    prof = T.CarriageProfile([(20.0, 0.0, 0.3)], x0=0.0)
    q0 = np.zeros(4)
    log_r, _, _ = simulate(p, Ct.LQR(p), prof, 12.0, q0, variant="ideal")
    log_i, _, _ = simulate(p, Ct.LQR(p, integral=True), prof, 12.0, q0, variant="ideal")
    K = Ct.lqr_design(p)["K"]
    # LQR steady state: k*alpha = gamma*ac with alpha = -K00 x  ->  x = -gamma*ac/(k*K00)
    x_ss = -p["gamma"] * 0.3 / (p["k"] * K[0, 0])
    assert log_r["x"].iloc[-1] == pytest.approx(x_ss, rel=1e-3)
    assert abs(log_i["x"].iloc[-1]) < 1e-5
