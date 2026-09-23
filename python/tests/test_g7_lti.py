"""G7 linear-analysis tests: controller state-space == implemented controllers; loop stability."""
import numpy as np
import pytest

from bbp import model as M, controllers as Ct, lti


@pytest.fixture(scope="module")
def p():
    return M.load_params()


@pytest.mark.parametrize("cid", ["PID", "LQR-diff", "LQR-kf", "LQI-kf", "LQRs-kf"])
def test_controller_ss_matches_implementation(p, cid):
    """After a common first sample, the SS form and the implemented controller give identical commands."""
    Ac, Bc, Cc, Dc = lti.controller_ss(cid, p)
    ctrl = Ct.make_controller(cid, p)
    ctrl.reset()
    ys = 1e-3 * np.random.default_rng(2).standard_normal((200, 2))    # small -> no saturation
    ctrl.step(0.0, ys[0], np.zeros(2), 0.0)
    state = _state_from_impl(cid, ctrl, p)
    for k in range(1, len(ys)):
        u_i = ctrl.step(k * 0.02, ys[k], np.zeros(2), 0.0)
        u_s = Cc @ state + Dc @ ys[k]
        state = Ac @ state + Bc @ ys[k]
        assert np.allclose(u_i, u_s, atol=1e-13), (cid, k)


def _state_from_impl(cid, c, p):
    """Map the implemented controller's internal state after its first step onto the SS state vector."""
    if cid == "PID":
        return np.array([c.I[0], c.vel.v[0], c.vel.y_prev[0], c.I[1], c.vel.v[1], c.vel.y_prev[1]])
    if cid == "LQR-diff":
        return np.array([c.est.v[0], c.est.y_prev[0], c.est.v[1], c.est.y_prev[1]])
    kf = Ct.kalman_servo_design(p) if cid == "LQRs-kf" else Ct.kalman_design(p)
    xm = kf["Ad"] @ c.est.x + kf["Bd"] @ c.u_prev          # next a-priori estimate
    return np.r_[xm, c.xi] if cid == "LQI-kf" else xm


@pytest.mark.parametrize("cid", ["PID", "LQR-diff", "LQR-kf", "LQI-kf", "LQRs-kf"])
def test_nominal_loops_stable_on_servo_plant(p, cid):
    Acl = lti.closed_loop_A(lti.controller_ss(cid, p), lti.plant_ss(p, servo=True))
    assert np.max(np.abs(np.linalg.eigvals(Acl))) < 1.0


def test_margins_known_first_order_loop():
    """L(z) = 0.3/(z - 0.9): real at Nyquist, L(-1) = -0.3/1.9 -> GM = 20 log10(1.9/0.3); |L| = 1 at cos(wT) = 0.905."""
    Ts = 0.02
    w = np.logspace(-2, np.log10(np.pi / Ts), 20000)
    z = np.exp(1j * w * Ts)
    m = lti.siso_margins(w, 0.3 / (z - 0.9), Ts)
    assert m["gm_up_db"] == pytest.approx(20 * np.log10(1.9 / 0.3), abs=1e-6)
    wg = np.arccos((1 + 0.81 - 0.09) / 1.8) / Ts
    assert m["w_gc"] == pytest.approx(wg, rel=1e-4)
    Lg = 0.3 / (np.exp(1j * wg * Ts) - 0.9)
    assert m["pm_deg"] == pytest.approx(np.rad2deg(np.angle(-Lg)), abs=1e-3)


def test_gain_margins_confirmed_by_closed_loop_eigenvalues(p):
    """Frequency-domain margins must bracket closed-loop stability under loop-gain scaling (PID, 1-sample latency)."""
    ctrl, plant = lti.controller_ss("PID", p), lti.plant_ss(p, True, 1)
    w, _, _, L11 = lti.loop_analysis(ctrl, plant, p["sensor"]["sample_time"], n=4000)
    m = lti.siso_margins(w, L11, p["sensor"]["sample_time"])
    Ac, Bc, Cc, Dc = ctrl
    rho = lambda k: np.max(np.abs(np.linalg.eigvals(lti.closed_loop_A((Ac, Bc, k * Cc, k * Dc), plant))))
    for gm, inside, outside in ((m["gm_up_db"], 0.98, 1.02), (m["gm_down_db"], 0.98, 1.02)):
        k = 10 ** (gm / 20)
        k_in, k_out = (k * inside, k * outside) if gm > 0 else (k / inside, k / outside)
        assert rho(k_in) < 1 < rho(k_out)
