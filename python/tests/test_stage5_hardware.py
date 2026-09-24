"""Stage 5 hardware-sizing tests: linkage Jacobian, virtual work, lever-arm and inertia limits, workspace."""
import numpy as np
import pytest

from bbp import model as M, hardware as H


@pytest.fixture(scope="module")
def p():
    return M.load_params()


@pytest.fixture(scope="module")
def tray(p):
    return H.tray_properties(p)


def test_tray_properties_closed_form(p, tray):
    h = p["hardware"]["plate"]
    assert tray["m_plate"] == pytest.approx(h["density"] * 0.2 * 0.2 * h["thickness"])
    assert tray["I"][0, 0] > tray["m_plate"] * 0.2 ** 2 / 12                  # plate alone is a lower bound


def test_level_jacobian_and_transmission_angle(p):
    J, L = H.plate_to_horn_jacobian(p, 0.0, 0.0)
    K = p["mechanism"]
    assert np.allclose(J, -K["horn_length"] / K["attach_radius"] * np.eye(2), atol=1e-6)
    assert np.allclose(H.transmission_angles(L), 90.0, atol=1e-9)


def test_virtual_power_balance(p, tray):
    """tau . theta_dot == M . Omega for arbitrary states (massless rigid rods)."""
    rng = np.random.default_rng(9)
    for _ in range(20):
        a, b = rng.uniform(-0.25, 0.25, 2)
        ad, bd, add, bdd = rng.uniform(-3, 3, 2).tolist() + rng.uniform(-80, 80, 2).tolist()
        F = rng.normal(0, 3, 3) + np.array([0, 0, 9.81])
        xy = rng.uniform(-0.08, 0.08, 2)
        tau, J, _ = H.servo_torques(p, tray, a, b, ad, bd, add, bdd, 1.3, xy, 0.064 * F)
        th_dot = np.linalg.solve(J, [ad, bd])
        Mw = H.plate_moment(p, tray, a, b, ad, bd, add, bdd, 1.3, xy, 0.064 * F)
        W, _ = M._omega(b, ad, bd, add, bdd)
        assert tau @ th_dot == pytest.approx(Mw @ (M.rotation(a, b) @ W), rel=1e-6, abs=1e-12)


def test_static_ball_lever_arm(p, tray):
    """Level tray at rest, ball at (x, 0) pressing with m g: tau_x = (l_h/a) m g x."""
    m, x = p["ball"]["mass"], 0.06
    tau, _, _ = H.servo_torques(p, tray, 0, 0, 0, 0, 0, 0, 0.0, [x, 0.0], m * np.array([0, 0, p["gravity"]]))
    ratio = p["mechanism"]["horn_length"] / p["mechanism"]["attach_radius"]
    assert tau[0] == pytest.approx(ratio * m * p["gravity"] * x, rel=1e-6)
    assert tau[1] == pytest.approx(0.0, abs=1e-12)


def test_pure_angular_acceleration_needs_inertia_times_acceleration(p, tray):
    tau, J, _ = H.servo_torques(p, tray, 0, 0, 0, 0, 100.0, 0, 0.0, [0, 0], np.zeros(3))
    assert tau[0] == pytest.approx(J[0, 0] * tray["I"][1, 1] * 100.0, rel=1e-6)


def test_workspace_is_reachable_and_well_conditioned(p):
    rows = H.workspace_check(p, n=11)
    assert all(r["reachable"] for r in rows)
    assert max(abs(r["theta_x"]) for r in rows) < np.pi / 2
    assert min(min(r["trans_x"], r["trans_y"]) for r in rows) > 40
    assert max(max(r["trans_x"], r["trans_y"]) for r in rows) < 140
    assert max(r["cond_J"] for r in rows) < 5
