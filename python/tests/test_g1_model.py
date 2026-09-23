"""G1 model tests: signs, limiting cases, linearisation vs finite differences, rank/eigen analysis."""
import numpy as np
import pytest

from bbp import model as M


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def test_derived_parameters(p):
    assert p["gamma"] == pytest.approx(5.0 / 7.0, abs=1e-15)
    assert p["k"] == pytest.approx(5.0 / 7.0 * 9.81, abs=1e-12)
    assert p["rim"] == pytest.approx(0.0875, abs=1e-15)


def test_rotation_is_proper_and_signs(p):
    for a, b in [(0.1, -0.2), (-0.25, 0.25), (0.0, 0.0)]:
        R = M.rotation(a, b)
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-14)
        assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-14)
    # +alpha lowers the +x edge; +beta lowers the +y edge
    assert M.rotation(0.1, 0.0)[2, 0] < 0
    assert M.rotation(0.0, 0.1)[2, 1] < 0


def test_accel_equals_gamma_times_projected_specific_force(p):
    """Model eqs == gamma * (g_vec - ac X) . {x_T, y_T} computed from the rotation matrix."""
    rng = np.random.default_rng(0)
    for _ in range(200):
        a, b = rng.uniform(-0.3, 0.3, 2)
        ac = rng.uniform(-3, 3)
        R = M.rotation(a, b)
        f = np.array([-ac, 0.0, -p["gravity"]])
        ax, ay = M.accel(a, b, ac, p)
        assert ax == pytest.approx(p["gamma"] * f @ R[:, 0], abs=1e-13)
        assert ay == pytest.approx(p["gamma"] * f @ R[:, 1], abs=1e-13)
        assert M.normal_accel(a, b, ac, p) == pytest.approx(-f @ R[:, 2], abs=1e-13)


def test_S0_level_plate_centered_ball_is_equilibrium(p):
    assert np.allclose(M.f_ideal(np.zeros(4), [0.0, 0.0], 0.0, p), 0.0)
    assert np.allclose(M.f_servo(np.zeros(6), [0.0, 0.0], 0.0, p), 0.0)


def test_S0_tilt_moves_ball_downhill(p):
    assert M.f_ideal(np.zeros(4), [0.05, 0.0], 0.0, p)[2] > 0
    assert M.f_ideal(np.zeros(4), [-0.05, 0.0], 0.0, p)[2] < 0
    assert M.f_ideal(np.zeros(4), [0.0, 0.05], 0.0, p)[3] > 0


def test_carriage_acceleration_pushes_ball_backwards(p):
    # carriage accelerates +X -> ball lags, i.e. accelerates -x relative to the level tray
    d = M.f_ideal(np.zeros(4), [0.0, 0.0], 1.0, p)
    assert d[2] == pytest.approx(-p["gamma"] * 1.0)
    assert d[3] == 0.0


def test_quasi_static_feedforward_equilibrium(p):
    ac = 1.5
    a_ff = np.arctan(ac / p["gravity"])
    ax, ay = M.accel(a_ff, 0.0, ac, p)
    assert ax == pytest.approx(0.0, abs=1e-14)


def test_moving_mode_with_zero_ac_equals_stationary(p):
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.normal(size=4)
        u = rng.uniform(-0.2, 0.2, 2)
        assert np.array_equal(M.f_ideal(q, u, 0.0, p), M.f_ideal(q, u, -0.0, p))
        a0 = M.accel(u[0], u[1], 0.0, p)
        assert a0[0] == pytest.approx(p["gamma"] * p["gravity"] * np.sin(u[0]))
        assert a0[1] == pytest.approx(p["gamma"] * p["gravity"] * np.cos(u[0]) * np.sin(u[1]))


def test_solid_sphere_vs_hollow_limit(p):
    hollow = M.load_params(overrides={"ball.inertia_coeff": 2.0 / 3.0})
    assert hollow["gamma"] == pytest.approx(0.6)
    no_inertia = M.load_params(overrides={"ball.inertia_coeff": 0.0})
    # frictionless-slider limit: a = g sin(alpha)
    assert M.accel(0.1, 0.0, 0.0, no_inertia)[0] == pytest.approx(9.81 * np.sin(0.1))


def _jacobians(p, h=1e-6):
    f = lambda q, u, d: M.f_ideal(q, u, d, p)
    q0, u0, d0 = np.zeros(4), np.zeros(2), 0.0
    A = np.column_stack([(f(q0 + h * e, u0, d0) - f(q0 - h * e, u0, d0)) / (2 * h) for e in np.eye(4)])
    B = np.column_stack([(f(q0, u0 + h * e, d0) - f(q0, u0 - h * e, d0)) / (2 * h) for e in np.eye(2)])
    E = ((f(q0, u0, d0 + h) - f(q0, u0, d0 - h)) / (2 * h))[:, None]
    return A, B, E


def test_linearisation_matches_finite_differences(p):
    A, B, C, D, E = M.linear_model(p)
    Afd, Bfd, Efd = _jacobians(p)
    assert np.allclose(A, Afd, atol=1e-8)
    assert np.allclose(B, Bfd, atol=1e-7)
    assert np.allclose(E, Efd, atol=1e-8)


def test_servo_linearisation_matches_finite_differences(p):
    A6, B6, *_ = M.linear_servo_model(p)
    h = 1e-7
    f = lambda z, c: M.f_servo(z, c, 0.0, p)
    z0, c0 = np.zeros(6), np.zeros(2)
    Afd = np.column_stack([(f(z0 + h * e, c0) - f(z0 - h * e, c0)) / (2 * h) for e in np.eye(6)])
    Bfd = np.column_stack([(f(z0, c0 + h * e) - f(z0, c0 - h * e)) / (2 * h) for e in np.eye(2)])
    assert np.allclose(A6, Afd, atol=1e-6)
    assert np.allclose(B6, Bfd, atol=1e-6)


def test_structural_analysis(p):
    r = M.analyze_linear_model(p)
    assert r["rank_ctrb"] == 4 and r["rank_obsv"] == 4
    assert np.allclose(r["eig"], 0.0)
    assert r["geometric_mult_zero"] == 2          # two Jordan blocks -> not Lyapunov stable
    assert r["disturbance_matched"]               # E in range(B): exact FF cancellation possible
    assert r["B"].shape == (4, 2) and r["C"].shape == (2, 4) and r["E"].shape == (4, 1)


def test_discretisation_closed_form(p):
    A, B, C, D, E = M.linear_model(p)
    Ts, k, g = 0.02, p["k"], p["gamma"]
    Ad, Bd, Ed = M.c2d(A, B, E, Ts)
    assert np.allclose(Ad, np.block([[np.eye(2), Ts * np.eye(2)], [np.zeros((2, 2)), np.eye(2)]]), atol=1e-14)
    assert np.allclose(Bd, k * np.vstack([Ts ** 2 / 2 * np.eye(2), Ts * np.eye(2)]), atol=1e-14)
    assert np.allclose(Ed.ravel(), -g * np.array([Ts ** 2 / 2, 0, Ts, 0]), atol=1e-15)


def test_contact_never_lost_within_limits(p):
    lim, amax = p["plate"]["tilt_limit"], p["carriage"]["a_max"]
    worst = min(M.normal_accel(a, b, ac, p) for a in (-lim, lim) for b in (-lim, lim) for ac in (-amax, amax))
    assert worst > 8.6


def test_rot_validity_closed_forms(p):
    w, x, vx = 2.0, 0.05, 0.3
    # constant alpha-rate only: centrifugal Omega^2 x in-plane; Coriolis (Omega x v) is normal -> no in-plane part
    e = M.rot_validity(0.0, 0.0, w, 0.0, 0.0, 0.0, x, 0.0, vx, 0.0, p)
    assert e == pytest.approx(w ** 2 * x, rel=1e-12)
    # pure alpha angular acceleration with ball at centre: Euler term acts at ball-centre height r
    e = M.rot_validity(0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0, p)
    assert e == pytest.approx(10.0 * p["ball"]["radius"], rel=1e-12)
    # beta-rate with vy: Coriolis 2 Omega x v along the normal again
    e = M.rot_validity(0.0, 0.0, 0.0, w, 0.0, 0.0, 0.0, 0.0, 0.0, vx, p)
    assert e == pytest.approx(0.0, abs=1e-15)
