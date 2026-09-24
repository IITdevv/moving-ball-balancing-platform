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


def test_full_model_reduces_to_quasi_static_without_rotation(p):
    rng = np.random.default_rng(5)
    for _ in range(50):
        q = np.r_[rng.normal(0, 0.03, 2), rng.normal(0, 0.1, 2), rng.normal(0, 3.0)]
        a, b, ac = rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25), rng.uniform(-2, 2)
        ax, ay, wnd = M.accel_full(q, a, b, 0, 0, 0, 0, ac, p)
        qx, qy = M.accel(a, b, ac, p)
        assert ax == pytest.approx(qx, abs=1e-14) and ay == pytest.approx(qy, abs=1e-14) and wnd == 0.0


def test_full_model_ball_and_beam_limit(p):
    """Constant alpha-rate w, level beta: x'' = gamma (g sin a + w^2 x) (classic ball-and-beam Lagrangian)."""
    w, x, a = 1.5, 0.04, 0.1
    ax, ay, _ = M.accel_full(np.array([x, 0, 0.2, 0, 0]), a, 0.0, w, 0.0, 0.0, 0.0, 0.0, p)
    assert ax == pytest.approx(p["gamma"] * (p["gravity"] * np.sin(a) + w ** 2 * x), rel=1e-12)
    assert ay == pytest.approx(0.0, abs=1e-15)


def test_full_model_spin_up_leaves_ball_inertially_at_rest(p):
    """Plate angular acceleration under a ball at rest at the pivot: ball centre does not accelerate
    inertially, so relative acceleration = -W' x rho exactly (factor 1, not gamma)."""
    ax, _, _ = M.accel_full(np.zeros(5), 0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, p)
    assert ax == pytest.approx(-10.0 * p["ball"]["radius"], rel=1e-12)


def _inertial_reference(p, prof_fun, tilt_fun, T_end, dt, q0):
    """INDEPENDENT check: ball as a free rigid body in the inertial frame, contact force solved each stage
    from the acceleration-level no-slip constraint (3 eqs) -> 9x9 linear system. Plate pose prescribed."""
    m, r = p["ball"]["mass"], p["ball"]["radius"]
    I = p["ball"]["inertia_coeff"] * m * r ** 2
    g = np.array([0, 0, -p["gravity"]])

    def plate(t):
        a, b, ad, bd, add, bdd = tilt_fun(t)
        Xc, Vc, Ac = prof_fun(t)
        R = M.rotation(a, b)
        W_T, Wd_T = M._omega(b, ad, bd, add, bdd)
        return R, R @ W_T, R @ Wd_T, np.array([Xc, 0, 0.]), np.array([Vc, 0, 0.]), np.array([Ac, 0, 0.])

    def deriv(t, s):
        P, V, w = s[:3], s[3:6], s[6:9]
        R, Om, Omd, O, VO, AO = plate(t)
        n = R[:, 2]
        nd = np.cross(Om, n)
        Q = P - r * n
        Qd = V - r * nd
        # unknowns: A (3), wd (3), G (3). Rows: m A - G = m g; I wd - (-r n) x G = 0; slip accel = 0
        Mx = np.zeros((9, 9)); rhs = np.zeros(9)
        Mx[0:3, 0:3] = m * np.eye(3); Mx[0:3, 6:9] = -np.eye(3); rhs[0:3] = m * g
        skew = lambda u: np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
        Mx[3:6, 3:6] = I * np.eye(3); Mx[3:6, 6:9] = -skew(-r * n)
        # A + wd x (-r n) + w x (-r nd) = AO + Omd x (Q - O) + Om x (Qd - VO)
        Mx[6:9, 0:3] = np.eye(3); Mx[6:9, 3:6] = -skew(-r * n)
        rhs[6:9] = AO + np.cross(Omd, Q - O) + np.cross(Om, Qd - VO) - np.cross(w, -r * nd)
        sol = np.linalg.solve(Mx, rhs)
        return np.r_[V, sol[0:3], sol[3:6]]

    # initial inertial state from plate-frame state q0 = [x, y, vx, vy, w_n]
    R, Om, _, O, VO, _ = plate(0.0)
    rho = np.array([q0[0], q0[1], r])
    P = O + R @ rho
    V = VO + np.cross(Om, R @ rho) + R @ np.array([q0[2], q0[3], 0])
    w = Om + R @ np.array([-q0[3] / r, q0[2] / r, q0[4]])
    s, t, out = np.r_[P, V, w], 0.0, []
    for k in range(int(round(T_end / dt))):
        k1 = deriv(t, s); k2 = deriv(t + dt / 2, s + dt / 2 * k1)
        k3 = deriv(t + dt / 2, s + dt / 2 * k2); k4 = deriv(t + dt, s + dt * k3)
        s = s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        t += dt
    R, Om, _, O, VO, _ = plate(t)
    rel = R.T @ (s[:3] - O)
    return rel


def test_full_model_matches_independent_inertial_rigid_body_simulation(p):
    """Aggressive smooth two-axis tilting on an accelerating carriage: plate-frame model == inertial DAE."""
    wa, wb = 7.0, 5.0
    tilt = lambda t: (0.15 * np.sin(wa * t), 0.12 * np.sin(wb * t + 0.4), 0.15 * wa * np.cos(wa * t),
                      0.12 * wb * np.cos(wb * t + 0.4), -0.15 * wa ** 2 * np.sin(wa * t),
                      -0.12 * wb ** 2 * np.sin(wb * t + 0.4))
    prof = lambda t: (0.3 * np.sin(2 * t), 0.6 * np.cos(2 * t), -1.2 * np.sin(2 * t))
    q0 = np.array([0.02, -0.01, 0.05, 0.03, 4.0])
    T_end, dt = 1.5, 1e-4
    ref = _inertial_reference(p, prof, tilt, T_end, dt, q0)
    q, t = q0.copy(), 0.0

    def f(t, q):
        a, b, ad, bd, add, bdd = tilt(t)
        ax, ay, wnd = M.accel_full(q, a, b, ad, bd, add, bdd, prof(t)[2], p)
        return np.array([q[2], q[3], ax, ay, wnd])
    for k in range(int(round(T_end / dt))):
        k1 = f(t, q); k2 = f(t + dt / 2, q + dt / 2 * k1); k3 = f(t + dt / 2, q + dt / 2 * k2); k4 = f(t + dt, q + dt * k3)
        q = q + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        t += dt
    assert abs(ref[2] - p["ball"]["radius"]) < 1e-9          # inertial solution stays in contact
    assert np.max(np.abs(q[:2] - ref[:2])) < 1e-8            # same ball position relative to the plate
    # and the quasi-static model differs clearly in this aggressive case (the test is discriminating)
    qs, t = q0[:4].copy(), 0.0
    for k in range(int(round(T_end / dt))):
        fq = lambda t, z: np.r_[z[2:4], M.accel(*tilt(t)[:2], prof(t)[2], p)]
        k1 = fq(t, qs); k2 = fq(t + dt / 2, qs + dt / 2 * k1); k3 = fq(t + dt / 2, qs + dt / 2 * k2); k4 = fq(t + dt, qs + dt * k3)
        qs = qs + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4); t += dt
    assert np.max(np.abs(qs[:2] - ref[:2])) > 1e-3


def test_full_impulse_matches_integrated_euler_term(p):
    z = np.array([0.03, -0.01, 0, 0, 0.0, 0.0, 0.0])
    j = M.full_impulse(z, np.zeros(2), np.array([0.04, 0.0]), p)
    rate = 0.04 / p["actuator"]["tau"]
    # dW = (0, rate, 0): -gamma[(dW x rho) + c r (dW x n)]_x = -gamma (rate r + c r rate) = -rate r
    assert j[0] == pytest.approx(-rate * p["ball"]["radius"], rel=1e-12)
    assert j[1] == pytest.approx(0.0, abs=1e-18) and j[2] == pytest.approx(0.0, abs=1e-18)


def test_linkage_inverse_kinematics(p):
    """Two-servo push-rod linkage: rods keep their length, level plate = level horns, stroke within +-90 deg."""
    from bbp import mechanism as K
    g = K.geometry(p)
    lvl = K.linkage(p, 0.1, 0.0, 0.0)
    assert lvl["theta_x"] == pytest.approx(0.0, abs=1e-12) and lvl["theta_y"] == pytest.approx(0.0, abs=1e-12)
    lim = p["plate"]["tilt_limit"]
    for a in np.linspace(-lim, lim, 7):
        for b in np.linspace(-lim, lim, 7):
            L = K.linkage(p, -0.2, a, b)
            assert L["reachable"]
            assert np.linalg.norm(L["tip_x"] - L["attach_x"]) == pytest.approx(g["rod"], abs=1e-12)
            assert np.linalg.norm(L["tip_y"] - L["attach_y"]) == pytest.approx(g["rod"], abs=1e-12)
            assert abs(L["theta_x"]) < np.pi / 2 and abs(L["theta_y"]) < np.pi / 2
    # +alpha lowers the +x edge -> the x-servo horn must rotate its tip DOWN (negative angle)
    assert K.linkage(p, 0.0, 0.1, 0.0)["theta_x"] < 0


def test_drawn_ball_maps_back_to_logged_state(p):
    """The drawn ball centre, mapped back into the tray frame, equals the logged (x, y) exactly."""
    from bbp import mechanism as K
    rng = np.random.default_rng(4)
    for _ in range(50):
        row = dict(x=rng.uniform(-0.08, 0.08), y=rng.uniform(-0.08, 0.08), alpha=rng.uniform(-0.26, 0.26),
                   beta=rng.uniform(-0.26, 0.26), Xc=rng.uniform(-0.2, 0.2))
        c = K.ball_world(p, row)
        back = M.rotation(row["alpha"], row["beta"]).T @ (c - np.array([row["Xc"], 0, p["plate"]["pivot_height"]]))
        assert np.allclose(back, [row["x"], row["y"], p["ball"]["radius"]], atol=1e-15)
