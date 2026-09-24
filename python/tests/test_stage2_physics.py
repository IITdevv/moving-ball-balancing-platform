"""Stage 2 physics verification: contact reaction, independent rigid-body reference on several
trajectories, time-step convergence, impulse vs smooth-ramp limit, engine validity flags, 2nd-order servo."""
import numpy as np
import pytest

from bbp import model as M, trajectories as T
from bbp.simulate import OpenLoop, simulate


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def skew(u):
    return np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])


class Inertial:
    """INDEPENDENT formulation: free rigid ball in the inertial frame; the 3-component contact force is
    solved at every evaluation from the acceleration-level no-slip constraint (9x9 linear system).
    Shares only the plate pose R(t) with the model under test; the plate angular velocity is taken
    from finite differences of R(t) here (not from model._omega)."""

    def __init__(self, p, tilt, carriage):
        self.p, self.tilt, self.car = p, tilt, carriage
        self.m, self.r = p["ball"]["mass"], p["ball"]["radius"]
        self.I = p["ball"]["inertia_coeff"] * self.m * self.r ** 2

    def plate(self, t, h=1e-5):
        R = lambda s: M.rotation(*self.tilt(s)[:2])
        vee = lambda S: np.array([S[2, 1], S[0, 2], S[1, 0]])
        Om = lambda s: vee((R(s + h) - R(s - h)) / (2 * h) @ R(s).T)
        Omd = (Om(t + h) - Om(t - h)) / (2 * h)
        X, V, A = self.car(t)
        return R(t), Om(t), Omd, np.array([X, 0, 0.]), np.array([V, 0, 0.]), np.array([A, 0, 0.])

    def solve(self, t, s):
        P, V, w = s[:3], s[3:6], s[6:9]
        R, Om, Omd, O, VO, AO = self.plate(t)
        n = R[:, 2]
        nd = np.cross(Om, n)
        Q, Qd = P - self.r * n, V - self.r * nd
        Mx, rhs = np.zeros((9, 9)), np.zeros(9)
        Mx[0:3, 0:3] = self.m * np.eye(3); Mx[0:3, 6:9] = -np.eye(3); rhs[0:3] = self.m * np.array([0, 0, -self.p["gravity"]])
        Mx[3:6, 3:6] = self.I * np.eye(3); Mx[3:6, 6:9] = -skew(-self.r * n)
        Mx[6:9, 0:3] = np.eye(3); Mx[6:9, 3:6] = -skew(-self.r * n)
        rhs[6:9] = AO + np.cross(Omd, Q - O) + np.cross(Om, Qd - VO) - np.cross(w, -self.r * nd)
        sol = np.linalg.solve(Mx, rhs)
        return sol[0:3], sol[3:6], sol[6:9]          # A, w_dot, contact force G (world)

    def deriv(self, t, s):
        A, wd, _ = self.solve(t, s)
        return np.r_[s[3:6], A, wd]

    def from_plate(self, t, q):
        R, Om, _, O, VO, _ = self.plate(t)
        rho = np.array([q[0], q[1], self.r])
        return np.r_[O + R @ rho, VO + np.cross(Om, R @ rho) + R @ np.array([q[2], q[3], 0]),
                     Om + R @ np.array([-q[3] / self.r, q[2] / self.r, q[4]])]

    def to_plate(self, t, s):
        R, Om, _, O, VO, _ = self.plate(t)
        rho = R.T @ (s[:3] - O)
        v = R.T @ (s[3:6] - VO - np.cross(Om, s[:3] - O))
        wr = R.T @ (s[6:9] - Om)
        return np.array([rho[0], rho[1], v[0], v[1], wr[2]]), rho[2]


def rk4(f, t, y, dt, n):
    for _ in range(n):
        k1 = f(t, y); k2 = f(t + dt / 2, y + dt / 2 * k1); k3 = f(t + dt / 2, y + dt / 2 * k2); k4 = f(t + dt, y + dt * k3)
        y = y + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        t += dt
    return y


def motion(seed):
    rng = np.random.default_rng(seed)
    aa, ab = rng.uniform(0.05, 0.2, 2)
    wa, wb = rng.uniform(2, 9, 2)
    pa, pb = rng.uniform(0, 2 * np.pi, 2)
    Ac, wc = rng.uniform(0.2, 2.0), rng.uniform(1, 4)
    tilt = lambda t: (aa * np.sin(wa * t + pa), ab * np.sin(wb * t + pb), aa * wa * np.cos(wa * t + pa),
                      ab * wb * np.cos(wb * t + pb), -aa * wa ** 2 * np.sin(wa * t + pa), -ab * wb ** 2 * np.sin(wb * t + pb))
    car = lambda t: (-Ac / wc ** 2 * np.sin(wc * t), -Ac / wc * np.cos(wc * t), Ac * np.sin(wc * t))
    q0 = np.r_[rng.uniform(-0.04, 0.04, 2), rng.uniform(-0.1, 0.1, 2), rng.uniform(-5, 5)]
    return tilt, car, q0


def plate_model(p, tilt, car):
    def f(t, q):
        a, b, ad, bd, add, bdd = tilt(t)
        ax, ay, wnd = M.accel_full(q, a, b, ad, bd, add, bdd, car(t)[2], p)
        return np.array([q[2], q[3], ax, ay, wnd])
    return f


def test_contact_reaction_quasi_static_limit(p):
    rng = np.random.default_rng(7)
    for _ in range(100):
        a, b, ac = rng.uniform(-0.26, 0.26), rng.uniform(-0.26, 0.26), rng.uniform(-2, 2)
        q = np.r_[rng.uniform(-0.08, 0.08, 2), rng.uniform(-0.2, 0.2, 2), rng.uniform(-5, 5)]
        N, Ft = M.contact_full(q, a, b, 0, 0, 0, 0, ac, p)
        f = M.rotation(a, b).T @ np.array([-ac, 0, -p["gravity"]])
        assert N == pytest.approx(M.normal_accel(a, b, ac, p), abs=1e-12)
        assert np.allclose(Ft, (p["gamma"] - 1) * f[:2], atol=1e-12)            # |F_t| = (1-gamma)|f_t|
        assert M.mu_required(N, Ft) == pytest.approx((1 - p["gamma"]) * np.hypot(*f[:2]) / -f[2], rel=1e-12)


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_contact_reaction_equals_independent_rigid_body_force(p, seed):
    tilt, car, q0 = motion(seed)
    ref = Inertial(p, tilt, car)
    s, t = ref.from_plate(0.0, q0), 0.0
    for _ in range(4):
        s = rk4(ref.deriv, t, s, 1e-4, 1000)
        t += 0.1
        q, h = ref.to_plate(t, s)
        assert h == pytest.approx(p["ball"]["radius"], abs=1e-9)              # contact maintained
        _, _, G = ref.solve(t, s)
        Gt = M.rotation(*tilt(t)[:2]).T @ G / p["ball"]["mass"]             # contact force / m, tray frame
        N, Ft = M.contact_full(q, *tilt(t), car(t)[2], p)
        assert N == pytest.approx(Gt[2], abs=1e-6 * p["gravity"])
        assert np.allclose(Ft, Gt[:2], atol=1e-6 * p["gravity"])


@pytest.mark.parametrize("seed", [4, 5, 6, 7, 8])
def test_full_model_matches_independent_reference_on_random_motions(p, seed):
    """Both axes moving, nonzero ball velocity and spin, accelerating carriage."""
    tilt, car, q0 = motion(seed)
    ref = Inertial(p, tilt, car)
    Tend, dt = 1.0, 1e-4
    n = int(round(Tend / dt))
    q = rk4(plate_model(p, tilt, car), 0.0, q0.copy(), dt, n)
    qr, h = ref.to_plate(Tend, rk4(ref.deriv, 0.0, ref.from_plate(0.0, q0), dt, n))
    assert abs(h - p["ball"]["radius"]) < 1e-8
    assert np.max(np.abs(q[:2] - qr[:2])) < 1e-8


def test_time_step_convergence_is_fourth_order_and_formulations_agree(p):
    """Error vs step size for both formulations (reference: dt = 2.5e-5)."""
    tilt, car, q0 = motion(11)
    ref = Inertial(p, tilt, car)
    Tend = 0.5
    f = plate_model(p, tilt, car)
    run_m = lambda dt: rk4(f, 0.0, q0.copy(), dt, int(round(Tend / dt)))[:2]
    run_r = lambda dt: ref.to_plate(Tend, rk4(ref.deriv, 0.0, ref.from_plate(0.0, q0), dt, int(round(Tend / dt))))[0][:2]
    fine_m, fine_r = run_m(2.5e-5), run_r(2.5e-5)
    em = [np.max(np.abs(run_m(dt) - fine_m)) for dt in (4e-3, 2e-3, 1e-3)]   # steps must divide Tend exactly
    assert 12 < em[0] / em[1] < 20 and 12 < em[1] / em[2] < 20                 # RK4: error ratio ~16
    assert np.max(np.abs(fine_m - fine_r)) < 1e-9                               # formulations agree


def test_first_order_servo_impulse_is_the_limit_of_a_fast_smooth_ramp(p):
    """Integrating accel_full across a rate ramp of duration d -> full_impulse as d -> 0 (error O(d))."""
    z = np.array([0.05, -0.03, 0.04, 0.02, 0.0, 0.2, 1.5])
    c = np.array([0.1, -0.05])
    jump = M.full_impulse(z, np.zeros(2), c, p)
    dr = M.servo_rates(z[4:6], c, p) - M.servo_rates(z[4:6], np.zeros(2), p)
    errs = []
    for d in (1e-4, 1e-5):
        def f(t, y, ramp):
            rate = dr * t / d if ramp else 0 * dr
            acc = dr / d if ramp else 0 * dr
            ax, ay, wnd = M.accel_full(np.r_[y[:4], y[6]], y[4], y[5], rate[0], rate[1], acc[0], acc[1], 0.0, p)
            return np.array([y[2], y[3], ax, ay, rate[0], rate[1], wnd])
        y1 = rk4(lambda t, y: f(t, y, True), 0.0, z.copy(), d / 200, 200)
        y0 = rk4(lambda t, y: f(t, y, False), 0.0, z.copy(), d / 200, 200)
        errs.append(np.max(np.abs((y1 - y0)[[2, 3, 6]] - jump)))
    assert errs[1] < 1e-3 * np.max(np.abs(jump))
    assert errs[0] / errs[1] == pytest.approx(10, rel=0.2)                      # first-order convergence in d


def test_engine_flags_slip_when_friction_is_insufficient(p):
    q = M.load_params(overrides={"contact.mu_s_provisional": 0.01})
    step = OpenLoop(lambda t, ac: [0.1, 0.0] if t >= 0.1 else [0.0, 0.0])
    _, _, info = simulate(q, step, T.stationary(), 1.0, np.zeros(7), variant="full")
    assert info["failed"] and info["fail_reason"] == "slip"
    # quasi-static rolling needs (1-gamma) tan(alpha) = 0.029 at 0.1 rad: mu_s = 0.2 must not flag it
    _, _, info = simulate(p, step, T.stationary(), 0.5, np.zeros(7), variant="full")
    assert not info["failed"] and info["mu_req_max"] > 0.02


def test_engine_flags_contact_loss(p):
    """Violent tilt reversal with the ball far out: the plate drops away faster than gravity."""
    q = M.load_params(overrides={"actuator.tau": 0.005, "actuator.rate_limit": 40.0})
    flip = OpenLoop(lambda t, ac: [0.26, 0.0] if t < 0.3 else [-0.26, 0.0])
    # plate already held at +0.26 rad: no initial command jump, so the violation comes from the flip
    log, _, info = simulate(q, flip, T.stationary(), 0.6, np.array([0.08, 0, 0, 0, 0.26, 0, 0]), variant="full",
                            stop_on_failure=True)
    assert info["failed"] and info["fail_reason"] in ("contact", "slip") and info["fail_time"] >= 0.3


def test_second_order_servo_step_response_and_no_impulses(p):
    s = p["actuator"]["second_order"]
    wn = s["wn"]
    c = 0.05
    log, _, info = simulate(p, OpenLoop(lambda t, ac: [c, 0.0]), T.stationary(), 0.3, np.zeros(9), variant="full2")
    t = log["t"].to_numpy()
    # critically damped closed form; RK4 truncation with wn*dt = 0.05 is ~3e-9 rad (6e-8 of the step)
    assert np.max(np.abs(log["alpha"] - c * (1 - (1 + wn * t) * np.exp(-wn * t)))) < 1e-7 * c
    assert info["impulse_sep_max"] == 0.0
    # bounded acceleration: spin-up kick r*theta_dd <= r*wn^2*c plus the gravity term gamma*g*c
    acc = np.abs(np.diff(log["vx"].to_numpy())) / p["simulation"]["dt_integrator"]
    assert np.max(acc) <= 1.1 * (p["ball"]["radius"] * wn ** 2 * c + p["gamma"] * p["gravity"] * c)
    # the first-order servo instead gives an instantaneous velocity jump r*c/tau in ONE step
    jump = abs(M.full_impulse(np.zeros(7), np.zeros(2), np.array([c, 0.0]), p)[0])
    assert jump == pytest.approx(p["ball"]["radius"] * c / p["actuator"]["tau"], rel=1e-12)
    assert np.max(acc) * p["simulation"]["dt_integrator"] < 0.15 * jump


def test_contact_state_at_t0_is_checked_after_first_command_update(p):
    """Regression (found in Stage 4): the t = 0+ state was logged but not checked. A violent first
    command with the ball far out must be flagged at t = 0 (after the command's velocity jump)."""
    q = M.load_params(overrides={"contact.mu_s_provisional": 0.05})
    step = OpenLoop(lambda t, ac: [-0.26, 0.0])
    log, ctrl, info = simulate(q, step, T.stationary(), 1.0, np.array([0.06, 0, 0, 0, 0, 0, 0]), variant="full")
    assert info["failed"] and info["fail_time"] == 0.0 and info["fail_reason"] in ("slip", "contact")
    assert len(log) == 1 and len(ctrl) == 1 and log["alpha_cmd"].iat[0] == -0.26
    assert log["mu_req"].iat[0] > 0.05
