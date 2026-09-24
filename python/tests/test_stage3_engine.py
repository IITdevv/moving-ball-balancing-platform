"""Stage 3 simulation-engine verification: command shaping, latency, logging synchronisation,
determinism, dropouts, and closed-loop agreement with an adaptive solver (full model, impulses,
carriage-profile breakpoints handled)."""
import numpy as np
import pytest
from scipy.integrate import solve_ivp

from bbp import model as M, trajectories as T, controllers as Ct, scenarios as Sc
from bbp.simulate import simulate


@pytest.fixture(scope="module")
def p():
    return M.load_params()


class Const:
    name, design_model, ff_preview = "const", "none", 0.0

    def __init__(self, seq):
        self.seq, self.k = seq, 0

    def reset(self):
        self.k = 0

    def step(self, t, y, ref, ac):
        u = self.seq[min(self.k, len(self.seq) - 1)]
        self.k += 1
        return np.array(u, float)


def shaped_sequence(p, targets):
    s = Ct.Shaped(Const(targets), p)
    s.reset()
    return np.array([s.step(0, np.zeros(2), np.zeros(2), 0.0) for _ in targets])


def test_shaper_respects_rate_and_acceleration_limits(p):
    c, Ts = p["command_shaping"], p["sensor"]["sample_time"]
    rng = np.random.default_rng(3)
    targets = np.clip(np.cumsum(rng.normal(0, 0.05, (400, 2)), axis=0), -0.26, 0.26)
    u = np.vstack([np.zeros((1, 2)), shaped_sequence(p, targets)])
    v = np.diff(u, axis=0) / Ts
    a = np.diff(np.vstack([np.zeros((1, 2)), v]), axis=0) / Ts
    assert np.max(np.abs(v)) <= c["rate_max"] + 1e-12
    assert np.max(np.abs(a)) <= c["accel_max"] + 1e-9
    assert np.max(np.abs(u)) <= p["plate"]["tilt_limit"] + 1e-15


def test_shaper_settles_on_constant_target_without_limit_cycle(p):
    Ts, a = p["sensor"]["sample_time"], p["command_shaping"]["accel_max"]
    u = shaped_sequence(p, [[0.2, -0.1]] * 80)
    assert np.allclose(u[-20:], [0.2, -0.1], atol=1e-12)                     # settles exactly
    assert np.max(u[:, 0]) - 0.2 <= a * Ts * Ts + 1e-12                       # overshoot at most one a*Ts^2 step
    d = np.diff(u[:, 0])
    assert np.sum(np.diff(np.sign(np.round(d, 12))) < 0) <= 1                 # no oscillation


def test_shaper_tells_estimator_the_applied_command(p):
    c = Ct.make_controller("LQR-kf+SR", p)
    c.reset()
    u = c.step(0.0, np.array([0.06, 0.0]), np.zeros(2), 0.0)
    assert np.array_equal(c.inner.u_prev, u)
    assert abs(u[0]) < abs(Ct.make_controller("LQR-kf", p).step(0.0, np.array([0.06, 0.0]), np.zeros(2), 0.0)[0])


def test_factory_rejects_unknown_options(p):
    with pytest.raises(ValueError):
        Ct.make_controller("LQR-kf+XX", p)
    assert Ct.make_controller("LQR-kf+FFp+SR", p).ff_preview == pytest.approx(0.05)


@pytest.mark.parametrize("L", [0, 1, 3])
def test_latency_delays_measurements_exactly(p, L):
    log, ctrl, _ = simulate(p, Ct.make_controller("LQR-kf", p), T.stationary(), 1.0,
                            np.array([0.03, -0.02, 0, 0, 0, 0, 0]), variant="full", latency=L)
    nsub = int(round(p["sensor"]["sample_time"] / p["simulation"]["dt_integrator"]))
    x = log["x"].to_numpy()
    for k in range(len(ctrl)):
        assert ctrl["y_x"].iat[k] == x[max(k - L, 0) * nsub]


def test_logging_is_synchronised(p):
    prof = T.out_and_back("scurve", p)
    log, ctrl, _ = simulate(p, Ct.make_controller("LQR-kf+FFp", p), prof, 2.0, np.zeros(7), variant="full")
    nsub = int(round(p["sensor"]["sample_time"] / p["simulation"]["dt_integrator"]))
    idx = np.arange(len(ctrl)) * nsub
    assert np.array_equal(ctrl["t"].to_numpy(), log["t"].to_numpy()[idx])
    assert np.array_equal(ctrl["ac_meas"].to_numpy(), log["ac"].to_numpy()[idx])        # ac at the sample instant
    for j in range(nsub):                                                                # command held (ZOH)
        assert np.array_equal(log["alpha_cmd"].to_numpy()[idx[:-1] + j], ctrl["alpha_cmd"].to_numpy()[:-1])
    X, V, A = prof.evaluate(log["t"].to_numpy())
    assert np.array_equal(log["Xc"].to_numpy(), X) and np.array_equal(log["ac"].to_numpy(), A)


def test_dropped_frames_appear_as_nan_measurements(p):
    S = Sc.load()
    case = {c["id"]: c for c in S["cases"]}["S5b"]
    N = int(round(case["T"] / p["sensor"]["sample_time"]))
    drop = Sc.drop_mask(case, N)
    _, ctrl, _ = simulate(p, Ct.make_controller("LQR-kf", p), T.stationary(), case["T"], Sc.z0(case),
                          noise=Sc.noise(S, p, N), drop=drop, variant="full")
    assert np.array_equal(np.isnan(ctrl["y_x"].to_numpy()), drop[: len(ctrl)])


def test_simulation_is_deterministic(p):
    S = Sc.load()
    nz = Sc.noise(S, p, 150)
    run = lambda: simulate(p, Ct.make_controller("LQR-kf+FFp+SR", p), T.out_and_back("scurve", p), 3.0,
                           np.zeros(7), noise=nz, variant="full")[0]
    assert run().equals(run())


@pytest.mark.parametrize("variant", ["full", "full2"])
def test_closed_loop_engine_matches_adaptive_solver(p, variant):
    """Replay the engine's own sampled commands through DOP853 (rtol 1e-12) between samples, applying the
    first-order-servo impulses at updates and stopping at every carriage-profile breakpoint."""
    S = Sc.load()
    prof = T.out_and_back("scurve", p)
    Tend, Ts = 1.5, p["sensor"]["sample_time"]
    N = int(round(Tend / Ts))
    log, ctrl, _ = simulate(p, Ct.make_controller("LQR-kf+FFp", p), prof, Tend, np.zeros(9 if variant == "full2" else 7),
                            noise=Sc.noise(S, p, N), variant=variant, stop_on_failure=False)
    f = M.f_servo2_full if variant == "full2" else M.f_servo_full
    z = np.zeros(9 if variant == "full2" else 7)
    cmd_old = np.zeros(2)
    nsub = int(round(Ts / p["simulation"]["dt_integrator"]))
    worst = 0.0
    for k in range(N):
        cmd = ctrl[["alpha_cmd", "beta_cmd"]].to_numpy()[k]
        if variant == "full":
            j = M.full_impulse(z, cmd_old, cmd, p)
            z[2:4] += j[:2]
            z[6] += j[2]
        cmd_old = cmd
        a, b = k * Ts, (k + 1) * Ts
        edges = [a] + [t for t in prof.t0 if a < t < b] + [b]
        for e0, e1 in zip(edges[:-1], edges[1:]):
            z = solve_ivp(lambda t, zz: f(zz, cmd, prof.ac(t), p), (e0, e1), z, method="DOP853",
                          rtol=1e-12, atol=1e-14).y[:, -1]
        zl = log.iloc[(k + 1) * nsub][["x", "y", "vx", "vy", "alpha", "beta"]].to_numpy(float)
        worst = max(worst, np.max(np.abs(zl - z[[0, 1, 2, 3, 4, 5]])))
    assert worst < 1e-8


def test_brake_speed_is_exact_discrete_stopping_distance(p):
    dv, Ts = p["command_shaping"]["accel_max"] * p["sensor"]["sample_time"], p["sensor"]["sample_time"]
    for d in np.linspace(0, 0.3, 301):
        v = Ct.Shaped.brake_speed(d, dv, Ts)
        travel, s = 0.0, v
        while s > 0:
            travel += s * Ts
            s -= dv
        assert travel == pytest.approx(d, abs=1e-12)            # stops exactly within d


def test_circle_reference_analytic_derivatives():
    """Analytic derivatives agree with central differences (h=1e-5) away from the ramp kinks; position
    equals the original ref_circle exactly."""
    t = np.linspace(0, 10, 4001)
    R = T.ref_circle_derivs(t, 0.04, 4.0, 1.0, 1.0)
    assert np.array_equal(R[:, :2], T.ref_circle(t, 0.04, 4.0, 1.0, 1.0))
    fd = T.with_derivatives(lambda tt: T.ref_circle(tt, 0.04, 4.0, 1.0, 1.0), smooth=True, h=1e-5)(t)
    away = (np.abs(t - 1.0) > 1e-3) & (np.abs(t - 2.0) > 1e-3)
    assert np.max(np.abs(R[away, 2:4] - fd[away, 2:4])) < 1e-8
    assert np.max(np.abs(R[away, 4:6] - fd[away, 4:6])) < 1e-3
