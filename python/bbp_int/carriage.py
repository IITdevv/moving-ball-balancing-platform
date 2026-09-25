"""Carriage subsystem: the carriage acceleration becomes a commanded input.

Signals kept distinct:
  ac_cmd   what the controller asks for (held over a control period),
  ac       what the carriage actually does (fed to the frozen ball plant),
  ac_meas  what the controller sees (actual value, optionally with gain error / bias / noise),
  X_c, V_c carriage position and velocity (the encoder measures X_c).

Every model integrates its own states exactly over a control period and returns the actual
acceleration on the engine's half-step grid, so the ball RK4 sees exactly what the frozen engine
would see for the same acceleration history.
"""
import numpy as np


class PlannedCarriage:
    """Level 0 with a planned profile: the drive tracks the planned acceleration exactly.
    The controller's carriage command is ignored. Reproduces the frozen sim-v1.0 carriage."""
    commanded = False

    def __init__(self, profile, ac_gain=1.0):
        self.profile, self.ac_gain = profile, ac_gain

    def reset(self, X0=None):
        self.t = 0.0

    def state(self, t):
        X, V, A = self.profile.evaluate(t)
        return float(X[0]), float(V[0]), float(A[0])

    def advance(self, h0, n_half, dt_half, ac_cmd=None):
        """Actual (Xc, Vc, ac) at half-grid indices h0..h0+n_half (t = h * dt_half, as in the frozen engine)."""
        return self.profile.evaluate(np.arange(h0, h0 + n_half + 1) * dt_half)

    def measured_ac(self, t):
        return self.ac_gain * self.state(t)[2]

    def planned_ac(self, t):
        return self.ac_gain * self.profile.evaluate(t)[2][0]


class AccelCarriage:
    """Acceleration-commanded carriage. The command is held (ZOH) over a control period.

    level 0: ac = ac_cmd (ideal acceleration control)
    level 1: tau_c * d(ac)/dt = ac_cmd - ac (first-order drive response), solved in closed form.

    Command limiting (|ac_cmd| <= a_max, jerk of the command sequence <= j_max * Ts, and a velocity
    guard) is the caller's job (see `limit_command`); this class models the physical response and
    reports violations of the hard travel limit.
    """
    commanded = True

    def __init__(self, level=0, tau_c=0.05, X0=0.0, V0=0.0, a0=0.0):
        assert level in (0, 1)
        self.level, self.tau_c = level, tau_c
        self.init = (X0, V0, a0)

    def reset(self, X0=None):
        X, V, A = self.init
        self.X, self.V, self.A = (X if X0 is None else X0), V, A

    def state(self, t=None):
        return self.X, self.V, self.A

    def advance(self, h0, n_half, dt_half, ac_cmd):
        s = np.arange(n_half + 1) * dt_half
        X0, V0, A0 = self.X, self.V, self.A
        u = float(ac_cmd)
        if self.level == 0:
            A = np.full_like(s, u)
            A[0] = u                       # ZOH: the new command acts from t0 on
            V = V0 + u * s
            X = X0 + V0 * s + u * s ** 2 / 2
        else:
            tc = self.tau_c
            e = np.exp(-s / tc)
            d = A0 - u
            A = u + d * e
            V = V0 + u * s + d * tc * (1 - e)
            X = X0 + V0 * s + u * s ** 2 / 2 + d * tc * (s - tc * (1 - e))
        self.X, self.V, self.A = float(X[-1]), float(V[-1]), float(A[-1])
        return X, V, A

    def measured_ac(self, t=None):
        return self.A


def _extremes_after(a, Xc, Vc, a_max, dj, Ts, direction):
    """Apply `a` for one period, then brake in `direction` (+1: limit forward motion) as hard as the
    discrete jerk limit allows. Returns (peak velocity, peak position) along `direction`."""
    def step(X, V, A):
        """Advance one period at constant A; also return the in-period position peak along direction."""
        X1, V1 = X + V * Ts + A * Ts ** 2 / 2, V + A * Ts
        pk = max(direction * X, direction * X1)
        if V * V1 < 0:                                   # velocity crosses zero inside the period
            ts = -V / A
            pk = max(pk, direction * (X + V * ts + A * ts ** 2 / 2))
        return X1, V1, pk

    X, V, x_pk = step(Xc, Vc, a)
    v_pk = max(direction * Vc, direction * V)
    A = a
    for _ in range(1000):
        if direction * V <= 0 and direction * A <= 0:
            break
        A = max(direction * A - dj, -a_max) * direction
        X, V, pk = step(X, V, A)
        v_pk, x_pk = max(v_pk, direction * V), max(x_pk, pk)
    return v_pk, x_pk


def limit_command(ac_cmd, ac_prev_cmd, Vc, Xc, p, Ts):
    """Carriage limits on a raw acceleration command (held for one period Ts).

    The jerk limit |a - a_prev| <= j_max Ts and |a| <= a_max are never violated. Within that interval
    the command closest to the request is chosen such that, even if the carriage brakes as hard as the
    jerk limit allows from the next period on, its speed stays within v_max and its position within
    the soft travel limit (look-ahead in the same discrete steps the drive executes)."""
    c = p["carriage"]
    a_max, v_max = c["a_max"], c["v_max"]
    dj = c["j_max"] * Ts
    travel = p["hardware"]["stops"]["carriage_soft_limit"]
    lo, hi = max(-a_max, ac_prev_cmd - dj), min(a_max, ac_prev_cmd + dj)
    a = float(np.clip(ac_cmd, lo, hi))

    def ok(a_, d):
        v_pk, x_pk = _extremes_after(a_, Xc, Vc, a_max, dj, Ts, d)
        return v_pk <= v_max + 1e-12 and x_pk <= travel + 1e-12

    for d, bound in ((+1, lo), (-1, hi)):            # forward limits push a down; backward limits push it up
        if not ok(a, d):
            if not ok(bound, d):
                a = bound
                continue
            good, bad = bound, a
            for _ in range(40):
                mid = 0.5 * (good + bad)
                good, bad = (mid, bad) if ok(mid, d) else (good, mid)
            a = good
    return float(a)


class CorrectedPlannedCarriage:
    """E1: the drive follows a planned profile plus a commanded CORRECTION acceleration d (ZOH per
    control period): a(t) = a_plan(t) + d. Position and velocity are integrated exactly (plan evaluated
    analytically, correction integrated in closed form). With d = 0 it reproduces PlannedCarriage."""
    commanded = True

    def __init__(self, profile):
        self.profile = profile

    def reset(self, X0=None):
        X, V, A = self.profile.evaluate(0.0)
        self.Xd = self.Vd = self.d = 0.0
        self.X, self.V, self.A = float(X[0]), float(V[0]), float(A[0])

    def state(self, t=None):
        return self.X, self.V, self.A

    def measured_ac(self, t=None):
        return self.A

    def planned_ac(self, t):
        return float(self.profile.evaluate(t)[2][0])

    def plan(self, t):
        X, V, A = self.profile.evaluate(t)
        return float(X[0]), float(V[0]), float(A[0])

    def advance(self, h0, n_half, dt_half, d):
        d = 0.0 if d is None else float(d)
        t = np.arange(h0, h0 + n_half + 1) * dt_half
        s = t - t[0]
        Xp, Vp, Ap = self.profile.evaluate(t)
        Xd = self.Xd + self.Vd * s + d * s ** 2 / 2
        Vd = self.Vd + d * s
        X, V, A = Xp + Xd, Vp + Vd, Ap + d
        self.Xd, self.Vd, self.d = float(Xd[-1]), float(Vd[-1]), d
        self.X, self.V, self.A = float(X[-1]), float(V[-1]), float(A[-1])
        return X, V, A


def limit_correction(d, d_prev, Xd, Vd, t, profile, p, Ts, d_max=0.5, xd_max=0.015):
    """Limits on the correction d added to a planned profile (E1): |d| <= d_max, |d - d_prev| <= j_max Ts,
    total |a_plan + d| <= a_max over the next period, total |V| <= v_max at its end, and the correction
    displacement guard |Xd| <= xd_max (braking assumed at half of d_max, because the planned profile may
    leave little acceleration headroom). The total-acceleration bound is applied last, so the guard is
    conservative rather than exact; the plan (+-0.20 m) plus 15 mm stays inside the +-0.22 m soft limit."""
    c = p["carriage"]
    dj = c["j_max"] * Ts
    d = float(np.clip(d, -d_max, d_max))
    d = float(np.clip(d, d_prev - dj, d_prev + dj))
    Vd1 = Vd + d * Ts
    Xd1 = Xd + Vd * Ts + d * Ts ** 2 / 2
    if Vd1 != 0 and abs(Xd1) + Vd1 ** 2 / (2 * 0.5 * d_max) + abs(Vd1) * d_max / (2 * c["j_max"]) > xd_max \
            and np.sign(Vd1) == np.sign(Xd1 if Xd1 != 0 else Vd1):
        d = float(np.clip(-np.sign(Vd1) * d_max, d_prev - dj, d_prev + dj))
    s = np.linspace(0, Ts, 41)
    _, Vp, Ap = profile.evaluate(t + s)
    # total speed |Vp(s) + Vd + d s| <= v_max at every sample of the period
    for sj, vj in zip(s[1:], Vp[1:]):
        if vj + Vd + d * sj > c["v_max"]:
            d = (c["v_max"] - vj - Vd) / sj
        if vj + Vd + d * sj < -c["v_max"]:
            d = (-c["v_max"] - vj - Vd) / sj
    d = float(np.clip(d, -c["a_max"] - Ap.min(), c["a_max"] - Ap.max()))      # total acceleration bound, last
    return d
