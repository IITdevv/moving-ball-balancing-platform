"""Carriage motion profiles and ball reference trajectories.

A carriage profile is a list of segments (duration, jerk, accel_override). Within each segment the
jerk is constant, and the carriage state is integrated exactly. accel_override (or None) sets the
acceleration at the start of the segment; the trapezoidal profile uses it to create its idealised
acceleration steps. Xc and Vc are always continuous. ac is continuous only for the S-curve.
"""
import numpy as np


class CarriageProfile:
    def __init__(self, segments, x0=0.0, name="custom"):
        self.name = name
        self.t0 = np.concatenate([[0.0], np.cumsum([s[0] for s in segments])])
        self.segments = segments
        X, V, A = x0, 0.0, 0.0
        self.start = []
        for T, j, a_set in segments:
            if a_set is not None:
                A = a_set
            self.start.append((X, V, A, j))
            X, V, A = (X + V * T + A * T ** 2 / 2 + j * T ** 3 / 6,
                       V + A * T + j * T ** 2 / 2,
                       A + j * T)
        self.end_state = (X, V, A)

    @property
    def duration(self):
        return self.t0[-1]

    def evaluate(self, t):
        """Return Xc, Vc, ac at time(s) t; the carriage holds its final position after the end."""
        t = np.atleast_1d(np.asarray(t, float))
        idx = np.clip(np.searchsorted(self.t0, t, side="right") - 1, 0, len(self.segments) - 1)
        Xs, Vs, As, Js = (np.array([s[i] for s in self.start])[idx] for i in range(4))
        tau = np.clip(t - self.t0[idx], 0.0, None)
        done = t >= self.duration
        if done.any() and abs(self.end_state[1]) > 1e-12:
            raise ValueError("profile evaluated past its end but does not end at rest")
        tau = np.where(done, np.array([s[0] for s in self.segments])[idx], tau)
        X = Xs + Vs * tau + As * tau ** 2 / 2 + Js * tau ** 3 / 6
        V = np.where(done, 0.0, Vs + As * tau + Js * tau ** 2 / 2)
        A = np.where(done, 0.0, As + Js * tau)
        return X, V, A

    def ac(self, t):
        return float(self.evaluate(t)[2][0])


def _trapezoid_move(d, v, a, sign):
    ta, tc = v / a, d / v - v / a
    if tc < 0:
        raise ValueError("move too short to reach v_max (triangular profile not implemented)")
    return [(ta, 0.0, sign * a), (tc, 0.0, 0.0), (ta, 0.0, -sign * a)]


def _scurve_move(d, v, a, j, sign):
    tj = a / j
    ta = v / a - tj
    d_acc = v * (v / a + a / j) / 2
    tc = (d - 2 * d_acc) / v
    if ta < 0 or tc < 0:
        raise ValueError("limits not reached; reduce a_max/j_max or lengthen the move")
    s = sign
    return [(tj, s * j, 0.0), (ta, 0.0, None), (tj, -s * j, None), (tc, 0.0, None),
            (tj, -s * j, None), (ta, 0.0, None), (tj, s * j, None)]


def out_and_back(kind, p, distance=0.40, t_wait=0.5, dwell=1.5, t_end_wait=2.0, scale=1.0):
    """Wait, move +distance, dwell, move back, wait. scale multiplies v/a/j limits (scale<=1)."""
    c = p["carriage"]
    v, a, j = c["v_max"] * scale, c["a_max"] * scale, c["j_max"] * scale
    move = _trapezoid_move if kind == "trapezoid" else _scurve_move
    args = (distance, v, a) if kind == "trapezoid" else (distance, v, a, j)
    segs = [(t_wait, 0.0, 0.0)] + move(*args, +1) + [(dwell, 0.0, 0.0)] + move(*args, -1) + [(t_end_wait, 0.0, 0.0)]
    return CarriageProfile(segs, x0=-distance / 2, name=f"{kind}_x{scale:g}")


def stationary(duration=10.0):
    return CarriageProfile([(duration, 0.0, 0.0)], x0=0.0, name="stationary")


def ref_step(t, xr=0.03, yr=-0.02, t_step=1.0):
    t = np.atleast_1d(t)
    on = (t >= t_step).astype(float)
    return np.column_stack([xr * on, yr * on])


def ref_circle(t, radius=0.04, period=4.0, t_start=1.0, t_ramp=1.0):
    """Circle about the plate centre; radius ramps in smoothly (smoothstep) so the reference is continuous."""
    t = np.atleast_1d(t)
    w = 2 * np.pi / period
    s = np.clip(t - t_start, 0.0, None)
    r = np.clip(s / t_ramp, 0.0, 1.0)
    r = radius * r * r * (3 - 2 * r)
    return np.column_stack([r * np.cos(w * s), r * np.sin(w * s)])


def ref_zero(t):
    return np.zeros((np.atleast_1d(t).size, 2))


def with_derivatives(fun, smooth, h=1e-4):
    """Return t -> [r, r_dot, r_ddot] (N x 6) by central differences; zero derivatives if not smooth (steps)."""
    def g(t):
        t = np.atleast_1d(np.asarray(t, float))
        r = fun(t)
        if not smooth:
            return np.hstack([r, np.zeros_like(r), np.zeros_like(r)])
        rp, rm = fun(t + h), fun(t - h)
        return np.hstack([r, (rp - rm) / (2 * h), (rp - 2 * r + rm) / (h * h)])
    return g


def ref_circle_derivs(t, radius=0.04, period=4.0, t_start=1.0, t_ramp=1.0):
    """Circle reference with ANALYTIC first and second derivatives -> N x 6 [r, r_dot, r_ddot] (Stage 3).

    rho(s) = R g(q), q = clip(s / t_ramp, 0, 1), g = q^2 (3 - 2q) (smoothstep), s = max(t - t_start, 0);
    p = rho [cos ws, sin ws]. Replaces central differences (h = 1e-4), whose second difference amplified
    last-bit sin/cos rounding by 1e8 and made MATLAB/Python inputs differ by ~1e-10.
    """
    t = np.atleast_1d(np.asarray(t, float))
    w = 2 * np.pi / period
    s = np.clip(t - t_start, 0.0, None)
    q = np.clip(s / t_ramp, 0.0, 1.0)
    inside = (s > 0) & (s < t_ramp)
    rho = radius * q * q * (3 - 2 * q)
    rho_d = np.where(inside, radius * 6 * q * (1 - q) / t_ramp, 0.0)
    rho_dd = np.where(inside, radius * (6 - 12 * q) / t_ramp ** 2, 0.0)
    c, sn = np.cos(w * s), np.sin(w * s)
    started = t > t_start
    wv = np.where(started, w, 0.0)
    r = np.column_stack([rho * c, rho * sn])
    rd = np.column_stack([rho_d * c - rho * wv * sn, rho_d * sn + rho * wv * c])
    rdd = np.column_stack([rho_dd * c - 2 * rho_d * wv * sn - rho * wv ** 2 * c,
                           rho_dd * sn + 2 * rho_d * wv * c - rho * wv ** 2 * sn])
    return np.hstack([r, rd, rdd])
