"""Discrete controllers and estimators (mirror of matlab/controllers/*.m and matlab/estimators/*.m).

All controllers run at Ts = sensor.sample_time, use the DESIGN parameters passed at construction
(which may differ from the truth plant), and share this interface:
    reset();  cmd = step(t, y_meas, ref, ac_meas);  attribute xhat (logged estimate [x, y, vx, vy]).
Sign convention: +alpha accelerates the ball towards +x (docs/model_derivation.md section 2).
"""
import numpy as np
from scipy.linalg import solve_discrete_are

from . import model as M


def pid_gains(p):
    """Analytic pole placement on k/s^2: s^3 + k Kd s^2 + k Kp s + k Ki = (s + p)(s^2 + 2 zeta wn s + wn^2)."""
    c, k = p["pid"], p["k"]
    wn, z = c["wn"], c["zeta"]
    pp = c["p_factor"] * wn
    return dict(Kp=(wn ** 2 + 2 * z * wn * pp) / k, Ki=pp * wn ** 2 / k, Kd=(2 * z * wn + pp) / k)


def dlqr(Ad, Bd, Q, R):
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    return K, P


def lqr_design(p, integral=False):
    """Bryson-rule discrete LQR (or LQI) on the ideal 4-state model discretised at Ts."""
    Ts = p["sensor"]["sample_time"]
    A, B, C, _, E = M.linear_model(p)
    Ad, Bd, Ed = M.c2d(A, B, E, Ts)
    c = p["lqr"]
    Q = np.diag([1 / c["x_max"] ** 2] * 2 + [1 / c["v_max"] ** 2] * 2)
    R = np.diag([1 / c["u_max"] ** 2] * 2)
    if integral:
        Aa = np.block([[Ad, np.zeros((4, 2))], [Ts * C, np.eye(2)]])
        Ba = np.vstack([Bd, np.zeros((2, 2))])
        Qa = np.block([[Q, np.zeros((4, 2))], [np.zeros((2, 4)), np.eye(2) / p["lqi"]["xi_max"] ** 2]])
        K, P = dlqr(Aa, Ba, Qa, R)
        return dict(K=K, P=P, Ad=Aa, Bd=Ba, Q=Qa, R=R, eig=np.linalg.eigvals(Aa - Ba @ K))
    K, P = dlqr(Ad, Bd, Q, R)
    return dict(K=K, P=P, Ad=Ad, Bd=Bd, Q=Q, R=R, eig=np.linalg.eigvals(Ad - Bd @ K))


def kalman_design(p):
    """Steady-state current-estimator Kalman gain for the ideal 4-state model.

    Discrete white-noise-acceleration (DWNA) model: an acceleration that is constant over each sample
    with std sigma_a, so Q_proc = sigma_a^2 G G^T, G = [Ts^2/2 I; Ts I]. (The continuous white-noise
    model with PSD q would instead give q [[Ts^3/3, Ts^2/2], [Ts^2/2, Ts]] per axis.) R_meas = sigma_y^2 I.
    Returns the a-priori covariance P (from the filtering DARE) and the gain Mk = P C^T (C P C^T + R)^-1.
    """
    Ts = p["sensor"]["sample_time"]
    A, B, C, _, E = M.linear_model(p)
    Ad, Bd, Ed = M.c2d(A, B, E, Ts)
    G = np.vstack([Ts ** 2 / 2 * np.eye(2), Ts * np.eye(2)])
    Qp = p["kalman"]["accel_noise_std"] ** 2 * G @ G.T
    Rm = p["sensor"]["position_noise_std"] ** 2 * np.eye(2)
    P = solve_discrete_are(Ad.T, C.T, Qp, Rm)
    Mk = P @ C.T @ np.linalg.inv(C @ P @ C.T + Rm)
    return dict(Mk=Mk, P=P, Q_proc=Qp, R_meas=Rm, Ad=Ad, Bd=Bd, Ed=Ed, C=C,
                eig=np.linalg.eigvals(Ad - Ad @ Mk @ C))


def lqr_servo_design(p):
    """G7 mitigation: LQR on the 6-state servo-augmented model (tilt states unweighted, same Q/R otherwise)."""
    Ts = p["sensor"]["sample_time"]
    A6, B6, C6, _, E6 = M.linear_servo_model(p)
    Ad, Bd, Ed = M.c2d(A6, B6, E6, Ts)
    c = p["lqr"]
    Q = np.diag([1 / c["x_max"] ** 2] * 2 + [1 / c["v_max"] ** 2] * 2 + [0.0, 0.0])
    R = np.diag([1 / c["u_max"] ** 2] * 2)
    K, P = dlqr(Ad, Bd, Q, R)
    return dict(K=K, P=P, Ad=Ad, Bd=Bd, Q=Q, R=R, eig=np.linalg.eigvals(Ad - Bd @ K))


def kalman_servo_design(p):
    """6-state steady-state Kalman filter (servo states driven by the known command; same noise model)."""
    Ts = p["sensor"]["sample_time"]
    A6, B6, C6, _, E6 = M.linear_servo_model(p)
    Ad, Bd, Ed = M.c2d(A6, B6, E6, Ts)
    G = np.vstack([Ts ** 2 / 2 * np.eye(2), Ts * np.eye(2), np.zeros((2, 2))])
    Qp = p["kalman"]["accel_noise_std"] ** 2 * G @ G.T
    Rm = p["sensor"]["position_noise_std"] ** 2 * np.eye(2)
    P = solve_discrete_are(Ad.T, C6.T, Qp, Rm)
    Mk = P @ C6.T @ np.linalg.inv(C6 @ P @ C6.T + Rm)
    return dict(Mk=Mk, P=P, Q_proc=Qp, R_meas=Rm, Ad=Ad, Bd=Bd, Ed=Ed, C=C6,
                eig=np.linalg.eigvals(Ad - Ad @ Mk @ C6))


class DiffVelocity:
    """Velocity from a first-order-filtered backward difference of the measured position."""
    name = "diff"

    def __init__(self, p):
        self.Ts = p["sensor"]["sample_time"]
        tf = p["pid"]["deriv_filter_tau"]
        self.a = tf / (tf + self.Ts)
        self.reset()

    def reset(self):
        self.y_prev, self.v, self.missed = None, np.zeros(2), 0

    def update(self, y, u_prev, ac_prev):
        """Dropped frame (NaN): hold the last valid position and velocity; the next difference spans the gap."""
        if np.isnan(y).any():
            self.missed += 1
            if self.y_prev is None:
                return np.full(4, np.nan)
            return np.concatenate([self.y_prev, self.v])
        if self.y_prev is None:
            self.v = np.zeros(2)
        else:
            self.v = self.a * self.v + (1 - self.a) * (y - self.y_prev) / (self.Ts * (self.missed + 1))
        self.missed = 0
        self.y_prev = np.array(y, float)
        return np.concatenate([y, self.v])


class KalmanEstimator:
    """Steady-state Kalman filter (predict with the applied command and measured ac, then correct)."""
    name = "kf"

    def __init__(self, p, servo=False):
        d = kalman_servo_design(p) if servo else kalman_design(p)
        self.n = d["Ad"].shape[0]
        self.Ad, self.Bd, self.Ed, self.C, self.Mk = d["Ad"], d["Bd"], d["Ed"], d["C"], d["Mk"]
        self.reset()

    def reset(self):
        self.x = None

    def update(self, y, u_prev, ac_prev):
        """Dropped frame (NaN): prediction only, no correction."""
        if self.x is None:
            if np.isnan(y).any():
                return np.full(4, np.nan)
            self.x = np.concatenate([y, np.zeros(self.n - 2)])
        else:
            xm = self.Ad @ self.x + self.Bd @ u_prev + self.Ed[:, 0] * ac_prev
            self.x = xm if np.isnan(y).any() else xm + self.Mk @ (y - self.C @ xm)
        return self.x.copy()


def _split_ref(ref, p):
    """ref = [r(2)] or [r, r_dot, r_ddot] (6). Returns (r, r_dot, u_ref = r_ddot / k)."""
    ref = np.asarray(ref, float)
    if ref.size == 2:
        return ref, np.zeros(2), np.zeros(2)
    return ref[:2], ref[2:4], ref[4:6] / p["k"]


def _split_ac(ac):
    """ac = scalar (measured now) or [ac_now, ac_for_feedforward] (preview of the planned profile)."""
    a = np.atleast_1d(np.asarray(ac, float))
    return (a[0], a[0]) if a.size == 1 else (a[0], a[1])


def _ff(p, ff, ac_ff):
    """Quasi-static carriage feedforward alpha_ff = atan(ac/g)."""
    return np.array([np.arctan(ac_ff / p["gravity"]), 0.0]) if ff else np.zeros(2)


def ff_preview_time(p, mode):
    """Preview for planned carriage motion: servo lag + half a ZOH sample (0 = no preview)."""
    return p["actuator"]["tau"] + p["sensor"]["sample_time"] / 2 if mode == "preview" else 0.0


def _integrate_mask(u_unsat, lim, e):
    """Conditional integration: freeze an axis whose command is saturated and whose error would deepen it."""
    return ~(((u_unsat > lim) & (e < 0)) | ((u_unsat < -lim) & (e > 0)))


class PID:
    """Per-axis PID: u = -(Kp e + Ki int(e) + Kd (v_f - r_dot)) + r_ddot/k + u_ff, e = y - r; derivative on filtered measurement."""
    design_model = "ideal 4-state (per-axis k/s^2), analytic pole placement"

    def __init__(self, p, ff=False):
        self.p, self.ff = p, bool(ff)
        self.ff_preview = ff_preview_time(p, ff)
        self.g = pid_gains(p)
        self.lim, self.Ts = p["plate"]["tilt_limit"], p["sensor"]["sample_time"]
        self.vel = DiffVelocity(p)
        self.name = "PID" + {False: "", True: "+FF", "preview": "+FFp"}[ff]
        self.reset()

    def reset(self):
        self.vel.reset()
        self.I = np.zeros(2)
        self.xhat = np.full(4, np.nan)

    def step(self, t, y, ref, ac):
        y = np.asarray(y, float)
        r, rd, u_ref = _split_ref(ref, self.p)
        self.xhat = self.vel.update(y, None, None)
        e = self.xhat[:2] - r          # == y - r for a valid frame
        g = self.g
        _, ac_ff = _split_ac(ac)
        u_unsat = -(g["Kp"] * e + g["Ki"] * self.I + g["Kd"] * (self.xhat[2:] - rd)) + u_ref + _ff(self.p, self.ff, ac_ff)
        u = np.clip(u_unsat, -self.lim, self.lim)
        self.I = self.I + self.Ts * e * _integrate_mask(u_unsat, self.lim, e)
        return u


class LQR:
    """u = -K (xhat - [r; r_dot]) [- Ki xi] + r_ddot/k + u_ff with a selectable velocity/state estimator."""

    def __init__(self, p, estimator="diff", integral=False, ff=False, servo=False):
        self.p, self.ff, self.integral, self.servo = p, bool(ff), integral, servo
        self.ff_preview = ff_preview_time(p, ff)
        self.d = lqr_servo_design(p) if servo else lqr_design(p, integral)
        self.K = self.d["K"]
        self.lim, self.Ts = p["plate"]["tilt_limit"], p["sensor"]["sample_time"]
        self.est = DiffVelocity(p) if estimator == "diff" else KalmanEstimator(p, servo=servo)
        self.name = ("LQRs" if servo else "LQI" if integral else "LQR") + f"[{self.est.name}]" + {False: "", True: "+FF", "preview": "+FFp"}[ff]
        self.design_model = ("servo-augmented 6-state (G7 mitigation)" if servo else "ideal 4-state") + \
            ", ZOH-discretised, Bryson-weighted DARE" + (" + position integrators" if integral else "")
        self.reset()

    def reset(self):
        self.est.reset()
        self.xi = np.zeros(2)
        self.u_prev, self.ac_prev = np.zeros(2), 0.0
        self.xhat = np.full(4, np.nan)

    def step(self, t, y, ref, ac):
        y = np.asarray(y, float)
        r, rd, u_ref = _split_ref(ref, self.p)
        ac, ac_ff = _split_ac(ac)
        xh = self.est.update(y, self.u_prev, self.ac_prev)
        self.xhat = xh[:4]
        if self.servo:
            # tilt-state reference = the open-loop tilt that the reference and feedforward require
            u0 = u_ref + _ff(self.p, self.ff, ac_ff)
            u_unsat = u0 - self.K @ (xh - np.concatenate([r, rd, u0]))
            u = np.clip(u_unsat, -self.lim, self.lim)
            self.u_prev, self.ac_prev = u, ac
            return u
        err = self.xhat - np.concatenate([r, rd])
        if self.integral:
            u_unsat = -(self.K[:, :4] @ err + self.K[:, 4:] @ self.xi)
        else:
            u_unsat = -(self.K @ err)
        u_unsat = u_unsat + u_ref + _ff(self.p, self.ff, ac_ff)
        u = np.clip(u_unsat, -self.lim, self.lim)
        if self.integral:
            e = (y if not np.isnan(y).any() else self.xhat[:2]) - r
            self.xi = self.xi + self.Ts * e * _integrate_mask(u_unsat, self.lim, e)
        self.u_prev, self.ac_prev = u, ac
        return u


class Shaped:
    """'+SR' option: slew/acceleration-limited command shaping around any controller (Stage 3).

    The shaped command u moves toward the inner controller's output with |du/dt| <= rate_max and
    |d2u/dt2| <= accel_max. Braking uses the exact DISCRETE stopping distance: a speed v (between
    m*a*Ts and (m+1)*a*Ts) decelerated by a*Ts per step travels Ts*[(m+1)v - a*Ts*m(m+1)/2] before
    stopping; inverting it gives the largest admissible speed for a distance d (brake_speed). It is
    applied to the error AND to the distance to the mechanical tilt stop, so the command never needs an
    unbraked stop. (The continuous sqrt(2 a d) rule limit-cycles and overshoots in discrete time.)
    The inner controller's estimator is told the SHAPED (actually applied) command.
    """

    def __init__(self, inner, p):
        c = p["command_shaping"]
        self.inner, self.rate_max, self.accel_max = inner, c["rate_max"], c["accel_max"]
        self.Ts, self.lim = p["sensor"]["sample_time"], p["plate"]["tilt_limit"]
        self.name = inner.name + "+SR"
        self.design_model = inner.design_model + "; command shaping (rate/accel limited)"
        self.ff_preview = getattr(inner, "ff_preview", 0.0)
        self.reset()

    @property
    def xhat(self):
        return self.inner.xhat

    def reset(self):
        self.inner.reset()
        self.u, self.v = np.zeros(2), np.zeros(2)

    @staticmethod
    def brake_speed(d, dv, Ts):
        """Largest speed that can be stopped within distance d >= 0 with per-step speed decrements dv."""
        d = max(d, 0.0)
        m = 0
        while True:
            v = (d / Ts + dv * m * (m + 1) / 2) / (m + 1)
            if v < (m + 1) * dv:
                return v
            m += 1

    def step(self, t, y, ref, ac):
        u_des = np.clip(self.inner.step(t, y, ref, ac), -self.lim, self.lim)
        e = u_des - self.u
        dv = self.accel_max * self.Ts
        vb = lambda dist: np.array([self.brake_speed(d_, dv, self.Ts) for d_ in np.atleast_1d(dist)])
        v_target = np.sign(e) * np.minimum(vb(np.abs(e)), self.rate_max)
        # the mechanical tilt stop is a braking constraint too: never need an unbraked stop at +-lim
        v_target = np.clip(v_target, -vb(self.u + self.lim), vb(self.lim - self.u))
        self.v = self.v + np.clip(v_target - self.v, -dv, dv)
        self.u = np.clip(self.u + self.v * self.Ts, -self.lim, self.lim)
        if hasattr(self.inner, "u_prev"):
            self.inner.u_prev = self.u.copy()      # estimator predicts with the applied command
        return self.u.copy()


def make_controller(cid, p):
    """Factory from '+'-separated ids: base 'PID' | 'LQR-diff' | 'LQR-kf' | 'LQI-diff' | 'LQI-kf' | 'LQRs-kf'
    with options FF (feedforward), FFp (preview feedforward), SR (command shaping), e.g. 'LQR-kf+FFp+SR'."""
    base, *opts = cid.split("+")
    unknown = set(opts) - {"FF", "FFp", "SR"}
    if unknown:
        raise ValueError(f"unknown controller option(s) {unknown} in {cid}")
    ff = "preview" if "FFp" in opts else ("FF" in opts)
    if base == "PID":
        c = PID(p, ff=ff)
    else:
        kind, est = base.split("-")
        c = LQR(p, estimator=est, integral=(kind == "LQI"), ff=ff, servo=(kind == "LQRs"))
    return Shaped(c, p) if "SR" in opts else c
