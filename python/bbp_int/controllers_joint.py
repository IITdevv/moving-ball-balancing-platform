"""Coordinated carriage-tray controllers (research extension). The frozen bbp controllers and their
Kalman estimator are reused unchanged; these classes only add the carriage command and, for the joint
design, replace the x-axis tilt command.

Every controller returns (tilt_cmd[2], ac_cmd) with ac_cmd already passed through the carriage limiter,
and tells the frozen estimator the tilt command and carriage acceleration actually applied (the same
mechanism the Shaped wrapper uses for the tilt).

Hierarchical (architecture B): frozen tray controller WITHOUT carriage feedforward (feedforward would
cancel exactly the carriage effect the planner wants to use) + a rule-based carriage planner:
  - chase: if the tilt-only stopping distance of the estimated ball would carry it past a position
    budget, accelerate the carriage with the ball (relative deceleration -gamma a_c);
  - home: otherwise return the carriage to X_ref with a gentle critically damped law.
Joint LQR (architecture A): discrete LQR on the x-chain [x, vx, Xc - Xref, Vc] with inputs
(alpha, a_c) (ideal-angle design, like LQR-kf); the y-axis uses the frozen controller's command.
"""
import numpy as np

from bbp import controllers as Ct
from bbp.controllers import dlqr

from .carriage import limit_command


def _core(ctrl):
    """The frozen LQR object that owns the estimator (unwrap Shaped)."""
    return ctrl.inner if hasattr(ctrl, "inner") else ctrl


class Hierarchical:
    def __init__(self, p, inner="LQR-kf", budget=0.07, home_wn=2.0, X_ref=0.0):
        if "FF" in inner:
            raise ValueError("carriage feedforward would cancel the planner's carriage action")
        self.p, self.inner = p, Ct.make_controller(inner, p)
        self.budget, self.wn, self.X_ref = budget, home_wn, X_ref
        self.a_tilt = p["gamma"] * p["gravity"] * np.sin(p["plate"]["tilt_limit"])
        self.Ts = p["sensor"]["sample_time"]
        self.name = f"H[{inner}]"
        self.ff_preview = 0.0
        self.reset()

    @property
    def xhat(self):
        return self.inner.xhat

    def reset(self):
        self.inner.reset()
        self.ac_prev_cmd = 0.0
        self.mode = "home"

    def step(self, tk, y, ref, ac_in, car):
        tilt = self.inner.step(tk, y, ref, ac_in)
        xh = self.inner.xhat
        X, V = car["X"], car["V"]
        a_home = -self.wn ** 2 * (X - self.X_ref) - 2 * self.wn * V
        a_des = a_home
        self.mode = "home"
        if np.all(np.isfinite(xh)):
            x, v = xh[0], xh[2]
            x_ext = x + np.sign(v) * v * v / (2 * self.a_tilt)
            if abs(x_ext) > self.budget and np.sign(x_ext) == np.sign(v):
                a_des = np.sign(v) * self.p["carriage"]["a_max"]
                self.mode = "chase"
        a = limit_command(a_des, self.ac_prev_cmd, V, X, self.p, self.Ts)
        self.ac_prev_cmd = a
        _core(self.inner).ac_prev = a            # the estimator predicts with the applied carriage acceleration
        return tilt, a


def joint_design(p, X_max=0.15, Vc_max=0.5, a_max=None):
    """Discrete LQR for the x-chain [x, vx, Xc, Vc] with inputs [alpha, a_c] (Bryson weights; the ball
    weights and the tilt weight are those of the frozen LQR design)."""
    Ts, g, gam = p["sensor"]["sample_time"], p["gravity"], p["gamma"]
    c = p["lqr"]
    a_max = p["carriage"]["a_max"] if a_max is None else a_max
    A = np.zeros((4, 4))
    A[0, 1] = A[2, 3] = 1.0
    B = np.array([[0.0, 0.0], [gam * g, -gam], [0.0, 0.0], [0.0, 1.0]])
    # exact ZOH discretization (A is nilpotent: A^2 = 0)
    Ad = np.eye(4) + A * Ts
    Bd = B * Ts + A @ B * Ts ** 2 / 2
    Q = np.diag([1 / c["x_max"] ** 2, 1 / c["v_max"] ** 2, 1 / X_max ** 2, 1 / Vc_max ** 2])
    R = np.diag([1 / c["u_max"] ** 2, 1 / a_max ** 2])
    K, P = dlqr(Ad, Bd, Q, R)
    return dict(K=K, P=P, Ad=Ad, Bd=Bd, Q=Q, R=R, eig=np.linalg.eigvals(Ad - Bd @ K))


class JointLQR:
    def __init__(self, p, shaped=False, X_ref=0.0, **weights):
        self.p = p
        self.inner = Ct.make_controller("LQR-kf" + ("+SR" if shaped else ""), p)
        self.d = joint_design(p, **weights)
        self.K = self.d["K"]
        self.X_ref, self.shaped = X_ref, shaped
        self.lim, self.Ts = p["plate"]["tilt_limit"], p["sensor"]["sample_time"]
        self.name = "J[LQR-kf" + ("+SR" if shaped else "") + "]"
        self.ff_preview = 0.0
        self.reset()

    @property
    def xhat(self):
        return self.inner.xhat

    def reset(self):
        self.inner.reset()
        self.ac_prev_cmd = 0.0
        self.sr_u, self.sr_v = 0.0, 0.0

    def _shape_x(self, u_des):
        """Same rate/acceleration shaping as the frozen Shaped wrapper, for the x tilt only."""
        c = self.p["command_shaping"]
        dv = c["accel_max"] * self.Ts
        bs = Ct.Shaped.brake_speed
        e = u_des - self.sr_u
        v_t = np.sign(e) * min(bs(abs(e), dv, self.Ts), c["rate_max"])
        v_t = float(np.clip(v_t, -bs(self.sr_u + self.lim, dv, self.Ts), bs(self.lim - self.sr_u, dv, self.Ts)))
        self.sr_v += float(np.clip(v_t - self.sr_v, -dv, dv))
        self.sr_u = float(np.clip(self.sr_u + self.sr_v * self.Ts, -self.lim, self.lim))
        return self.sr_u

    def step(self, tk, y, ref, ac_in, car):
        tilt = np.array(self.inner.step(tk, y, ref, ac_in), float)     # y command and estimator update
        xh = self.inner.xhat
        X, V = car["X"], car["V"]
        if np.all(np.isfinite(xh)):
            u = -self.K @ np.array([xh[0] - ref[0], xh[2], X - self.X_ref, V])
        else:
            u = np.array([0.0, -2.0 ** 2 * (X - self.X_ref) - 4.0 * V])
        alpha = float(np.clip(u[0], -self.lim, self.lim))
        if self.shaped:
            alpha = self._shape_x(alpha)
        tilt[0] = alpha
        a = limit_command(u[1], self.ac_prev_cmd, V, X, self.p, self.Ts)
        self.ac_prev_cmd = a
        core = _core(self.inner)
        core.u_prev = tilt.copy()                   # estimator predicts with the applied commands
        core.ac_prev = a
        if hasattr(self.inner, "u"):                # keep the frozen shaper's x state equal to the applied command
            self.inner.u[0], self.inner.v[0] = tilt[0], self.sr_v
        return tilt, a


class JointTrack:
    """E1 joint transport controller: the carriage follows a planned profile plus an LQR correction;
    the tray uses preview feedforward of the planned acceleration plus the same joint LQR (original E2
    weights, not retuned) on [x, vx, Xc - Xplan, Vc - Vplan]. Optional predictive friction filter
    (the E2b filter, tilt change reduced first, then the correction).
    Use with bbp_int.carriage.CorrectedPlannedCarriage; ac_cmd returned = the correction d."""

    def __init__(self, p, profile, shaped=True, friction_filter=False, mu_design=None, N_design=2.0):
        from .friction_aware import FrictionAwareJoint
        self.f = FrictionAwareJoint(p, mu_design=mu_design, N_design=N_design, shaped=shaped)
        self.p, self.profile, self.use_filter = p, profile, friction_filter
        self.pv = p["actuator"]["tau"] + p["sensor"]["sample_time"] / 2      # same preview as FFp
        self.name = "JT[" + ("F" if friction_filter else "") + "LQR+SR]"
        self.ff_preview = 0.0                                                 # preview computed here from the plan
        self.reset()

    @property
    def xhat(self):
        return self.f.inner.xhat

    @property
    def inner(self):
        return self.f.inner

    def reset(self):
        self.f.reset()
        self.d_prev, self.Xd, self.Vd = 0.0, 0.0, 0.0
        self.active = 0

    def step(self, tk, y, ref, ac_in, car):
        from .carriage import limit_correction
        f, p = self.f, self.p
        tilt = np.array(f.inner.step(tk, y, ref, ac_in), float)
        xh = f.inner.xhat
        Xp, Vp, Ap = (float(v[0]) for v in self.profile.evaluate(tk))
        a_prev_plan = float(self.profile.evaluate(tk + self.pv)[2][0])
        self.Xd, self.Vd = car["X"] - Xp, car["V"] - Vp
        if np.all(np.isfinite(xh)):
            u = -f.K @ np.array([xh[0] - ref[0], xh[2], self.Xd, self.Vd])
        else:
            u = np.zeros(2)
        alpha_d = float(np.clip(np.arctan(a_prev_plan / p["gravity"]) + u[0], -f.lim, f.lim))
        sr_state = (f.sr_u, f.sr_v)
        if f.shaped:
            alpha_d = f._shape_x(alpha_d)
        d_d = limit_correction(u[1], self.d_prev, self.Xd, self.Vd, tk, self.profile, p, f.Ts)
        alpha, d = alpha_d, d_d
        if self.use_filter and np.all(np.isfinite(xh)):
            cmd = lambda al: np.array([al, tilt[1]])
            ok = lambda al, dd: f._ok(xh, cmd(al), Ap + dd)[0]
            if not ok(alpha_d, d_d):
                self.active += 1
                dv = p["command_shaping"]["accel_max"] * f.Ts
                v_lo = float(np.clip(0.0, sr_state[1] - dv, sr_state[1] + dv))
                a_p = f.applied[0]
                tilt_at = lambda lam: float(np.clip(a_p + f.Ts * (v_lo + lam * ((alpha_d - a_p) / f.Ts - v_lo)), -f.lim, f.lim))
                if ok(tilt_at(0.0), d_d):
                    lo, hi = 0.0, 1.0
                    for _ in range(10):
                        mid = 0.5 * (lo + hi)
                        lo, hi = (mid, hi) if ok(tilt_at(mid), d_d) else (lo, mid)
                    alpha = tilt_at(lo)
                else:
                    alpha = tilt_at(0.0)
                    if ok(alpha, self.d_prev):
                        lo, hi = 0.0, 1.0
                        for _ in range(10):
                            mid = 0.5 * (lo + hi)
                            lo, hi = (mid, hi) if ok(alpha, self.d_prev + mid * (d_d - self.d_prev)) else (lo, mid)
                        d = self.d_prev + lo * (d_d - self.d_prev)
                    else:
                        cands = [(alpha, self.d_prev), (alpha_d, self.d_prev), (alpha, d_d), (alpha_d, d_d)]
                        alpha, d = min(cands, key=lambda c: f.predict(xh, cmd(c[0]), Ap + c[1])[0])
                d = limit_correction(d, self.d_prev, self.Xd, self.Vd, tk, self.profile, p, f.Ts)
        if f.shaped:
            f.sr_v = (alpha - sr_state[0]) / f.Ts
            f.sr_u = alpha
        tilt[0] = alpha
        f.applied = tilt.copy()
        self.d_prev = d
        core = _core(f.inner)
        core.u_prev, core.ac_prev = tilt.copy(), Ap + d
        if hasattr(f.inner, "u"):
            f.inner.u[0], f.inner.v[0] = tilt[0], f.sr_v
        f._propagate_servo(tilt, f.Ts)
        return tilt, d
