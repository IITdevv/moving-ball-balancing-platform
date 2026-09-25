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
