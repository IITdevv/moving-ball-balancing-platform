"""E2b: friction-aware joint controller (predictive contact/friction filter on the joint LQR).

Physical constraint (rolling without slip, contact kept): mu_req(t) = |F_t| / N <= mu_design and
N/m >= N_design at every instant. Design budget: mu_design = 0.75 * mu_s (assumed mu_s = 0.2 -> 0.15),
N_design = 2 m/s^2.

Why allocation matters only through plate rotation: for a rolling ball the quasi-static friction demand
is mu_qs = (1 - gamma)/gamma * |relative acceleration| / (N/m), identical whether the relative
acceleration comes from tilt or from carriage acceleration. The allocation-dependent part is the
plate-rotation contribution (Omega' x rho, Omega x (Omega x rho), 2 Omega x rho', spin terms), which only
tilting produces. Hence the filter's priority: when the predicted demand exceeds the budget, reduce the
TILT change first, then the carriage change.

Prediction: over the next control period, with the frozen contact recovery (bbp.model.contact_full)
and full rolling model, from the estimated ball state (Kalman filter; spin assumed 0), the carriage
acceleration candidate (level 0), and an internal bounded-acceleration servo model (second-order,
wn = 50 rad/s, zeta = 1: the physically realisable model) propagated from the applied commands.
"""
import numpy as np

from bbp import model as M

from .carriage import limit_command
from .controllers_joint import JointLQR, _core


class FrictionAwareJoint(JointLQR):
    def __init__(self, p, mu_design=None, N_design=2.0, n_sub=5, shaped=True, **weights):
        super().__init__(p, shaped=shaped, **weights)
        self.mu_design = 0.75 * p["contact"]["mu_s_provisional"] if mu_design is None else mu_design
        self.N_design, self.n_sub = N_design, n_sub
        s = p["actuator"]["second_order"]
        self.wn, self.zeta, self.rl = s["wn"], s["zeta"], p["actuator"]["rate_limit"]
        self.name = "F[joint LQR" + ("+SR" if shaped else "") + f", mu<={self.mu_design:.2f}]"

    def reset(self):
        super().reset()
        self.th, self.thd = np.zeros(2), np.zeros(2)       # internal servo-model state (plate angles)
        self.applied = np.zeros(2)
        self.active = 0                                    # steps on which the filter intervened

    # -- internal bounded-acceleration servo model ---------------------------------------------
    def _servo_acc(self, th, thd, cmd):
        acc = self.wn ** 2 * (np.clip(cmd, -self.lim, self.lim) - th) - 2 * self.zeta * self.wn * thd
        return np.where((np.abs(thd) >= self.rl) & (acc * np.sign(thd) > 0), 0.0, acc)

    def _propagate_servo(self, cmd, T):
        n = 20
        h = T / n
        for _ in range(n):
            a = self._servo_acc(self.th, self.thd, cmd)
            self.thd = self.thd + h * a
            self.th = self.th + h * self.thd

    def predict(self, xh, cmd, ac):
        """Max mu_req and min N/m over the next period for tilt command `cmd` and carriage accel `ac`."""
        q = np.array([xh[0], xh[1], xh[2], xh[3], 0.0])
        th, thd = self.th.copy(), self.thd.copy()
        h = self.Ts / self.n_sub
        mu_max, N_min = 0.0, np.inf
        for _ in range(self.n_sub + 1):
            thdd = self._servo_acc(th, thd, cmd)
            N, Ft = M.contact_full(q, th[0], th[1], thd[0], thd[1], thdd[0], thdd[1], ac, self.p)
            N_min = min(N_min, N)
            mu_max = max(mu_max, M.mu_required(N, Ft))
            ax, ay, wnd = M.accel_full(q, th[0], th[1], thd[0], thd[1], thdd[0], thdd[1], ac, self.p)
            q = q + h * np.array([q[2], q[3], ax, ay, wnd])
            thd = thd + h * thdd
            th = th + h * thd
        return mu_max, N_min

    def _ok(self, xh, cmd, ac):
        mu, N = self.predict(xh, cmd, ac)
        return mu <= self.mu_design and N >= self.N_design, mu

    def step(self, tk, y, ref, ac_in, car):
        tilt = np.array(self.inner.step(tk, y, ref, ac_in), float)
        xh = self.inner.xhat
        X, V = car["X"], car["V"]
        if np.all(np.isfinite(xh)):
            u = -self.K @ np.array([xh[0] - ref[0], xh[2], X - self.X_ref, V])
        else:
            u = np.array([0.0, -2.0 ** 2 * (X - self.X_ref) - 4.0 * V])
        sr_state = (self.sr_u, self.sr_v)
        alpha_d = float(np.clip(u[0], -self.lim, self.lim))
        if self.shaped:
            alpha_d = self._shape_x(alpha_d)
        a_d = limit_command(u[1], self.ac_prev_cmd, V, X, self.p, self.Ts)
        alpha_p, a_p = self.applied[0], self.ac_prev_cmd
        alpha, a = alpha_d, a_d
        # tilt candidates stay inside the shaper's feasible set: lambda = 0 is the largest admissible
        # slow-down of the tilt motion (tilt rate change <= accel_max * Ts), lambda = 1 the desired command
        if self.shaped:
            dv = self.p["command_shaping"]["accel_max"] * self.Ts
            v_prev = sr_state[1]
            v_lo = float(np.clip(0.0, v_prev - dv, v_prev + dv))
            v_d = (alpha_d - alpha_p) / self.Ts
            tilt_at = lambda lam: float(np.clip(alpha_p + self.Ts * (v_lo + lam * (v_d - v_lo)), -self.lim, self.lim))
        else:
            tilt_at = lambda lam: alpha_p + lam * (alpha_d - alpha_p)
        if np.all(np.isfinite(xh)):
            cmd = lambda al: np.array([al, tilt[1]])
            ok, _ = self._ok(xh, cmd(alpha_d), a_d)
            if not ok:
                self.active += 1
                # stage 1: scale back the tilt change (the only source of plate-rotation friction demand)
                a0 = tilt_at(0.0)
                if self._ok(xh, cmd(a0), a_d)[0]:
                    lo, hi = 0.0, 1.0
                    for _ in range(10):
                        mid = 0.5 * (lo + hi)
                        lo, hi = (mid, hi) if self._ok(xh, cmd(tilt_at(mid)), a_d)[0] else (lo, mid)
                    alpha = tilt_at(lo)
                else:
                    # stage 2: tilt change withheld as far as the shaper allows; scale back the carriage change
                    alpha = a0
                    if self._ok(xh, cmd(a0), a_p)[0]:
                        lo, hi = 0.0, 1.0
                        for _ in range(10):
                            mid = 0.5 * (lo + hi)
                            lo, hi = (mid, hi) if self._ok(xh, cmd(a0), a_p + mid * (a_d - a_p))[0] else (lo, mid)
                        a = a_p + lo * (a_d - a_p)
                    else:
                        # nothing admissible: least-demanding of the candidate actions
                        cands = [(a0, a_p), (alpha_d, a_p), (a0, a_d), (alpha_d, a_d)]
                        alpha, a = min(cands, key=lambda c: self.predict(xh, cmd(c[0]), c[1])[0])
                a = limit_command(a, self.ac_prev_cmd, V, X, self.p, self.Ts)
        if self.shaped:                                   # shaper continues from the applied tilt
            self.sr_v = (alpha - sr_state[0]) / self.Ts
            self.sr_u = alpha
        tilt[0] = alpha
        self.applied = tilt.copy()
        self.ac_prev_cmd = a
        core = _core(self.inner)
        core.u_prev, core.ac_prev = tilt.copy(), a
        if hasattr(self.inner, "u"):
            self.inner.u[0], self.inner.v[0] = tilt[0], self.sr_v
        self._propagate_servo(tilt, self.Ts)
        return tilt, a
