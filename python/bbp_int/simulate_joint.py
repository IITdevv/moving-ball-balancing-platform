"""Sampled-data engine with a controlled carriage (research extension).

Mirrors bbp.simulate.simulate step for step: the same frozen plant functions (bbp.model), RK4 at
dt_integrator on the half-step grid, ZOH commands, first-order-servo impulses, the contact/slip/rim
checks at every step including t = 0+, dropped frames and latency. The only difference is where the
carriage acceleration comes from: a carriage object (bbp_int.carriage) driven by the controller's
carriage command, instead of a precomputed profile. With a PlannedCarriage it reproduces the frozen
engine (tested to 1e-12 m).

Controller interface: step(tk, y_meas, ref, ac_in, car_meas) -> (tilt_cmd[2], ac_cmd or None).
`TiltOnly` wraps any frozen bbp controller (its carriage command is None).
"""
import numpy as np
import pandas as pd

from bbp import model as M
from bbp.simulate import rot_validity_from_log
from bbp.trajectories import ref_zero


class TiltOnly:
    """Frozen tray controller; the carriage is not commanded by it."""

    def __init__(self, ctrl):
        self.ctrl = ctrl
        self.ff_preview = getattr(ctrl, "ff_preview", 0.0)
        self.name = getattr(ctrl, "name", "tilt_only")

    def reset(self):
        self.ctrl.reset()

    @property
    def xhat(self):
        return getattr(self.ctrl, "xhat", np.full(4, np.nan))

    def step(self, tk, y_meas, ref, ac_in, car_meas):
        return self.ctrl.step(tk, y_meas, ref, ac_in), None


def simulate_joint(p, controller, carriage, T, z0, variant="full", ref_fun=ref_zero, noise=None,
                   latency=None, stop_on_failure=True, drop=None, travel_hard=None):
    Ts, dt = p["sensor"]["sample_time"], p["simulation"]["dt_integrator"]
    nsub = int(round(Ts / dt))
    assert abs(nsub * dt - Ts) < 1e-12
    N = int(round(T / Ts))
    L = p["sensor"]["latency_samples"] if latency is None else latency
    lim = p["plate"]["tilt_limit"]
    travel_hard = p["carriage"]["travel"] / 2 if travel_hard is None else travel_hard
    servo = variant in ("servo", "full", "full2")
    nz = {"ideal": 4, "servo": 6, "full": 7, "full2": 9}[variant]
    z = np.zeros(nz)
    z[: min(len(z0), nz)] = np.asarray(z0)[:nz]
    f = {"servo": M.f_servo, "full": M.f_servo_full, "full2": M.f_servo2_full, "ideal": M.f_ideal}[variant]
    cmd_old = np.zeros(2)
    mu_s = p["contact"]["mu_s_provisional"]
    nlog = N * nsub + 1
    Ncon, MUq = np.full(nlog, np.nan), np.full(nlog, np.nan)
    imp_min = 0.0
    dth = dt / 2

    tk_all = np.arange(N) * Ts
    refs = np.asarray(ref_fun(tk_all), float)
    if refs.shape[1] == 2:
        refs = np.hstack([refs, np.zeros((N, 4))])
    noise = np.zeros((N, 2)) if noise is None else np.asarray(noise)[:N]
    drop = np.zeros(N, bool) if drop is None else np.asarray(drop, bool)[:N]

    Z = np.full((nlog, nz), np.nan)
    U = np.full((nlog, 2), np.nan)
    Xc_l, Vc_l, ac_l, acc_l = (np.full(nlog, np.nan) for _ in range(4))
    Z[0] = z
    ctrl_rows = []
    y_buf = []
    controller.reset()
    carriage.reset()
    fail_t, fail_reason = np.nan, ""
    ac_prev_cmd = 0.0
    i = 0
    for k in range(N):
        tk = k * Ts
        y_buf.append(np.full(2, np.nan) if drop[k] else z[:2] + noise[k])
        y_meas = y_buf[max(k - L, 0)]
        t_grid = (2 * i) * dth                                   # same float as the frozen half-step grid
        Xc, Vc, _ = carriage.state(t_grid) if not carriage.commanded else carriage.state()
        ac_meas = carriage.measured_ac(t_grid) if not carriage.commanded else carriage.measured_ac()
        pv = getattr(controller, "ff_preview", 0.0)
        if pv == 0.0:
            ac_in = ac_meas
        else:
            if not hasattr(carriage, "planned_ac"):
                raise ValueError("preview feedforward needs a planned carriage profile")
            ac_in = np.array([ac_meas, carriage.planned_ac(tk + pv)])
        tilt, ac_cmd = controller.step(tk, y_meas, refs[k], ac_in, dict(X=Xc, V=Vc, a=ac_meas))
        cmd = np.clip(tilt, -lim, lim)
        ac_cmd = ac_prev_cmd if ac_cmd is None else float(ac_cmd)
        ac_prev_cmd = ac_cmd
        ctrl_rows.append((tk, *y_meas, *cmd, *refs[k][:2], ac_meas, ac_cmd, Xc, Vc,
                          *getattr(controller, "xhat", np.full(4, np.nan))[:4]))
        Xh, Vh, Ah = carriage.advance(2 * i, 2 * nsub, dth, ac_cmd)
        u_apply = cmd
        if variant == "full":
            imp_min = min(imp_min, M.impulse_normal_jump(z, cmd_old, cmd, p))
            jmp = M.full_impulse(z, cmd_old, cmd, p)
            z[2:4] += jmp[:2]
            z[6] += jmp[2]
            cmd_old = cmd
        Xc_l[i], Vc_l[i], ac_l[i], acc_l[i] = Xh[0], Vh[0], Ah[0], ac_cmd
        if i == 0:
            Ncon[0], MUq[0] = M.contact_state(z, cmd, Ah[0], p, variant)
            if Ncon[0] <= 0:
                fail_t, fail_reason = 0.0, "contact"
            elif MUq[0] > mu_s:
                fail_t, fail_reason = 0.0, "slip"
            if stop_on_failure and np.isfinite(fail_t):
                U[0] = cmd
                break
        for j in range(nsub):
            a0, a1, a2 = Ah[2 * j], Ah[2 * j + 1], Ah[2 * j + 2]
            k1 = f(z, u_apply, a0, p)
            k2 = f(z + dt / 2 * k1, u_apply, a1, p)
            k3 = f(z + dt / 2 * k2, u_apply, a1, p)
            k4 = f(z + dt * k3, u_apply, a2, p)
            z = z + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            U[i] = cmd
            i += 1
            Z[i] = z
            Xc_l[i], Vc_l[i], ac_l[i], acc_l[i] = Xh[2 * j + 2], Vh[2 * j + 2], Ah[2 * j + 2], ac_cmd
            Ncon[i], MUq[i] = M.contact_state(z, u_apply, a2, p, variant)
            if not np.isfinite(fail_t):
                if max(abs(z[0]), abs(z[1])) >= p["rim"]:
                    fail_t, fail_reason = i * dt, "rim"
                elif Ncon[i] <= 0:
                    fail_t, fail_reason = i * dt, "contact"
                elif MUq[i] > mu_s:
                    fail_t, fail_reason = i * dt, "slip"
                elif abs(Xh[2 * j + 2]) > travel_hard:
                    fail_t, fail_reason = i * dt, "travel"
            if stop_on_failure and np.isfinite(fail_t):
                break
        if stop_on_failure and np.isfinite(fail_t):
            break
    n = i + 1
    if n > 1:
        U[n - 1] = U[n - 2]
    elif np.isnan(U[0]).any():
        U[0] = 0.0
    t = np.arange(n) * dt
    log = pd.DataFrame({"t": t, "x": Z[:n, 0], "y": Z[:n, 1], "vx": Z[:n, 2], "vy": Z[:n, 3]})
    if variant in ("full", "full2"):
        log["w_n"] = Z[:n, 6]
    if servo:
        log["alpha"], log["beta"] = Z[:n, 4], Z[:n, 5]
    else:
        log["alpha"], log["beta"] = U[:n, 0], U[:n, 1]
    log["alpha_cmd"], log["beta_cmd"] = U[:n, 0], U[:n, 1]
    log["Xc"], log["Vc"], log["ac"], log["ac_cmd"] = Xc_l[:n], Vc_l[:n], ac_l[:n], acc_l[:n]
    ref_log = np.asarray(ref_fun(t), float)[:, :2]
    log["x_ref"], log["y_ref"] = ref_log[:, 0], ref_log[:, 1]
    ctrl = pd.DataFrame(ctrl_rows, columns=["t", "y_x", "y_y", "alpha_cmd", "beta_cmd", "x_ref", "y_ref", "ac_meas",
                                            "ac_cmd", "Xc_meas", "Vc_meas", "x_hat", "y_hat", "vx_hat", "vy_hat"])
    eps = rot_validity_from_log(log, p, Z[:n, 7:9] if variant == "full2" else None) if servo else np.full(n, np.nan)
    log["eps_rot"] = eps
    log["n_contact"], log["mu_req"] = Ncon[:n], np.minimum(MUq[:n], 1e6)
    info = dict(variant=variant, controller=getattr(controller, "name", "joint"), carriage=type(carriage).__name__,
                failed=bool(np.isfinite(fail_t)), fail_time=fail_t, fail_reason=fail_reason,
                eps_rot_max=float(np.nanmax(eps)) if servo else np.nan,
                eps_rot_rms=float(np.sqrt(np.nanmean(eps ** 2))) if servo else np.nan,
                authority=float(M.authority(p)),
                n_contact_min=float(np.min(Ncon[:n])), mu_req_max=float(np.min([np.max(MUq[:n]), 1e6])),
                impulse_sep_max=float(-imp_min), travel_used=float(np.max(np.abs(Xc_l[:n]))))
    return log, ctrl, info
