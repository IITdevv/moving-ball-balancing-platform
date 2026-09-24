"""Sampled-data simulation engine (identical algorithm in matlab/simulations/bbp_simulate.m).

Plant: quasi-static nonlinear model ('ideal' 4-state or 'servo' 6-state), integrated with fixed-step
RK4 at simulation.dt_integrator. The controller runs every sensor.sample_time and its command is held
(ZOH) between samples. Carriage acceleration comes from a CarriageProfile evaluated on the RK4 half-step grid.
"""
import numpy as np
import pandas as pd

from . import model as M
from .trajectories import ref_zero


class OpenLoop:
    """Open-loop command: cmd = fun(t, ac_meas)."""
    name = "open_loop"
    design_model = "none"

    def __init__(self, fun):
        self.fun = fun

    def reset(self):
        pass

    def step(self, t, y, ref, ac_meas):
        return np.asarray(self.fun(t, ac_meas), float)


def simulate(p, controller, profile, T, z0, variant="servo", ref_fun=ref_zero, noise=None,
             ac_gain=1.0, latency=None, stop_on_failure=True, drop=None):
    """Run one trial. p = TRUTH plant parameters (may differ from the controller's design parameters)."""
    Ts, dt = p["sensor"]["sample_time"], p["simulation"]["dt_integrator"]
    nsub = int(round(Ts / dt))
    assert abs(nsub * dt - Ts) < 1e-12, "sample time must be an integer multiple of dt"
    N = int(round(T / Ts))
    L = p["sensor"]["latency_samples"] if latency is None else latency
    lim = p["plate"]["tilt_limit"]
    servo = variant in ("servo", "full", "full2")
    nz = {"ideal": 4, "servo": 6, "full": 7, "full2": 9}[variant]
    z = np.zeros(nz)
    z[: min(len(z0), nz)] = np.asarray(z0)[:nz]
    f = {"servo": M.f_servo, "full": M.f_servo_full, "full2": M.f_servo2_full, "ideal": M.f_ideal}[variant]
    cmd_old = np.zeros(2)
    mu_s = p["contact"]["mu_s_provisional"]
    Ncon, MUq = np.full(N * nsub + 1, np.nan), np.full(N * nsub + 1, np.nan)
    imp_min = 0.0          # most negative plate normal-velocity jump under the ball (first-order servo only)

    # carriage on the half-step grid: index 2*i -> t = i*dt
    th = np.arange(2 * N * nsub + 1) * (dt / 2)
    Xc_h, Vc_h, ac_h = profile.evaluate(th)
    tk_all = np.arange(N) * Ts
    refs = np.asarray(ref_fun(tk_all), float)
    if refs.shape[1] == 2:
        refs = np.hstack([refs, np.zeros((N, 4))])   # [r, r_dot, r_ddot]
    noise = np.zeros((N, 2)) if noise is None else np.asarray(noise)[:N]
    drop = np.zeros(N, bool) if drop is None else np.asarray(drop, bool)[:N]

    nlog = N * nsub + 1
    Z = np.full((nlog, nz), np.nan)
    U = np.full((nlog, 2), np.nan)
    Z[0] = z
    ctrl_t, ctrl_y, ctrl_u, ctrl_ref, ctrl_ac, ctrl_xhat = [], [], [], [], [], []
    y_buf = []
    controller.reset()
    fail_t, fail_reason = np.nan, ""
    i = 0
    for k in range(N):
        tk = k * Ts
        y_buf.append(np.full(2, np.nan) if drop[k] else z[:2] + noise[k])   # dropped frame -> NaN
        y_meas = y_buf[max(k - L, 0)]
        ac_meas = ac_gain * ac_h[2 * i]
        pv = getattr(controller, "ff_preview", 0.0)
        ac_in = ac_meas if pv == 0.0 else np.array([ac_meas, ac_gain * profile.evaluate(tk + pv)[2][0]])
        cmd = np.clip(controller.step(tk, y_meas, refs[k], ac_in), -lim, lim)
        ctrl_t.append(tk); ctrl_y.append(y_meas); ctrl_u.append(cmd); ctrl_ref.append(refs[k]); ctrl_ac.append(ac_meas)
        ctrl_xhat.append(getattr(controller, "xhat", np.full(4, np.nan))[:4].copy())
        u_apply = cmd
        if variant == "full":
            imp_min = min(imp_min, M.impulse_normal_jump(z, cmd_old, cmd, p))
            jmp = M.full_impulse(z, cmd_old, cmd, p)
            z[2:4] += jmp[:2]
            z[6] += jmp[2]
            cmd_old = cmd
        if i == 0:
            # t = 0+: state AFTER the first command update (and its velocity jump), checked like any instant
            Ncon[0], MUq[0] = M.contact_state(z, cmd, ac_h[0], p, variant)
            if Ncon[0] <= 0:
                fail_t, fail_reason = 0.0, "contact"
            elif MUq[0] > mu_s:
                fail_t, fail_reason = 0.0, "slip"
            if stop_on_failure and np.isfinite(fail_t):
                U[0] = cmd
                break
        for _ in range(nsub):
            a0, a1, a2 = ac_h[2 * i], ac_h[2 * i + 1], ac_h[2 * i + 2]
            k1 = f(z, u_apply, a0, p)
            k2 = f(z + dt / 2 * k1, u_apply, a1, p)
            k3 = f(z + dt / 2 * k2, u_apply, a1, p)
            k4 = f(z + dt * k3, u_apply, a2, p)
            z = z + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            U[i] = cmd
            i += 1
            Z[i] = z
            Ncon[i], MUq[i] = M.contact_state(z, u_apply, a2, p, variant)
            if not np.isfinite(fail_t):
                if max(abs(z[0]), abs(z[1])) >= p["rim"]:
                    fail_t, fail_reason = i * dt, "rim"
                elif Ncon[i] <= 0:
                    fail_t, fail_reason = i * dt, "contact"     # model invalid: ball would leave the plate
                elif MUq[i] > mu_s:
                    fail_t, fail_reason = i * dt, "slip"        # pure rolling needs more than mu_s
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
    log["Xc"], log["Vc"], log["ac"] = Xc_h[: 2 * n : 2], Vc_h[: 2 * n : 2], ac_h[: 2 * n : 2]
    ctrl_ref = np.array(ctrl_ref)[:, :2]
    ref_log = np.asarray(ref_fun(t), float)[:, :2]      # reference at every logged instant (not ZOH-held)
    log["x_ref"], log["y_ref"] = ref_log[:, 0], ref_log[:, 1]
    ctrl = pd.DataFrame({"t": ctrl_t, "y_x": np.array(ctrl_y)[:, 0], "y_y": np.array(ctrl_y)[:, 1],
                         "alpha_cmd": np.array(ctrl_u)[:, 0], "beta_cmd": np.array(ctrl_u)[:, 1],
                         "x_ref": ctrl_ref[:, 0], "y_ref": ctrl_ref[:, 1], "ac_meas": ctrl_ac})
    xh = np.array(ctrl_xhat)
    for j, name in enumerate(["x_hat", "y_hat", "vx_hat", "vy_hat"]):
        ctrl[name] = xh[:, j]
    eps = rot_validity_from_log(log, p, Z[:n, 7:9] if variant == "full2" else None) if servo else np.full(n, np.nan)
    log["eps_rot"] = eps
    log["n_contact"], log["mu_req"] = Ncon[:n], np.minimum(MUq[:n], 1e6)   # N/m [m/s^2], |F_t|/N (1e6 = no contact)
    info = dict(variant=variant, controller=controller.name, design_model=controller.design_model,
                profile=profile.name, failed=bool(np.isfinite(fail_t)), fail_time=fail_t,
                fail_reason=fail_reason, eps_rot_max=float(np.nanmax(eps)) if servo else np.nan,
                eps_rot_rms=float(np.sqrt(np.nanmean(eps ** 2))) if servo else np.nan,
                authority=float(M.authority(p)),
                n_contact_min=float(np.min(Ncon[:n])), mu_req_max=float(np.min([np.max(MUq[:n]), 1e6])),
                impulse_sep_max=float(-imp_min))
    # eps_rot is an INDICATOR only; the A1 deviation (quasi-static vs full model) is the validity measure
    return log, ctrl, info


def rot_validity_from_log(log, p, rates=None):
    """eps_rot from logged servo angles.

    Angle rates come from the servo law. Angular accelerations are central differences of the rates
    over one control period Ts. The first-order servo idealisation makes the rate jump instantaneously
    at each command update; a real servo cannot, so a pointwise derivative would be an artefact of
    the idealisation.
    """
    th = log[["alpha", "beta"]].to_numpy()
    cmd = log[["alpha_cmd", "beta_cmd"]].to_numpy()
    if rates is None:
        rates = M.servo_rates(th, cmd, p)
    dt, Ts = p["simulation"]["dt_integrator"], p["sensor"]["sample_time"]
    h = int(round(Ts / dt / 2))
    idx = np.arange(len(rates))
    hi, lo = np.minimum(idx + h, len(rates) - 1), np.maximum(idx - h, 0)
    span = np.maximum(hi - lo, 1)[:, None] * dt
    acc = (rates[hi] - rates[lo]) / span
    return M.rot_validity(th[:, 0], th[:, 1], rates[:, 0], rates[:, 1], acc[:, 0], acc[:, 1],
                          log["x"].to_numpy(), log["y"].to_numpy(), log["vx"].to_numpy(), log["vy"].to_numpy(), p)
