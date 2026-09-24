"""Engineering metrics (guide section 11), computed from logged truth states and controller logs."""
import numpy as np


def compute(log, ctrl, info, p, kind, t_eval_start=0.0, t_step=None):
    t = log["t"].to_numpy()
    ex, ey = (log["x"] - log["x_ref"]).to_numpy(), (log["y"] - log["y_ref"]).to_numpy()
    er = np.hypot(ex, ey)
    t0 = t_step if kind == "step" else t_eval_start
    w = t >= t0 - 1e-12
    m = dict(failed=info["failed"], fail_reason=info["fail_reason"],
             eps_rot_rms=info["eps_rot_rms"], eps_rot_max=info["eps_rot_max"])
    m["n_contact_min"] = info["n_contact_min"]          # min normal force per unit mass [m/s^2]
    m["mu_req_max"] = info["mu_req_max"]                # max friction coefficient needed for rolling
    m["impulse_sep_mm_s"] = 1e3 * info["impulse_sep_max"]  # first-order-servo diagnostic (see model docs)
    m["rmse_mm"] = 1e3 * np.sqrt(np.mean(er[w] ** 2))
    m["rmse_x_mm"] = 1e3 * np.sqrt(np.mean(ex[w] ** 2))
    m["rmse_y_mm"] = 1e3 * np.sqrt(np.mean(ey[w] ** 2))
    m["peak_err_mm"] = 1e3 * np.max(er[w])
    if kind in ("reg", "step"):
        i0 = np.argmax(w)
        e0v = np.array([ex[i0], ey[i0]])
        e0 = np.hypot(*e0v)
        band = max(0.002, 0.02 * e0)
        outside = np.where(w & (er > band))[0]
        final_in = er[-1] <= band
        m["settle_s"] = (t[outside[-1]] - t0 if len(outside) else 0.0) if final_in and not info["failed"] else np.nan
        if e0 > 0:
            s = (ex[w] * e0v[0] + ey[w] * e0v[1]) / e0
            m["overshoot_pct"] = 100 * max(0.0, -s.min()) / e0
        else:
            m["overshoot_pct"] = np.nan   # no initial error (e.g. moving-base cases start centred)
    else:
        m["settle_s"], m["overshoot_pct"] = np.nan, np.nan
    tc = ctrl["t"].to_numpy()
    wc = tc >= t0 - 1e-12
    u = ctrl[["alpha_cmd", "beta_cmd"]].to_numpy()[wc]
    Ts = p["sensor"]["sample_time"]
    m["tilt_rms_deg"] = np.rad2deg(np.sqrt(np.mean(np.sum(u ** 2, axis=1))))
    m["tilt_isq"] = float(np.sum(u ** 2) * Ts)
    m["sat_time_s"] = Ts * int(np.sum(np.any(np.abs(u) >= p["plate"]["tilt_limit"] - 1e-9, axis=1)))
    last = t >= t[-1] - 0.5
    m["terminal_mm"] = 1e3 * np.mean(er[last])
    # estimation error at controller samples (truth sampled on the same instants)
    nsub = int(round(Ts / p["simulation"]["dt_integrator"]))
    xh = ctrl[["x_hat", "y_hat", "vx_hat", "vy_hat"]].to_numpy()
    idx = np.arange(len(tc)) * nsub
    ok = idx < len(log)
    tru = log[["x", "y", "vx", "vy"]].to_numpy()[idx[ok]]
    if np.isfinite(xh).all():
        d = xh[ok] - tru
        m["est_pos_rmse_mm"] = 1e3 * np.sqrt(np.mean(np.sum(d[:, :2] ** 2, axis=1)))
        m["est_vel_rmse_mms"] = 1e3 * np.sqrt(np.mean(np.sum(d[:, 2:] ** 2, axis=1)))
    else:
        m["est_pos_rmse_mm"] = m["est_vel_rmse_mms"] = np.nan
    return m


A1_TOL_MM = 1.0   # model-validity threshold: max position change between the quasi-static and full models


def a1_check(log, log_frame):
    # log = reduced quasi-static model, log_frame = full model (truth)
    """Assumption-A1 sensitivity: max |ball position difference| between the quasi-static (servo) and full rotating-plate model."""
    n = min(len(log), len(log_frame))
    d = np.hypot(log["x"].to_numpy()[:n] - log_frame["x"].to_numpy()[:n], log["y"].to_numpy()[:n] - log_frame["y"].to_numpy()[:n])
    dev = 1e3 * float(np.max(d))
    return dict(a1_dev_max_mm=dev, a1_ok=bool(dev <= A1_TOL_MM and len(log) == len(log_frame)))
