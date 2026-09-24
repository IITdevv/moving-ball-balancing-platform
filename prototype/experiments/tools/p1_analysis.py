"""P1 analysis: static friction from SLIP onset (not from the angle at which a resting ball starts to roll).

Input folder (one per surface/ball combination):
  runs.csv    run_id, theta_deg, track_file, [surface, ball_id, date, temp_C, rh_pct, notes]
  track files t_s, x_m (ball-centre travel along the incline), phi_rad (marker rotation angle)
Output: per-run fits, per-angle classification, theta* bracket, mu_s (estimate and lower bound),
mu_k two ways (translation, rotation) from slipping runs, gamma_eff from rolling runs.
Run: .venv/bin/python prototype/experiments/tools/p1_analysis.py <folder> --radius 0.0125
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

G = 9.81
GAMMA = 5 / 7          # solid sphere, I = 2/5 m r^2


def quad_fit(t, y):
    """y = c0 + c1 t + c2 t^2 / 2 by least squares; returns coefficients and their covariance."""
    A = np.column_stack([np.ones_like(t), t, t ** 2 / 2])
    coef, res, *_ = np.linalg.lstsq(A, y, rcond=None)
    dof = max(len(t) - 3, 1)
    s2 = float(np.sum((y - A @ coef) ** 2)) / dof
    cov = s2 * np.linalg.inv(A.T @ A)
    return coef, cov


def fit_run(t, x, phi, r):
    """Translational acceleration a, angular acceleration alpha, and the slip-velocity growth rate
    d(v - r omega)/dt = a - r alpha with its standard error."""
    (_, _, a), ca = quad_fit(t, x)
    (_, _, al), cp = quad_fit(t, phi)
    ds = a - r * al
    se = float(np.sqrt(ca[2, 2] + r ** 2 * cp[2, 2]))
    return dict(a=float(a), alpha=float(al), slip_rate=float(ds), slip_rate_se=se)


def classify(fit, z=1.96):
    return "slip" if fit["slip_rate"] - z * fit["slip_rate_se"] > 0 else "roll"


def analyse(runs, r):
    """runs: DataFrame with theta_deg and per-run fit columns. Returns the summary dict."""
    runs = runs.copy()
    runs["regime"] = [classify(f) for f in runs[["a", "alpha", "slip_rate", "slip_rate_se"]].to_dict("records")]
    by = runs.groupby("theta_deg").regime.agg(lambda s: "roll" if (s == "roll").all() else ("slip" if (s == "slip").all() else "mixed"))
    angles = sorted(by.index)
    roll = [a for a in angles if by[a] == "roll"]
    slip = [a for a in angles if by[a] == "slip"]
    out = dict(classification={float(a): by[a] for a in angles})
    th_roll = max([a for a in roll if not slip or a < min(slip)], default=None)
    th_slip = min([a for a in slip if th_roll is None or a > th_roll], default=None)
    if th_roll is not None and th_slip is not None:
        th = 0.5 * (th_roll + th_slip)
        out.update(theta_last_roll_deg=th_roll, theta_first_slip_deg=th_slip, theta_star_deg=th,
                   mu_s=(1 - GAMMA) * np.tan(np.radians(th)),
                   mu_s_lower_bound=(1 - GAMMA) * np.tan(np.radians(th_roll)),
                   mu_s_upper_bound=(1 - GAMMA) * np.tan(np.radians(th_slip)))
    else:
        out["note"] = "no rolling-to-slipping transition inside the tested angles: extend the angle range"
    sl = runs[runs.regime == "slip"]
    if len(sl):
        th = np.radians(sl.theta_deg)
        mk_t = np.tan(th) - sl.a / (G * np.cos(th))
        mk_r = 2 * r * sl.alpha / (5 * G * np.cos(th))
        out.update(mu_k_translation_mean=float(mk_t.mean()), mu_k_translation_sd=float(mk_t.std(ddof=1)) if len(sl) > 1 else None,
                   mu_k_rotation_mean=float(mk_r.mean()), mu_k_rotation_sd=float(mk_r.std(ddof=1)) if len(sl) > 1 else None)
    ro = runs[runs.regime == "roll"]
    if len(ro):
        ge = ro.a / (G * np.sin(np.radians(ro.theta_deg)))
        out.update(gamma_eff_mean=float(ge.mean()), gamma_eff_sd=float(ge.std(ddof=1)) if len(ro) > 1 else None)
    return out, runs


def main():
    folder = Path(sys.argv[1])
    r = float(sys.argv[sys.argv.index("--radius") + 1]) if "--radius" in sys.argv else 0.0125
    meta = pd.read_csv(folder / "runs.csv")
    fits = []
    for _, m in meta.iterrows():
        d = pd.read_csv(folder / m.track_file)
        fits.append({**m.to_dict(), **fit_run(d.t_s.to_numpy(), d.x_m.to_numpy(), d.phi_rad.to_numpy(), r)})
    summary, runs = analyse(pd.DataFrame(fits), r)
    runs.to_csv(folder / "p1_run_fits.csv", index=False, float_format="%.6g")
    (folder / "p1_summary.json").write_text(json.dumps(summary, indent=1, default=float))
    print(json.dumps(summary, indent=1, default=float))


if __name__ == "__main__":
    main()
