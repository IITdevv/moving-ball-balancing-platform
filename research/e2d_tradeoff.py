"""E2d: capture envelope vs friction budget (pre-registered in research/e2d_plan.md; mapping only).

Friction-aware joint LQR+SR (original weights) with mu_limit in {0.08, 0.10, 0.12, 0.15}; two-frame
start; E2 scenario, sweep, both servo models. Python-only. Writes results_int/e2d/.
Run: .venv/bin/python research/e2d_tradeoff.py
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

from bbp import model as M, scenarios as Sc
from bbp_int.carriage import AccelCarriage
from bbp_int.friction_aware import FrictionAwareJoint
from bbp_int.simulate_joint import simulate_joint
from bbp_int.startup import TwoFrameStart

sys.path.insert(0, str(Path(__file__).resolve().parent))
from e2_capture import X0, T, SPEEDS, envelope  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results_int" / "e2d"
BUDGETS = [0.08, 0.10, 0.12, 0.15]


def run(p, S, mu, v0, variant):
    N = int(round(T / p["sensor"]["sample_time"]))
    z0 = [X0, 0.0, v0, 0.0, 0.0, 0.0, 0.0] + ([0.0, 0.0] if variant == "full2" else [])
    ctrl = TwoFrameStart(FrictionAwareJoint(p, mu_design=mu), p)
    log, clog, info = simulate_joint(p, ctrl, AccelCarriage(level=0), T, np.array(z0), noise=Sc.noise(S, p, N), variant=variant)
    r = np.hypot(log.x, log.y).to_numpy()
    t = log.t.to_numpy()
    out = np.flatnonzero(r > 0.005)
    end = t >= T - 0.5
    captured = (not info["failed"]) and bool(np.all(r[end] < 0.005)) and abs(log.Vc.iloc[-1]) < 0.01
    return dict(mu_limit=mu, servo=variant, v0=v0, failed=info["failed"], fail_reason=info["fail_reason"], captured=captured,
                settle_5mm_s=(float(t[out[-1]]) if len(out) else 0.0) if captured else np.nan,
                carriage_peak_mm=1e3 * info["travel_used"],
                tilt_peak_deg=float(np.degrees(np.max(np.abs(np.r_[log.alpha, log.beta])))),
                N_min=info["n_contact_min"], mu_req_max=info["mu_req_max"],
                limiter_active_pct=100 * ctrl.ctrl.active / len(clog))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    S = Sc.load()
    rows = [run(p, S, mu, float(v), var) for mu in BUDGETS for var in ("full", "full2") for v in SPEEDS]
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "e2d_runs.csv", index=False, float_format="%.6g")
    summ = []
    for (mu, var), d in df.groupby(["mu_limit", "servo"]):
        d = d.sort_values("v0")
        env = envelope(d)
        cap = d[d.captured & (d.v0 <= env + 1e-9)]
        summ.append(dict(mu_limit=mu, servo=var, envelope_m_s=env,
                         settle_at_envelope_s=float(cap[cap.v0 == env].settle_5mm_s.iloc[0]) if len(cap) else None,
                         settle_median_s=float(cap.settle_5mm_s.median()) if len(cap) else None,
                         carriage_peak_mm=float(cap.carriage_peak_mm.max()) if len(cap) else None,
                         tilt_peak_deg=float(cap.tilt_peak_deg.max()) if len(cap) else None,
                         N_min=float(cap.N_min.min()) if len(cap) else None,
                         mu_req_peak=float(cap.mu_req_max.max()) if len(cap) else None,
                         limiter_active_pct_max=float(cap.limiter_active_pct.max()) if len(cap) else None,
                         limiter_active_pct_mean=float(cap.limiter_active_pct.mean()) if len(cap) else None,
                         rolling_contact_failures_all_speeds=d[d.fail_reason.isin(["slip", "contact"])][["v0", "fail_reason"]].values.tolist(),
                         other_failures=d[d.failed & ~d.fail_reason.isin(["slip", "contact"])].fail_reason.value_counts().to_dict()))
    (OUT / "e2d_summary.json").write_text(json.dumps(summ, indent=1, default=float))
    print(pd.DataFrame(summ).drop(columns=["rolling_contact_failures_all_speeds"]).round(3).to_string())


if __name__ == "__main__":
    main()
