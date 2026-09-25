"""E2: ball capture on a stationary-task tray, tilt-only vs coordinated carriage-tray control.

The ball enters near the rim (x0 = -80 mm) moving inward at v0 (swept); the tray must stop it and
bring it to the centre without rim contact, contact loss, slip or carriage travel violation; for
coordinated controllers the carriage must also return to rest near its start. Full rotating-plate
truth plant (frozen), both servo models, 1 mm camera noise, ideal acceleration-controlled carriage
(level 0) with the v/a/jerk/travel limits. Python-only research result (not MATLAB cross-checked).
Writes results_int/e2/.  Run: .venv/bin/python research/e2_capture.py
"""
import json
from pathlib import Path

import numpy as np
import pandas as pd

from bbp import model as M, controllers as Ct, scenarios as Sc
from bbp_int.carriage import AccelCarriage
from bbp_int.controllers_joint import Hierarchical, JointLQR
from bbp_int.simulate_joint import simulate_joint, TiltOnly

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results_int" / "e2"
X0 = -0.080
T = 4.0
SPEEDS = np.round(np.arange(0.10, 1.301, 0.05), 3)
CTRLS = {
    "R: LQR-kf (tilt only)": lambda p: TiltOnly(Ct.make_controller("LQR-kf", p)),
    "R: LQR-kf+SR (tilt only)": lambda p: TiltOnly(Ct.make_controller("LQR-kf+SR", p)),
    "B: hierarchical, LQR-kf": lambda p: Hierarchical(p, "LQR-kf"),
    "B: hierarchical, LQR-kf+SR": lambda p: Hierarchical(p, "LQR-kf+SR"),
    "A: joint LQR": lambda p: JointLQR(p),
    "A: joint LQR+SR": lambda p: JointLQR(p, shaped=True),
}


def run(p, S, name, v0, variant):
    N = int(round(T / p["sensor"]["sample_time"]))
    z0 = [X0, 0.0, v0, 0.0, 0.0, 0.0, 0.0] + ([0.0, 0.0] if variant == "full2" else [])
    log, ctrl, info = simulate_joint(p, CTRLS[name](p), AccelCarriage(level=0), T, np.array(z0),
                                     noise=Sc.noise(S, p, N), variant=variant)
    r = np.hypot(log.x, log.y).to_numpy()
    t = log.t.to_numpy()
    band = 0.005
    out = np.flatnonzero(r > band)
    settle = float(t[out[-1]]) if len(out) else 0.0
    end = t >= T - 0.5
    captured = (not info["failed"]) and bool(np.all(r[end] < band)) and abs(log.Vc.iloc[-1]) < 0.01
    return dict(controller=name, servo=variant, v0=v0, failed=info["failed"], fail_reason=info["fail_reason"],
                captured=captured, settle_5mm_s=settle if captured else np.nan,
                peak_x_mm=1e3 * float(np.max(np.abs(log.x))), travel_used_mm=1e3 * info["travel_used"],
                Xc_final_mm=1e3 * float(log.Xc.iloc[-1]), mu_req_max=info["mu_req_max"], N_min=info["n_contact_min"],
                tilt_peak_deg=float(np.degrees(np.max(np.abs(log.alpha)))),
                ac_peak=float(np.max(np.abs(log.ac))))


def envelope(d):
    """Largest v0 such that every tested speed up to it was captured."""
    best = 0.0
    for v, c in zip(d.v0, d.captured):
        if not c:
            break
        best = v
    return best


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    S = Sc.load()
    rows = [run(p, S, name, float(v), var) for var in ("full", "full2") for name in CTRLS for v in SPEEDS]
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "e2_runs.csv", index=False, float_format="%.6g")
    env = {}
    for (name, var), d in df.groupby(["controller", "servo"], sort=False):
        d = d.sort_values("v0")
        cap = d[d.captured]
        env.setdefault(name, {})[var] = dict(
            envelope_m_s=envelope(d), any_capture_above_envelope=bool((cap.v0 > envelope(d)).any()),
            failure_reasons=d[d.failed].fail_reason.value_counts().to_dict(),
            max_travel_used_mm=float(cap.travel_used_mm.max()) if len(cap) else None,
            max_mu_req_captured=float(cap.mu_req_max.max()) if len(cap) else None,
            min_N_captured=float(cap.N_min.min()) if len(cap) else None)
    (OUT / "e2_summary.json").write_text(json.dumps(env, indent=1, default=float))
    print(json.dumps(env, indent=1, default=float))


if __name__ == "__main__":
    main()
