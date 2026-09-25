"""E2c and E2b capture sweeps (pre-registered in research/e2c_e2b_plan.md).

Same scenario, sweep, servo models, noise, carriage and failure checks as E2 (research/e2_capture.py,
unchanged). Every controller is wrapped in the two-frame estimator start-up (bbp_int.startup).
  E2c: R, B, A (+SR) and their unshaped versions.
  E2b: R, A, F (friction-aware joint LQR+SR, mu_design = 0.15, N_design = 2).
Python-only research result. Writes results_int/e2c/ and results_int/e2b/.
Run: .venv/bin/python research/e2c_e2b_capture.py [e2c|e2b]
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

from bbp import model as M, controllers as Ct, scenarios as Sc
from bbp_int.carriage import AccelCarriage
from bbp_int.controllers_joint import Hierarchical, JointLQR
from bbp_int.friction_aware import FrictionAwareJoint
from bbp_int.simulate_joint import simulate_joint, TiltOnly
from bbp_int.startup import TwoFrameStart

sys.path.insert(0, str(Path(__file__).resolve().parent))
from e2_capture import X0, T, SPEEDS, envelope  # noqa: E402  (same scenario constants as E2)

ROOT = Path(__file__).resolve().parents[1]
SETS = {
    "e2c": {
        "R: LQR-kf+SR (tilt only)": lambda p: TiltOnly(Ct.make_controller("LQR-kf+SR", p)),
        "B: hierarchical, LQR-kf+SR": lambda p: Hierarchical(p, "LQR-kf+SR"),
        "A: joint LQR+SR": lambda p: JointLQR(p, shaped=True),
        "R: LQR-kf (tilt only)": lambda p: TiltOnly(Ct.make_controller("LQR-kf", p)),
        "B: hierarchical, LQR-kf": lambda p: Hierarchical(p, "LQR-kf"),
        "A: joint LQR": lambda p: JointLQR(p),
    },
    "e2b": {
        "R: LQR-kf+SR (tilt only)": lambda p: TiltOnly(Ct.make_controller("LQR-kf+SR", p)),
        "A: joint LQR+SR": lambda p: JointLQR(p, shaped=True),
        "F: friction-aware joint LQR+SR": lambda p: FrictionAwareJoint(p),
    },
}


def run(p, S, make, name, v0, variant):
    N = int(round(T / p["sensor"]["sample_time"]))
    z0 = [X0, 0.0, v0, 0.0, 0.0, 0.0, 0.0] + ([0.0, 0.0] if variant == "full2" else [])
    ctrl = TwoFrameStart(make(p), p)
    log, clog, info = simulate_joint(p, ctrl, AccelCarriage(level=0), T, np.array(z0), noise=Sc.noise(S, p, N), variant=variant)
    r = np.hypot(log.x, log.y).to_numpy()
    t = log.t.to_numpy()
    out = np.flatnonzero(r > 0.005)
    end = t >= T - 0.5
    captured = (not info["failed"]) and bool(np.all(r[end] < 0.005)) and abs(log.Vc.iloc[-1]) < 0.01
    active = getattr(ctrl.ctrl, "active", np.nan)
    return dict(controller=name, servo=variant, v0=v0, failed=info["failed"], fail_reason=info["fail_reason"],
                captured=captured, settle_5mm_s=(float(t[out[-1]]) if len(out) else 0.0) if captured else np.nan,
                peak_x_mm=1e3 * float(np.max(np.abs(log.x))), travel_used_mm=1e3 * info["travel_used"],
                mu_req_max=info["mu_req_max"], N_min=info["n_contact_min"],
                filter_active_frac=(active / len(clog)) if np.isfinite(active) else np.nan)


def summarise(df):
    env = {}
    for (name, var), d in df.groupby(["controller", "servo"], sort=False):
        d = d.sort_values("v0")
        cap = d[d.captured]
        lo = cap.v0.min() if len(cap) else None
        contiguous_from_lowest = 0.0
        if lo is not None:
            for v, c in zip(d[d.v0 >= lo].v0, d[d.v0 >= lo].captured):
                if not c:
                    break
                contiguous_from_lowest = v
        env.setdefault(name, {})[var] = dict(
            envelope_m_s=envelope(d), contiguous_from_lowest=[lo, contiguous_from_lowest] if lo is not None else None,
            captured_speeds=cap.v0.round(2).tolist(), failure_reasons=d[d.failed].fail_reason.value_counts().to_dict(),
            max_mu_req_captured=float(cap.mu_req_max.max()) if len(cap) else None,
            min_N_captured=float(cap.N_min.min()) if len(cap) else None,
            max_travel_used_mm=float(cap.travel_used_mm.max()) if len(cap) else None,
            filter_active_frac_max=float(cap.filter_active_frac.max()) if len(cap) and cap.filter_active_frac.notna().any() else None)
    return env


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "e2c"
    out = ROOT / "results_int" / which
    out.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    S = Sc.load()
    rows = [run(p, S, make, name, float(v), var) for var in ("full", "full2") for name, make in SETS[which].items() for v in SPEEDS]
    df = pd.DataFrame(rows)
    df.to_csv(out / f"{which}_runs.csv", index=False, float_format="%.6g")
    env = summarise(df)
    (out / f"{which}_summary.json").write_text(json.dumps(env, indent=1, default=float))
    print(json.dumps(env, indent=1, default=float))


if __name__ == "__main__":
    main()
