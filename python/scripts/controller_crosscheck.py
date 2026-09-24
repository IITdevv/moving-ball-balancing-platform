"""Function-level MATLAB/Python controller cross-check (Stage 3).

Feeds identical synthetic sequences (config/stage3_controllers.json) to every controller variant and
compares commands and state estimates sample by sample with matlab/analysis/controller_crosscheck.m.
Python writes results/stage3/controllers/inputs.csv and BOTH languages read it, so the comparison
isolates controller logic (reference generation is covered by the trajectory cross-checks).
Without --compare it only writes the Python outputs.
"""
import argparse
import json
import sys

import numpy as np
import pandas as pd

from bbp import model as M, controllers as Ct, trajectories as T, scenarios as Sc

OUT = M.REPO / "results" / "stage3" / "controllers"
TOL = 1e-12


def inputs(p, cfg):
    S = Sc.load()
    N, Ts = cfg["N"], p["sensor"]["sample_time"]
    t = np.arange(N) * Ts
    n = np.loadtxt(M.REPO / S["noise_file"], delimiter=",", skiprows=1)[:N] * 1e-3
    y = np.column_stack([0.05 * np.cos(1.1 * t), 0.03 * np.sin(0.7 * t)]) + n
    b0, b1, amp = cfg["burst"]
    y[b0:b1, 0] += amp                                   # forces saturation / anti-windup paths
    k = np.arange(N)
    d = cfg["drop"]
    y[(k % d["every"] == d["offset"]) | ((k >= d["burst"][0]) & (k < d["burst"][1]))] = np.nan
    ref = T.ref_circle_derivs(t, 0.02, 3.0, 0.5, 0.5)
    return t, y, ref, T.out_and_back("scurve", p)


def run(cid, p, t, y, ref, ac, ac_pv):
    c = Ct.make_controller(cid, p)
    c.reset()
    pv = getattr(c, "ff_preview", 0.0)
    assert pv == 0.0 or abs(pv - (p["actuator"]["tau"] + p["sensor"]["sample_time"] / 2)) < 1e-15
    rows = []
    for k, tk in enumerate(t):
        ac_in = ac[k] if pv == 0.0 else np.array([ac[k], ac_pv[k]])
        u = c.step(tk, y[k], ref[k], ac_in)
        rows.append(np.r_[tk, u, np.asarray(c.xhat, float)[:4]])
    return pd.DataFrame(rows, columns=["t", "u1", "u2", "xh1", "xh2", "xh3", "xh4"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--compare", action="store_true")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((M.REPO / "config" / "stage3_controllers.json").read_text())
    p = M.load_params()
    t, y, ref, prof = inputs(p, cfg)
    pv = p["actuator"]["tau"] + p["sensor"]["sample_time"] / 2
    ac = prof.evaluate(t)[2]
    ac_pv = prof.evaluate(t + pv)[2]
    # ONE input file for both languages: isolates controller logic from input-generation rounding
    pd.DataFrame(np.column_stack([t, y, ref, ac, ac_pv]),
                 columns=["t", "y1", "y2", "r1", "r2", "rd1", "rd2", "rdd1", "rdd2", "ac", "ac_pv"]).to_csv(
        OUT / "inputs.csv", index=False, float_format="%.17g", na_rep="NaN")
    inp = pd.read_csv(OUT / "inputs.csv")
    y, ref = inp[["y1", "y2"]].to_numpy(), inp[["r1", "r2", "rd1", "rd2", "rdd1", "rdd2"]].to_numpy()
    ac, ac_pv = inp["ac"].to_numpy(), inp["ac_pv"].to_numpy()
    ok_all, lines = True, []
    for cid in cfg["controllers"]:
        P = run(cid, p, t, y, ref, ac, ac_pv)
        name = cid.replace("+", "p")
        P.to_csv(OUT / f"{name}_python.csv", index=False, float_format="%.17g")
        if not a.compare:
            continue
        fm = OUT / f"{name}_matlab.csv"
        if not fm.exists():
            lines.append(f"FAIL  {cid:<16s} MATLAB output missing")
            ok_all = False
            continue
        Mt = pd.read_csv(fm)
        same_shape = list(P.columns) == list(Mt.columns) and len(P) == len(Mt) == cfg["N"]
        err = float(np.nanmax(np.abs(P.to_numpy() - Mt.to_numpy()))) if same_shape else np.inf
        nan_ok = same_shape and np.array_equal(np.isnan(P.to_numpy()), np.isnan(Mt.to_numpy()))
        sat = int((np.abs(P[["u1", "u2"]].to_numpy()) >= p["plate"]["tilt_limit"] - 1e-12).sum())
        ok = same_shape and nan_ok and err <= TOL
        ok_all &= ok
        lines.append(f"{'PASS' if ok else 'FAIL'}  {cid:<16s} max|py-ml| = {err:.2e}  saturated samples {sat:3d}"
                     + ("" if nan_ok else "  <-- NaN pattern/shape differs"))
    if a.compare:
        lines.append(f"{'PASS' if ok_all else 'FAIL'}  AGGREGATE: {len(cfg['controllers'])} controllers x {cfg['N']} samples, tol {TOL:g}")
        (OUT.parent / "controller_crosscheck_report.txt").write_text("\n".join(lines) + "\n")
        print("\n".join(lines))
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
