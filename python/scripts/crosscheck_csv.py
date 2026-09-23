"""Compare MATLAB vs Python trajectory CSVs: results/<gate>/<id>_python.csv vs <id>_matlab.csv."""
import argparse
import sys

import numpy as np
import pandas as pd

from bbp.model import REPO

COLS = ["x", "y", "vx", "vy", "w_n", "alpha", "beta", "alpha_cmd", "beta_cmd", "Xc", "Vc", "ac", "x_ref", "y_ref", "eps_rot"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("gate")
    ap.add_argument("--tol", type=float, default=1e-9)
    ap.add_argument("--suffix", default="")
    a = ap.parse_args()
    d = REPO / "results" / a.gate
    lines, ok_all = [], True
    for fp in sorted(d.glob(f"*{a.suffix}_python.csv")):
        if fp.name.startswith(("metrics", "summary")):
            continue
        fm = fp.with_name(fp.name.replace("_python.csv", "_matlab.csv"))
        if not fm.exists():
            lines.append(f"MISSING  {fm.name}")
            ok_all = False
            continue
        P, Mt = pd.read_csv(fp), pd.read_csv(fm)
        n_ok = len(P) == len(Mt)
        n = min(len(P), len(Mt))
        errs = {}
        for c in COLS:
            if c in P and c in Mt:
                a_, b_ = P[c].to_numpy()[:n], Mt[c].to_numpy()[:n]
                both_nan = np.isnan(a_) & np.isnan(b_)
                errs[c] = float(np.max(np.abs(np.where(both_nan, 0.0, a_ - b_))))
        pos = max(errs[c] for c in ("x", "y"))
        worst = max(errs, key=errs.get)
        # eps_rot contains finite-difference accelerations, compare with a looser tolerance
        state_ok = all(v <= a.tol for c, v in errs.items() if c != "eps_rot") and errs.get("eps_rot", 0) <= 1e-6
        ok = n_ok and state_ok
        ok_all &= ok
        lines.append(f"{'PASS' if ok else 'FAIL'}  {fp.name.replace('_python.csv', ''):<32s} rows {len(P)}/{len(Mt)}  "
                     f"max|dpos| = {pos:.2e} m  worst column {worst} = {errs[worst]:.2e}")
    mp, mm = d / "metrics_python.csv", d / "metrics_matlab.csv"
    if mp.exists() and mm.exists():
        P, Mt = pd.read_csv(mp), pd.read_csv(mm)
        num = [c for c in P.columns if c in Mt.columns and P[c].dtype.kind == "f"]
        Mt = Mt.set_index(["case", "controller"]).loc[list(zip(P["case"], P["controller"]))].reset_index()
        diff = np.nanmax(np.abs(P[num].to_numpy() - Mt[num].to_numpy()) / np.maximum(1.0, np.abs(P[num].to_numpy())))
        ok = diff < 1e-5   # metrics CSV stored with 6 significant digits
        ok_all &= bool(ok)
        lines.append(f"{'PASS' if ok else 'FAIL'}  metrics table ({len(P)} rows, {len(num)} numeric columns) max rel diff = {diff:.2e}")
    report = "\n".join(lines)
    (d / f"crosscheck_report{a.suffix}.txt").write_text(report + "\n")
    print(report)
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
