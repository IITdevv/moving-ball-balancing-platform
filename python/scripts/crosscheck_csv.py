"""Strict MATLAB vs Python comparison of one gate: every expected trial, metrics tables, failure status.

Exit status 0 only if every expected trajectory exists in BOTH languages and agrees (see
bbp/crosscheck.py for the rules). Writes results/<gate>/crosscheck_report.txt.
Usage: python crosscheck_csv.py g5 [--tol 1e-9]
"""
import argparse
import sys

import numpy as np
import pandas as pd

from bbp import crosscheck as X
from bbp.model import REPO

# Metrics CSVs are written with 6 significant digits -> relative tolerance 1e-5 (unchanged from before).
TABLES = {"g2": [], "g7": [("robust", ["condition", "case", "controller"], 1e-5)]}
# LTI: Python frequency-grid implementation vs MATLAB (toolbox sigma/allmargin; eigenvalue bisection for GM).
# Spectral radius: identical axes give repeated eigenvalues, perturbation ~ sqrt(eps) -> 1e-7.
LTI_TOL = dict(spectral_radius=1e-7, Ms=1e-6, Mt=1e-6, pm_deg=0.05, w_gc=1e-3, gm_up_db=0.02, gm_down_db=0.02, dm_s=1e-3)


def compare_lti(d):
    lp, lm = d / "lti_python.csv", d / "lti_matlab.csv"
    if not lp.exists() or not lm.exists():
        return False, ["FAIL  LTI tables MISSING"]
    P, Mt = pd.read_csv(lp), pd.read_csv(lm)
    keys = ["controller", "sweep", "value"]
    Pi, Mi = P.set_index(keys).sort_index(), Mt.set_index(keys).sort_index()
    if len(P) == 0 or not Pi.index.equals(Mi.index):
        return False, ["FAIL  LTI row keys differ or table empty"]
    lines, ok_all = [], True
    for c, t in LTI_TOL.items():
        if c not in Pi or c not in Mi:
            lines.append(f"FAIL  LTI column {c} missing")
            ok_all = False
            continue
        a, b = Pi[c].to_numpy(float), Mi[c].to_numpy(float)
        same_pattern = np.array_equal(np.isnan(a), np.isnan(b)) and np.array_equal(np.isposinf(a), np.isposinf(b)) \
            and np.array_equal(np.isneginf(a), np.isneginf(b))
        both = np.isfinite(a) & np.isfinite(b)
        e = float(np.max(np.abs(a[both] - b[both]) / np.maximum(1.0, np.abs(a[both])))) if both.any() else 0.0
        ok = same_pattern and e <= t
        ok_all &= ok
        lines.append(f"{'PASS' if ok else 'FAIL'}  LTI {c:<16s} max rel diff = {e:.2e} (tol {t:g})"
                     + ("" if same_pattern else "  <-- NaN/inf pattern differs"))
    ok_all &= bool((Pi["stable"].astype(bool).to_numpy() == Mi["stable"].astype(bool).to_numpy()).all())
    return ok_all, lines


def run(gate, tol=1e-9):
    d = REPO / "results" / gate
    tables = TABLES.get(gate, [("metrics", ["case", "controller"], 1e-5)])
    ok, lines = X.compare_gate(d, X.expected_ids(gate), tol, table_specs=tables, summary_json=(gate == "g2"))
    if gate == "g7":
        ok_l, l_lines = compare_lti(d)
        ok = ok and ok_l
        aggregate = lines.pop().split("  ", 1)[1]
        lines += l_lines + [f"{'PASS' if ok else 'FAIL'}  {aggregate}"]
    return ok, lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("gate")
    ap.add_argument("--tol", type=float, default=1e-9)
    a = ap.parse_args()
    ok, lines = run(a.gate, a.tol)
    report = "\n".join(lines)
    (REPO / "results" / a.gate / "crosscheck_report.txt").write_text(report + "\n")
    print(report)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
