"""Strict MATLAB <-> Python comparison helpers (Stage 1 hardening).

Every check FAILS rather than skips when something expected is absent:
missing/unexpected trial files, zero comparisons, differing column sets, missing mandatory
columns, length or timestamp mismatch, one-sided NaN, differing failure status/reason.
"""
import json

import numpy as np
import pandas as pd

from .model import REPO

MANDATORY = ["t", "x", "y", "vx", "vy", "alpha", "beta", "alpha_cmd", "beta_cmd", "Xc", "Vc", "ac",
             "x_ref", "y_ref", "eps_rot", "n_contact", "mu_req"]
NAN_ALLOWED = {"eps_rot"}        # NaN by design for the ideal-angle variant; must then be NaN on BOTH sides
T_TOL = 1e-12                     # timestamps are generated as k*dt in both languages
EPS_ROT_TOL = 1e-6                # eps_rot contains finite-difference accelerations
MU_TOL = 1e-6                     # mu_req = |F_t|/N is ill-conditioned where N is small
N_TOL = 1e-6                      # n_contact contains servo angular acceleration (theta'' = -theta'/tau),
                                  # an acceleration-level signal like eps_rot: 1e-6 m/s^2 = 1e-7 g


def fname(cid):
    return cid.replace("+", "p")


def expected_ids(gate):
    """Trial ids that MUST exist for a gate, derived from the shared scenario configuration."""
    cfg = REPO / "config"
    if gate == "g2":
        return [c["id"] for c in json.loads((cfg / "scenarios_g2.json").read_text())["cases"]]
    if gate == "g7":
        R = json.loads((cfg / "robustness_g7.json").read_text())
        return [f"{c['id']}__{case}__{fname(cid)}" for c in R["conditions"] for case in R["cases"]
                for cid in R["controllers"]]
    g = json.loads((cfg / "scenarios_ctrl.json").read_text())["gates"][gate]
    return [f"{case}__{fname(cid)}" for case in g["cases"] for cid in g["controllers"]]


def compare_trajectory(P, Mt, tol):
    """Compare one pair of logged trajectories. Returns (ok, message, per-column max errors)."""
    problems = []
    if set(P.columns) != set(Mt.columns):
        problems.append(f"column sets differ: only python {sorted(set(P.columns) - set(Mt.columns))}, "
                        f"only matlab {sorted(set(Mt.columns) - set(P.columns))}")
    missing = [c for c in MANDATORY if c not in P.columns or c not in Mt.columns]
    if missing:
        problems.append(f"mandatory columns missing: {missing}")
    if len(P) != len(Mt):
        problems.append(f"lengths differ: {len(P)} vs {len(Mt)}")
    if len(P) == 0 or len(Mt) == 0:
        problems.append("empty trajectory")
    errs = {}
    n = min(len(P), len(Mt))
    for c in sorted(set(P.columns) & set(Mt.columns)):
        a, b = P[c].to_numpy(float)[:n], Mt[c].to_numpy(float)[:n]
        na, nb = ~np.isfinite(a), ~np.isfinite(b)
        if (na | nb).any():
            if c not in NAN_ALLOWED:
                problems.append(f"non-finite values in {c}")
            elif not np.array_equal(na, nb):
                problems.append(f"NaN pattern differs in {c}")
        both = ~na & ~nb
        errs[c] = float(np.max(np.abs(a[both] - b[both]))) if both.any() else 0.0
        lim = {"t": T_TOL, "eps_rot": EPS_ROT_TOL, "mu_req": MU_TOL, "n_contact": N_TOL}.get(c, tol)
        if errs[c] > lim:
            problems.append(f"{c}: max|py-ml| = {errs[c]:.3e} > {lim:.1e}")
    ok = not problems
    pos = max(errs.get("x", np.inf), errs.get("y", np.inf))
    msg = (f"rows {len(P)}/{len(Mt)}  max|dpos| = {pos:.2e} m  max|dt| = {errs.get('t', np.inf):.1e} s"
           + ("" if ok else "  <-- " + "; ".join(problems)))
    return ok, msg, errs


def _as_bool(s):
    return s.map(lambda v: v.strip().lower() in ("true", "1") if isinstance(v, str) else bool(v))


def compare_table(P, Mt, keys, rel_tol, name):
    """Compare metrics tables row-by-row on identical key sets and identical column sets."""
    problems = []
    if len(P) == 0 or len(Mt) == 0:
        problems.append("empty table")
    if set(P.columns) != set(Mt.columns):
        problems.append(f"column sets differ: only python {sorted(set(P.columns) - set(Mt.columns))}, "
                        f"only matlab {sorted(set(Mt.columns) - set(P.columns))}")
    if not problems:
        kp = set(map(tuple, P[keys].astype(str).to_numpy()))
        km = set(map(tuple, Mt[keys].astype(str).to_numpy()))
        if kp != km:
            problems.append(f"row keys differ: only python {sorted(kp - km)[:3]}, only matlab {sorted(km - kp)[:3]}")
        if len(kp) != len(P) or len(km) != len(Mt):
            problems.append("duplicate row keys")
    worst = 0.0
    if not problems:
        Pi = P.assign(**{k: P[k].astype(str) for k in keys}).set_index(keys).sort_index()
        Mi = Mt.assign(**{k: Mt[k].astype(str) for k in keys}).set_index(keys).sort_index()
        for c in Pi.columns:
            if c in ("failed", "a1_ok"):
                if not (_as_bool(Pi[c]).to_numpy() == _as_bool(Mi[c]).to_numpy()).all():
                    problems.append(f"{c} differs")
            elif not (pd.api.types.is_numeric_dtype(Pi[c]) and pd.api.types.is_numeric_dtype(Mi[c])):
                # textual on at least one side (pandas may read an all-empty column as float NaN)
                if not (Pi[c].fillna("").astype(str).to_numpy() == Mi[c].fillna("").astype(str).to_numpy()).all():
                    problems.append(f"{c} differs")
            else:
                a, b = Pi[c].to_numpy(float), Mi[c].to_numpy(float)
                if not np.array_equal(np.isnan(a), np.isnan(b)):
                    problems.append(f"NaN pattern differs in {c}")
                both = ~np.isnan(a) & ~np.isnan(b)
                if both.any():
                    e = float(np.max(np.abs(a[both] - b[both]) / np.maximum(1.0, np.abs(a[both]))))
                    worst = max(worst, e)
                    if e > rel_tol:
                        problems.append(f"{c}: rel diff {e:.2e} > {rel_tol:.1e}")
    ok = not problems
    return ok, (f"{'PASS' if ok else 'FAIL'}  {name} table ({len(P)} rows) max rel diff = {worst:.2e}"
                + ("" if ok else "  <-- " + "; ".join(problems)))


def compare_gate(d, expected, tol=1e-9, table_specs=(), summary_json=False):
    """Compare every expected trial of a gate directory. Returns (ok, report_lines)."""
    lines, ok_all = [], True
    if not expected:
        return False, ["FAIL  no expected trials: nothing would be compared"]
    found_py = {f.name[: -len("_python.csv")] for f in d.glob("*_python.csv")}
    found_ml = {f.name[: -len("_matlab.csv")] for f in d.glob("*_matlab.csv")}
    tables = {s[0] for s in table_specs} | {"lti"}
    for extra in sorted((found_py | found_ml) - set(expected) - tables):
        lines.append(f"FAIL  unexpected trial file {extra}")
        ok_all = False
    compared = 0
    for tid in expected:
        fp, fm = d / f"{tid}_python.csv", d / f"{tid}_matlab.csv"
        if not fp.exists() or not fm.exists():
            miss = [s for s, f in (("python", fp), ("matlab", fm)) if not f.exists()]
            lines.append(f"FAIL  {tid:<34s} MISSING {' and '.join(miss)} file")
            ok_all = False
            continue
        ok, msg, _ = compare_trajectory(pd.read_csv(fp), pd.read_csv(fm), tol)
        compared += 1
        ok_all &= ok
        lines.append(f"{'PASS' if ok else 'FAIL'}  {tid:<34s} {msg}")
    for stem, keys, rel in table_specs:
        tp, tm = d / f"{stem}_python.csv", d / f"{stem}_matlab.csv"
        if not tp.exists() or not tm.exists():
            lines.append(f"FAIL  {stem} table MISSING")
            ok_all = False
            continue
        ok, msg = compare_table(pd.read_csv(tp), pd.read_csv(tm), keys, rel, stem)
        ok_all &= ok
        lines.append(msg)
    if summary_json:
        sp, sm = d / "summary_python.json", d / "summary_matlab.json"
        if not sp.exists() or not sm.exists():
            lines.append("FAIL  summary json MISSING")
            ok_all = False
        else:
            A = {r["id"]: r for r in json.loads(sp.read_text())}
            B = {r["id"]: r for r in json.loads(sm.read_text())}
            bad = [i for i in A if i not in B or bool(A[i]["failed"]) != bool(B[i]["failed"])
                   or (A[i]["failed"] and abs(A[i]["fail_time"] - B[i]["fail_time"]) > 1e-9)]
            bad += [i for i in B if i not in A]
            ok = not bad and len(A) > 0 and set(A) == set(expected)
            ok_all &= ok
            lines.append(f"{'PASS' if ok else 'FAIL'}  failure status/time ({len(A)} cases, tol 1e-9 s)"
                         + ("" if ok else f"  <-- {bad or 'case set differs from expected'}"))
    if compared == 0:
        lines.append("FAIL  zero trajectories compared")
        ok_all = False
    lines.append(f"{'PASS' if ok_all else 'FAIL'}  AGGREGATE: {compared}/{len(expected)} expected trajectories compared")
    return ok_all, lines


def compare_dicts(py, ml, atol, keys=None):
    """Compare numeric entries; key sets must match (except 'source'). Raise AssertionError on any failure."""
    lines, failed = [], []
    if keys is None:
        kp, km = set(py) - {"source"}, set(ml) - {"source"}
        if kp != km:
            failed.append("<key sets>")
            lines.append(f"FAIL  key sets differ: only python {sorted(kp - km)}, only matlab {sorted(km - kp)}")
        keys = sorted(kp & km)
    if not keys:
        failed.append("<empty>")
        lines.append("FAIL  nothing to compare")
    for k in keys:
        a = np.atleast_1d(np.asarray(py[k], float))
        b = np.atleast_1d(np.asarray(ml[k], float))
        if a.size == b.size and a.shape != b.shape:
            b = b.reshape(a.shape)  # jsonencode flattens column vectors
        finite = np.all(np.isfinite(a)) and np.all(np.isfinite(b))
        err = float(np.max(np.abs(a - b))) if a.shape == b.shape and finite else np.inf
        ok = err <= atol
        lines.append(f"{'PASS' if ok else 'FAIL'}  {k:<28s} max|py-ml| = {err:.3e}  (tol {atol:.1e})")
        if not ok:
            failed.append(k)
    n_ok = len(keys) - len([f for f in failed if f in keys])
    lines.append(f"{n_ok}/{len(keys)} quantities agree")
    report = "\n".join(lines)
    if failed:
        raise AssertionError(report)
    return report
