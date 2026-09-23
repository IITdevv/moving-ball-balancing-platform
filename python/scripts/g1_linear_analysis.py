"""G1: print the linear-model analysis, export it, and compare against the MATLAB export if present."""
import json

import numpy as np

from bbp import model as M
from bbp.crosscheck import compare_dicts

OUT = M.REPO / "results" / "g1"


def main():
    p = M.load_params()
    r = M.analyze_linear_model(p)
    Ad, Bd, Ed = M.c2d(r["A"], r["B"], r["E"], p["sensor"]["sample_time"])
    A6, B6, _, _, E6 = M.linear_servo_model(p)
    eig6 = np.sort(np.linalg.eigvals(A6).real)
    print(f"gamma = {p['gamma']:.6f}, k = {p['k']:.6f} m/s^2/rad")
    print("eig(A) =", r["eig"], " rank ctrb =", r["rank_ctrb"], " rank obsv =", r["rank_obsv"],
          " geometric multiplicity of 0 =", r["geometric_mult_zero"])
    print("eig(A6 servo) =", eig6)
    out = {k: np.asarray(v).tolist() for k, v in dict(
        A=r["A"], B=r["B"], C=r["C"], D=r["D"], E=r["E"], Ad=Ad, Bd=Bd, Ed=Ed,
        A6=A6, B6=B6, E6=E6, rank_ctrb=r["rank_ctrb"], rank_obsv=r["rank_obsv"], eig6=eig6).items()}
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "linear_model_python.json").write_text(json.dumps(dict(source="python", **out), indent=2))
    ml = OUT / "linear_model_matlab.json"
    if ml.exists():
        report = compare_dicts(out, json.loads(ml.read_text()), atol=1e-12)
        (OUT / "crosscheck_report.txt").write_text(report)
        print(report)
    else:
        print("MATLAB export not found; run matlab/analysis/g1_linear_analysis.m first.")


if __name__ == "__main__":
    main()
