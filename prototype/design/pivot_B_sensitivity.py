"""Focused pivot-offset check for mount option B (h_p = 10.8, 11.3, 11.9 mm; 0 and 10 mm for reference)
on the most demanding scenarios in which the reference controllers are valid in sim-v1.0.

Experimental offset model (prototype/model/exp_model.py) inside the frozen engine, controllers,
scenarios and noise. Both servo models. Writes prototype/design/results/pivot_B_sensitivity/.
Run: .venv/bin/python prototype/design/pivot_B_sensitivity.py
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

from bbp import model as M, controllers as Ct, scenarios as Sc, metrics
from bbp.simulate import simulate

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "model"))
import exp_model as E  # noqa: E402

OUT = Path(__file__).resolve().parent / "results" / "pivot_B_sensitivity"
OFFSETS_MM = [0.0, 10.0, 10.8, 11.3, 11.9]
# largest regulation offset, circle tracking, dropouts, carriage moves (S-curve and trapezoid), with and
# without command shaping; all valid under both servo models in sim-v1.0 (results/stage3/validity.csv)
RUNS = [("S1d", "LQR-kf"), ("S1d", "LQR-kf+SR"), ("S2circ", "LQR-kf"), ("S2circ", "LQR-kf+SR"),
        ("S5b", "LQR-kf"), ("S5b", "LQR-kf+SR"), ("S4scurve", "LQR-kf"), ("S4scurve", "LQR-kf+FFp"),
        ("S4scurve", "LQR-kf+FFp+SR"), ("S4trap", "LQR-kf+FFp"), ("S4trap", "LQR-kf+FFp+SR")]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    S = Sc.load()
    cases = {c["id"]: c for c in S["cases"]}
    mu_s = p["contact"]["mu_s_provisional"]
    rows = []
    for hmm in OFFSETS_MM:
        for cname, cid in RUNS:
            case = cases[cname]
            N = int(round(case["T"] / p["sensor"]["sample_time"]))
            for variant in ("full", "full2"):
                z0 = Sc.z0(case) if variant == "full" else np.r_[Sc.z0(case), 0.0, 0.0]
                with E.pivot_offset(hmm / 1e3):
                    log, clog, info = simulate(p, Ct.make_controller(cid, p), Sc.profile(case, p), case["T"], z0,
                                               ref_fun=Sc.ref_fun(case), noise=Sc.noise(S, p, N), drop=Sc.drop_mask(case, N),
                                               variant=variant)
                m = metrics.compute(log, clog, info, p, case["kind"], case.get("t_eval_start", 0.0), case.get("ref", {}).get("t_step"))
                rows.append(dict(h_mm=hmm, case=cname, controller=cid, servo=variant, failed=info["failed"],
                                 fail_reason=info["fail_reason"], peak_err_mm=m["peak_err_mm"], rmse_mm=m["rmse_mm"],
                                 n_contact_min=info["n_contact_min"], mu_req_max=info["mu_req_max"],
                                 friction_margin=mu_s - info["mu_req_max"]))
        print(f"h = {hmm} mm done", flush=True)
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "runs.csv", index=False, float_format="%.6g")
    base = df[df.h_mm == 0].set_index(["case", "controller", "servo"])
    summ = {}
    for h in OFFSETS_MM:
        d = df[df.h_mm == h]
        ch = [100 * (r.peak_err_mm / base.loc[(r.case, r.controller, r.servo)].peak_err_mm - 1) for r in d.itertuples()]
        sh = d[d.controller.str.contains("SR")]
        un = d[~d.controller.str.contains("SR")]
        summ[str(h)] = dict(failures=int(d.failed.sum()), failed_runs=d[d.failed][["case", "controller", "servo", "fail_reason"]].values.tolist(),
                            worst_peak_change_pct=float(max(ch)), median_peak_change_pct=float(np.median(ch)),
                            S4scurve_FFp_peak_mm=d[(d.case == "S4scurve") & (d.controller == "LQR-kf+FFp")].set_index("servo").peak_err_mm.to_dict(),
                            S4scurve_FFp_SR_peak_mm=d[(d.case == "S4scurve") & (d.controller == "LQR-kf+FFp+SR")].set_index("servo").peak_err_mm.to_dict(),
                            mu_req_max_unshaped=float(un.mu_req_max.max()), mu_req_max_shaped=float(sh.mu_req_max.max()),
                            min_friction_margin_unshaped=float(un.friction_margin.min()), min_friction_margin_shaped=float(sh.friction_margin.min()),
                            N_min_unshaped=float(un.n_contact_min.min()), N_min_shaped=float(sh.n_contact_min.min()))
    (OUT / "summary.json").write_text(json.dumps(summ, indent=1, default=float))
    print(json.dumps(summ, indent=1, default=float))


if __name__ == "__main__":
    main()
