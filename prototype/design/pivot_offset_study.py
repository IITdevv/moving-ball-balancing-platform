"""Consequences of the U-joint centre sitting h_p below the contact surface (prototype workstream).

Uses the experimental offset model (prototype/model/exp_model.py, verified against an independent
inertial reference) inside the frozen sim-v1.0 engine, controllers and scenarios. Nothing in the
baseline is modified. Writes prototype/design/results/pivot_offset/.
Run: .venv/bin/python prototype/design/pivot_offset_study.py
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, controllers as Ct, scenarios as Sc, trajectories as T, metrics
from bbp.simulate import simulate, OpenLoop

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "model"))
import exp_model as E  # noqa: E402

OUT = Path(__file__).resolve().parent / "results" / "pivot_offset"
OFFSETS_MM = [0, 5, 10, 15, 20, 30]
RUNS = [("S1a", "LQR-kf"), ("S1a", "LQR-kf+SR"), ("S2circ", "LQR-kf"), ("S2circ", "LQR-kf+SR"),
        ("S4scurve", "LQR-kf"), ("S4scurve", "LQR-kf+FFp"), ("S4scurve", "LQR-kf+FFp+SR")]


def closed_loop(p, S, cases, h):
    rows = []
    for cname, cid in RUNS:
        case = cases[cname]
        N = int(round(case["T"] / p["sensor"]["sample_time"]))
        for variant in ("full", "full2"):
            z0 = Sc.z0(case)
            if variant == "full2":
                z0 = np.r_[z0, 0.0, 0.0]
            with E.pivot_offset(h):
                log, clog, info = simulate(p, Ct.make_controller(cid, p), Sc.profile(case, p), case["T"], z0,
                                           ref_fun=Sc.ref_fun(case), noise=Sc.noise(S, p, N), drop=Sc.drop_mask(case, N),
                                           variant=variant)
            m = metrics.compute(log, clog, info, p, case["kind"], case.get("t_eval_start", 0.0), case.get("ref", {}).get("t_step"))
            rows.append(dict(h_mm=1e3 * h, case=cname, controller=cid, servo=variant, failed=info["failed"],
                             fail_reason=info["fail_reason"], peak_err_mm=m["peak_err_mm"], rmse_mm=m["rmse_mm"],
                             n_contact_min=info["n_contact_min"], mu_req_max=info["mu_req_max"],
                             impulse_sep_mm_s=1e3 * info["impulse_sep_max"]))
    return rows


def open_loop(p, h):
    prof = T.out_and_back("scurve", p)
    ff = OpenLoop(lambda t, ac: [np.arctan(ac / p["gravity"]), 0.0])
    with E.pivot_offset(h):
        log, _, info = simulate(p, ff, prof, 7.0, np.zeros(7), variant="full")
    return dict(h_mm=1e3 * h, ff_only_peak_mm=1e3 * float(np.max(np.abs(log["x"]))), failed=info["failed"])


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    S = Sc.load()
    cases = {c["id"]: c for c in S["cases"]}
    r = p["ball"]["radius"]
    lim = p["plate"]["tilt_limit"]
    rows, ol = [], []
    for hmm in OFFSETS_MM:
        h = hmm / 1e3
        rows += closed_loop(p, S, cases, h)
        ol.append(open_loop(p, h))
        print(f"h = {hmm} mm done", flush=True)
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "closed_loop.csv", index=False, float_format="%.6g")
    pd.DataFrame(ol).to_csv(OUT / "open_loop.csv", index=False, float_format="%.6g")

    kin = [dict(h_mm=hmm, kick_scale=(r + hmm / 1e3) / r,
                ball_world_shift_at_15deg_mm=1e3 * (hmm / 1e3) * np.sin(lim),
                contact_plane_rise_mm=hmm) for hmm in OFFSETS_MM]
    pd.DataFrame(kin).to_csv(OUT / "kinematics.csv", index=False, float_format="%.4g")

    # relative change vs h = 0 for the key runs
    base = df[df.h_mm == 0].set_index(["case", "controller", "servo"])
    rel = []
    for _, row in df[df.h_mm > 0].iterrows():
        b = base.loc[(row.case, row.controller, row.servo)]
        rel.append(dict(h_mm=row.h_mm, case=row.case, controller=row.controller, servo=row.servo, failed=row.failed,
                        peak_change_pct=100 * (row.peak_err_mm / b.peak_err_mm - 1),
                        rmse_change_pct=100 * (row.rmse_mm / b.rmse_mm - 1),
                        mu_req_max=row.mu_req_max, mu_req_max_h0=b.mu_req_max,
                        n_contact_min=row.n_contact_min, n_contact_min_h0=b.n_contact_min))
    pd.DataFrame(rel).to_csv(OUT / "change_vs_zero_offset.csv", index=False, float_format="%.4g")

    summary = dict(
        offsets_mm=OFFSETS_MM,
        any_failure_by_h={int(h): bool(df[df.h_mm == h].failed.any()) for h in OFFSETS_MM},
        worst_peak_change_pct_by_h={int(h): float(pd.DataFrame(rel)[pd.DataFrame(rel).h_mm == h].peak_change_pct.max()) for h in OFFSETS_MM[1:]},
        worst_mu_req_by_h={int(h): float(df[(df.h_mm == h) & ~df.failed].mu_req_max.max()) for h in OFFSETS_MM},
        min_N_by_h={int(h): float(df[(df.h_mm == h) & ~df.failed].n_contact_min.min()) for h in OFFSETS_MM},
        open_loop_ff_only_peak_mm={int(o["h_mm"]): o["ff_only_peak_mm"] for o in ol})
    (OUT / "summary.json").write_text(json.dumps(summary, indent=1))

    fig, ax = plt.subplots(1, 3, figsize=(10.5, 3.0))
    cols = {"LQR-kf": "#2a78d6", "LQR-kf+FFp": "#1baf7a", "LQR-kf+FFp+SR": "#eda100", "LQR-kf+SR": "#e87ba4"}
    d4 = df[(df.case == "S4scurve")]
    for cid, c in cols.items():
        for sv, ls in (("full", "-"), ("full2", "--")):
            d = d4[(d4.controller == cid) & (d4.servo == sv)]
            if len(d):
                ax[0].plot(d.h_mm, d.peak_err_mm, ls, color=c, marker="o", ms=3, label=f"{cid} ({'1st' if sv == 'full' else '2nd'}-order)")
    ax[0].set(xlabel="pivot offset h_p [mm]", ylabel="S4 peak displacement [mm]")
    ax[0].legend(fontsize=6, frameon=False)
    for sv, ls in (("full", "-"), ("full2", "--")):
        d = df[(df.servo == sv) & ~df.failed].groupby("h_mm")
        ax[1].plot(d.mu_req_max.max().index, d.mu_req_max.max().values, ls, marker="o", ms=3, color="#2a78d6",
                   label=f"max μ_req ({'1st' if sv == 'full' else '2nd'}-order)")
    ax[1].axhline(p["contact"]["mu_s_provisional"], color="#c00000", ls=":", lw=0.8, label="assumed μ_s")
    ax[1].set(xlabel="pivot offset h_p [mm]", ylabel="max friction demand")
    ax[1].legend(fontsize=6, frameon=False)
    o = pd.DataFrame(ol)
    ax[2].plot(o.h_mm, o.ff_only_peak_mm, "o-", color="#52514e")
    ax[2].set(xlabel="pivot offset h_p [mm]", ylabel="open-loop FF-only drift [mm]")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "pivot_offset.png", dpi=160)
    plt.close(fig)
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
