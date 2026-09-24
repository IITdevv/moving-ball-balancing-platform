"""Stage 2: contact / rolling feasibility and servo-model sensitivity.

Every G4-G6 trial is run on the truth plant with (a) the first-order servo used for all reported
results ('full') and (b) the second-order, acceleration-bounded servo sensitivity variant ('full2').
Controllers, noise and scenarios are identical. Reports min normal force, max friction coefficient
needed for pure rolling, the first-order impulse diagnostic, failures and performance.
Output: results/stage2/contact_study.csv (+ a figure). mu_s used for flags is PROVISIONAL.
"""
import json

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, controllers as Ct, metrics, scenarios as Sc
from bbp.simulate import simulate

OUT = M.REPO / "results" / "stage2"


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    S = Sc.load()
    cases = {c["id"]: c for c in S["cases"]}
    rows = []
    for gate in ("g4", "g5", "g6"):
        g = S["gates"][gate]
        for cname in g["cases"]:
            case = cases[cname]
            N = int(round(case["T"] / p["sensor"]["sample_time"]))
            nz = Sc.noise(S, p, N) if g["noise"] else None
            for cid in g["controllers"]:
                for variant in ("full", "full2"):
                    log, clog, info = simulate(p, Ct.make_controller(cid, p), Sc.profile(case, p), case["T"], Sc.z0(case),
                                               ref_fun=Sc.ref_fun(case), noise=nz, drop=Sc.drop_mask(case, N), variant=variant)
                    m = metrics.compute(log, clog, info, p, case["kind"], case.get("t_eval_start", 0.0),
                                        case.get("ref", {}).get("t_step"))
                    rows.append(dict(gate=gate, case=cname, controller=cid, servo=variant, failed=info["failed"],
                                     fail_reason=info["fail_reason"], fail_time=info["fail_time"],
                                     n_contact_min=info["n_contact_min"], mu_req_max=info["mu_req_max"],
                                     impulse_sep_mm_s=1e3 * info["impulse_sep_max"], peak_err_mm=m["peak_err_mm"],
                                     rmse_mm=m["rmse_mm"], tilt_rms_deg=m["tilt_rms_deg"]))
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "contact_study.csv", index=False, float_format="%.6g")

    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8), constrained_layout=True)
    for v, c, mk in (("full", "#2a78d6", "o"), ("full2", "#1baf7a", "s")):
        d = df[df.servo == v]
        lab = "first-order servo (reported results)" if v == "full" else "second-order servo (sensitivity)"
        ax[0].scatter(np.arange(len(d)), d.n_contact_min, s=12, color=c, marker=mk, label=lab)
        ax[1].scatter(np.arange(len(d)), np.minimum(d.mu_req_max, 1.0), s=12, color=c, marker=mk, label=lab)
    ax[0].axhline(0, color="k", lw=0.8)
    ax[0].axhline(p["gravity"], color="0.5", ls=":", lw=0.8)
    ax[0].set(ylabel="min N/m over the run [m/s²]", xlabel="trial (G4, G5, G6 order)")
    ax[1].axhline(p["contact"]["mu_s_provisional"], color="r", ls="--", lw=0.8, label="provisional μ_s")
    ax[1].set(ylabel="max μ required (clipped at 1)", xlabel="trial (G4, G5, G6 order)")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(fontsize=7)
    fig.savefig(OUT / "contact_study.png", dpi=150)
    plt.close(fig)

    pd.set_option("display.width", 250)
    for v in ("full", "full2"):
        d = df[df.servo == v]
        print(f"== servo={v}: {len(d)} trials, failures {int(d.failed.sum())} "
              f"({d[d.failed].fail_reason.value_counts().to_dict()}), min N/m {d.n_contact_min.min():.2f}, "
              f"max mu_req (finite) {d.mu_req_max[d.mu_req_max < 1e5].max():.3f}, "
              f"max impulse sep {d.impulse_sep_mm_s.max():.1f} mm/s")
    print(df[df.failed | (df.n_contact_min < 5)].round(3).to_string(index=False))
    summary = {v: dict(trials=int((df.servo == v).sum()), failures=int(df[df.servo == v].failed.sum()),
                       reasons=df[(df.servo == v) & df.failed].fail_reason.value_counts().to_dict(),
                       n_contact_min=float(df[df.servo == v].n_contact_min.min()))
               for v in ("full", "full2")}
    (OUT / "contact_study_summary.json").write_text(json.dumps(summary, indent=2))




def full2_crosscheck():
    """Python side of the 'full2' MATLAB/Python cross-check (MATLAB: stage2_full2_check.m)."""
    from bbp import crosscheck as X
    p = M.load_params()
    S = Sc.load()
    cases = {c["id"]: c for c in S["cases"]}
    ok_all, lines = True, []
    for cname, cid in (("S1a", "LQR-kf"), ("S4scurve", "LQR-kf+FFp")):
        case = cases[cname]
        N = int(round(case["T"] / p["sensor"]["sample_time"]))
        log, _, _ = simulate(p, Ct.make_controller(cid, p), Sc.profile(case, p), case["T"], Sc.z0(case),
                             ref_fun=Sc.ref_fun(case), noise=Sc.noise(S, p, N), drop=Sc.drop_mask(case, N), variant="full2")
        tid = f"{cname}__{cid.replace('+', 'p')}__full2"
        log.to_csv(OUT / f"{tid}_python.csv", index=False, float_format="%.17g")
        ml = OUT / f"{tid}_matlab.csv"
        if not ml.exists():
            lines.append(f"FAIL  {tid} MATLAB file missing")
            ok_all = False
            continue
        ok, msg, _ = X.compare_trajectory(log, pd.read_csv(ml), 1e-9)
        ok_all &= ok
        lines.append(f"{'PASS' if ok else 'FAIL'}  {tid:<34s} {msg}")
    (OUT / "full2_crosscheck_report.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return ok_all


if __name__ == "__main__":
    import sys
    main()
    sys.exit(0 if full2_crosscheck() else 1)
