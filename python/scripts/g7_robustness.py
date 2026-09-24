"""G7: linear loop analysis (S/T singular values, margins vs latency and servo lag) and the nonlinear
one-at-a-time robustness grid from config/robustness_g7.json. Truth plant = full model."""
import json

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, controllers as Ct, lti, metrics, scenarios as Sc
from bbp.simulate import simulate

OUT = M.REPO / "results" / "g7"
COL = {"PID": "#d62728", "LQR-diff": "#1f77b4", "LQR-kf": "#17becf", "LQI-kf": "#2ca02c", "LQRs-kf": "#9467bd"}


def lti_part(R, p):
    rows = []
    Ts = p["sensor"]["sample_time"]
    for cid in R["lti"]["controllers"]:
        ctrl = lti.controller_ss(cid, p)
        for kind, vals in (("latency", R["lti"]["latency"]), ("tau", R["lti"]["tau"])):
            for v in vals:
                pt = M.load_params(overrides={"actuator.tau": v}) if kind == "tau" else p
                plant = lti.plant_ss(pt, servo=True, latency=v if kind == "latency" else 0)
                rho = float(np.max(np.abs(np.linalg.eigvals(lti.closed_loop_A(ctrl, plant)))))
                w, sS, sT, L11 = lti.loop_analysis(ctrl, plant, Ts)
                m = lti.siso_margins(w, L11, Ts)
                if rho >= 1:                      # nominally unstable loop: margins are not defined
                    m.update(gm_up_db=np.nan, gm_down_db=np.nan)
                rows.append(dict(controller=cid, sweep=kind, value=v, spectral_radius=rho, stable=rho < 1,
                                 Ms=sS[:, 0].max(), Mt=sT[:, 0].max(), **m))
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "lti_python.csv", index=False, float_format="%.8g")
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    plant = lti.plant_ss(p, servo=True)
    for cid in R["lti"]["controllers"]:
        w, sS, sT, _ = lti.loop_analysis(lti.controller_ss(cid, p), plant, Ts)
        ax[0].semilogx(w, 20 * np.log10(sS[:, 0]), color=COL[cid], label=f"{cid} (Ms = {sS[:, 0].max():.2f})")
        ax[1].semilogx(w, 20 * np.log10(sT[:, 0]), color=COL[cid], label=f"{cid} (Mt = {sT[:, 0].max():.2f})")
    for a, t in zip(ax, ("σ_max S_i (input sensitivity)", "σ_max T_i (input complementary sensitivity)")):
        a.set(xlabel="ω [rad/s]", ylabel="dB", title=t)
        a.axvline(np.pi / Ts, color="k", ls=":", lw=0.8)
        a.grid(alpha=0.3, which="both")
        a.legend(fontsize=8)
    fig.suptitle("Loop broken at the plant input; nominal servo plant (τ = 40 ms), Ts = 20 ms, no latency", fontsize=10)
    fig.savefig(OUT / "sigma_ST.png", dpi=150)
    plt.close(fig)
    return df


def grid_part(R, p):
    S = Sc.load()
    cases = {c["id"]: c for c in S["cases"]}
    rows = []
    for cond in R["conditions"]:
        pt = M.load_params(overrides=dict(cond["overrides"]))
        # design-side overrides: limits the real designer knows (e.g. the actual tilt stop); gains unchanged
        pdz = M.load_params(overrides=dict(cond.get("design_overrides", [])))
        for cname in R["cases"]:
            case = cases[cname]
            N = int(round(case["T"] / p["sensor"]["sample_time"]))
            for cid in R["controllers"]:
                log, clog, info = simulate(pt, Ct.make_controller(cid, pdz), Sc.profile(case, p), case["T"], Sc.z0(case),
                                           ref_fun=Sc.ref_fun(case), noise=Sc.noise(S, pt, N), variant="full",
                                           ac_gain=cond.get("ac_gain", 1.0))
                log.to_csv(OUT / f"{cond['id']}__{cname}__{cid.replace('+', 'p')}_python.csv", index=False, float_format="%.17g")
                m = metrics.compute(log, clog, info, pt, case["kind"], case.get("t_eval_start", 0.0))
                rows.append(dict(condition=cond["id"], case=cname, controller=cid, **m))
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "robust_python.csv", index=False, float_format="%.6g")
    return df


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    R = json.loads((M.REPO / "config" / "robustness_g7.json").read_text())
    p = M.load_params()
    d1 = lti_part(R, p)
    pd.set_option("display.width", 250)
    print(d1.round(3).to_string(index=False))
    d2 = grid_part(R, p)
    print(d2[["condition", "case", "controller", "failed", "fail_reason", "rmse_mm", "peak_err_mm", "settle_s",
              "tilt_rms_deg", "sat_time_s", "terminal_mm"]].round(2).to_string(index=False))


if __name__ == "__main__":
    main()
