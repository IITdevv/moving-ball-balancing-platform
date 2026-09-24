"""Run a gate's controller x case matrix from config/scenarios_ctrl.json (G3-G6).

Outputs in results/<gate>/: <case>__<ctrl>_python.csv (truth log), metrics_python.csv,
<case>_compare.png (all controllers, same limits/reference/noise), optional animations.
"""
import argparse

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, controllers as Ct, metrics, scenarios as Sc, viz
from bbp.simulate import simulate

COLORS = {"PID": "#d62728", "PID+FF": "#ff9896", "LQR-diff": "#1f77b4", "LQR-kf": "#17becf",
          "LQI-diff": "#2ca02c", "LQI-kf": "#98df8a", "LQR-kf+FF": "#9467bd", "LQI-kf+FF": "#8c564b"}


def fname(cid):
    return cid.replace("+", "p")


def compare_figure(case, runs, p, path):
    fig, ax = plt.subplots(2, 2, figsize=(12, 7.5), constrained_layout=True)
    for cid, (log, ctrl, info) in runs.items():
        c = COLORS.get(cid, None)
        er = 1e3 * np.hypot(log["x"] - log["x_ref"], log["y"] - log["y_ref"])
        ax[0, 0].plot(log["t"], 1e3 * log["x"], color=c, label=f"{cid} x")
        ax[0, 0].plot(log["t"], 1e3 * log["y"], color=c, ls="--", label=f"{cid} y")
        ax[1, 0].plot(log["t"], er, color=c, label=cid + (" (FAILED)" if info["failed"] else ""))
        ax[0, 1].plot(1e3 * log["x"], 1e3 * log["y"], color=c, label=cid)
        ax[1, 1].plot(ctrl["t"], np.rad2deg(ctrl["alpha_cmd"]), color=c, label=f"{cid} α_cmd")
        ax[1, 1].plot(ctrl["t"], np.rad2deg(ctrl["beta_cmd"]), color=c, ls="--", label=f"{cid} β_cmd")
    log0 = next(iter(runs.values()))[0]
    ax[0, 0].plot(log0["t"], 1e3 * log0["x_ref"], "k:", lw=1, label="x_ref")
    ax[0, 0].plot(log0["t"], 1e3 * log0["y_ref"], "k-.", lw=1, label="y_ref")
    ax[0, 1].plot(1e3 * log0["x_ref"], 1e3 * log0["y_ref"], "k:", lw=1, label="reference")
    lim = np.rad2deg(p["plate"]["tilt_limit"])
    for s in (-1, 1):
        ax[1, 1].axhline(s * lim, color="k", ls=":", lw=0.8)
    ax[0, 0].set(ylabel="ball position [mm]", xlabel="t [s]")
    ax[1, 0].set(ylabel="radial error [mm]", xlabel="t [s]", yscale="log", ylim=(1e-2, None))
    Lmm = 1e3 * p["plate"]["half_width"]
    ax[0, 1].add_patch(plt.Rectangle((-1e3 * p["rim"],) * 2, 2e3 * p["rim"], 2e3 * p["rim"], fc="none", ec="k", ls=":", lw=0.8))
    ax[0, 1].set(xlabel="x [mm]", ylabel="y [mm]", xlim=(-Lmm, Lmm), ylim=(-Lmm, Lmm), aspect="equal",
                 title="tray-plane path (dotted = rim limit)")
    ax[1, 1].set(ylabel="commanded tilt [deg]", xlabel="t [s]")
    for a in ax.flat:
        a.grid(alpha=0.3)
        a.legend(fontsize=6, ncol=2)
    fig.suptitle(f"{case['id']} ({case['kind']}), truth plant = full rotating-plate model + servo, identical limits/reference/noise", fontsize=10)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("gate")
    ap.add_argument("--animate", nargs="*", default=[], help="entries case:ctrl")
    a = ap.parse_args()
    S = Sc.load()
    g = S["gates"][a.gate]
    p = M.load_params()
    out = M.REPO / "results" / a.gate
    out.mkdir(parents=True, exist_ok=True)
    cases = {c["id"]: c for c in S["cases"]}
    rows = []
    for cid_case in g["cases"]:
        case = cases[cid_case]
        N = int(round(case["T"] / p["sensor"]["sample_time"]))
        nz = Sc.noise(S, p, N) if g["noise"] else None
        runs = {}
        for cid in g["controllers"]:
            ctrl = Ct.make_controller(cid, p)
            log, clog, info = simulate(p, ctrl, Sc.profile(case, p), case["T"], Sc.z0(case),
                                       ref_fun=Sc.ref_fun(case), noise=nz, drop=Sc.drop_mask(case, N),
                                       variant=g.get("variant", "full"))
            runs[cid] = (log, clog, info)
            # reduced (quasi-static) model with identical inputs -> assumption-A1 deviation
            log_q, _, _ = simulate(p, Ct.make_controller(cid, p), Sc.profile(case, p), case["T"], Sc.z0(case),
                                   ref_fun=Sc.ref_fun(case), noise=nz, drop=Sc.drop_mask(case, N), variant="servo")
            log.to_csv(out / f"{case['id']}__{fname(cid)}_python.csv", index=False, float_format="%.17g")
            m = metrics.compute(log, clog, info, p, case["kind"], case.get("t_eval_start", 0.0),
                                case.get("ref", {}).get("t_step"))
            rows.append(dict(case=case["id"], controller=cid, **m, **metrics.a1_check(log_q, log)))
            if f"{case['id']}:{cid}" in a.animate:
                viz.animate(log, info, p, f"{a.gate.upper()} {case['id']} — {cid} (full-model plant{', noisy camera' if g['noise'] else ''})",
                            out / f"{case['id']}__{fname(cid)}_python.mp4")
        compare_figure(case, runs, p, out / f"{case['id']}_compare.png")
    df = pd.DataFrame(rows)
    df.to_csv(out / "metrics_python.csv", index=False, float_format="%.6g")
    with pd.option_context("display.width", 250, "display.max_columns", 30):
        print(df[["case", "controller", "failed", "a1_ok", "a1_dev_max_mm", "rmse_mm", "peak_err_mm", "settle_s", "overshoot_pct",
                  "tilt_rms_deg", "sat_time_s", "terminal_mm", "est_vel_rmse_mms", "eps_rot_rms"]].round(3).to_string(index=False))


if __name__ == "__main__":
    main()
