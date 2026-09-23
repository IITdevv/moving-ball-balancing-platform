"""Actuator sizing: how much tilt range, rate and acceleration the moving-base task needs.

Sweeps the mechanical tilt limit (known to both the controller and the truth plant) for the
S-curve carriage move at full and half aggressiveness, and records the peak tilt, rate and angular
acceleration the servos must deliver. Truth plant = full model, camera noise sigma = 1 mm.
"""
import json

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, controllers as Ct, metrics, scenarios as Sc, trajectories as T
from bbp.simulate import simulate, rot_validity_from_log

OUT = M.REPO / "results" / "sizing"
LIMITS_DEG = [6, 8, 10, 11, 12, 13, 15, 18, 20]
SCALES = [1.0, 0.5]
CTRLS = ["LQR-kf+FFp", "LQRs-kf+FFp", "PID+FF"]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    S = Sc.load()
    rows = []
    for scale in SCALES:
        for lim in LIMITS_DEG:
            p = M.load_params(overrides={"plate.tilt_limit": np.deg2rad(lim)})
            prof = T.out_and_back("scurve", p, scale=scale)
            Tend = prof.duration + 0.7
            nz = Sc.noise(S, p, int(round(Tend / p["sensor"]["sample_time"])))
            for cid in CTRLS:
                log, clog, info = simulate(p, Ct.make_controller(cid, p), prof, Tend, np.zeros(7),
                                           noise=nz, variant="full")
                m = metrics.compute(log, clog, info, p, "reg")
                rate = M.servo_rates(log[["alpha", "beta"]].to_numpy(), log[["alpha_cmd", "beta_cmd"]].to_numpy(), p)
                dt = p["simulation"]["dt_integrator"]
                h = int(round(p["sensor"]["sample_time"] / dt / 2))
                acc = (np.roll(rate, -h, 0) - np.roll(rate, h, 0))[h:-h] / (2 * h * dt)
                rows.append(dict(a_max=p["carriage"]["a_max"] * scale, tilt_limit_deg=lim, controller=cid,
                                 failed=info["failed"], peak_err_mm=m["peak_err_mm"], rmse_mm=m["rmse_mm"],
                                 sat_time_s=m["sat_time_s"],
                                 peak_tilt_deg=float(np.rad2deg(np.max(np.abs(log[["alpha", "beta"]].to_numpy())))),
                                 peak_rate_rad_s=float(np.max(np.abs(rate))),
                                 peak_ang_acc_rad_s2=float(np.max(np.abs(acc)))))
                print(rows[-1])
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "tilt_sweep_python.csv", index=False, float_format="%.6g")

    g = 9.81
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2), constrained_layout=True)
    for scale, ls in zip(SCALES, ("-", "--")):
        amax = 2.0 * scale
        for cid, c in zip(CTRLS, ("#9467bd", "#17becf", "#d62728")):
            d = df[(df.a_max == amax) & (df.controller == cid)]
            ax[0].plot(d.tilt_limit_deg, d.peak_err_mm, ls, marker="o", ms=3, color=c, label=f"{cid}, a_max={amax:g} m/s²")
        ax[0].axvline(np.rad2deg(np.arctan(amax / g)), color="k", ls=ls, lw=0.8)
    ax[0].axhline(1e3 * M.load_params()["rim"], color="k", ls=":", lw=0.8)
    ax[0].text(15.2, 84, "rim", fontsize=8)
    ax[0].set(xlabel="mechanical tilt limit [deg]", ylabel="peak ball displacement [mm]", yscale="log",
              title="Vertical lines: atan(a_max/g), the tilt needed just to cancel ac")
    ax[0].legend(fontsize=7)
    a = np.linspace(0, 4, 200)
    ax[1].plot(a, np.rad2deg(np.arctan(a / g)), "k")
    for lim in (8, 15, 20):
        ax[1].axhline(lim, color="0.6", ls=":", lw=0.8)
        ax[1].text(3.3, lim + 0.3, f"{lim}° limit", fontsize=8)
    ax[1].set(xlabel="carriage acceleration a_c [m/s²]", ylabel="required feedforward tilt [deg]",
              title="Quasi-static requirement tan α = a_c / g")
    for x in ax:
        x.grid(alpha=0.3, which="both")
    fig.savefig(OUT / "tilt_sizing.png", dpi=150)
    plt.close(fig)
    (OUT / "requirements.json").write_text(json.dumps(dict(
        max_cancellable_ac_at_15deg=g * np.tan(np.deg2rad(15)),
        nominal=df[(df.a_max == 2.0) & (df.tilt_limit_deg == 15)].to_dict(orient="records")), indent=2))


if __name__ == "__main__":
    main()
