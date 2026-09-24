"""Stage 5: servo, push-rod and support loads from simulated trajectories + linkage workspace check +
carriage/belt and camera requirements. Writes results/stage5/ and prints a summary.

Dynamic loads use the shape2 gate logs (second-order, acceleration-bounded servo; with and without
command shaping) because the first-order servo's instantaneous rate jumps imply unbounded angular
acceleration and therefore unbounded torque. Every mass/inertia is ASSUMED (config 'hardware').
"""
import json

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, hardware as H, scenarios as Sc

OUT = M.REPO / "results" / "stage5"


def loads_from_log(p, tray, log):
    t = log["t"].to_numpy()
    dt = t[1] - t[0]
    a, b = log["alpha"].to_numpy(), log["beta"].to_numpy()
    ad, bd = np.gradient(a, dt), np.gradient(b, dt)
    add, bdd = np.gradient(ad, dt), np.gradient(bd, dt)
    m_b, r = p["ball"]["mass"], p["ball"]["radius"]
    lh = p["mechanism"]["horn_length"]
    rows = []
    for i in range(len(t)):
        q = np.array([log["x"].iat[i], log["y"].iat[i], log["vx"].iat[i], log["vy"].iat[i], log["w_n"].iat[i]])
        N, Ft = M.contact_full(q, a[i], b[i], ad[i], bd[i], add[i], bdd[i], log["ac"].iat[i], p)
        F_T = m_b * np.array([Ft[0], Ft[1], N])                           # ball contact force (on ball), tray frame
        tau, J, L = H.servo_torques(p, tray, a[i], b[i], ad[i], bd[i], add[i], bdd[i], log["ac"].iat[i], q[:2], F_T)
        hd = np.linalg.solve(J, [ad[i], bd[i]])                           # horn angular velocities
        ta = np.radians(H.transmission_angles(L))
        rod = np.abs(tau) / (lh * np.sin(ta))
        # support (U-joint + rods) resultant: m_tray (a_cm - g) + ball force on tray, world frame
        R = M.rotation(a[i], b[i])
        W, Wd = M._omega(b[i], ad[i], bd[i], add[i], bdd[i])
        rcm = np.array([0, 0, tray["z_cm"]])
        a_cm = np.array([log["ac"].iat[i], 0, 0]) + R @ (np.cross(Wd, rcm) + np.cross(W, np.cross(W, rcm)))
        Fsup = tray["mass"] * (a_cm - np.array([0, 0, -p["gravity"]])) + R @ F_T
        rows.append((abs(tau[0]), abs(tau[1]), abs(hd[0]), abs(hd[1]), rod[0], rod[1], np.linalg.norm(Fsup)))
    A = np.array(rows)
    return dict(tau_peak=A[:, :2].max(), tau_rms=np.sqrt(np.mean(A[:, :2] ** 2)), horn_speed_peak=A[:, 2:4].max(),
                rod_force_peak=A[:, 4:6].max(), support_force_peak=A[:, 6].max(),
                tilt_acc_peak=float(np.max(np.hypot(add, bdd))))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    tray = H.tray_properties(p)
    S = Sc.load()
    g = S["gates"]["shape2"]
    val = pd.read_csv(M.REPO / "results" / "stage3" / "validity.csv")
    rows = []
    for case in g["cases"]:
        for cid in g["controllers"]:
            log = pd.read_csv(M.REPO / "results" / "shape2" / f"{case}__{cid.replace('+', 'p')}_python.csv")
            v = val[(val.gate == "shape") & (val.case == case) & (val.controller == cid)].verdict.iloc[0]
            rows.append(dict(case=case, controller=cid, verdict=v, duration=float(log.t.iat[-1]), **loads_from_log(p, tray, log)))
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "servo_loads.csv", index=False, float_format="%.6g")

    ws = pd.DataFrame(H.workspace_check(p, n=31))
    ws.to_csv(OUT / "linkage_workspace.csv", index=False, float_format="%.6g")

    sf = p["hardware"]["safety_factor_torque"]
    ok = df[df.verdict == "valid"]
    summ = dict(
        assumptions=dict(tray=dict(mass_kg=tray["mass"], I_pivot_kgm2=float(tray["I"][0, 0]), z_cm_m=tray["z_cm"]),
                         hardware=p["hardware"]),
        per_controller={c: dict(valid_runs=int((d.verdict == "valid").sum()), runs=len(d),
                                tau_peak_Nm=float(d.tau_peak.max()), tau_rms_Nm=float(d.tau_rms.max()),
                                horn_speed_peak_rad_s=float(d.horn_speed_peak.max()),
                                rod_force_peak_N=float(d.rod_force_peak.max()),
                                support_force_peak_N=float(d.support_force_peak.max()),
                                tilt_acc_peak_rad_s2=float(d.tilt_acc_peak.max()))
                        for c, d in df.groupby("controller")},
        requirement_valid_runs=dict(servo_torque_peak_Nm=float(ok.tau_peak.max()),
                                    servo_torque_with_safety_factor_Nm=float(sf * ok.tau_peak.max()),
                                    horn_speed_peak_rad_s=float(ok.horn_speed_peak.max()),
                                    rod_force_peak_N=float(ok.rod_force_peak.max()),
                                    support_force_peak_N=float(ok.support_force_peak.max())),
        linkage=dict(reachable_all=bool(ws.reachable.all()),
                     horn_travel_deg=float(np.degrees(ws[["theta_x", "theta_y"]].abs().max().max())),
                     transmission_deg=[float(ws[["trans_x", "trans_y"]].min().min()), float(ws[["trans_x", "trans_y"]].max().max())],
                     cond_J_max=float(ws.cond_J.max()), rod_rod_min_mm=1e3 * float(ws.rod_rod.min()),
                     rod_post_min_mm=1e3 * float(ws.rod_post.min()), tip_above_deck_min_mm=1e3 * float(ws.tip_above_deck.min())),
        carriage=H.carriage_requirements(p),
        camera=H.camera_requirements(p, v_ball_max=0.35),
    )
    (OUT / "hardware_summary.json").write_text(json.dumps(summ, indent=2, default=float))

    order = ["PID", "PID+SR", "LQR-diff", "LQR-diff+SR", "LQR-kf", "LQR-kf+SR", "LQR-kf+FFp", "LQR-kf+FFp+SR"]
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), constrained_layout=True)
    for k, (col, lab) in enumerate((("tau_peak", "peak servo torque [N m]"), ("horn_speed_peak", "peak horn speed [rad/s]"))):
        vals = [df[df.controller == c][col].max() for c in order]
        ax[k].bar(range(len(order)), vals, color=["#2a78d6" if "+SR" not in c else "#1baf7a" for c in order])
        ax[k].set_xticks(range(len(order)), order, rotation=35, ha="right", fontsize=8)
        ax[k].set_ylabel(lab)
        ax[k].grid(axis="y", alpha=0.3)
    ax[0].axhline(ok.tau_peak.max(), color="k", ls=":", lw=0.8)
    fig.suptitle("Second-order servo, 8 noisy scenarios per controller (blue: unshaped, green: +SR); assumed tray inertia", fontsize=9)
    fig.savefig(OUT / "servo_loads.png", dpi=150)
    plt.close(fig)

    pd.set_option("display.width", 200)
    print(pd.DataFrame(summ["per_controller"]).T.round(3).to_string())
    print(json.dumps({k: summ[k] for k in ("requirement_valid_runs", "linkage", "carriage", "camera")}, indent=1, default=float))


if __name__ == "__main__":
    main()
