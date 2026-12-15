"""Stationary two-axis tray: engineering design calculations (prototype workstream, not the simulation report).

Reads the frozen simulation baseline (sim-v1.0) read-only: parameters from config/parameters.json,
kinematics and virtual-work torques from python/bbp/{mechanism,hardware}.py, and the simulated loads in
results/stage5/. Nothing in the baseline is modified. Every mass and dimension here is an ASSUMPTION
until measured; nothing is a manufacturer specification.

Writes prototype/design/results/ (JSON, CSV, figures). Run from the repository root:
    .venv/bin/python prototype/design/stationary_design_calc.py
"""
import json
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, mechanism as K, hardware as H

OUT = Path(__file__).resolve().parent / "results"
DEG = np.pi / 180
INK, MUTED = "#0b0b0b", "#52514e"
COL = ["#2a78d6", "#1baf7a", "#eda100", "#e87ba4", "#eb6834"]


# ---------------------------------------------------------------- kinematics
def forward_kinematics(p, th_x, th_y, guess=(0.0, 0.0), tol=1e-12):
    """(alpha, beta) from horn angles by Newton iteration on the tested inverse kinematics."""
    q = np.array(guess, float)
    for _ in range(50):
        L = K.linkage(p, 0.0, *q)
        r = np.array([L["theta_x"] - th_x, L["theta_y"] - th_y])
        if np.max(np.abs(r)) < tol:
            return q, True
        J, _ = H.plate_to_horn_jacobian(p, *q)          # d(alpha,beta)/d(theta)
        q = q - J @ r
    return q, False


def fk_roundtrip(p, lim, n=21):
    worst = 0.0
    for a in np.linspace(-lim, lim, n):
        for b in np.linspace(-lim, lim, n):
            L = K.linkage(p, 0.0, a, b)
            q, ok = forward_kinematics(p, L["theta_x"], L["theta_y"])
            assert ok, "forward kinematics did not converge"
            worst = max(worst, np.max(np.abs(q - [a, b])))
    return worst


def workspace_summary(p, lim, n=31):
    pp = json.loads(json.dumps(p))
    pp["plate"]["tilt_limit"] = lim
    ws = pd.DataFrame(H.workspace_check(pp, n=n))
    return dict(tilt_deg=lim / DEG, reachable=bool(ws.reachable.all()),
                horn_min_deg=float(np.degrees(min(ws.theta_x.min(), ws.theta_y.min()))),
                horn_max_deg=float(np.degrees(max(ws.theta_x.max(), ws.theta_y.max()))),
                trans_min_deg=float(min(ws.trans_x.min(), ws.trans_y.min())),
                trans_max_deg=float(max(ws.trans_x.max(), ws.trans_y.max())),
                cond_J_max=float(ws.cond_J.max()), rod_rod_min_mm=1e3 * float(ws.rod_rod.min()),
                rod_post_min_mm=1e3 * float(ws.rod_post.min()), tip_above_deck_min_mm=1e3 * float(ws.tip_above_deck.min()))


def max_reachable_tilt(p, lo=15.0, hi=40.0, trans_floor=30.0):
    """Largest symmetric tilt (deg, both axes) the linkage reaches with transmission angle >= trans_floor."""
    ok_last = lo
    for t in np.arange(lo, hi + 1e-9, 0.5):
        s = workspace_summary(p, t * DEG, n=9)
        if not s["reachable"] or s["trans_min_deg"] < trans_floor or s["trans_max_deg"] > 180 - trans_floor:
            break
        ok_last = t
    return ok_last


def horn_rate_factor(p, lim, n=21):
    """max over the workspace of |d theta / d alpha| + |d theta / d beta| (horn rate per unit plate rate,
    both axes moving at the same rate) and of |d theta_x / d alpha| alone."""
    both, single = 0.0, 0.0
    for a in np.linspace(-lim, lim, n):
        for b in np.linspace(-lim, lim, n):
            J, _ = H.plate_to_horn_jacobian(p, a, b)
            Ji = np.linalg.inv(J)                    # d theta / d(alpha, beta)
            both = max(both, np.max(np.abs(Ji).sum(axis=1)))
            single = max(single, abs(Ji[0, 0]), abs(Ji[1, 1]))
    return both, single


# ---------------------------------------------------------------- loads
def ball_force_attached(p, alpha, beta, ad, bd, add, bdd, xy):
    """Contact force on the ball (tray frame) if the ball were a point mass fixed at its centre (x, y, r).
    A conservative bound for sizing: a rolling ball partly 'lets go' tangentially."""
    m, r = p["ball"]["mass"], p["ball"]["radius"]
    W, Wd = M._omega(beta, ad, bd, add, bdd)
    rho = np.array([xy[0], xy[1], r])
    a = np.cross(Wd, rho) + np.cross(W, np.cross(W, rho))
    g_T = M.rotation(alpha, beta).T @ np.array([0.0, 0.0, -p["gravity"]])
    return m * (a - g_T)


def torque_envelope(p, tray, acc, rate, lim, balls=None):
    """Max |servo torque| over tilt corners, ball positions (centre, edges, corners at the rim limit),
    and signed angular rates/accelerations of both axes."""
    rim = p["rim"]
    if balls is None:
        balls = [(0, 0)] + [(sx * rim, sy * rim) for sx in (-1, 0, 1) for sy in (-1, 0, 1) if (sx, sy) != (0, 0)]
    worst, arg = 0.0, None
    for a in (-lim, 0.0, lim):
        for b in (-lim, 0.0, lim):
            for xy in balls:
                for sa in (-1, 0, 1):
                    for sb in (-1, 0, 1):
                        for sr in (-1, 1):
                            ad, bd = sr * rate * abs(sa), sr * rate * abs(sb)
                            add, bdd = sa * acc, sb * acc
                            if xy is None:
                                F, xy_ = np.zeros(3), (0.0, 0.0)
                            else:
                                F, xy_ = ball_force_attached(p, a, b, ad, bd, add, bdd, xy), xy
                            tau, _, _ = H.servo_torques(p, tray, a, b, ad, bd, add, bdd, 0.0, xy_, F)
                            if np.max(np.abs(tau)) > worst:
                                worst, arg = float(np.max(np.abs(tau))), dict(
                                    alpha_deg=a / DEG, beta_deg=b / DEG, ball_mm=[1e3 * xy_[0], 1e3 * xy_[1]],
                                    acc=[add, bdd], rate=[ad, bd])
    return worst, arg


def static_torque_cases(p, tray, lim):
    rim = p["rim"]
    rows = []
    for name, xy, a, b in (("ball centre, level", (0, 0), 0, 0),
                           ("ball at rim (+x), level", (rim, 0), 0, 0),
                           ("ball at rim (+x), tilt 15 deg both", (rim, 0), lim, lim),
                           ("ball at corner, tilt 15 deg both", (rim, rim), lim, lim),
                           ("no ball, tilt 15 deg both", None, lim, lim)):
        F = np.zeros(3) if xy is None else ball_force_attached(p, a, b, 0, 0, 0, 0, xy)
        tau, _, _ = H.servo_torques(p, tray, a, b, 0, 0, 0, 0, 0.0, (0, 0) if xy is None else xy, F)
        rows.append(dict(case=name, tau_x_Nm=float(tau[0]), tau_y_Nm=float(tau[1])))
    return rows


def plate_options(p):
    """Tray mass/inertia for candidate plates (assumed densities; same 200 mm square, same rim and yoke)."""
    out = []
    for name, rho, t in (("acrylic 5 mm (baseline)", 1190.0, 0.005), ("acrylic 3 mm", 1190.0, 0.003),
                         ("aluminium 2 mm", 2700.0, 0.002), ("aluminium 3 mm", 2700.0, 0.003)):
        pp = M.load_params(overrides={"hardware.plate.density": rho, "hardware.plate.thickness": t})
        tr = H.tray_properties(pp)
        out.append(dict(plate=name, mass_kg=tr["mass"], I_pivot_kgm2=float(tr["I"][0, 0]),
                        inertia_torque_at_113_Nm_plate=float(tr["I"][0, 0]) * 113.0))
    return out


# ---------------------------------------------------------------- horn-length trade
def horn_trade(lengths_mm, lim):
    rows = []
    for lh in lengths_mm:
        pp = M.load_params(overrides={"mechanism.horn_length": lh / 1e3})
        s = workspace_summary(pp, lim, n=21)
        both, single = horn_rate_factor(pp, lim, n=11)
        tray = H.tray_properties(pp)
        env, _ = torque_envelope(pp, tray, 113.0, 3.0, lim)
        rows.append(dict(horn_mm=lh, ratio_lh_over_a=lh / 1e3 / pp["mechanism"]["attach_radius"],
                         horn_range_deg=[s["horn_min_deg"], s["horn_max_deg"]], trans_min_deg=s["trans_min_deg"],
                         trans_max_deg=s["trans_max_deg"], cond_J_max=s["cond_J_max"], reachable=s["reachable"],
                         horn_rate_per_plate_rate_single=single, horn_rate_per_plate_rate_both=both,
                         torque_envelope_113_Nm=env, rod_post_min_mm=s["rod_post_min_mm"],
                         tip_above_deck_min_mm=s["tip_above_deck_min_mm"]))
    return rows


# ---------------------------------------------------------------- figures
def fig_layout(p, path):
    g = K.geometry(p)
    fig, ax = plt.subplots(1, 2, figsize=(9.5, 3.8))
    for k, (a_deg, ls) in enumerate(((0, "-"), (15, "--"), (-15, ":"))):
        L = K.linkage(p, 0.0, a_deg * DEG, 0.0)
        R = L["R"]
        piv = L["pivot"]
        ends = [piv + R @ np.array([s * p["plate"]["half_width"], 0, 0]) for s in (-1, 1)]
        col = COL[k]
        ax[0].plot([ends[0][0] * 1e3, ends[1][0] * 1e3], [ends[0][2] * 1e3, ends[1][2] * 1e3], color=col, ls=ls, lw=2,
                   label=f"plate α = {a_deg:+d}°")
        ax[0].plot([L["shaft_x"][0] * 1e3, L["tip_x"][0] * 1e3], [L["shaft_x"][2] * 1e3, L["tip_x"][2] * 1e3], color=col, ls=ls, lw=2.5)
        ax[0].plot([L["tip_x"][0] * 1e3, L["attach_x"][0] * 1e3], [L["tip_x"][2] * 1e3, L["attach_x"][2] * 1e3], color=col, ls=ls, lw=1.2)
    L0 = K.linkage(p, 0.0, 0.0, 0.0)
    ax[0].plot([0, 0], [30, g["pivot"] * 1e3], color=MUTED, lw=4, alpha=0.5)
    ax[0].plot(0, g["pivot"] * 1e3, "o", color=INK, ms=6)
    ax[0].plot(L0["shaft_x"][0] * 1e3, L0["shaft_x"][2] * 1e3, "s", color=INK, ms=7)
    ax[0].axhline(30, color=MUTED, lw=1)
    ax[0].annotate("U-joint centre\n(plate top surface)", (0, g["pivot"] * 1e3), (-95, 185), fontsize=8,
                   arrowprops=dict(arrowstyle="-", color=MUTED))
    ax[0].annotate("x-servo shaft", (L0["shaft_x"][0] * 1e3, L0["shaft_x"][2] * 1e3), (40, 25), fontsize=8,
                   arrowprops=dict(arrowstyle="-", color=MUTED))
    ax[0].text(-95, 33, "base / carriage deck", fontsize=8, color=MUTED)
    ax[0].set(xlabel="X [mm]", ylabel="Z [mm]", title="Side view (X–Z), x-axis linkage", aspect="equal",
              xlim=(-110, 120), ylim=(20, 200))
    ax[0].legend(fontsize=7, loc="upper right", frameon=False)
    hw = p["plate"]["half_width"] * 1e3
    ax[1].add_patch(plt.Rectangle((-hw, -hw), 2 * hw, 2 * hw, fill=False, lw=2, color=INK))
    ax[1].add_patch(plt.Rectangle((-p["rim"] * 1e3, -p["rim"] * 1e3), 2 * p["rim"] * 1e3, 2 * p["rim"] * 1e3,
                                  fill=False, lw=1, ls=":", color=MUTED))
    ax[1].plot(0, 0, "o", color=INK)
    for s, (dx, dy) in (("x", (1, 0)), ("y", (0, 1))):
        a = g["attach"] * 1e3
        ax[1].plot(a * dx, a * dy, "o", color=COL[0], ms=7)
        sh = L0[f"shaft_{s}"] * 1e3
        ax[1].plot(sh[0], sh[1], "s", color=INK, ms=7)
        ax[1].text(a * dx + 4 * (1 - dx), a * dy + 4 * dx - 10 * dy, f"rod joint {s}\n({a:.0f} mm)", fontsize=7)
    ax[1].text(-hw + 3, -hw + 4, f"plate {2*hw:.0f}×{2*hw:.0f} mm\nball-centre limit ±{p['rim']*1e3:.1f} mm (dotted)", fontsize=7)
    ax[1].set(xlabel="x_T [mm]", ylabel="y_T [mm]", title="Top view, level (squares: servo shafts)", aspect="equal",
              xlim=(-115, 115), ylim=(-115, 115))
    for a_ in ax:
        a_.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def fig_horn_trade(rows, path):
    d = pd.DataFrame(rows)
    fig, ax = plt.subplots(1, 3, figsize=(10, 3.0))
    ax[0].plot(d.horn_mm, [r[1] for r in d.horn_range_deg], "o-", color=COL[0])
    ax[0].axhline(60, color=MUTED, ls=":", lw=0.8)
    ax[0].set(xlabel="horn length [mm]", ylabel="max horn angle for ±15° [deg]")
    ax[1].plot(d.horn_mm, d.torque_envelope_113_Nm, "o-", color=COL[1])
    ax[1].set(xlabel="horn length [mm]", ylabel="torque envelope [N·m]\n(113 rad/s², 3 rad/s)")
    ax[2].plot(d.horn_mm, d.horn_rate_per_plate_rate_single * 3.0, "o-", color=COL[2], label="3 rad/s plate (+SR)")
    ax[2].plot(d.horn_mm, d.horn_rate_per_plate_rate_single * 8.0, "s--", color=COL[3], label="8 rad/s plate (sim limit)")
    ax[2].set(xlabel="horn length [mm]", ylabel="horn speed needed [rad/s]")
    ax[2].legend(fontsize=7, frameon=False)
    for a_ in ax:
        a_.axvline(35, color=MUTED, lw=0.8)
        a_.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def fig_torque_speed(points, path):
    """Minimum no-load speed a servo needs, given its stall torque, to deliver each required point on a
    linear torque-speed line: omega0 >= omega_req / (1 - tau_req / tau_stall)."""
    ts = np.linspace(0.05, 2.0, 400)
    fig, ax = plt.subplots(figsize=(5.2, 3.4))
    for (name, tau, om), c in zip(points, COL):
        w0 = np.where(ts > tau, om / (1 - tau / np.maximum(ts, 1e-9)), np.nan)
        t60 = (np.pi / 3) / w0
        ax.plot(ts, t60, color=c, lw=1.8, label=f"{name}: {tau:.2f} N·m at {om:.1f} rad/s")
    ax.set(xlabel="servo stall torque (datasheet) [N·m]", ylabel="max no-load time for 60° [s]",
           ylim=(0, 0.25), xlim=(0, 2.0))
    ax.text(1.05, 0.215, "acceptable: below the curve", fontsize=8, color=MUTED)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, frameon=False, loc="lower right")
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


# ---------------------------------------------------------------- main
def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    lim = p["plate"]["tilt_limit"]
    stop = p["hardware"]["stops"]["tilt_mech_stop_deg"] * DEG
    tray = H.tray_properties(p)
    g = K.geometry(p)
    s5 = json.loads((M.REPO / "results" / "stage5" / "hardware_summary.json").read_text())["per_controller"]

    res = dict(source="frozen baseline sim-v1.0 (config/parameters.json, results/stage5); all values ASSUMED")
    L0 = K.linkage(p, 0.0, 0.0, 0.0)
    res["layout_mm"] = dict(plate_side=2e3 * p["plate"]["half_width"], ball_centre_limit=1e3 * p["rim"],
                            ball_diameter=2e3 * p["ball"]["radius"], pivot_above_deck=1e3 * (g["pivot"] - 0.03),
                            pivot_height_model=1e3 * g["pivot"], attach_radius=1e3 * g["attach"], horn=1e3 * g["horn"],
                            rod=1e3 * g["rod"], shaft_x=(1e3 * L0["shaft_x"]).tolist(), shaft_y=(1e3 * L0["shaft_y"]).tolist())
    res["tray"] = dict(mass_kg=tray["mass"], I_pivot_kgm2=float(tray["I"][0, 0]), I_normal_kgm2=float(tray["I"][2, 2]),
                       z_cm_mm=1e3 * tray["z_cm"], ball_mass_kg=p["ball"]["mass"],
                       ball_at_rim_inertia_kgm2=p["ball"]["mass"] * p["rim"] ** 2)
    res["plate_options"] = plate_options(p)

    # kinematics
    res["workspace_15deg"] = workspace_summary(p, lim)
    res["workspace_17deg_stop"] = workspace_summary(p, stop)
    res["max_reachable_tilt_deg_trans30"] = max_reachable_tilt(p)
    res["fk_roundtrip_max_err_rad_15deg"] = fk_roundtrip(p, lim)
    both, single = horn_rate_factor(p, lim)
    res["horn_rate_factor"] = dict(single_axis_max=single, both_axes_max=both, level=float(np.linalg.inv(H.plate_to_horn_jacobian(p, 0, 0)[0])[0, 0]))
    res["mobility"] = dict(bodies_incl_ground=6, joints="U(2) + 2 x [R(1) + S(3) + S(3)]",
                           kutzbach=6 * (6 - 1) - (4 + 2 * (5 + 3 + 3)), actuated=2,
                           idle="2 (spin of each push-rod about its own axis; no effect on the plate)")

    # loads
    res["static_torques"] = static_torque_cases(p, tray, lim)
    env = {}
    for name, acc, rate in (("shaped command limit (50 rad/s², 3 rad/s)", 50.0, 3.0),
                            ("simulated peak with +SR (113 rad/s², 3 rad/s)", 113.0, 3.0),
                            ("simulated peak without shaping (372 rad/s², 8 rad/s)", 372.0, 8.0)):
        w, arg = torque_envelope(p, tray, acc, rate, lim)
        env[name] = dict(tau_max_Nm=w, worst_case=arg)
    res["torque_envelope"] = env
    res["torque_envelope_ball_position_113"] = {
        name: torque_envelope(p, tray, 113.0, 3.0, lim, balls=b)[0]
        for name, b in (("no ball", [None]), ("ball at centre", [(0, 0)]),
                        ("ball at rim, on an axis", [(p["rim"], 0), (0, p["rim"])]),
                        ("ball at rim corner", [(p["rim"], p["rim"])]))}
    res["simulated_loads_stage5"] = {k: s5[k] for k in ("LQR-kf+SR", "LQR-kf+FFp+SR", "LQR-diff+SR", "LQR-kf", "PID")}

    # speed / acceleration at the horn
    res["horn_speed_needed_rad_s"] = dict(
        plate_3_rad_s_shaped=3.0 * single, plate_8_rad_s_sim_limit=8.0 * single,
        simulated_peak_with_SR=s5["LQR-diff+SR"]["horn_speed_peak_rad_s"],
        simulated_peak_without_SR_LQR_kf=s5["LQR-kf"]["horn_speed_peak_rad_s"])
    res["horn_accel_needed_rad_s2"] = dict(plate_113=113.0 * single, plate_372=372.0 * single,
                                           note="first-order term only (J^-1 * plate acceleration); the J-dot term adds a few % at 3 rad/s")

    # torque-speed requirement points (safety factor on torque)
    sf = p["hardware"]["safety_factor_torque"]
    pts = [("with +SR", sf * s5["LQR-diff+SR"]["tau_peak_Nm"], s5["LQR-diff+SR"]["horn_speed_peak_rad_s"]),
           ("with +SR, envelope", env["simulated peak with +SR (113 rad/s², 3 rad/s)"]["tau_max_Nm"] * sf, 3.0 * single),
           ("without shaping (LQR-kf)", sf * s5["LQR-kf"]["tau_peak_Nm"], s5["LQR-kf"]["horn_speed_peak_rad_s"])]
    res["torque_speed_points"] = [dict(name=n, tau_Nm=t, omega_rad_s=o) for n, t, o in pts]
    res["continuous_torque_rms_Nm"] = max(s5[k]["tau_rms_Nm"] for k in ("LQR-kf+SR", "LQR-kf+FFp+SR", "LQR-diff+SR"))

    # push-rods, supports, stops
    E, d_root, L_rod = 200e9, 2.4e-3, g["rod"]
    I_rod = np.pi * d_root ** 4 / 64
    res["push_rod"] = dict(peak_force_N_with_SR=s5["LQR-diff+SR"]["rod_force_peak_N"], peak_force_N_without_LQR_kf=s5["LQR-kf"]["rod_force_peak_N"],
                           euler_buckling_N_M3_steel_pinned=np.pi ** 2 * E * I_rod / L_rod ** 2,
                           assumption="M3 steel threaded rod, root diameter 2.4 mm, E = 200 GPa, pinned-pinned")
    res["u_joint"] = dict(support_force_peak_N=max(s5[k]["support_force_peak_N"] for k in s5), static_N=(tray["mass"] + p["ball"]["mass"]) * p["gravity"])
    I_tot = float(tray["I"][0, 0]) + p["ball"]["mass"] * p["rim"] ** 2
    res["end_stop"] = dict(stop_deg=stop / DEG, impact_energy_J_at_8_rad_s=0.5 * I_tot * 8.0 ** 2,
                           impact_energy_J_at_3_rad_s=0.5 * I_tot * 3.0 ** 2,
                           plate_moment_per_Nm_of_servo_torque_at_level=1 / (g["horn"] / g["attach"]),
                           stop_force_per_Nm_servo_torque_at_90mm_N=(g["attach"] / g["horn"]) / 0.09)

    # sensing (stationary phase: tray-fixed overhead camera over the 200 mm tray + margin)
    fov = 0.25
    px = p["sensor"]["position_noise_std"] / p["hardware"]["camera"]["centroid_noise_px"]
    res["camera"] = dict(frame_rate_min_Hz=1 / p["sensor"]["sample_time"], fov_m=fov, pixel_footprint_max_mm=1e3 * px,
                         min_pixels_across=int(np.ceil(fov / px)), latency_target_ms=1e3 * p["sensor"]["sample_time"],
                         latency_max_ms_G7_valid=2e3 * p["sensor"]["sample_time"],
                         tilt_parallax_mm_at_15deg=dict(foreshortening_at_rim=1e3 * p["rim"] * (1 - np.cos(lim)),
                                                         ball_centre_height_shift=1e3 * p["ball"]["radius"] * np.sin(lim)))
    res["friction"] = dict(mu_s_assumed=p["contact"]["mu_s_provisional"], mu_req_max_valid_runs=0.185,
                           quasi_static_mu_req_15deg=(1 - p["gamma"]) * np.tan(lim),
                           incline_slip_angle_for_mu=dict((f"{m:.2f}", float(np.degrees(np.arctan(m / (1 - p["gamma"])))))
                                                          for m in (0.1, 0.15, 0.2, 0.3, 0.5)))
    res["deadband_effect"] = dict((f"{d:.2f}_deg_plate", float(p["gamma"] * p["gravity"] * d * DEG * 1e3))
                                  for d in (0.05, 0.1, 0.25, 0.5))
    res["deadband_effect_units"] = "unopposed ball acceleration [mm/s^2] from a plate-angle error equal to the deadband"

    trade = horn_trade([25, 30, 35, 40, 45, 55], lim)
    res["horn_trade"] = trade
    pd.DataFrame(trade).to_csv(OUT / "horn_trade.csv", index=False, float_format="%.4g")

    (OUT / "design_calc.json").write_text(json.dumps(res, indent=1, default=float))
    fig_layout(p, OUT / "layout.png")
    fig_horn_trade(trade, OUT / "horn_trade.png")
    fig_torque_speed(pts, OUT / "torque_speed.png")
    print(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main()
