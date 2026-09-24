"""Stationary tray design iteration v2: 40 mm servo arm (provisional) vs 35 mm (documented alternative).

Checks for each arm length: full-workspace reachability, single- and simultaneous-axis extremes at the
command limit and at the mechanical stops, worst-case local velocity ratio and mechanical advantage,
push-rod interference and ball-joint articulation, stop margins to the linkage limits, servo loads
recomputed from the simulated second-order-servo logs, and the torque-speed requirement.
Reads the frozen sim-v1.0 baseline read-only; parameters in params_stationary_v2.json.
Writes prototype/design/results/layout_v2/.  Run: .venv/bin/python prototype/design/layout_v2_calc.py
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, mechanism as K, hardware as H

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(M.REPO / "python" / "scripts"))
import stationary_design_calc as S1     # noqa: E402  (iteration-1 functions, unchanged)
import hardware_sizing as HS             # noqa: E402  (frozen Stage 5 load recovery, imported read-only)

OUT = HERE / "results" / "layout_v2"
CFG = json.loads((HERE / "params_stationary_v2.json").read_text())
DEG = np.pi / 180
VALID_CTRLS = ["LQR-kf+SR", "LQR-kf+FFp+SR", "LQR-diff+SR", "LQR-kf"]     # valid 8/8 under both servo models


def params(horn_m):
    ov = dict(CFG["overrides"])
    ov["mechanism.horn_length"] = horn_m
    return M.load_params(overrides=ov)


def articulation(L, R):
    """Ball-joint articulation [deg] at the 4 rod ends (rod out of the plane normal to the stud)."""
    ex, ey = np.eye(3)[0], np.eye(3)[1]
    out = {}
    for s, horn_stud, plate_stud in (("x", ey, R @ ey), ("y", ex, R @ ex)):
        u = L[f"attach_{s}"] - L[f"tip_{s}"]
        u = u / np.linalg.norm(u)
        out[f"{s}_horn_end"] = np.degrees(np.arcsin(abs(u @ horn_stud)))
        out[f"{s}_plate_end"] = np.degrees(np.arcsin(abs(u @ plate_stud)))
    return out


def point_check(p, a, b):
    J, L = H.plate_to_horn_jacobian(p, a, b)
    Ji = np.linalg.inv(J)
    tr = H.transmission_angles(L)
    art = articulation(L, L["R"])
    post_bot, post_top = np.array([0, 0, 0.03]), np.array([0, 0, p["plate"]["pivot_height"] - 0.008])
    return dict(alpha_deg=a / DEG, beta_deg=b / DEG, reachable=L["reachable"],
                theta_x_deg=np.degrees(L["theta_x"]), theta_y_deg=np.degrees(L["theta_y"]),
                trans_x_deg=tr[0], trans_y_deg=tr[1], cond_J=np.linalg.cond(J),
                velocity_ratio=np.linalg.svd(Ji, compute_uv=False)[0],
                mech_advantage_min=1 / np.linalg.svd(J, compute_uv=False)[0],
                artic_max_deg=max(art.values()), **{f"artic_{k}_deg": v for k, v in art.items()},
                rod_rod_mm=1e3 * H.segment_distance(L["tip_x"], L["attach_x"], L["tip_y"], L["attach_y"]),
                rod_post_mm=1e3 * min(H.segment_distance(L["tip_x"], L["attach_x"], post_bot, post_top),
                                      H.segment_distance(L["tip_y"], L["attach_y"], post_bot, post_top)),
                tip_above_base_mm=1e3 * (min(L["tip_x"][2], L["tip_y"][2]) - 0.03))


def extremes(p, lim):
    pts = [(lim, 0), (-lim, 0), (0, lim), (0, -lim), (lim, lim), (lim, -lim), (-lim, lim), (-lim, -lim)]
    return [point_check(p, a, b) for a, b in pts]


def grid(p, lim, n=31):
    return pd.DataFrame([point_check(p, a, b) for a in np.linspace(-lim, lim, n) for b in np.linspace(-lim, lim, n)])


def linkage_limit(p, floor_deg, lo=15.0, hi=40.0, step=0.25):
    """Largest tilt t such that the whole square |alpha|,|beta| <= t is reachable with transmission angles
    inside [floor, 180 - floor]."""
    ok = lo
    for t in np.arange(lo, hi + 1e-9, step):
        g = pd.DataFrame([point_check(p, a, b) for a in np.linspace(-t, t, 9) * DEG for b in np.linspace(-t, t, 9) * DEG])
        tr = pd.concat([g.trans_x_deg, g.trans_y_deg])
        if not g.reachable.all() or tr.min() < floor_deg or tr.max() > 180 - floor_deg:
            break
        ok = t
    return ok


def sim_loads(p):
    tray = H.tray_properties(p)
    rows = []
    for cid in VALID_CTRLS:
        for f in sorted((M.REPO / "results" / "shape2").glob(f"*__{cid.replace('+', 'p')}_python.csv")):
            case = f.name.split("__")[0]
            rows.append(dict(controller=cid, case=case, **{k: float(v) for k, v in HS.loads_from_log(p, tray, pd.read_csv(f)).items()}))
    return pd.DataFrame(rows)


def surface_layer_options(p):
    d = CFG["design"]
    out = []
    for ts in d["surface_layer_options_m"]:
        extra_mass = d["surface_layer_density_kg_m3"] * d["plate"]["side_m"] ** 2 * ts
        pp = json.loads(json.dumps(p))
        pp["hardware"]["plate"]["extra_mass"] = p["hardware"]["plate"]["extra_mass"]
        tr = H.tray_properties(pp)
        I_extra = extra_mass * d["plate"]["side_m"] ** 2 / 12 + extra_mass * (ts / 2) ** 2
        out.append(dict(surface_layer_mm=1e3 * ts, extra_mass_g=1e3 * extra_mass, tray_mass_kg=tr["mass"] + extra_mass,
                        I_pivot_kgm2=float(tr["I"][0, 0]) + I_extra, h_p_increase_mm=1e3 * ts))
    return out


def fig_layout(p, path, h_p):
    g = K.geometry(p)
    lim, stop = CFG["design"]["command_limit_deg"], CFG["design"]["mech_stop_deg"]
    t_pl = CFG["design"]["plate"]["thickness_m"]
    fig = plt.figure(figsize=(12, 5.2))
    ax = fig.add_axes([0.04, 0.1, 0.5, 0.82])
    base = 30.0
    piv = g["pivot"] * 1e3
    cols = {0: "#2a78d6", lim: "#1baf7a", -lim: "#eda100"}
    for a_deg, c in cols.items():
        L = K.linkage(p, 0.0, a_deg * DEG, 0.0)
        R = L["R"]
        surf = [L["pivot"] + R @ np.array([s * 0.1, 0, h_p]) for s in (-1, 1)]
        under = [L["pivot"] + R @ np.array([s * 0.1, 0, h_p - t_pl]) for s in (-1, 1)]
        ls = "-" if a_deg == 0 else "--"
        ax.fill([1e3 * surf[0][0], 1e3 * surf[1][0], 1e3 * under[1][0], 1e3 * under[0][0]],
                [1e3 * surf[0][2], 1e3 * surf[1][2], 1e3 * under[1][2], 1e3 * under[0][2]], color=c, alpha=0.25 if a_deg == 0 else 0.1)
        ax.plot([1e3 * surf[0][0], 1e3 * surf[1][0]], [1e3 * surf[0][2], 1e3 * surf[1][2]], color=c, ls=ls, lw=1.5,
                label=f"plate surface, α = {a_deg:+.0f}°")
        ax.plot([1e3 * L["shaft_x"][0], 1e3 * L["tip_x"][0]], [1e3 * L["shaft_x"][2], 1e3 * L["tip_x"][2]], color=c, ls=ls, lw=3)
        ax.plot([1e3 * L["tip_x"][0], 1e3 * L["attach_x"][0]], [1e3 * L["tip_x"][2], 1e3 * L["attach_x"][2]], color=c, ls=ls, lw=1.3)
        ax.plot(1e3 * L["attach_x"][0], 1e3 * L["attach_x"][2], "o", color=c, ms=5)
        ax.plot(1e3 * L["tip_x"][0], 1e3 * L["tip_x"][2], "o", color=c, ms=4)
        if a_deg == 0:   # bracket from the plate underside down to the rod joint (joint at pivot height)
            ax.plot([1e3 * L["attach_x"][0]] * 2, [1e3 * L["attach_x"][2], 1e3 * (L["pivot"][2] + h_p - t_pl)], color="#52514e", lw=2)
    L0 = K.linkage(p, 0.0, 0.0, 0.0)
    ax.plot([0, 0], [base, piv], color="#9a9994", lw=6, solid_capstyle="butt")
    ax.plot(0, piv, "o", color="#0b0b0b", ms=7, zorder=5)
    ax.plot(1e3 * L0["shaft_x"][0], 1e3 * L0["shaft_x"][2], "s", color="#0b0b0b", ms=8, zorder=5)
    ax.axhline(base, color="#52514e", lw=1.2)
    for s in (-1, 1):   # stop wedges
        ang = s * stop * DEG
        ax.plot([0, 110 * np.cos(ang)], [piv, piv - 110 * np.sin(ang)], color="#c00000", lw=0.8, ls=":")
    ax.text(58, piv - 110 * np.sin(stop * DEG) + 3, f"±{stop:.0f}° hard stop", color="#c00000", fontsize=8)
    # dimensions
    def dim(x0, y0, x1, y1, text, off=(0, 0), **kw):
        ax.annotate("", (x1, y1), (x0, y0), arrowprops=dict(arrowstyle="<->", color="#52514e", lw=0.8))
        ax.text((x0 + x1) / 2 + off[0], (y0 + y1) / 2 + off[1], text, fontsize=8, color="#0b0b0b", ha="center", **kw)
    dim(-80, base, -80, piv, f"{piv - base:.0f}", off=(-9, 0))
    dim(-60, piv, -60, piv + 1e3 * h_p, f"h_p = {1e3*h_p:.0f}", off=(-18, 1))
    dim(0, piv - 25, 1e3 * g["attach"], piv - 25, f"{1e3*g['attach']:.0f}", off=(0, 2))
    dim(1e3 * L0["shaft_x"][0], 1e3 * L0["shaft_x"][2] - 9, 1e3 * L0["tip_x"][0], 1e3 * L0["tip_x"][2] - 9, f"horn {1e3*g['horn']:.0f}", off=(0, -9))
    dim(1e3 * g["attach"] + 12, 1e3 * L0["tip_x"][2], 1e3 * g["attach"] + 12, piv, f"rod {1e3*g['rod']:.0f}", off=(16, 0))
    dim(1e3 * L0["shaft_x"][0] + 0, base, 1e3 * L0["shaft_x"][0], 1e3 * L0["shaft_x"][2], f"{1e3*L0['shaft_x'][2]-base:.0f}", off=(-8, -3))
    ax.text(3, piv + 3, "U-joint centre", fontsize=8)
    ax.text(1e3 * L0["shaft_x"][0] - 38, 1e3 * L0["shaft_x"][2] + 5, "x-servo shaft", fontsize=8)
    ax.text(-105, base + 3, "base plate", fontsize=8, color="#52514e")
    ax.set(xlabel="X [mm]", ylabel="Z [mm]", title=f"Side view X–Z (x-axis linkage; y-axis identical in Y–Z), horn {1e3*g['horn']:.0f} mm",
           aspect="equal", xlim=(-115, 130), ylim=(20, 205))
    ax.legend(fontsize=7, loc="upper right", frameon=False)
    ax.grid(alpha=0.25)
    # top view
    at = fig.add_axes([0.58, 0.1, 0.4, 0.82])
    hw, rim = 100, 1e3 * p["rim"]
    at.add_patch(plt.Rectangle((-hw, -hw), 2 * hw, 2 * hw, fill=False, lw=2, color="#0b0b0b"))
    at.add_patch(plt.Rectangle((-hw + 3, -hw + 3), 2 * hw - 6, 2 * hw - 6, fill=False, lw=0.8, color="#52514e"))
    at.add_patch(plt.Rectangle((-rim, -rim), 2 * rim, 2 * rim, fill=False, lw=1, ls=":", color="#52514e"))
    at.add_patch(plt.Circle((0, 0), 12.5, fill=False, color="#52514e"))
    for s, v in (("x", np.array([1, 0])), ("y", np.array([0, 1]))):
        att = 1e3 * g["attach"] * v
        sh = 1e3 * L0[f"shaft_{s}"][:2]
        at.plot(*att, "o", color="#2a78d6", ms=8)
        at.plot(*sh, "s", color="#0b0b0b", ms=9)
        at.plot([sh[0], att[0]], [sh[1], att[1]], color="#2a78d6", lw=3)
        at.text(att[0] + 3 - 40 * v[1], att[1] + 5 - 14 * v[0], f"{s}-rod joint ({1e3*g['attach']:.0f})", fontsize=8)
        at.text(sh[0] - 22 + 4 * v[1], sh[1] - 12 + 20 * v[1], f"{s}-servo shaft", fontsize=8)
    at.plot(0, 0, "o", color="#0b0b0b", ms=7)
    at.text(-hw + 4, -hw + 6, f"plate 200 × 200 × {1e3*t_pl:.0f} mm, 3 mm rim\nball-centre limit ±{rim:.1f} mm (dotted); Ø25 ball at centre",
            fontsize=8)
    at.set(xlabel="x_T [mm]", ylabel="y_T [mm]", title="Top view (level): servos, rods, rim", aspect="equal",
           xlim=(-110, 110), ylim=(-110, 110))
    at.grid(alpha=0.25)
    fig.savefig(path, dpi=170)
    plt.close(fig)


def fig_torque_speed(req, path):
    ts = np.linspace(0.05, 2.5, 500)
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    cols = ["#2a78d6", "#1baf7a", "#eda100", "#e87ba4"]
    k = 0
    for horn, pts in req.items():
        for (name, tau, om) in pts:
            if name.startswith("C"):
                continue
            w0 = np.where(ts > tau, om / (1 - tau / ts), np.nan)
            ax.plot(ts, (np.pi / 3) / w0, color=cols[k % 4], ls="-" if horn == "40" else "--", lw=1.7,
                    label=f"{horn} mm, {name}: {tau:.2f} N·m @ {om:.1f} rad/s")
            k += 1
    ax.set(xlabel="stall torque at the operating supply voltage [N·m]", ylabel="max no-load time for 60° [s]",
           ylim=(0, 0.2), xlim=(0, 2.5), title="Linear torque–speed screening (bench test is decisive)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, frameon=False, loc="lower right")
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    d = CFG["design"]
    lim, stop, sf = d["command_limit_deg"] * DEG, d["mech_stop_deg"] * DEG, d["torque_safety_factor"]
    res, req, ext_rows = dict(config=CFG), {}, []
    for horn_mm in (40, 35):
        p = params(horn_mm / 1e3)
        tray = H.tray_properties(p)
        r = {}
        g15 = grid(p, lim)
        g17 = grid(p, stop, n=21)
        for tag, gg in (("15deg", g15), ("17deg_stop", g17)):
            tr = pd.concat([gg.trans_x_deg, gg.trans_y_deg])
            r[f"grid_{tag}"] = dict(all_reachable=bool(gg.reachable.all()),
                                   horn_range_deg=[float(min(gg.theta_x_deg.min(), gg.theta_y_deg.min())),
                                                   float(max(gg.theta_x_deg.max(), gg.theta_y_deg.max()))],
                                   trans_range_deg=[float(tr.min()), float(tr.max())], cond_J_max=float(gg.cond_J.max()),
                                   velocity_ratio_max=float(gg.velocity_ratio.max()),
                                   velocity_ratio_level=float(point_check(p, 0, 0)["velocity_ratio"]),
                                   mech_advantage_min=float(gg.mech_advantage_min.min()),
                                   mech_advantage_level=float(point_check(p, 0, 0)["mech_advantage_min"]),
                                   articulation_max_deg=float(gg.artic_max_deg.max()),
                                   rod_rod_min_mm=float(gg.rod_rod_mm.min()), rod_post_min_mm=float(gg.rod_post_mm.min()),
                                   tip_above_base_min_mm=float(gg.tip_above_base_mm.min()))
        for tag, L_ in (("15deg", lim), ("17deg_stop", stop)):
            for row in extremes(p, L_):
                ext_rows.append(dict(horn_mm=horn_mm, level=tag, **row))
        r["linkage_limit_deg"] = {f"transmission_floor_{int(f)}": linkage_limit(p, f) for f in d["transmission_floor_deg"]}
        r["fk_roundtrip_max_err_rad"] = S1.fk_roundtrip(p, stop)
        # loads
        loads = sim_loads(p)
        loads.to_csv(OUT / f"sim_loads_horn{horn_mm}.csv", index=False, float_format="%.5g")
        shaped = loads[loads.controller.str.endswith("+SR")]
        unshaped = loads[loads.controller == "LQR-kf"]
        env113, arg113 = S1.torque_envelope(p, tray, 113.0, 3.0, lim)
        env372, _ = S1.torque_envelope(p, tray, 372.0, 8.0, lim)
        vr = r["grid_15deg"]["velocity_ratio_max"]
        r["loads"] = dict(sim_peak_torque_shaped_Nm=float(shaped.tau_peak.max()), sim_rms_torque_shaped_Nm=float(shaped.tau_rms.max()),
                          sim_peak_horn_speed_shaped=float(shaped.horn_speed_peak.max()),
                          sim_peak_torque_unshaped_Nm=float(unshaped.tau_peak.max()),
                          sim_peak_horn_speed_unshaped=float(unshaped.horn_speed_peak.max()),
                          sim_peak_rod_force_N=float(loads.rod_force_peak.max()), sim_peak_support_N=float(loads.support_force_peak.max()),
                          envelope_113_3_Nm=env113, envelope_113_worst_case=arg113, envelope_372_8_Nm=env372,
                          horn_speed_at_3rad_s_plate_worst=3.0 * vr, horn_accel_at_113_worst=113.0 * vr)
        pts = [("A: sim peak with +SR ×2.5", sf * r["loads"]["sim_peak_torque_shaped_Nm"], r["loads"]["sim_peak_horn_speed_shaped"]),
               ("B: envelope with +SR ×2.5", sf * env113, 3.0 * vr),
               ("C: sim peak without shaping ×2.5", sf * r["loads"]["sim_peak_torque_unshaped_Nm"], r["loads"]["sim_peak_horn_speed_unshaped"])]
        req[str(horn_mm)] = pts
        r["torque_speed_points"] = [dict(name=n, tau_Nm=t, omega_rad_s=o,
                                         max_t60_s_for_stall={f"{s:.1f}": ((np.pi / 3) * (1 - t / s) / o if s > t else None)
                                                              for s in (0.5, 1.0, 1.5, 2.0, 2.5)}) for n, t, o in pts]
        g = K.geometry(p)
        r["stops"] = dict(stop_deg=d["mech_stop_deg"], horn_angle_at_stop_deg=r["grid_17deg_stop"]["horn_range_deg"],
                          margin_to_linkage_limit_deg={k: v - d["mech_stop_deg"] for k, v in r["linkage_limit_deg"].items()},
                          stop_force_per_Nm_servo_N=(g["attach"] / g["horn"]) / d["stop_contact_radius_m"],
                          impact_energy_J_3rad_s=0.5 * (float(tray["I"][0, 0]) + p["ball"]["mass"] * p["rim"] ** 2) * 9.0)
        res[f"horn_{horn_mm}"] = r
        if horn_mm == 40:
            res["surface_layer_options"] = surface_layer_options(p)
            fig_layout(p, OUT / "layout_40mm.png", d["pivot_offset_target_m"])
        print(f"horn {horn_mm} mm done", flush=True)
    pd.DataFrame(ext_rows).to_csv(OUT / "extremes.csv", index=False, float_format="%.4g")
    (OUT / "layout_v2.json").write_text(json.dumps(res, indent=1, default=float))
    fig_torque_speed(req, OUT / "torque_speed_v2.png")
    print(json.dumps({k: v for k, v in res.items() if k != "config"}, indent=1, default=float))


if __name__ == "__main__":
    main()
