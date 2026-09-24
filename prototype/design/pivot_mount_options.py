"""Pivot-mount alternatives A/B/C for the stationary tray: achievable pivot offset h_p, fork-to-plate
clearance over the full +-17 deg stop range, compound joint articulation, rough plate stiffness,
effect on the model (via the pivot-offset study), and dimensioned cross-sections.

All dimensions are ASSUMED (params_pivot_mounts.json). Reads the frozen baseline read-only.
Writes prototype/design/results/pivot_mounts/.  Run: .venv/bin/python prototype/design/pivot_mount_options.py
"""
import json
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

from bbp import model as M

HERE = Path(__file__).resolve().parent
OUT = HERE / "results" / "pivot_mounts"
CFG = json.loads((HERE / "params_pivot_mounts.json").read_text())
DEG = np.pi / 180


def geometry(opt, key, t_s, pocket=0.0, e=None, w=None, lift=0.0):
    """Heights (tray frame, origin at the cross centre) of the moving parts, and h_p."""
    c = CFG["common"]
    t_p = c["plate_thickness_m"]
    if key == "A":
        e = (opt["yoke_face_offset_nominal_m"] if e is None else e) + lift
        hub_bottom = e
        h_p = t_s + t_p + opt["hub_thickness_m"] + e
        return dict(h_p=h_p, solid=[(0.0, opt["hub_radius_m"], hub_bottom), (opt["hub_radius_m"], 1.0, e + opt["hub_thickness_m"])],
                    hole=None, w=opt["fixed_yoke_half_width_m"] if w is None else w, rb=opt["fixed_yoke_boss_radius_m"],
                    bracket=h_p - t_s - t_p)
    if key == "B":
        ceiling = opt["boss_radius_m"] + opt["gap_m"] + lift
        plate_bottom = ceiling - pocket
        h_p = t_s + plate_bottom + t_p
        solid = [(0.0, opt["pocket_radius_m"], ceiling), (opt["pocket_radius_m"], 1.0, plate_bottom)] if pocket > 0 else \
            [(0.0, 1.0, plate_bottom)]
        return dict(h_p=h_p, solid=solid, hole=None, w=opt["fixed_fork_half_width_m"] if w is None else w, rb=opt["boss_radius_m"],
                    bracket=h_p - t_s - t_p, web=t_p - pocket)
    cap_bottom = opt["boss_radius_m"] + opt["gap_m"] + lift
    h_p = t_s + cap_bottom + opt["cap_thickness_m"]
    plate_bottom = h_p - t_s - t_p
    return dict(h_p=h_p, solid=[(0.0, opt["hole_radius_m"], cap_bottom), (opt["hole_radius_m"], 1.0, plate_bottom)],
                hole=(opt["hole_radius_m"], plate_bottom, h_p - t_s), w=opt["fixed_fork_half_width_m"] if w is None else w,
                rb=opt["boss_radius_m"],
                arm=opt["fork_arm_half_thickness_m"], bracket=h_p - t_s - t_p)


def fixed_fork_points(g):
    """Surface points of the base-fixed fork: bosses around the outer (Y) axis at y = +-w and the arms below."""
    w, rb = g["w"], g["rb"]
    a = g.get("arm", rb)
    pts = []
    for sy in (-1, 1):
        for ph in np.linspace(0, np.pi, 13):                               # upper half of each boss
            for dy in (-a, a):
                pts.append((rb * np.cos(ph), sy * w + dy, rb * np.sin(ph)))
        for z in np.linspace(-0.015, 0.0, 7):                              # arm faces
            for dx in (-rb, rb):
                for dy in (-a, a):
                    pts.append((dx, sy * w + dy, z))
    return np.array(pts)


def clearance(g, lim_deg, n=15):
    """Minimum vertical gap between the fixed fork and the moving plate/hub/cap over the tilt square,
    and (option C) the minimum radial gap between the fork arms and the hole wall."""
    P = fixed_fork_points(g)
    worst_v, worst_r = np.inf, np.inf
    for a in np.linspace(-lim_deg, lim_deg, n) * DEG:
        for b in np.linspace(-lim_deg, lim_deg, n) * DEG:
            PT = P @ M.rotation(a, b)                                       # rows: R^T p
            rho = np.hypot(PT[:, 0], PT[:, 1])
            for r0, r1, zb in g["solid"]:
                m = (rho >= r0) & (rho < r1)
                if m.any():
                    worst_v = min(worst_v, float(np.min(zb - PT[m, 2])))
            if g["hole"] is not None:
                rh, z0, z1 = g["hole"]
                m = (PT[:, 2] >= z0) & (PT[:, 2] <= z1)
                if m.any():
                    worst_r = min(worst_r, float(np.min(rh - rho[m])))
    return worst_v, worst_r


def required(opt, key, t_s, lim_deg, target, **v):
    """Raise the moving parts (plate/hub/cap) until the vertical clearance reaches `target`.
    Returns the geometry at that lift and the lift [m]."""
    lift = 0.0
    for _ in range(6):
        g = geometry(opt, key, t_s, lift=lift, **v)
        cv, cr = clearance(g, lim_deg)
        if cv >= target - 1e-6:
            return g, lift, cv, cr
        lift += target - cv
    return g, lift, cv, cr


def moving_fork_depth(g, lim_deg):
    """How far below the cross the moving fork's arm bottoms swing (sets the fixed-fork base depth)."""
    w, rb = g["w"], g["rb"]
    worst = 0.0
    for a in np.linspace(-lim_deg, lim_deg, 15) * DEG:
        for b in np.linspace(-lim_deg, lim_deg, 15) * DEG:
            R = M.rotation(a, b)
            for sx in (-1, 1):
                worst = min(worst, float((R @ np.array([sx * w, 0.0, -rb]))[2]))
    return -worst


def stiffness(support_r, t_s):
    """Rough corner slope [deg] of a cantilevered strip from the support edge to the far corner, under
    the ball (static) plus self-weight x (1 + 1.6) (1.6 g at the corner at 113 rad/s^2). Width 0.1-0.2 m
    brackets the true 2-D plate. Indicative only."""
    c = CFG["common"]
    E, t, rho = c["acrylic_E_Pa"], c["plate_thickness_m"], c["acrylic_density"]
    L = np.hypot(0.1, 0.1) - support_r
    out = []
    for b in (0.1, 0.2):
        I = b * t ** 3 / 12
        F = c["ball_mass_kg"] * 9.81
        w = rho * b * t * 9.81 * (1 + 1.6)
        slope = F * L ** 2 / (2 * E * I) + w * L ** 3 / (6 * E * I)
        out.append(np.degrees(slope))
    return min(out), max(out)


def model_effect(h_p):
    d = pd.read_csv(HERE / "results" / "pivot_offset" / "closed_loop.csv")
    base = d[d.h_mm == 0].set_index(["case", "controller", "servo"])
    hs = sorted(d.h_mm.unique())
    peak = {}
    for key in (("S4scurve", "LQR-kf+FFp", "full"), ("S4scurve", "LQR-kf+FFp+SR", "full")):
        vals = [float(d[(d.h_mm == h) & (d.case == key[0]) & (d.controller == key[1]) & (d.servo == key[2])].peak_err_mm.iloc[0]) for h in hs]
        peak[key[1]] = float(np.interp(1e3 * h_p, hs, vals))
    mu_unshaped = [float(d[(d.h_mm == h) & (d.servo == "full2") & ~d.controller.str.contains("SR")].mu_req_max.max()) for h in hs]
    mu_shaped = [float(d[(d.h_mm == h) & d.controller.str.contains("SR")].mu_req_max.max()) for h in hs]
    fails_unshaped = [bool(d[(d.h_mm == h) & ~d.controller.str.contains("SR")].failed.any()) for h in hs]
    return dict(S4_peak_FFp_mm=peak["LQR-kf+FFp"], S4_peak_FFp_SR_mm=peak["LQR-kf+FFp+SR"],
                mu_req_max_unshaped=float(np.interp(1e3 * h_p, hs, mu_unshaped)),
                mu_req_max_shaped=float(np.interp(1e3 * h_p, hs, mu_shaped)),
                unshaped_mu_above_assumed_mu_s=bool(np.interp(1e3 * h_p, hs, mu_unshaped) > 0.2),
                note="interpolated from results/pivot_offset (tested at 0, 5, 10, 15, 20, 30 mm)")


def sketch(path, lim, target):
    """Cross-sections (x-z, level) of representative variants AT THE REQUIRED CLEARANCE."""
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.8))
    c = CFG["common"]
    t_p = c["plate_thickness_m"] * 1e3
    reps = {"A": dict(e=CFG["options"]["A"]["yoke_face_offset_range_m"][0]), "B": dict(pocket=0.002, w=0.008), "C": dict(w=0.008)}
    for ax, key in zip(axs, "ABC"):
        opt = CFG["options"][key]
        g, lift, cv, cr = required(opt, key, 0.0, lim, target, **reps[key])
        h = g["h_p"] * 1e3
        rb, w = g["rb"] * 1e3, g["w"] * 1e3
        top, pb = h, h - t_p
        low = g["solid"][0][2] * 1e3                                         # hub bottom / pocket ceiling / cap bottom
        if key == "A":
            hr, hub_t = opt["hub_radius_m"] * 1e3, opt["hub_thickness_m"] * 1e3
            ax.add_patch(Rectangle((-44, pb), 88, t_p, color="#9ec5f0"))
            ax.add_patch(Rectangle((-hr, low), 2 * hr, hub_t, color="#8b8a86"))
            ax.add_patch(Rectangle((-5, 0), 10, low, color="#eda100", alpha=0.8))
            ax.text(6, low / 2, f"upper yoke face\ne = {low:.1f} mm", fontsize=8)
            ax.text(-hr, low - 3, f"hub Ø{2*hr:.0f} × {hub_t:.0f}", fontsize=8)
        elif key == "B":
            pr = opt["pocket_radius_m"] * 1e3
            ax.add_patch(Rectangle((-44, pb), 44 - pr, t_p, color="#9ec5f0"))
            ax.add_patch(Rectangle((pr, pb), 44 - pr, t_p, color="#9ec5f0"))
            ax.add_patch(Rectangle((-pr, low), 2 * pr, top - low, color="#9ec5f0"))
            ax.text(-pr, pb - 3, f"pocket Ø{2*pr:.0f} × 2 mm; web {top-low:.1f} mm", fontsize=8)
            for s_ in (-1, 1):
                ax.add_patch(Rectangle((s_ * w - 2, -rb), 4, low + rb, color="#eda100", alpha=0.8))
            ax.text(w + 2.5, -rb, "moving fork\narm (x = ±w)", fontsize=7)
        else:
            rh = opt["hole_radius_m"] * 1e3
            ax.add_patch(Rectangle((-44, pb), 44 - rh, t_p, color="#9ec5f0"))
            ax.add_patch(Rectangle((rh, pb), 44 - rh, t_p, color="#9ec5f0"))
            ax.add_patch(Rectangle((-rh - 3, low), 2 * rh + 6, opt["cap_thickness_m"] * 1e3, color="#52514e"))
            ax.add_patch(Rectangle((-rh - 3, pb - 2), 2 * rh + 6, 2, color="#8b8a86"))
            ax.text(rh + 1, top + 1.6, f"flush cap, hole Ø{2*rh:.0f}", fontsize=8)
            ax.text(-rh - 3, pb - 5, "support ring", fontsize=8)
        ax.add_patch(Circle((0, 0), rb, fill=False, color="#0b0b0b", lw=1.5))
        ax.plot(0, 0, "o", color="#c00000", ms=5)
        ax.add_patch(Rectangle((-rb, -18), 2 * rb, 18 + rb, fill=False, ls="--", color="#52514e"))
        ax.text(-rb - 1, -19.5, f"fixed fork boss at y = ±{w:.0f} (behind)", fontsize=7, color="#52514e")
        ax.plot([-46, 46], [top, top], color="#1baf7a", lw=2)
        ax.annotate("", (34, 0), (34, top), arrowprops=dict(arrowstyle="<->", color="#c00000"))
        ax.text(35, top / 2, f"h_p =\n{h:.1f} mm", color="#c00000", fontsize=9)
        ax.annotate("", (-38, pb), (-38, top), arrowprops=dict(arrowstyle="<->", color="#52514e"))
        ax.text(-45, (pb + top) / 2, f"{t_p:.0f}", fontsize=8)
        ax.text(-44, top + 1.2, "contact surface (bare)", fontsize=8, color="#1baf7a")
        ax.set(title=f"{key}: {opt['name']}\n(≥ {1e3*target:.0f} mm clearance at ±{lim:.0f}°)", xlim=(-47, 47), ylim=(-22, 28),
               aspect="equal", xlabel="x [mm]", ylabel="z [mm] (0 = cross centre)")
        ax.title.set_fontsize(8.5)
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    c = CFG["common"]
    lim = c["tilt_stop_deg"]
    rows = []
    target = c["min_clearance_target_m"]
    for key in "ABC":
        opt = CFG["options"][key]
        if key == "A":
            variants = [dict(e=opt["yoke_face_offset_range_m"][0])]
        elif key == "B":
            variants = [dict(pocket=pk, w=w) for pk in opt["pocket_depth_options_m"] for w in (0.006, 0.008, 0.010)]
        else:
            variants = [dict(w=w) for w in (0.006, 0.008, 0.010)]
        for v in variants:
            for t_s in c["surface_layer_options_m"]:
                g0 = geometry(opt, key, t_s, **v)
                cv0, _ = clearance(g0, lim)
                g, lift, cv, cr = required(opt, key, t_s, lim, target, **v)
                s_lo, s_hi = stiffness(opt["support_radius_m"], t_s)
                rows.append(dict(option=key, variant=json.dumps({k: round(1e3 * x, 2) for k, x in v.items()}),
                                 surface_layer_mm=1e3 * t_s, h_p_as_drawn_mm=1e3 * g0["h_p"], clearance_as_drawn_mm=1e3 * cv0,
                                 lift_needed_mm=1e3 * lift, h_p_mm=1e3 * g["h_p"], vertical_clearance_mm=1e3 * cv,
                                 hole_radial_clearance_mm=(1e3 * cr if np.isfinite(cr) else None),
                                 rod_bracket_below_plate_mm=1e3 * g["bracket"],
                                 moving_fork_swing_below_cross_mm=1e3 * moving_fork_depth(g, lim),
                                 corner_slope_deg=[s_lo, s_hi], local_web_mm=(1e3 * g["web"] if "web" in g else None),
                                 tray_cm_above_pivot_mm=1e3 * (g["h_p"] - t_s - c["plate_thickness_m"] / 2),
                                 gravity_torque_plate_Nm_at_15deg=0.302 * 9.81 * (g["h_p"] - t_s - c["plate_thickness_m"] / 2) * np.sin(15 * DEG),
                                 **model_effect(g["h_p"]), cost_usd=opt["cost_usd"], difficulty=opt["difficulty"]))
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "pivot_mounts.csv", index=False, float_format="%.4g")
    res = dict(compound_articulation_deg_at_stop_corner=float(np.degrees(np.arccos(np.cos(lim * DEG) ** 2))),
               compound_articulation_deg_at_15_corner=float(np.degrees(np.arccos(np.cos(15 * DEG) ** 2))),
               rows=rows)
    (OUT / "pivot_mounts.json").write_text(json.dumps(res, indent=1, default=float))
    sketch(OUT / "pivot_mounts.png", lim, target)
    pd.set_option("display.width", 250)
    print(df.drop(columns=["note", "cost_usd"]).round(3).to_string())
    print({k: v for k, v in res.items() if k != "rows"})


if __name__ == "__main__":
    main()
