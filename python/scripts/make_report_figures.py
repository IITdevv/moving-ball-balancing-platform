"""Build every report figure (PDF) and LaTeX table directly from logged/recomputed results.

Nothing here types a number by hand: tables are generated from the metrics CSVs so the paper and
the data cannot drift apart. Run after ./run_all.sh and python/scripts/actuator_sizing.py.

`--slides` redraws the same data for projection (report/figures/slides/, report/tables/slide_*.tex).
Slide figures are drawn at their size on the slide, so the font sizes below are the on-slide sizes.
"""
import json
import sys

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bbp import model as M, controllers as Ct, lti, scenarios as Sc, trajectories as T, viz
from bbp.simulate import simulate, OpenLoop

R = M.REPO / "results"
FIG = M.REPO / "report" / "figures"
TAB = M.REPO / "report" / "tables"
W1, W2 = 3.5, 7.16          # IEEE single / double column width [in]

# Output style. PAPER reproduces the IEEE figures. SLIDE is sized for half or full width of a 16:9
# beamer slide (160 mm) with 8-10 pt text. Only layout and labels differ; the plotted data are identical.
PAPER = dict(slides=False, dir=FIG, w1=W1, w2=W2, legend=7, small=6.5, tiny=5.5,
             rc={"font.size": 8, "axes.labelsize": 8, "legend.fontsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7})
SLIDE = dict(slides=True, dir=FIG / "slides", w1=3.15, w2=6.2, legend=8.5, small=8.5, tiny=8,
             rc={"font.size": 9.5, "axes.labelsize": 9.5, "legend.fontsize": 8.5, "xtick.labelsize": 8.5,
                 "ytick.labelsize": 8.5})
ST = PAPER

# Fixed entity -> colour (reference categorical order, never cycled). Line style is a second cue.
C = {"PID": "#2a78d6", "LQR-diff": "#eb6834", "LQR-kf": "#1baf7a", "LQI": "#eda100", "LQRs-kf": "#e87ba4"}
LS = {"PID": "-", "LQR-diff": "--", "LQR-kf": "-", "LQI": "-.", "LQRs-kf": (0, (5, 1.5))}
INK, MUTED, GRID = "#0b0b0b", "#52514e", "#e4e3df"

plt.rcParams.update({
    "font.family": "serif", "font.size": 8, "axes.labelsize": 8, "axes.titlesize": 8, "legend.fontsize": 7,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.edgecolor": MUTED, "axes.labelcolor": INK,
    "xtick.color": MUTED, "ytick.color": MUTED, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "lines.linewidth": 1.4, "legend.frameon": False, "savefig.bbox": "tight", "savefig.pad_inches": 0.02,
    "pdf.fonttype": 42,
})


def use_style(style):
    global ST
    ST = style
    plt.rcParams.update(style["rc"])
    style["dir"].mkdir(parents=True, exist_ok=True)


def out(name):
    return ST["dir"] / name


def key(cid):
    return "LQI" if cid.startswith("LQI") else cid.split("+")[0]


def csv(gate, name):
    return pd.read_csv(R / gate / f"{name}_python.csv")


# ---------------------------------------------------------------- figures
def fig_frames(p):
    log = csv("g6", "S4scurve__LQR-kfpFFp")
    times = [0.40, 0.72, 1.52, 2.50]
    fig = plt.figure(figsize=(W2, 1.95))
    su, sv, sw = viz.sphere_mesh(p["ball"]["radius"])
    for k, tt in enumerate(times):
        i = int(np.argmin(np.abs(log["t"] - tt)))
        row = log.iloc[i]
        ax = fig.add_subplot(1, 4, k + 1, projection="3d")
        viz.draw_world(ax, row, p, su, sv, sw, labels=False, still=True)
        ax.set_xticklabels([]); ax.set_yticklabels([]); ax.set_zticklabels([])
        ax.set_title(f"({'abcd'[k]}) t = {row['t']:.2f} s, $a_c$ = {row['ac']:+.1f} m/s²\n"
                     f"α = {np.rad2deg(row['alpha']):+.1f}°, ball $x$ = {1e3*row['x']:+.1f} mm", fontsize=7)
    fig.subplots_adjust(left=0, right=1, bottom=0, top=0.86, wspace=0)
    fig.savefig(FIG / "frames_g6.pdf")
    fig.savefig(FIG / "frames_g6.png", dpi=200)
    plt.close(fig)


def fig_frames_slide(p):
    """Slide version of the animation frames: two panels (at rest, accelerating), readable titles."""
    log = csv("g6", "S4scurve__LQR-kfpFFp")
    fig = plt.figure(figsize=(3.7, 2.3))
    su, sv, sw = viz.sphere_mesh(p["ball"]["radius"])
    for k, tt in enumerate((0.40, 0.72)):
        row = log.iloc[int(np.argmin(np.abs(log["t"] - tt)))]
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        viz.draw_world(ax, row, p, su, sv, sw, labels=False, still=True)
        ax.set_xticklabels([]); ax.set_yticklabels([]); ax.set_zticklabels([])
        ax.set_title(f"t = {row['t']:.2f} s, $a_c$ = {row['ac']:+.1f} m/s²\ntray tilt α = {np.rad2deg(row['alpha']):+.1f}°",
                     fontsize=ST["small"])
    fig.subplots_adjust(left=0, right=1, bottom=0, top=0.84, wspace=0)
    fig.savefig(out("frames_g6.png"), dpi=250)
    plt.close(fig)


def fig_openloop(p):
    full = csv("g2", "G2d_ff_scurve")
    lvl = csv("g2", "G2c_level_scurve")
    prof = T.out_and_back("scurve", p)
    ff = OpenLoop(lambda t, ac: [np.arctan(ac / p["gravity"]), 0.0])
    qs, _, _ = simulate(p, ff, prof, 7.0, np.zeros(6), variant="servo")
    sl = ST["slides"]
    fig, ax = plt.subplots(2, 1, figsize=(ST["w1"], 2.45 if sl else 2.7), sharex=True, gridspec_kw=dict(height_ratios=[1, 2]))
    ax[0].plot(full["t"], full["ac"], color=INK, lw=1)
    ax[0].set_ylabel("$a_c$ [m/s²]")
    ax[1].plot(full["t"], 1e3 * full["x"], color=C["LQR-kf"], label="FF only, full model" if sl else "FF only, full model (truth)")
    ax[1].plot(qs["t"], 1e3 * qs["x"], color=C["PID"], ls="--", label="FF only, reduced model" if sl else "FF only, quasi-static model")
    ax[1].plot(lvl["t"], 1e3 * lvl["x"], color=C["LQR-diff"], ls="-.", label="level plate" if sl else "level plate (hits rim)")
    ax[1].axhline(-1e3 * p["rim"], color=MUTED, ls=":", lw=0.8)
    ax[1].axhline(1e3 * p["rim"], color=MUTED, ls=":", lw=0.8)
    ax[1].set(xlabel="t [s]", ylabel="ball $x$ [mm]", ylim=(-100, 100))
    if sl:   # legend above both panels, clear of the traces; rim label under the rim line
        ax[1].text(7.0, 1e3 * p["rim"] - 4, "rim", color=MUTED, fontsize=ST["tiny"], ha="right", va="top")
        ax[0].legend(*ax[1].get_legend_handles_labels(), loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2,
                     handlelength=1.8, columnspacing=1.0)
    else:
        ax[1].text(0.1, 1e3 * p["rim"] + 4, "rim", color=MUTED, fontsize=7)
        ax[1].legend(loc="upper right", fontsize=6.5)
    fig.align_ylabels()
    fig.savefig(out("openloop.pdf"))
    plt.close(fig)


def fig_regulation(p):
    fig, ax = plt.subplots(2, 1, figsize=(ST["w1"], 2.8), sharex=True, gridspec_kw=dict(height_ratios=[3, 2]))
    for cid in ("PID", "LQR-diff", "LQI-diff"):
        d = csv("g4", f"S1a__{cid}")
        k = key(cid)
        ax[0].plot(d["t"], 1e3 * d["x"], color=C[k], ls=LS[k], label=cid)
        ax[1].plot(d["t"], np.rad2deg(d["alpha_cmd"]), color=C[k], ls=LS[k])
    ax[0].axhline(0, color=MUTED, lw=0.6)
    ax[0].set(ylabel="ball $x$ [mm]", xlim=(0, 4))
    ax[0].legend(loc="upper right")
    ax[1].set(xlabel="t [s]", ylabel=r"$\alpha_{cmd}$ [deg]")
    fig.align_ylabels()
    fig.savefig(out("regulation_s1a.pdf"))
    plt.close(fig)


def fig_estimation(p):
    S = Sc.load()
    case = {c["id"]: c for c in S["cases"]}["S5b"]
    N = int(round(case["T"] / p["sensor"]["sample_time"]))
    sl = ST["slides"]
    fig, ax = plt.subplots(2, 1, figsize=(ST["w1"], 2.9), sharex=True)
    drop = Sc.drop_mask(case, N)
    for cid in ("LQR-diff", "LQR-kf"):
        log, ctrl, _ = simulate(p, Ct.make_controller(cid, p), T.stationary(8), case["T"], Sc.z0(case),
                                noise=Sc.noise(S, p, N), drop=drop, variant="full")
        tru = log["vx"].to_numpy()[::20][: len(ctrl)]
        ax[0].plot(ctrl["t"], 1e3 * ctrl["vx_hat"], color=C[cid], ls=LS[cid], lw=1, label=cid if sl else f"{cid} estimate")
        ax[1].plot(ctrl["t"], 1e3 * (ctrl["vx_hat"] - tru), color=C[cid], ls=LS[cid], lw=1, label=cid)
    ax[0].plot(log["t"], 1e3 * log["vx"], color=INK, lw=0.9, label="true $v_x$" if sl else "true $v_x$ (LQR-kf run)")
    tk = ctrl["t"].to_numpy()
    for a in ax:
        for t0 in tk[drop[: len(tk)]]:
            a.axvspan(t0 - 0.01, t0 + 0.01, color="#c3c2b7", alpha=0.35, lw=0)
    ax[0].set(ylabel="$v_x$ [mm/s]", xlim=(0, 4))
    ax[0].legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, fontsize=ST["legend"] if sl else 6.3)
    ax[1].set(xlabel="t [s]", ylabel="est. error [mm/s]" if sl else "estimate error [mm/s]")
    ax[1].text(0.745 if not sl else 0.70, 0.06, "10-frame\ndropout", fontsize=ST["tiny"] if sl else 6.3, color=MUTED,
               transform=ax[1].transAxes)
    fig.align_ylabels()
    fig.savefig(out("estimation_s5b.pdf"))
    plt.close(fig)


def fig_feedforward(p):
    sl = ST["slides"]
    fig, ax = plt.subplots(2, 1, figsize=(ST["w1"], 2.8), sharex=True, gridspec_kw=dict(height_ratios=[1, 2.2]))
    d0 = csv("g6", "S4scurve__LQR-kf")
    ax[0].plot(d0["t"], d0["ac"], color=INK, lw=1)
    ax[0].set_ylabel("$a_c$ [m/s²]")
    for name, lab, col, ls in (("LQR-kf", "feedback only", C["PID"], ":"), ("LQR-kfpFF", "+ FF", C["LQR-diff"], "--"),
                               ("LQR-kfpFFp", "+ preview FF", C["LQR-kf"], "-")):
        d = csv("g6", f"S4scurve__{name}")
        ax[1].plot(d["t"], 1e3 * d["x"], color=col, ls=ls, label=lab if sl else f"LQR-kf {lab}")
    ax[1].set(xlabel="t [s]", ylabel="ball $x$ [mm]")
    ax[0].legend(*ax[1].get_legend_handles_labels(), loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3,
                 fontsize=ST["legend"] if sl else 6.3, handlelength=1.8 if sl else 2.0)
    fig.align_ylabels()
    fig.savefig(out("feedforward_s4.pdf"))
    plt.close(fig)


def fig_sigma(p):
    Ts = p["sensor"]["sample_time"]
    sl = ST["slides"]
    plant = lti.plant_ss(p, servo=True)
    fig, ax = plt.subplots(2, 1, figsize=(ST["w1"], 3.0 if not sl else 2.75), sharex=True)
    for cid in ("PID", "LQR-diff", "LQR-kf", "LQI-kf", "LQRs-kf"):
        w, sS, sT, _ = lti.loop_analysis(lti.controller_ss(cid, p), plant, Ts)
        k = key(cid)
        ax[0].semilogx(w, 20 * np.log10(sS[:, 0]), color=C[k], ls=LS[k], label=cid if sl else f"{cid} ($M_s$={sS[:, 0].max():.2f})")
        ax[1].semilogx(w, 20 * np.log10(sT[:, 0]), color=C[k], ls=LS[k])
    for a in ax:
        a.axvline(np.pi / Ts, color=MUTED, ls=":", lw=0.8)
    ax[0].set(ylabel=r"$\bar\sigma(S_i)$ [dB]", ylim=(-45, 12))
    ax[1].set(ylabel=r"$\bar\sigma(T_i)$ [dB]", xlabel=r"$\omega$ [rad/s]", ylim=(-60, 12))
    if sl:   # legend above the plot (the M_s values are in the table next to it)
        ax[0].legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, handlelength=1.8, columnspacing=1.0)
    else:
        ax[0].legend(loc="lower right", fontsize=6.3)
    ax[1].text(np.pi / Ts * 0.93, -15 if sl else -52, "Nyquist", ha="right", fontsize=ST["tiny"] if sl else 6.5, color=MUTED)
    fig.align_ylabels()
    fig.savefig(out("sigma.pdf"))
    plt.close(fig)


def fig_robustness():
    d = pd.read_csv(R / "g7" / "robust_python.csv")
    d = d[d.case == "S4scurve"]
    conds = list(dict.fromkeys(d.condition))
    ctrls = ["PID+FF", "LQR-kf+FFp", "LQI-kf+FF", "LQRs-kf+FFp"]
    sl = ST["slides"]
    fig, ax = plt.subplots(figsize=(ST["w2"], 2.2 if not sl else 2.25))
    bw = 0.2
    x = np.arange(len(conds))
    for j, cid in enumerate(ctrls):
        v = [float(d[(d.condition == c) & (d.controller == cid)].peak_err_mm.iloc[0]) for c in conds]
        f = [bool(d[(d.condition == c) & (d.controller == cid)].failed.iloc[0]) for c in conds]
        xs = x + (j - 1.5) * bw
        k = key(cid)
        ax.bar(xs, v, width=bw * 0.9, color=C[k], label=cid, edgecolor="white", linewidth=0.5)
        for xi, vi, fi in zip(xs, v, f):
            if fi:
                if sl:
                    ax.text(xi, vi + 1.5, "FAIL (rim)", ha="center", va="bottom", fontsize=ST["tiny"], color=INK)
                else:
                    ax.text(xi, vi + 1.5, "FAIL", ha="center", fontsize=5.5, color=INK, rotation=90)
    ax.axhline(1e3 * M.load_params()["rim"], color=MUTED, ls=":", lw=0.8)
    ax.set_xticks(x, [c.replace("_", " ") for c in conds], rotation=30, ha="right")
    ax.set_ylabel("peak ball displacement [mm]" if not sl else "peak displacement [mm]")
    ax.grid(axis="x", visible=False)
    ax.set_ylim(0, 100 if not sl else 105)
    ax.text(len(conds) - 0.5, 1e3 * M.load_params()["rim"] + 1.5, "rim", ha="right", fontsize=ST["tiny"] if sl else 6.5, color=MUTED)
    ax.legend(ncol=4, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    fig.savefig(out("robustness_bars.pdf"))
    plt.close(fig)


def fig_sizing():
    d = pd.read_csv(R / "sizing" / "tilt_sweep_python.csv")
    fig, ax = plt.subplots(figsize=(W1, 2.3))
    for cid in ("PID+FF", "LQR-kf+FFp", "LQRs-kf+FFp"):
        k = key(cid)
        s2 = d[(d.controller == cid) & (d.a_max == 2.0)]
        s1 = d[(d.controller == cid) & (d.a_max == 1.0)]
        ax.plot(s2.tilt_limit_deg, s2.peak_err_mm, color=C[k], ls=LS[k], marker="o", ms=3.5, label=cid)
        ax.plot(s1.tilt_limit_deg, s1.peak_err_mm, color=C[k], ls=LS[k], marker="s", ms=3, alpha=0.45)
    for amax, lab in ((2.0, "atan(2/g)"), (1.0, "atan(1/g)")):
        xv = np.rad2deg(np.arctan(amax / 9.81))
        ax.axvline(xv, color=MUTED, ls=":", lw=0.8)
        ax.text(xv + 0.2, 1.25, lab, fontsize=6.3, color=MUTED)
    ax.axvline(15, color=INK, lw=0.6)
    ax.text(15.2, 60, "design\n±15°", fontsize=6.3, color=INK)
    ax.set(xlabel="mechanical tilt limit [deg]", ylabel="peak displacement [mm]", yscale="log", ylim=(1.1, 120))
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, fontsize=6.5)
    fig.savefig(FIG / "tilt_sizing.pdf")
    plt.close(fig)


# ---------------------------------------------------------------- tables
def f(v, n=2):
    return "--" if pd.isna(v) else (r"$\infty$" if np.isinf(v) else f"{v:.{n}f}")


def write(name, body):
    (TAB / f"{name}.tex").write_text(body)


def tab_parameters(p):
    rows = [("Ball (solid steel) radius / mass", f"{1e3*p['ball']['radius']:.1f} mm / {1e3*p['ball']['mass']:.1f} g"),
            (r"Rolling factor $\gamma$, gain $k=\gamma g$", f"{p['gamma']:.4f}, {p['k']:.3f} m/s$^2$/rad"),
            ("Plate half-width / rim limit", f"{1e3*p['plate']['half_width']:.0f} mm / {1e3*p['rim']:.1f} mm"),
            ("Tilt limit", f"$\\pm${np.rad2deg(p['plate']['tilt_limit']):.0f}$^\\circ$"),
            (r"Servo time constant / rate limit", f"{1e3*p['actuator']['tau']:.0f} ms / {p['actuator']['rate_limit']:.0f} rad/s"),
            ("Camera rate / noise $\\sigma$", f"{1/p['sensor']['sample_time']:.0f} Hz / {1e3*p['sensor']['position_noise_std']:.0f} mm"),
            ("Carriage travel, $v_{max}$, $a_{max}$, $j_{max}$",
             f"{p['carriage']['travel']:.1f} m, {p['carriage']['v_max']:.1f} m/s, {p['carriage']['a_max']:.0f} m/s$^2$, {p['carriage']['j_max']:.0f} m/s$^3$"),
            ("Integrator (RK4) / control period", f"{1e3*p['simulation']['dt_integrator']:.0f} ms / {1e3*p['sensor']['sample_time']:.0f} ms")]
    body = "\\begin{tabular}{@{}ll@{}}\n\\toprule\nQuantity (nominal, assumed) & Value\\\\\n\\midrule\n"
    body += "".join(f"{a} & {b}\\\\\n" for a, b in rows) + "\\bottomrule\n\\end{tabular}\n"
    write("parameters", body)


VAL = None


def validity():
    """Validity labels (results/stage3/validity.csv): valid / servo-dependent / invalid per trial."""
    global VAL
    if VAL is None:
        VAL = pd.read_csv(R / "stage3" / "validity.csv")
    return VAL


def mark(gate, case, cid):
    """Table marker: dagger = valid only with the first-order servo; double dagger = invalid (contact/slip)."""
    v = validity()
    r = v[(v.gate == gate) & (v.case == case) & (v.controller == cid)]
    if r.empty:
        return ""
    return {"valid": "", "servo-dependent": "$^\\dagger$", "invalid": "$^\\ddagger$"}[r.verdict.iloc[0]]


def valid_count(gate, cid, cases=None):
    v = validity()
    d = v[(v.gate == gate) & (v.controller == cid)]
    if cases is not None:
        d = d[d.case.isin(cases)]
    return f"{int((d.verdict == 'valid').sum())}/{len(d)}"


def tab_nominal():
    g4 = pd.read_csv(R / "g4" / "metrics_python.csv")
    g5 = pd.read_csv(R / "g5" / "metrics_python.csv")
    S1 = ["S1a", "S1b", "S1c", "S1d"]

    def rng(df, c, col, n=2):
        # statistics over the S1 offsets whose run did NOT fail (invalid runs are reported by count)
        d = df[(df.controller == c) & (df.case.isin(S1)) & ~df.failed.astype(bool)][col]
        if d.empty:
            return "--"
        return f"{d.min():.{n}f}--{d.max():.{n}f}" if d.max() - d.min() > 10 ** -n / 2 else f"{d.mean():.{n}f}"

    def one(df, c, case, col, n=2):
        r = df[(df.controller == c) & (df.case == case)].iloc[0]
        return "--" if bool(r.failed) else f(float(r[col]), n)

    def nfail(df, c):
        k = int(df[(df.controller == c) & (df.case.isin(S1))].failed.astype(bool).sum())
        return f" ({k} inv.)" if k else ""

    body = ("\\begin{tabular}{@{}lcccccc@{}}\n\\toprule\n"
            " & $t_s$ S1 [s] & OS S1 [\\%] & $t_s$ step [s] & RMSE circ. [mm] & $\\hat v$ RMSE [mm/s] & Valid\\\\\n\\midrule\n"
            "\\multicolumn{7}{@{}l}{\\emph{Noise-free camera (G4)}}\\\\\n")
    for c in ("PID", "LQR-diff", "LQI-diff"):
        body += (f"{c} & {rng(g4, c, 'settle_s')}{nfail(g4, c)} & {rng(g4, c, 'overshoot_pct', n=0)} & {one(g4, c, 'S2step', 'settle_s')}"
                 f" & {one(g4, c, 'S2circ', 'rmse_mm')} & {rng(g4, c, 'est_vel_rmse_mms', n=0)} & {valid_count('g4', c)}\\\\\n")
    body += "\\midrule\n\\multicolumn{7}{@{}l}{\\emph{Camera noise $\\sigma=1$ mm (G5)}}\\\\\n"
    for c in ("PID", "LQR-diff", "LQR-kf", "LQI-kf"):
        body += (f"{c} & {rng(g5, c, 'settle_s')}{nfail(g5, c)} & {rng(g5, c, 'overshoot_pct', n=0)} & {one(g5, c, 'S2step', 'settle_s')}"
                 f" & {one(g5, c, 'S2circ', 'rmse_mm')}{mark('g5', 'S2circ', c)} & {rng(g5, c, 'est_vel_rmse_mms', n=0)}"
                 f" & {valid_count('g5', c)}\\\\\n")
    body += "\\bottomrule\n\\end{tabular}\n"
    write("nominal", body)
    s5 = g5[g5.case == "S5b"].set_index("controller")
    return dict(s5b={c: (s5.loc[c, "settle_s"], s5.loc[c, "terminal_mm"]) for c in s5.index})


def tab_ff():
    g6 = pd.read_csv(R / "g6" / "metrics_python.csv")
    ctrls = ["PID", "PID+FF", "LQR-kf", "LQR-kf+FF", "LQR-kf+FFp", "LQI-kf", "LQI-kf+FF"]
    body = ("\\begin{tabular}{@{}lccc@{}}\n\\toprule\n"
            "Controller & S-curve 2 m/s$^2$ & S-curve 1 m/s$^2$ & Trapezoid 2 m/s$^2$\\\\\n\\midrule\n")
    for c in ctrls:
        cells = []
        for case in ("S4scurve", "S4scurve_half", "S4trap"):
            r = g6[(g6.controller == c) & (g6.case == case)].iloc[0]
            cells.append(f"{r.peak_err_mm:.1f} / {r.rmse_mm:.1f}{mark('g6', case, c)}")
        body += f"{c} & " + " & ".join(cells) + "\\\\\n"
    body += "\\bottomrule\n\\end{tabular}\n"
    write("feedforward", body)


def tab_shaping():
    """Command shaping: validity under both servo models and cost (first-order servo, 8 noisy scenarios)."""
    s1 = pd.read_csv(R / "shape1" / "metrics_python.csv")
    body = ("\\begin{tabular}{@{}lccccc@{}}\n\\toprule\n"
            "Controller & Valid & RMSE [mm] & S4 peak [mm] & max $\\mu_{req}$ & min $N/m$\\\\\n\\midrule\n")
    for c in ("PID", "LQR-diff", "LQR-kf", "LQR-kf+FFp"):
        for cid in (c, c + "+SR"):
            d = s1[s1.controller == cid]
            s4 = float(d[d.case == "S4scurve"].peak_err_mm.iloc[0])
            body += (f"{cid} & {valid_count('shape', cid)} & {d.rmse_mm.mean():.2f} & {s4:.1f} & "
                     f"{np.minimum(d.mu_req_max, 9.99).max():.3f} & {d.n_contact_min.min():.1f}\\\\\n")
        if c != "LQR-kf+FFp":
            body += "\\addlinespace[2pt]\n"
    body += "\\bottomrule\n\\end{tabular}\n"
    write("shaping", body)


def tab_margins():
    d = pd.read_csv(R / "g7" / "lti_python.csv")
    body = ("\\begin{tabular}{@{}lcccccc@{}}\n\\toprule\n"
            "Controller & $M_s$ & PM [$^\\circ$] & GM [dB] & DM [ms] & $M_s$ ($L{=}2$) & $\\rho$ ($L{=}3$)\\\\\n\\midrule\n")
    for c in ("PID", "LQR-diff", "LQR-kf", "LQI-kf", "LQRs-kf"):
        n = d[(d.controller == c) & (d.sweep == "latency") & (d.value == 0)].iloc[0]
        l2 = d[(d.controller == c) & (d.sweep == "latency") & (d.value == 2)].iloc[0]
        l3 = d[(d.controller == c) & (d.sweep == "latency") & (d.value == 3)].iloc[0]
        gm = f"+{n.gm_up_db:.1f}" + (f" / {n.gm_down_db:.1f}" if np.isfinite(n.gm_down_db) else "")
        body += (f"{c} & {n.Ms:.2f} & {n.pm_deg:.1f} & {gm} & {1e3*n.dm_s:.0f} & {l2.Ms:.2f} & "
                 f"{l3.spectral_radius:.4f}{'' if l3.stable else '$^\\dagger$'}\\\\\n")
    body += "\\bottomrule\n\\end{tabular}\n"
    write("margins", body)


def tab_robust():
    d = pd.read_csv(R / "g7" / "robust_python.csv")
    s1 = d[d.case == "S1a"].groupby("controller").terminal_mm.agg(["min", "max"])
    write("robust_terminal", "".join(f"% {c}: terminal {r['min']:.2f}-{r['max']:.2f} mm\n" for c, r in s1.iterrows()))


# ---------------------------------------------------------------- slide tables (fewer columns, same data)
def tab_slide_ff():
    g6 = pd.read_csv(R / "g6" / "metrics_python.csv")
    body = "\\begin{tabular}{@{}lcc@{}}\n\\toprule\nS-curve, 2 m/s$^2$ & Peak [mm] & RMS [mm]\\\\\n\\midrule\n"
    for c in ("PID", "PID+FF", "LQR-kf", "LQR-kf+FF", "LQR-kf+FFp"):
        r = g6[(g6.controller == c) & (g6.case == "S4scurve")].iloc[0]
        b = "\\textbf{%s}" if c == "LQR-kf+FFp" else "%s"
        body += f"{c} & {b % f'{r.peak_err_mm:.1f}'} & {r.rmse_mm:.1f}{mark('g6', 'S4scurve', c)}\\\\\n"
    body += "\\bottomrule\n\\end{tabular}\n"
    write("slide_feedforward", body)


def tab_slide_margins():
    d = pd.read_csv(R / "g7" / "lti_python.csv")
    body = ("\\begin{tabular}{@{}lcccc@{}}\n\\toprule\n"
            "Controller & $M_s$ & PM [$^\\circ$] & DM [ms] & 3 samples late\\\\\n\\midrule\n")
    for c in ("PID", "LQR-diff", "LQR-kf", "LQI-kf", "LQRs-kf"):
        n = d[(d.controller == c) & (d.sweep == "latency") & (d.value == 0)].iloc[0]
        l3 = d[(d.controller == c) & (d.sweep == "latency") & (d.value == 3)].iloc[0]
        b = "\\textbf{%s}" if c == "LQRs-kf" else "%s"
        body += (f"{b % c} & {n.Ms:.2f} & {b % f'{n.pm_deg:.1f}'} & {1e3*n.dm_s:.0f} & "
                 f"{'stable' if l3.stable else '\\textbf{unstable}'}\\\\\n")
    body += "\\bottomrule\n\\end{tabular}\n"
    write("slide_margins", body)


def tab_slide_shaping():
    s1 = pd.read_csv(R / "shape1" / "metrics_python.csv")
    body = ("\\begin{tabular}{@{}lcccc@{}}\n\\toprule\n"
            "Controller & Valid & RMSE & max $\\mu_{req}$ & min $N/m$\\\\\n\\midrule\n")
    for c in ("PID", "LQR-diff", "LQR-kf", "LQR-kf+FFp"):
        for cid in (c, c + "+SR"):
            d = s1[s1.controller == cid]
            body += (f"{cid} & {valid_count('shape', cid)} & {d.rmse_mm.mean():.1f} & "
                     f"{np.minimum(d.mu_req_max, 9.99).max():.3f} & {d.n_contact_min.min():.1f}\\\\\n")
        if c != "LQR-kf+FFp":
            body += "\\addlinespace[2pt]\n"
    body += "\\bottomrule\n\\end{tabular}\n"
    write("slide_shaping", body)


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    TAB.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    if "--slides" in sys.argv:
        use_style(SLIDE)
        fig_frames_slide(p); fig_openloop(p); fig_regulation(p); fig_estimation(p); fig_feedforward(p)
        fig_sigma(p); fig_robustness()
        tab_slide_ff(); tab_slide_margins(); tab_slide_shaping()
        return
    use_style(PAPER)
    fig_frames(p); fig_openloop(p); fig_regulation(p); fig_estimation(p); fig_feedforward(p)
    fig_sigma(p); fig_robustness(); fig_sizing()
    tab_parameters(p)
    extra = tab_nominal()
    tab_ff(); tab_shaping(); tab_margins(); tab_robust()
    print(json.dumps(extra, indent=1, default=float))


if __name__ == "__main__":
    main()
