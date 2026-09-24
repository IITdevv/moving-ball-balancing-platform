"""Figures and animations drawn ONLY from logged simulation states (no re-simulation, no smoothing)."""
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from . import model as M, mechanism as mech

COL = {"x": "#1f77b4", "y": "#d62728", "ref": "#555555", "ff": "#2ca02c", "c2": "#9467bd"}


def plot_timeseries(log, info, p, title, path, ctrl=None):
    t = log["t"]
    fig, ax = plt.subplots(4, 1, figsize=(8, 9), sharex=True, constrained_layout=True)
    ax[0].plot(t, 1e3 * log["x"], color=COL["x"], label="x (ball, tray frame)")
    ax[0].plot(t, 1e3 * log["y"], color=COL["y"], label="y (ball, tray frame)")
    if np.any(log["x_ref"] != 0) or np.any(log["y_ref"] != 0):
        ax[0].plot(t, 1e3 * log["x_ref"], "--", color=COL["x"], lw=0.9, label="x_ref")
        ax[0].plot(t, 1e3 * log["y_ref"], "--", color=COL["y"], lw=0.9, label="y_ref")
    if ctrl is not None and np.isfinite(ctrl["x_hat"]).any():
        ax[0].plot(ctrl["t"], 1e3 * ctrl["y_x"], ".", ms=1.5, color="0.6", label="camera x (noisy)")
    for s in (-1, 1):
        ax[0].axhline(1e3 * s * p["rim"], color="k", ls=":", lw=0.8)
    ax[0].set_ylabel("position [mm]")
    ax[0].legend(fontsize=7, ncol=3, loc="best")
    ax[1].plot(t, np.rad2deg(log["alpha"]), color=COL["x"], label="α actual")
    ax[1].plot(t, np.rad2deg(log["beta"]), color=COL["y"], label="β actual")
    ax[1].plot(t, np.rad2deg(log["alpha_cmd"]), "--", color=COL["x"], lw=0.8, label="α cmd")
    ax[1].plot(t, np.rad2deg(log["beta_cmd"]), "--", color=COL["y"], lw=0.8, label="β cmd")
    lim = np.rad2deg(p["plate"]["tilt_limit"])
    for s in (-1, 1):
        ax[1].axhline(s * lim, color="k", ls=":", lw=0.8)
    ax[1].set_ylabel("tilt [deg]")
    ax[1].legend(fontsize=7, ncol=4)
    ax[2].plot(t, log["Xc"], color="k", label="Xc [m]")
    ax[2].plot(t, log["Vc"], color=COL["ff"], label="Vc [m/s]")
    ax[2].plot(t, log["ac"], color=COL["c2"], label="ac [m/s²]")
    ax[2].set_ylabel("carriage")
    ax[2].legend(fontsize=7, ncol=3)
    if np.isfinite(log["eps_rot"]).any():
        ax[3].plot(t, log["eps_rot"], color="k", label="eps_rot (neglected rotating-frame bound)")
        ax[3].set_title(f"indicator only; run RMS = {info['eps_rot_rms']:.3f} m/s², "
                        f"tilt authority = {info['authority']:.2f} m/s²", fontsize=8)
        ax[3].legend(fontsize=7)
    else:
        ax[3].text(0.5, 0.5, "eps_rot undefined for the ideal-angle variant", ha="center", transform=ax[3].transAxes)
    ax[3].set_ylabel("[m/s²]")
    ax[3].set_xlabel("t [s]")
    status = f"FAILED ({info['fail_reason']} at t={info['fail_time']:.3f} s)" if info["failed"] else "no failure event"
    fig.suptitle(f"{title}\nvariant={info['variant']}, controller={info['controller']}, {status}", fontsize=10)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def _cuboid(c, s):
    x, y, z = c
    dx, dy, dz = s
    v = np.array([[x - dx, y - dy, z - dz], [x + dx, y - dy, z - dz], [x + dx, y + dy, z - dz], [x - dx, y + dy, z - dz],
                  [x - dx, y - dy, z + dz], [x + dx, y - dy, z + dz], [x + dx, y + dy, z + dz], [x - dx, y + dy, z + dz]])
    f = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6], [1, 2, 6, 5], [0, 3, 7, 4]]
    return [v[i] for i in f]


def sphere_mesh(r):
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 16), np.linspace(0, np.pi, 9))
    return r * np.cos(u) * np.sin(v), r * np.sin(u) * np.sin(v), r * np.cos(v)


MECH_KEY = ("Mechanism: blue boxes = the two tilt servos (motors) on the carriage, orange = servo horns, "
            "dark = push-rods to the plate edges; grey centre post = PASSIVE universal joint (pivot only, no motor).")
MECH = {"servo": "#1f3b73", "horn": "#eb6834", "rod": "#3a3a3a", "post": "#8c8c8c"}


def _box(ax3, center, half, color, alpha=0.95):
    ax3.add_collection3d(Poly3DCollection(_cuboid(center, half), facecolor=color, edgecolor="k", lw=0.3, alpha=alpha))


def draw_mechanism(ax3, p, Xc, alpha, beta):
    """Carriage deck, passive centre U-joint post and the two servo push-rod linkages that create the tilt."""
    L = mech.linkage(p, Xc, alpha, beta)
    deck = 0.03
    _box(ax3, (Xc, 0.0, 0.015), (0.11, 0.07, 0.015), "#b9b9b9", 0.85)              # carriage block / deck
    piv = L["pivot"]
    ax3.plot([Xc, Xc], [0, 0], [deck, piv[2] - 0.008], color=MECH["post"], lw=2.5)  # passive post
    ax3.scatter(*piv, s=28, color="k", depthshade=False)                           # U-joint (gimbal pivot)
    for sh, tip, att, axis in ((L["shaft_x"], L["tip_x"], L["attach_x"], 0), (L["shaft_y"], L["tip_y"], L["attach_y"], 1)):
        half = [0.012, 0.012, (sh[2] - deck) / 2]
        half[axis] = 0.02
        _box(ax3, (sh[0], sh[1], deck + half[2]), tuple(half), MECH["servo"])      # servo body on the deck
        ax3.plot(*zip(sh, tip), color=MECH["horn"], lw=4.0, solid_capstyle="round")   # servo horn (motor output)
        ax3.plot(*zip(tip, att), color=MECH["rod"], lw=2.2)                          # push-rod
        ax3.scatter(*np.array([tip, att]).T, s=8, color=MECH["rod"], depthshade=False)
    return L


def draw_world(ax3, row, p, su=None, sv=None, sw=None, labels=True, still=False, trail=None):
    """3D world view from ONE logged row: rail, carriage, two-servo linkage, tilted plate, ball, reference.

    trail: optional (N,2) array of recent tray-frame ball positions, drawn on the CURRENT plate.
    """
    L_, r = p["plate"]["half_width"], p["ball"]["radius"]
    travel = p["carriage"]["travel"]
    if su is None:
        su, sv, sw = sphere_mesh(r)
    ax3.cla()
    ax3.plot([-travel / 2 - 0.1, travel / 2 + 0.1], [0.045, 0.045], [0, 0], color="0.4", lw=2)
    ax3.plot([-travel / 2 - 0.1, travel / 2 + 0.1], [-0.045, -0.045], [0, 0], color="0.4", lw=2)
    Lk = draw_mechanism(ax3, p, row["Xc"], row["alpha"], row["beta"])
    piv, R = Lk["pivot"], Lk["R"]
    corners = np.array([piv + R @ np.array([sx * L_, sy * L_, 0]) for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
    ax3.add_collection3d(Poly3DCollection([corners], facecolor="#cfe3f5", edgecolor="#1f4e79", lw=1.2, alpha=0.45))
    if trail is not None and len(trail) > 1:
        tw = np.array([piv + R @ np.array([tx, ty, 0.001]) for tx, ty in trail])
        ax3.plot(tw[:, 0], tw[:, 1], tw[:, 2], color="#e34948", lw=1.2)
    c = mech.ball_world(p, row)
    ax3.plot_surface(c[0] + su, c[1] + sv, c[2] + sw, color="#3a3a3a", shade=True, linewidth=0)
    refw = piv + R @ np.array([row["x_ref"], row["y_ref"], 0.001])
    ax3.scatter(*refw, marker="+", color="#e34948", s=30, depthshade=False)
    if still:   # close-up that follows the carriage
        ax3.set_xlim(row["Xc"] - 0.14, row["Xc"] + 0.14)
        ax3.set_ylim(-0.13, 0.13)
        ax3.set_zlim(0.0, 0.2)
        ax3.set_box_aspect((0.28, 0.26, 0.2))
        ax3.view_init(elev=14, azim=-38)
    else:
        ax3.set_xlim(-travel / 2 - 0.1, travel / 2 + 0.1)
        ax3.set_ylim(-0.2, 0.2)
        ax3.set_zlim(0, 0.3)
        ax3.set_box_aspect((travel + 0.2, 0.4, 0.3))
        ax3.view_init(elev=22, azim=-60)
    if labels:
        ax3.set_xlabel("world X [m]")
        ax3.set_ylabel("world Y [m]")
        ax3.set_zlabel("Z [m]")
    return Lk


def draw_top(axt, log, i, p, trail_s=1.0, color="#e34948"):
    """Tray-local top view: plate, rim limit, ball (true size), reference and the last trail_s seconds."""
    L_, r = 1e3 * p["plate"]["half_width"], 1e3 * p["ball"]["radius"]
    t = log["t"].to_numpy()
    row = log.iloc[i]
    axt.cla()
    axt.add_patch(plt.Rectangle((-L_, -L_), 2 * L_, 2 * L_, fc="#eef5fb", ec="#1f4e79", lw=1.5))
    axt.add_patch(plt.Rectangle((-1e3 * p["rim"],) * 2, 2e3 * p["rim"], 2e3 * p["rim"], fc="none", ec="k", ls=":", lw=0.8))
    j0 = max(0, i - int(trail_s / (t[1] - t[0])))
    axt.plot(1e3 * log["x"].iloc[j0:i + 1], 1e3 * log["y"].iloc[j0:i + 1], color=color, lw=1.2)
    axt.add_patch(plt.Circle((1e3 * row["x"], 1e3 * row["y"]), r, fc="#3a3a3a", ec="k"))
    axt.plot(1e3 * row["x_ref"], 1e3 * row["y_ref"], "+", color="#e34948", ms=8)
    axt.set_xlim(-L_ - 5, L_ + 5)
    axt.set_ylim(-L_ - 5, L_ + 5)
    axt.set_aspect("equal")
    axt.tick_params(labelsize=7)


def frame_indices(t, fps):
    """Pick LOGGED samples nearest to display times; verify the timestamp error is below half a step."""
    dt = t[1] - t[0]
    targets = np.arange(0.0, t[-1] + 1e-12, 1.0 / fps)
    idx = np.clip(np.round(targets / dt).astype(int), 0, len(t) - 1)
    assert np.max(np.abs(t[idx] - targets)) <= dt / 2 + 1e-12, "frame/solver timestamp mismatch"
    return idx


def animate(log, info, p, title, path, fps=30, trail=1.0):
    t = log["t"].to_numpy()
    idx = frame_indices(t, fps)
    L, r, h = p["plate"]["half_width"], p["ball"]["radius"], p["plate"]["pivot_height"]
    travel = p["carriage"]["travel"]
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    ax3 = fig.add_axes([0.0, 0.18, 0.58, 0.74], projection="3d")
    axt = fig.add_axes([0.63, 0.40, 0.34, 0.50])
    axs = fig.add_axes([0.06, 0.05, 0.9, 0.13])
    sphere_u, sphere_v = np.meshgrid(np.linspace(0, 2 * np.pi, 16), np.linspace(0, np.pi, 9))
    su, sv, sw = r * np.cos(sphere_u) * np.sin(sphere_v), r * np.sin(sphere_u) * np.sin(sphere_v), r * np.cos(sphere_v)

    axs.plot(t, 1e3 * log["x"], color=COL["x"], lw=1, label="x")
    axs.plot(t, 1e3 * log["y"], color=COL["y"], lw=1, label="y")
    axs.plot(t, 1e3 * log["Xc"] / 5, color="k", lw=0.8, ls="--", label="Xc / 5")
    axs.set_xlim(t[0], t[-1])
    axs.set_ylabel("mm")
    axs.legend(fontsize=7, loc="upper right", ncol=3)
    cursor = axs.axvline(0, color="k", lw=0.8)

    def draw(n):
        i = idx[n]
        row = log.iloc[i]
        j0 = max(0, i - int(trail / (t[1] - t[0])))
        Lk = draw_world(ax3, row, p, su, sv, sw, trail=log[["x", "y"]].to_numpy()[j0:i + 1])
        ax3.set_title(f"World view   t = {row['t']:.3f} s (logged)", fontsize=10)
        draw_top(axt, log, i, p, trail)
        axt.set_xlabel("tray x [mm]")
        axt.set_ylabel("tray y [mm]")
        axt.set_title("Tray-local top view (ball relative to tray)", fontsize=10)
        axt.text(0.02, -0.22, f"α = {np.rad2deg(row['alpha']):+6.2f}°   β = {np.rad2deg(row['beta']):+6.2f}°\n"
                              f"servo horns x/y = {np.rad2deg(Lk['theta_x']):+5.1f}° / {np.rad2deg(Lk['theta_y']):+5.1f}°\n"
                              f"Xc = {row['Xc']:+.3f} m   Vc = {row['Vc']:+.3f} m/s   ac = {row['ac']:+.2f} m/s²",
                 transform=axt.transAxes, fontsize=9, family="monospace", va="top")
        cursor.set_xdata([row["t"], row["t"]])
        return []

    fig.suptitle(title, fontsize=11, x=0.5, y=0.985)
    fig.text(0.03, 0.19, MECH_KEY, fontsize=7.5, color="#333333", wrap=True)
    anim = animation.FuncAnimation(fig, draw, frames=len(idx), blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=3000))
    plt.close(fig)
    return len(idx)


def animate_compare(runs, p, title, path, fps=30, t_end=None, trail=1.0):
    """Side-by-side demo drawn only from logged samples.

    runs: list of (label, log, info, colour). Logs share the 1 ms time grid; a run that stopped early
    (rim contact) keeps showing its LAST logged state with a red "RIM CONTACT" banner - the model is
    not valid past the rim, so nothing is extrapolated.
    """
    t_full = max((r[1]["t"].to_numpy() for r in runs), key=len)
    if t_end is not None:
        t_full = t_full[t_full <= t_end + 1e-12]
    for _, log, _, _ in runs:
        n = min(len(log), len(t_full))
        assert np.allclose(log["t"].to_numpy()[:n], t_full[:n], atol=1e-12), "logs must share the time grid"
    idx = frame_indices(t_full, fps)
    su, sv, sw = sphere_mesh(p["ball"]["radius"])
    n = len(runs)
    fig = plt.figure(figsize=(14.4, 8.1), dpi=100)
    ax3s = [fig.add_axes([i / n, 0.40, 1 / n, 0.47], projection="3d") for i in range(n)]
    axts = [fig.add_axes([i / n + 0.5 / n - 0.085, 0.215, 0.17, 0.17]) for i in range(n)]
    axs = fig.add_axes([0.06, 0.055, 0.9, 0.12])
    for lb, log, info, c in runs:
        axs.plot(log["t"], 1e3 * log["x"], color=c, lw=1.4, label=lb)
        if info["failed"]:
            axs.plot(log["t"].iloc[-1], 1e3 * log["x"].iloc[-1], "x", color=c, ms=9, mew=2)
    for s_ in (-1, 1):
        axs.axhline(1e3 * s_ * p["rim"], color="k", ls=":", lw=0.8)
    axs.set(xlim=(0, t_full[-1]), ylim=(-100, 100), xlabel="t [s]", ylabel="ball x [mm]")
    axs.grid(alpha=0.3)
    axs.legend(loc="upper right", fontsize=8, ncol=n)
    cursor = axs.axvline(0, color="k", lw=0.8)
    fig.text(0.5, 0.395, MECH_KEY, ha="center", fontsize=8.5, color="#333333")

    def draw(k):
        i_glob = idx[k]
        for ax3, axt, (lb, log, info, c) in zip(ax3s, axts, runs):
            i = min(i_glob, len(log) - 1)
            row = log.iloc[i]
            j0 = max(0, i - int(trail / 0.001))
            Lk = draw_world(ax3, row, p, su, sv, sw, labels=False, still=True,
                            trail=log[["x", "y"]].to_numpy()[j0:i + 1])
            ax3.set_xticklabels([]); ax3.set_yticklabels([]); ax3.set_zticklabels([])
            ax3.set_title(f"{lb}\nball x = {1e3 * row['x']:+6.1f} mm   plate α = {np.rad2deg(row['alpha']):+5.1f}°   "
                          f"servo horn = {np.rad2deg(Lk['theta_x']):+5.1f}°", fontsize=10, color=c)
            draw_top(axt, log, i, p, trail, color=c)
            if info["failed"] and i_glob >= len(log) - 1:
                ax3.text2D(0.5, 0.5, f"RIM CONTACT at t = {info['fail_time']:.2f} s\n(simulation stops: ball leaves the plate)",
                           transform=ax3.transAxes, ha="center", color="#c00000", fontsize=11, weight="bold")
        row = runs[0][1].iloc[min(i_glob, len(runs[0][1]) - 1)] if len(runs[0][1]) > i_glob else runs[1][1].iloc[i_glob]
        fig.suptitle(f"{title}\nt = {t_full[i_glob]:.2f} s   carriage Xc = {row['Xc']:+.3f} m   ac = {row['ac']:+.2f} m/s²   "
                     "(every frame is a logged simulation state)", fontsize=12, y=0.985)
        cursor.set_xdata([t_full[i_glob]] * 2)
        return []

    anim = animation.FuncAnimation(fig, draw, frames=len(idx), blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=5000))
    plt.close(fig)
    return len(idx)
