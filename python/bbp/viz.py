"""Figures and animations drawn ONLY from logged simulation states (no re-simulation, no smoothing)."""
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from . import model as M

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


def draw_world(ax3, row, p, su=None, sv=None, sw=None, labels=True, still=False):
    """3D world view of rail, carriage, gimbal post, tilted plate, ball and reference from ONE logged row."""
    L, r, h = p["plate"]["half_width"], p["ball"]["radius"], p["plate"]["pivot_height"]
    travel = p["carriage"]["travel"]
    if su is None:
        su, sv, sw = sphere_mesh(r)
    ax3.cla()
    R = M.rotation(row["alpha"], row["beta"])
    piv = np.array([row["Xc"], 0.0, h])
    ax3.plot([-travel / 2 - 0.05, travel / 2 + 0.05], [0.03, 0.03], [0, 0], color="0.4", lw=2)
    ax3.plot([-travel / 2 - 0.05, travel / 2 + 0.05], [-0.03, -0.03], [0, 0], color="0.4", lw=2)
    ax3.add_collection3d(Poly3DCollection(_cuboid((row["Xc"], 0, 0.015), (0.06, 0.05, 0.015)),
                                          facecolor="#8c8c8c", edgecolor="k", lw=0.3, alpha=0.9))
    ax3.plot([row["Xc"]] * 2, [0, 0], [0.03, h], color="k", lw=3)
    corners = np.array([piv + R @ np.array([sx * L, sy * L, 0]) for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
    ax3.add_collection3d(Poly3DCollection([corners], facecolor="#cfe3f5", edgecolor="#1f4e79", lw=1.2,
                                          alpha=0.55 if still else 0.75))
    c = piv + R @ np.array([row["x"], row["y"], r])
    ax3.plot_surface(c[0] + su, c[1] + sv, c[2] + sw, color="#3a3a3a" if still else "#b0b0b0", shade=True, linewidth=0)
    refw = piv + R @ np.array([row["x_ref"], row["y_ref"], 0.001])
    if still:   # close-up that follows the carriage; plate-centre marker instead of axis arrows
        ax3.scatter(*refw, marker="+", color="#e34948", s=30, depthshade=False)
        ax3.set_xlim(row["Xc"] - 0.16, row["Xc"] + 0.16)
        ax3.set_ylim(-0.13, 0.13)
        ax3.set_zlim(0.0, 0.22)
        ax3.set_box_aspect((0.32, 0.26, 0.22))
        ax3.view_init(elev=24, azim=-58)
        return
    ax3.scatter(*refw, marker="x", color="r", s=40)
    ax3.quiver(*piv, *(0.06 * R[:, 0]), color=COL["x"], lw=1)
    ax3.quiver(*piv, *(0.06 * R[:, 1]), color=COL["y"], lw=1)
    ax3.set_xlim(-travel / 2 - 0.08, travel / 2 + 0.08)
    ax3.set_ylim(-0.2, 0.2)
    ax3.set_zlim(0, 0.3)
    ax3.set_box_aspect((travel + 0.16, 0.4, 0.3))
    ax3.view_init(elev=22, azim=-60)
    if labels:
        ax3.set_xlabel("world X [m]")
        ax3.set_ylabel("world Y [m]")
        ax3.set_zlabel("Z [m]")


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
        draw_world(ax3, row, p, su, sv, sw)
        ax3.set_title(f"World view   t = {row['t']:.3f} s (logged)", fontsize=10)

        axt.cla()
        axt.add_patch(plt.Rectangle((-L * 1e3, -L * 1e3), 2 * L * 1e3, 2 * L * 1e3, fc="#eef5fb", ec="#1f4e79", lw=1.5))
        axt.add_patch(plt.Rectangle((-p["rim"] * 1e3,) * 2, 2 * p["rim"] * 1e3, 2 * p["rim"] * 1e3, fc="none", ec="k", ls=":", lw=0.8))
        j0 = max(0, i - int(trail / (t[1] - t[0])))
        axt.plot(1e3 * log["x"].iloc[j0:i + 1], 1e3 * log["y"].iloc[j0:i + 1], color="0.5", lw=1)
        axt.add_patch(plt.Circle((1e3 * row["x"], 1e3 * row["y"]), r * 1e3, fc="#b0b0b0", ec="k"))
        axt.plot(1e3 * row["x_ref"], 1e3 * row["y_ref"], "rx", ms=8)
        axt.set_xlim(-L * 1e3 - 5, L * 1e3 + 5)
        axt.set_ylim(-L * 1e3 - 5, L * 1e3 + 5)
        axt.set_aspect("equal")
        axt.set_xlabel("tray x [mm]")
        axt.set_ylabel("tray y [mm]")
        axt.set_title("Tray-local top view (ball relative to tray)", fontsize=10)
        axt.text(0.02, -0.28, f"α = {np.rad2deg(row['alpha']):+6.2f}°   β = {np.rad2deg(row['beta']):+6.2f}°\n"
                              f"Xc = {row['Xc']:+.3f} m   Vc = {row['Vc']:+.3f} m/s   ac = {row['ac']:+.2f} m/s²",
                 transform=axt.transAxes, fontsize=9, family="monospace", va="top")
        cursor.set_xdata([row["t"], row["t"]])
        return []

    fig.suptitle(title, fontsize=11, x=0.5, y=0.985)
    anim = animation.FuncAnimation(fig, draw, frames=len(idx), blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=3000))
    plt.close(fig)
    return len(idx)


def animate_compare(logs, p, title, path, fps=30):
    """Side-by-side demo: one close-up 3D view per controller plus a shared displacement strip.

    logs: {label: log}. All logs must share the same time grid; frames are logged samples only.
    """
    labels = list(logs)
    t = logs[labels[0]]["t"].to_numpy()
    for lb in labels[1:]:
        assert np.array_equal(logs[lb]["t"].to_numpy()[: len(t)], t), "logs must share the time grid"
    idx = frame_indices(t, fps)
    su, sv, sw = sphere_mesh(p["ball"]["radius"])
    n = len(labels)
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    axs3 = [fig.add_axes([i / n, 0.30, 1 / n, 0.54], projection="3d") for i in range(n)]
    axs = fig.add_axes([0.07, 0.07, 0.88, 0.2])
    cols = ["#2a78d6", "#1baf7a", "#eb6834", "#e87ba4"]
    for lb, c in zip(labels, cols):
        axs.plot(t, 1e3 * logs[lb]["x"], color=c, lw=1.4, label=lb)
    axs.set(xlim=(t[0], t[-1]), xlabel="t [s]", ylabel="ball x [mm]")
    axs.grid(alpha=0.3)
    axs.legend(loc="upper right", fontsize=9)
    cursor = axs.axvline(0, color="k", lw=0.8)

    def draw(k):
        i = idx[k]
        for ax, lb, c in zip(axs3, labels, cols):
            row = logs[lb].iloc[i]
            draw_world(ax, row, p, su, sv, sw, labels=False, still=True)
            ax.set_xticklabels([]); ax.set_yticklabels([]); ax.set_zticklabels([])
            ax.set_title(f"{lb}\nball x = {1e3 * row['x']:+6.1f} mm   α = {np.rad2deg(row['alpha']):+5.1f}°",
                         fontsize=11, color=c)
        row = logs[labels[0]].iloc[i]
        fig.suptitle(f"{title}\nt = {row['t']:.2f} s   carriage Xc = {row['Xc']:+.3f} m   "
                     f"ac = {row['ac']:+.2f} m/s²   (logged states)", fontsize=12, y=0.985)
        cursor.set_xdata([row["t"], row["t"]])
        return []

    anim = animation.FuncAnimation(fig, draw, frames=len(idx), blit=False)
    anim.save(path, writer=animation.FFMpegWriter(fps=fps, bitrate=4000))
    plt.close(fig)
    return len(idx)
