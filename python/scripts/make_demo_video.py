"""Presentation demo: same S-curve carriage move (2 m/s^2) with no control, feedback only, and
feedback + preview feedforward. Truth plant = full rotating-plate model; every frame is a logged state."""
import numpy as np
import pandas as pd

from bbp import model as M, controllers as Ct, scenarios as Sc, trajectories as T, viz
from bbp.simulate import OpenLoop, simulate


def main():
    p = M.load_params()
    S = Sc.load()
    prof = T.out_and_back("scurve", p)
    Tend = 7.0
    nz = Sc.noise(S, p, int(round(Tend / p["sensor"]["sample_time"])))
    runs = []
    log, _, info = simulate(p, OpenLoop(lambda t, ac: [0.0, 0.0]), prof, Tend, np.zeros(7), variant="full")
    runs.append(("No control (plate held level)", log, info, "#c00000"))
    for cid, lb, c in (("LQR-kf", "Feedback only (LQR + Kalman)", "#2a78d6"),
                       ("LQR-kf+FFp", "Feedback + preview feedforward", "#1baf7a")):
        log, _, info = simulate(p, Ct.make_controller(cid, p), prof, Tend, np.zeros(7), noise=nz, variant="full")
        ref = pd.read_csv(M.REPO / "results" / "g6" / f"S4scurve__{cid.replace('+', 'p')}_python.csv")
        assert np.max(np.abs(ref["x"].to_numpy() - log["x"].to_numpy())) < 1e-12, "demo must match the G6 trial"
        runs.append((lb, log, info, c))
    out = M.REPO / "report" / "demo_feedforward_comparison.mp4"
    n = viz.animate_compare(runs, p, "Moving ball-balancing platform: S-curve carriage move, 2 m/s²", out, t_end=Tend)
    print(f"{out}: {n} frames")
    backup_frames(out)


# Backup slides if the video cannot be played: exact frames of the encoded video (30 fps, frame k = k/30 s).
BACKUP = {"demo_frame": 46, "demo_backup_1": 28, "demo_backup_2": 46, "demo_backup_3": 106, "demo_backup_4": 180}


def backup_frames(video):
    import subprocess
    fig = M.REPO / "report" / "figures"
    for name, k in BACKUP.items():
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", str(video), "-vf", f"select=eq(n\\,{k})", "-frames:v", "1",
                        str(fig / f"{name}.png")], check=True)
    print("backup frames:", {n: f"{k / 30:.3f} s" for n, k in BACKUP.items()})


if __name__ == "__main__":
    main()
