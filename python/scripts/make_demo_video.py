"""Presentation demo: side-by-side animation, feedback only vs preview feedforward (G6 S4scurve, full model)."""
import pandas as pd

from bbp import model as M, viz


def main():
    p = M.load_params()
    d = M.REPO / "results" / "g6"
    logs = {"LQR-kf, feedback only": pd.read_csv(d / "S4scurve__LQR-kf_python.csv"),
            "LQR-kf + preview feedforward": pd.read_csv(d / "S4scurve__LQR-kfpFFp_python.csv")}
    out = M.REPO / "report" / "demo_feedforward_comparison.mp4"
    n = viz.animate_compare(logs, p, "Moving ball-balancing platform: S-curve carriage move, 2 m/s²", out)
    print(f"{out}: {n} frames")


if __name__ == "__main__":
    main()
