"""G2: open-loop stationary/moving-base cases from config/scenarios_g2.json -> CSV, figures, animations."""
import argparse
import json

import numpy as np

from bbp import model as M, trajectories as T, viz, metrics
from bbp.simulate import OpenLoop, simulate

OUT = M.REPO / "results" / "g2"


def build_profile(spec, p):
    if spec["kind"] == "stationary":
        return T.stationary()
    return T.out_and_back(spec["kind"], p, scale=spec.get("scale", 1.0))


def build_cmd(spec, p):
    if spec["type"] == "ff":
        return OpenLoop(lambda t, ac: [np.arctan(ac / p["gravity"]), 0.0])
    val, t_on = np.array(spec["value"]), spec["t_on"]
    return OpenLoop(lambda t, ac: val * (t >= t_on))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--animate", nargs="*", default=["G2c_level_scurve", "G2d_ff_scurve"])
    args = ap.parse_args()
    p = M.load_params()
    cases = json.loads((M.REPO / "config" / "scenarios_g2.json").read_text())["cases"]
    OUT.mkdir(parents=True, exist_ok=True)
    summary = []
    for c in cases:
        prof = build_profile(c["profile"], p)
        log, ctrl, info = simulate(p, build_cmd(c["cmd"], p), prof, c["T"], np.array(c["z0"], float), variant=c["variant"])
        log_q, _, _ = simulate(p, build_cmd(c["cmd"], p), prof, c["T"], np.array(c["z0"], float), variant="servo")
        log.to_csv(OUT / f"{c['id']}_python.csv", index=False, float_format="%.17g")
        viz.plot_timeseries(log, info, p, f"{c['id']}: {c['desc']}", OUT / f"{c['id']}.png")
        row = dict(id=c["id"], failed=info["failed"], fail_reason=info["fail_reason"], fail_time=info["fail_time"],
                   max_abs_x_mm=1e3 * float(np.max(np.abs(log["x"]))), max_abs_y_mm=1e3 * float(np.max(np.abs(log["y"]))),
                   eps_rot_max=info["eps_rot_max"], eps_rot_rms=info["eps_rot_rms"], authority=info["authority"],
                   **metrics.a1_check(log_q, log))
        summary.append(row)
        print(json.dumps(row))
        if c["id"] in args.animate:
            n = viz.animate(log, info, p, f"{c['id']} — {c['desc']}", OUT / f"{c['id']}_python.mp4")
            print(f"  animation: {n} frames from logged states")
    (OUT / "summary_python.json").write_text(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
