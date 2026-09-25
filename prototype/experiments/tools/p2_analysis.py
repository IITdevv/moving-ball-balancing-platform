"""P2 analysis: servo step response, deadband, repeatability and loaded torque-speed points.

Input: logs with columns t_s, cmd_deg, angle_deg (angle from the independent sensor), one file per
test, plus a runs.csv (run_id, test, file, load_Nm, supply_V, notes).
Run: .venv/bin/python prototype/experiments/tools/p2_analysis.py <folder>
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.optimize import curve_fit


def step_segments(t, cmd):
    """Indices where the command changes."""
    return np.flatnonzero(np.abs(np.diff(cmd)) > 1e-9) + 1


def fit_step(t, cmd, ang, k, k_end, move_threshold_deg=0.05, settle_band_deg=0.1):
    """Characterise the response to the command step at index k (window up to k_end)."""
    t0, c0, c1 = t[k], cmd[k - 1], cmd[k]
    tt, yy = t[k:k_end] - t0, ang[k:k_end]
    y0 = float(np.median(ang[max(0, k - 20):k]))
    step = c1 - c0
    moved = np.flatnonzero(np.abs(yy - y0) > move_threshold_deg)
    latency = float(tt[moved[0]]) if len(moved) else np.nan
    model = lambda s, L, tau, gain: y0 + gain * step * (1 - np.exp(-np.clip(s - L, 0, None) / tau))
    try:
        (L, tau, gain), _ = curve_fit(model, tt, yy, p0=[max(latency, 0.0) if np.isfinite(latency) else 0.0, 0.03, 1.0],
                                      bounds=([0, 1e-4, 0.2], [0.2, 1.0, 2.0]))
    except RuntimeError:
        L, tau, gain = np.nan, np.nan, np.nan
    final = float(np.median(yy[-max(5, len(yy) // 10):]))
    span = final - y0
    over = float(np.max((yy - final) * np.sign(span)) / abs(span) * 100) if abs(span) > 1e-9 else np.nan
    out_band = np.flatnonzero(np.abs(yy - final) > settle_band_deg)
    settle = float(tt[out_band[-1]]) if len(out_band) else 0.0
    slope = np.gradient(yy, tt)
    return dict(t_cmd=float(t0), step_deg=float(step), moved=bool(len(moved)), latency_s=latency, fit_delay_s=float(L),
                tau_s=float(tau), gain=float(gain), overshoot_pct=over, settle_s=settle,
                steady_error_deg=float(c1 - final), peak_speed_deg_s=float(np.max(np.abs(slope))))


def slew_speed(t, ang, lo=0.2, hi=0.8):
    """Steady slew speed [deg/s] of one large move: straight-line fit of angle over the part of the
    transition between `lo` and `hi` of the total angle change (T6 torque-speed points)."""
    a0, a1 = float(np.median(ang[:10])), float(np.median(ang[-10:]))
    frac = (ang - a0) / (a1 - a0) if abs(a1 - a0) > 1e-9 else np.zeros_like(ang)
    m = (frac >= lo) & (frac <= hi)
    if m.sum() < 3:
        return np.nan
    return float(np.polyfit(t[m], ang[m], 1)[0])


def analyse_log(d):
    t, cmd, ang = d.t_s.to_numpy(), d.cmd_deg.to_numpy(), d.angle_deg.to_numpy()
    ks = list(step_segments(t, cmd)) + [len(t)]
    return pd.DataFrame([fit_step(t, cmd, ang, ks[i], ks[i + 1]) for i in range(len(ks) - 1)])


def deadband(steps):
    """Smallest commanded step that produced motion, and the largest that did not."""
    s = steps.assign(abs_step=steps.step_deg.abs())
    moved, still = s[s.moved].abs_step, s[~s.moved].abs_step
    return dict(smallest_step_moved_deg=float(moved.min()) if len(moved) else None,
                largest_step_not_moved_deg=float(still.max()) if len(still) else None)


def main():
    folder = Path(sys.argv[1])
    meta = pd.read_csv(folder / "runs.csv")
    all_steps, ts_rows = [], []
    for _, m in meta.iterrows():
        st = analyse_log(pd.read_csv(folder / m.file)).assign(run_id=m.run_id, test=m.test, load_Nm=m.get("load_Nm", np.nan))
        all_steps.append(st)
        if m.test == "T6":
            d = pd.read_csv(folder / m.file)
            t, cmd, ang = d.t_s.to_numpy(), d.cmd_deg.to_numpy(), d.angle_deg.to_numpy()
            ks = list(step_segments(t, cmd)) + [len(t)]
            speeds = [abs(slew_speed(t[a:b], ang[a:b])) for a, b in zip(ks[:-1], ks[1:]) if abs(cmd[a] - cmd[a - 1]) >= 20]
            ts_rows.append(dict(run_id=m.run_id, load_Nm=m.load_Nm, direction=m.get("notes", ""),
                                speed_rad_s=float(np.radians(np.nanmedian(speeds))) if speeds else np.nan))
    steps = pd.concat(all_steps, ignore_index=True)
    steps.to_csv(folder / "p2_steps.csv", index=False, float_format="%.6g")
    small = steps[(steps.test == "T2") & steps.moved]
    summary = dict(deadband=deadband(steps[steps.test == "T2"]),
                   tau_small_steps_s=dict(median=float(small.tau_s.median()), max=float(small.tau_s.max())) if len(small) else None,
                   latency_s=dict(median=float(steps.latency_s.median()), max=float(steps.latency_s.max())),
                   torque_speed=ts_rows)
    (folder / "p2_summary.json").write_text(json.dumps(summary, indent=1, default=float))
    print(json.dumps(summary, indent=1, default=float))


if __name__ == "__main__":
    main()
