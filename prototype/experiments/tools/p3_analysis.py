"""P3 analysis: tray flatness and load-induced deflection (rigid tilt vs plate bending).

Input CSV (templates/p3_readings.csv): case, repeat, x_mm, y_mm, z_mm, load_N, load_x_mm, load_y_mm
(case 'L0' = no load). Heights are dial readings relative to the base (positive up).
Run: .venv/bin/python prototype/experiments/tools/p3_analysis.py <readings.csv>
"""
import json
import sys

import numpy as np
import pandas as pd


def plane_fit(x, y, z):
    A = np.column_stack([np.ones_like(x), x, y])
    c, *_ = np.linalg.lstsq(A, z, rcond=None)
    return c, z - A @ c


def quad_fit(x, y, z):
    A = np.column_stack([np.ones_like(x), x, y, x * x, x * y, y * y])
    c, *_ = np.linalg.lstsq(A, z, rcond=None)
    return c


def slope_deg(gx, gy):
    """Slope magnitude [deg] from a height gradient [mm/mm]."""
    return float(np.degrees(np.arctan(np.hypot(gx, gy))))


def flatness(l0):
    c, res = plane_fit(l0.x_mm.to_numpy(), l0.y_mm.to_numpy(), l0.z_mm.to_numpy())
    g = l0.assign(res=res).pivot_table(index="y_mm", columns="x_mm", values="res")
    xs, ys = g.columns.to_numpy(float), g.index.to_numpy(float)
    sx = np.abs(np.diff(g.to_numpy(), axis=1)) / np.diff(xs)[None, :]
    sy = np.abs(np.diff(g.to_numpy(), axis=0)) / np.diff(ys)[:, None]
    return dict(peak_to_valley_mm=float(res.max() - res.min()),
                max_local_slope_deg=float(np.degrees(np.arctan(max(np.nanmax(sx), np.nanmax(sy))))),
                plane_tilt_deg=slope_deg(c[1], c[2]))


def load_case(d, l0):
    m = d.merge(l0[["x_mm", "y_mm", "z_mm"]], on=["x_mm", "y_mm"], suffixes=("", "_0"))
    x, y, dz = m.x_mm.to_numpy(), m.y_mm.to_numpy(), (m.z_mm - m.z_mm_0).to_numpy()
    c, res = plane_fit(x, y, dz)
    q = quad_fit(x, y, res)
    lx, ly = float(d.load_x_mm.iloc[0]), float(d.load_y_mm.iloc[0])
    gx = q[1] + 2 * q[3] * lx + q[4] * ly
    gy = q[2] + q[4] * lx + 2 * q[5] * ly
    load = float(d.load_N.iloc[0])
    rigid, bend = slope_deg(c[1], c[2]), slope_deg(gx, gy)
    return dict(load_N=load, load_x_mm=lx, load_y_mm=ly, rigid_tilt_deg=rigid, bending_slope_deg=bend,
                rigid_deg_per_N=rigid / load if load else None, bending_deg_per_N=bend / load if load else None)


def analyse(df):
    avg = df.groupby(["case", "x_mm", "y_mm"], as_index=False).agg(
        z_mm=("z_mm", "mean"), z_sd=("z_mm", "std"), load_N=("load_N", "first"),
        load_x_mm=("load_x_mm", "first"), load_y_mm=("load_y_mm", "first"))
    l0 = avg[avg.case == "L0"]
    out = dict(flatness=flatness(l0), repeatability_mm_max_sd=float(avg.z_sd.max()) if avg.z_sd.notna().any() else None,
               cases={})
    for case, d in avg[avg.case != "L0"].groupby("case"):
        out["cases"][case] = load_case(d, l0)
    return out


def main():
    res = analyse(pd.read_csv(sys.argv[1]))
    print(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main()
