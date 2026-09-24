"""Servo candidate screening against the stationary-tray torque-speed requirement (prototype workstream).

Candidates are entered from MANUFACTURER DATA ONLY, with the source recorded, in a CSV with the columns
of `servo_candidates_template.csv`. Requirement points come from
prototype/design/results/layout_v2/layout_v2.json (40 mm horn by default, 35 mm alternative).

The requirement is a torque AND a speed at the same time. A datasheet stall torque and no-load speed
are the two end points of one curve and are never used as if both were available at once:
  - with a digitized manufacturer torque-speed curve (at the operating voltage), speed at the required
    torque is interpolated from it;
  - with only stall torque and no-load speed, a linear DC-motor line w(t) = w0 (1 - t / t_stall) is used
    as a SCREEN (optimistic for servos whose electronics limit current);
  - values quoted at a voltage other than the operating voltage are not rescaled: the candidate is
    marked "data at wrong voltage".
Every candidate that passes still needs the P2 bench test; nothing here is a selection.
Run: .venv/bin/python prototype/components/servo_screening.py [candidates.csv] [--horn 35]
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
LAYOUT = HERE.parent / "design" / "results" / "layout_v2" / "layout_v2.json"
TRAVEL_NEEDED_DEG = 45.0          # horn range to the +-17 deg stops is -38.1/+38.7 deg (40 mm), plus margin
HOLD_TORQUE_NM = 0.026            # ball at the rim, level, 40 mm horn
RMS_TORQUE_NM = 0.012             # simulated shaped runs, 40 mm horn
DEADBAND_MAX_DEG = 0.25


def requirement_points(horn_mm=40):
    r = json.loads(LAYOUT.read_text())[f"horn_{horn_mm}"]
    return {pt["name"].split(":")[0]: (pt["tau_Nm"], pt["omega_rad_s"]) for pt in r["torque_speed_points"]}


def speed_at(row, tau, curve_dir):
    """Available speed [rad/s] at torque tau, and the method used."""
    curve = str(row.get("curve_csv", "") or "").strip()
    if curve and curve.lower() != "nan":
        d = pd.read_csv((curve_dir / curve) if not Path(curve).is_absolute() else Path(curve))
        d = d.sort_values("torque_Nm")
        if tau > d.torque_Nm.max():
            return 0.0, "curve"
        return float(np.interp(tau, d.torque_Nm, d.speed_rad_s)), "curve"
    ts, t60 = float(row["stall_torque_Nm"]), float(row["no_load_t60_s"])
    w0 = (np.pi / 3) / t60
    return (max(0.0, w0 * (1 - tau / ts)), "linear screen")


def screen(df, horn_mm=40, curve_dir=HERE):
    pts = requirement_points(horn_mm)
    out = []
    for _, row in df.iterrows():
        res = dict(model=row["model"], source=row.get("source", ""))
        missing = [c for c in ("stall_torque_Nm", "no_load_t60_s", "datasheet_voltage_V", "operating_voltage_V")
                   if pd.isna(row.get(c))]
        if missing:
            out.append({**res, "verdict": "incomplete data", "notes": "missing " + ", ".join(missing)})
            continue
        if abs(float(row["datasheet_voltage_V"]) - float(row["operating_voltage_V"])) > 1e-9:
            out.append({**res, "verdict": "data at wrong voltage",
                        "notes": "obtain data at the operating voltage (no rescaling is applied)"})
            continue
        notes, ok = [], True
        for name, (tau, om) in pts.items():
            w, how = speed_at(row, tau, curve_dir)
            res[f"{name}_speed_margin_pct"] = 100 * (w / om - 1)
            res[f"{name}_method"] = how
            if name in ("A", "B") and w < om:
                ok = False
                notes.append(f"point {name}: {w:.2f} < {om:.2f} rad/s at {tau:.2f} N·m")
        if not pd.isna(row.get("travel_deg")) and float(row["travel_deg"]) / 2 < TRAVEL_NEEDED_DEG:
            ok = False
            notes.append(f"travel ±{float(row['travel_deg'])/2:.0f}° < ±{TRAVEL_NEEDED_DEG:.0f}°")
        if not pd.isna(row.get("continuous_torque_Nm")):
            if float(row["continuous_torque_Nm"]) < max(HOLD_TORQUE_NM, RMS_TORQUE_NM):
                ok = False
                notes.append("continuous torque below the holding requirement")
        else:
            notes.append("continuous rating not given: bench T9 decides")
        if not pd.isna(row.get("deadband_deg")) and float(row["deadband_deg"]) > DEADBAND_MAX_DEG:
            ok = False
            notes.append(f"deadband {row['deadband_deg']}° > {DEADBAND_MAX_DEG}°")
        res["verdict"] = "screen pass: bench test P2 required" if ok else "fail"
        res["notes"] = "; ".join(notes)
        out.append(res)
    return pd.DataFrame(out)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    horn = 35 if "--horn" in sys.argv and "35" in sys.argv else 40
    path = Path(args[0]) if args else HERE / "servo_candidates.csv"
    if not path.exists():
        print(f"{path} not found: copy servo_candidates_template.csv, fill it from datasheets, and rerun.")
        return
    res = screen(pd.read_csv(path), horn, curve_dir=path.parent)
    res.to_csv(path.with_name(path.stem + f"_screened_horn{horn}.csv"), index=False, float_format="%.1f")
    pd.set_option("display.width", 200)
    print(res.to_string(index=False))


if __name__ == "__main__":
    main()
