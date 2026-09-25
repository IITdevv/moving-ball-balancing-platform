"""P2 load points for the drum-and-hanging-mass torque method, and the reflected-inertia load bar.

A drum of radius r_d on the servo output, with a string and a hanging mass m, gives a constant load
torque tau = m g r_d at every angle (unlike a lever). The hanging mass also adds inertia m r_d^2, so
torque-speed points are read from the steady slew phase, and response/acceleration tests use the
inertia bar without hanging masses. Writes prototype/experiments/templates/p2_load_points.csv.
Run: .venv/bin/python prototype/experiments/tools/p2_load_points.py [--drum 0.025]
"""
import sys
from pathlib import Path

import pandas as pd

G = 9.81
HERE = Path(__file__).resolve().parents[1]
# torque points [N m] at the horn (40 mm horn): 0, 0.10, A ~0.20, 0.30, B 0.35, 0.45, C ~0.59
POINTS = [(0.0, "no load"), (0.10, ""), (0.20, "A: shaped simulated peak x2.5"), (0.30, ""), (0.35, "B: screening point"),
          (0.45, ""), (0.60, "C: unshaped simulated peak x2.5")]
PLATE_INERTIA = 1.03e-3 + 0.0642 * 0.0875 ** 2          # tray + ball at the rim [kg m^2] (assumed)


def main():
    r = float(sys.argv[sys.argv.index("--drum") + 1]) if "--drum" in sys.argv else 0.025
    rows = [dict(torque_Nm=t, hanging_mass_kg=round(t / (G * r), 3), added_inertia_kgm2=(t / (G * r)) * r ** 2,
                 lift_per_80deg_mm=round(1e3 * r * 80 / 57.2958, 1), note=n) for t, n in POINTS]
    df = pd.DataFrame(rows)
    out = HERE / "templates" / "p2_load_points.csv"
    df.to_csv(out, index=False, float_format="%.4g")
    for horn in (0.040, 0.035):
        Ih = PLATE_INERTIA * (horn / 0.085) ** 2
        print(f"horn {1e3*horn:.0f} mm: reflected inertia {Ih:.3g} kg m^2 = two {Ih / (2 * 0.05 ** 2) * 1e3:.0f} g masses at 50 mm")
    print(df.to_string(index=False))
    print(f"written {out}")


if __name__ == "__main__":
    main()
