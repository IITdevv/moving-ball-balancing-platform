"""E1: coordinated transport (pre-registered in research/e1_plan.md, commit 1eaf1bf).

R1 = frozen LQR-kf+FFp+SR with the planned carriage (reference); R0 = LQR-kf+FFp (context);
J = joint transport controller (E2 weights, preview FF, +SR) with planned-plus-correction carriage;
F = J + E2b friction filter. Two-frame start for all. S4 S-curve 2 m/s^2 (primary), S4 S-curve 1 m/s^2,
S4 trapezoid; both servo models; 1 mm noise. Python-only. Writes results_int/e1/.
Run: .venv/bin/python research/e1_transport.py
"""
import json
from pathlib import Path

import numpy as np
import pandas as pd

from bbp import model as M, controllers as Ct, scenarios as Sc
from bbp_int.carriage import PlannedCarriage, CorrectedPlannedCarriage
from bbp_int.controllers_joint import JointTrack
from bbp_int.simulate_joint import simulate_joint, TiltOnly
from bbp_int.startup import TwoFrameStart

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results_int" / "e1"
CASES = ["S4scurve", "S4scurve_half", "S4trap"]
CTRLS = {
    "R1: LQR-kf+FFp+SR (reference)": (lambda p, prof: TiltOnly(Ct.make_controller("LQR-kf+FFp+SR", p)), PlannedCarriage),
    "R0: LQR-kf+FFp (context)": (lambda p, prof: TiltOnly(Ct.make_controller("LQR-kf+FFp", p)), PlannedCarriage),
    "J: joint transport +SR": (lambda p, prof: JointTrack(p, prof), CorrectedPlannedCarriage),
    "F: joint transport +SR, friction filter": (lambda p, prof: JointTrack(p, prof, friction_filter=True), CorrectedPlannedCarriage),
}


def moves(prof, t):
    """Planned move intervals [(t_start, t_end, destination)] from the plan sampled on t."""
    X, V, A = prof.evaluate(t)
    moving = (np.abs(V) > 1e-9) | (np.abs(A) > 1e-9)
    out, i = [], 0
    while i < len(t):
        if moving[i]:
            j = i
            while j + 1 < len(t) and moving[j + 1]:
                j += 1
            out.append((t[i], t[j], float(X[j])))
            i = j + 1
        else:
            i += 1
    return out


def lateness(log, mv, t_next):
    """Arrival = first time after which the carriage stays within 1 mm of the destination with
    |V| <= 5 mm/s until t_next; lateness = max(0, arrival - planned end)."""
    t0, t1, dest = mv
    w = (log.t >= t0) & (log.t < t_next)
    t = log.t[w].to_numpy()
    ok = (np.abs(log.Xc[w].to_numpy() - dest) <= 1e-3) & (np.abs(log.Vc[w].to_numpy()) <= 5e-3)
    bad = np.flatnonzero(~ok)
    if len(bad) and bad[-1] == len(ok) - 1:
        return np.inf
    t_arr = t[bad[-1] + 1] if len(bad) else t[0]
    return max(0.0, float(t_arr - t1))


def run(p, S, name, case_id, variant):
    case = {c["id"]: c for c in S["cases"]}[case_id]
    prof = Sc.profile(case, p)
    make, Car = CTRLS[name]
    N = int(round(case["T"] / p["sensor"]["sample_time"]))
    z0 = np.r_[Sc.z0(case), [0.0, 0.0]] if variant == "full2" else Sc.z0(case)
    ctrl = TwoFrameStart(make(p, prof), p)
    log, clog, info = simulate_joint(p, ctrl, Car(prof), case["T"], z0, noise=Sc.noise(S, p, N), variant=variant)
    t = log.t.to_numpy()
    mv = moves(prof, t)
    late = [lateness(log, m, (mv[k + 1][0] if k + 1 < len(mv) else t[-1] + 1)) for k, m in enumerate(mv)]
    move_dur = max(m[1] - m[0] for m in mv)
    Xp = prof.evaluate(t)[0]
    tilt = np.hypot(log.alpha, log.beta).to_numpy()
    rate = np.hypot(np.gradient(log.alpha, t), np.gradient(log.beta, t))
    return dict(case=case_id, controller=name, servo=variant, failed=info["failed"], fail_reason=info["fail_reason"],
                peak_ball_mm=1e3 * float(np.max(np.hypot(log.x, log.y))), rms_ball_mm=1e3 * float(np.sqrt(np.mean(log.x ** 2 + log.y ** 2))),
                rms_tilt_deg=float(np.degrees(np.sqrt(np.mean(tilt ** 2)))), peak_tilt_deg=float(np.degrees(tilt.max())),
                rms_tilt_rate_deg_s=float(np.degrees(np.sqrt(np.mean(rate ** 2)))),
                peak_correction_mm=1e3 * float(np.max(np.abs(log.Xc.to_numpy() - Xp))),
                final_carriage_error_mm=1e3 * abs(float(log.Xc.iloc[-1] - Xp[-1])),
                lateness_ms=[1e3 * x for x in late], lateness_limit_ms=1e3 * 0.05 * move_dur,
                peak_ac=float(np.max(np.abs(log.ac))), mu_req_max=info["mu_req_max"], N_min=info["n_contact_min"],
                filter_active_pct=100 * getattr(ctrl.ctrl, "f", ctrl.ctrl).__dict__.get("active", 0) / len(clog)
                if name.startswith("F") else None)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    S = Sc.load()
    rows = [run(p, S, name, c, v) for c in CASES for v in ("full", "full2") for name in CTRLS]
    df = pd.DataFrame(rows)
    df.to_json(OUT / "e1_runs.json", orient="records", indent=1)
    df.drop(columns=["lateness_ms"]).to_csv(OUT / "e1_runs.csv", index=False, float_format="%.5g")
    pd.set_option("display.width", 260)
    print(df.round(3).to_string())


if __name__ == "__main__":
    main()
