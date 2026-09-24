"""Integrated carriage-tray control: feasibility numbers (analysis only; no controllers).

Reads the frozen sim-v1.0 parameters and trajectory generator read-only. Writes research/results/.
Run: .venv/bin/python research/feasibility_calc.py
"""
import json
from pathlib import Path

import numpy as np
from scipy.linalg import null_space

from bbp import model as M, trajectories as T

OUT = Path(__file__).resolve().parent / "results"
DEG = np.pi / 180


def input_matrix(p, alpha, beta, ac):
    """d(x_ddot, y_ddot)/d(alpha, beta, a_c) of the reduced model at an operating point."""
    g, gam = p["gravity"], p["gamma"]
    ca, sa, cb, sb = np.cos(alpha), np.sin(alpha), np.cos(beta), np.sin(beta)
    return gam * np.array([
        [g * ca + ac * sa, 0.0, -ca],
        [-g * sa * sb + ac * ca * sb, g * ca * cb + ac * sa * cb, sa * sb]])


def augmented_lti(p, tau_s, tau_c):
    """x-channel + y-channel linearization at level with first-order tilt servos (tau_s) and a first-order
    carriage acceleration loop (tau_c; tau_c = 0 -> ideal acceleration command).
    States: [x, vx, Xc, Vc, alpha, (ac), y, vy, beta]; inputs [alpha_cmd, beta_cmd, ac_cmd]."""
    g, gam = p["gravity"], p["gamma"]
    ideal = tau_c == 0
    n = 8 if ideal else 9
    A, B = np.zeros((n, n)), np.zeros((n, 3))
    ix, ivx, iX, iV, ia = 0, 1, 2, 3, 4
    iy, ivy, ib = (5, 6, 7) if ideal else (6, 7, 8)
    A[ix, ivx] = A[iX, iV] = A[iy, ivy] = 1
    A[ivx, ia] = gam * g
    A[ivy, ib] = gam * g
    A[ia, ia] = A[ib, ib] = -1 / tau_s
    B[ia, 0] = B[ib, 1] = 1 / tau_s
    if ideal:
        B[ivx, 2] = -gam
        B[iV, 2] = 1
    else:
        ic = 5
        A[ivx, ic] = -gam
        A[iV, ic] = 1
        A[ic, ic] = -1 / tau_c
        B[ic, 2] = 1 / tau_c
    return A, B, dict(x=ix, vx=ivx, Xc=iX, Vc=iV, alpha=ia, y=iy, vy=ivy, beta=ib)


def _pbh(A, M, left):
    """PBH test: min over eigenvalues of rank [lambda I - A, B] (or its dual); well conditioned, unlike
    the Krylov matrix whose columns scale as (1/tau)^k."""
    n = A.shape[0]
    worst = n
    for lam in np.unique(np.round(np.linalg.eigvals(A), 9)):
        P = np.hstack([lam * np.eye(n) - A, M]) if left else np.vstack([lam * np.eye(n) - A, M])
        sv = np.linalg.svd(P, compute_uv=False)
        worst = min(worst, int(np.sum(sv > 1e-9 * sv[0])))
    return worst, n


def ctrb_rank(A, B):
    r, n = _pbh(A, B, True)
    return dict(controllable=r == n, pbh_min_rank=r, n=n)


def obsv_rank(A, C):
    r, n = _pbh(A, C, False)
    return dict(observable=r == n, pbh_min_rank=r, n=n)


def move_duration(kind, p, d=0.40):
    c = p["carriage"]
    segs = T._trapezoid_move(d, c["v_max"], c["a_max"], 1) if kind == "trapezoid" else \
        T._scurve_move(d, c["v_max"], c["a_max"], c["j_max"], 1)
    return float(sum(s[0] for s in segs))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    p = M.load_params()
    g, gam = p["gravity"], p["gamma"]
    lim, amax, vmax, jmax = p["plate"]["tilt_limit"], p["carriage"]["a_max"], p["carriage"]["v_max"], p["carriage"]["j_max"]
    res = {}

    # 1. local input structure
    pts = {"level": (0, 0, 0), "alpha 11.5 deg, ac 2 (preview FF)": (np.arctan(2 / g), 0, 2.0),
           "alpha 10, beta 10 deg, ac 1": (10 * DEG, 10 * DEG, 1.0), "alpha 15, beta 15 deg, ac -2": (lim, lim, -2.0)}
    res["input_matrix"] = {}
    for k, (a, b, ac) in pts.items():
        Bm = input_matrix(p, a, b, ac)
        ns = null_space(Bm)[:, 0]
        ns = ns / ns[np.argmax(np.abs(ns))]
        res["input_matrix"][k] = dict(B=Bm.round(5).tolist(), rank=int(np.linalg.matrix_rank(Bm)),
                                      singular_values=np.linalg.svd(Bm, compute_uv=False).tolist(),
                                      nullspace_direction_alpha_beta_ac=ns.tolist())
    res["nullspace_note"] = ("At level the null direction is (d alpha, d beta, d ac) = (1, 0, g): tilting by d ac / g "
                             "cancels a carriage acceleration exactly; the nonlinear version is tan(alpha) = ac/g.")
    # authority along x per unit of each actuator's limit
    res["x_authority_m_s2"] = dict(tilt_only=gam * g * np.sin(lim), carriage_only=gam * amax,
                                   combined_same_sign=gam * (g * np.sin(lim) + amax * np.cos(lim)),
                                   y_axis_carriage_effect_at_level=0.0)

    # 2. augmented LTI: controllability / observability
    A, B, ix = augmented_lti(p, p["actuator"]["tau"], 0.0)
    A2, B2, ix2 = augmented_lti(p, p["actuator"]["tau"], 0.05)
    res["augmented"] = {}
    for name, (AA, BB, ii) in {"ideal carriage acceleration": (A, B, ix), "first-order carriage loop, tau_c = 50 ms (placeholder)": (A2, B2, ix2)}.items():
        n = AA.shape[0]
        def C_of(rows):
            """rows: list of state names, or dicts {state: coefficient} for combined measurements."""
            C = np.zeros((len(rows), n))
            for r_, s in enumerate(rows):
                for k, c in ({s: 1.0} if isinstance(s, str) else s).items():
                    C[r_, ii[k]] = c
            return C
        res["augmented"][name] = dict(
            n_states=n, ctrb_all_inputs=ctrb_rank(AA, BB),
            ctrb_tilt_only=ctrb_rank(AA, BB[:, :2]), ctrb_carriage_only=ctrb_rank(AA, BB[:, 2:]),
            obsv_camera_only=obsv_rank(AA, C_of(["x", "y"])),
            obsv_camera_plus_encoder=obsv_rank(AA, C_of(["x", "y", "Xc"])),
            obsv_fixed_world_camera_ball_only=obsv_rank(AA, C_of([{"x": 1.0, "Xc": 1.0}, "y"])),
            obsv_fixed_world_camera_plus_encoder=obsv_rank(AA, C_of([{"x": 1.0, "Xc": 1.0}, "y", "Xc"])),
            obsv_fixed_camera_ball_and_carriage_fiducials=obsv_rank(AA, C_of([{"x": 1.0, "Xc": 1.0}, "y", "Xc"])))
    res["augmented_note"] = ("With tilt only, (Xc, Vc) are uncontrollable (the carriage is a separate chain). "
                             "Tilt + carriage makes the whole augmented state controllable; carriage alone controls "
                             "the x-chain and the carriage but not y. Observability is a property of the MEASUREMENT MODEL: "
                             "a camera that sees only the ball (tray-mounted or fixed) cannot observe Xc; any measurement of "
                             "Xc (encoder, or a fixed camera that also tracks carriage/tray fiducials) makes the state observable.")

    # 3. what the carriage can do to the ball over a complete manoeuvre (reduced model, level tray)
    res["carriage_net_effect"] = dict(
        relative_velocity_change="-gamma * (Vc_end - Vc_start): zero for a manoeuvre that starts and ends at rest",
        relative_position_change="-gamma * (Xc_end - Xc_start - Vc_start * T): 5/7 of the net carriage displacement",
        ball_world_position_change="(1 - gamma) * carriage displacement (2/7)",
        example_relative_shift_for_full_travel_mm=1e3 * gam * 2 * p["hardware"]["stops"]["carriage_soft_limit"],
        transient_relative_velocity_change_max_m_s=gam * vmax,
        time_to_reach_vmax_s=vmax / amax + amax / jmax,
        carriage_stopping_distance_from_vmax_m=vmax ** 2 / (2 * amax) + vmax * amax / (2 * jmax),
        note="The carriage can change the ball's relative velocity by at most gamma * v_max = 0.36 m/s while "
             "it speeds up, and gives the same amount back while it stops. Capture must keep "
             "|Xc| + stopping distance <= travel limit at all times.")

    # 4. capture envelope: ball entering at the rim, moving inward (bounds, reduced model, no lag)
    rim = p["rim"]
    a_tilt = gam * g * np.sin(lim)
    d_tray = 2 * rim
    travel = p["hardware"]["stops"]["carriage_soft_limit"]
    res["capture_bounds"] = dict(
        tilt_only_max_entry_speed_m_s=float(np.sqrt(2 * a_tilt * d_tray)),
        tilt_plus_carriage_travel_upper_bound_m_s=float(np.sqrt(2 * a_tilt * (d_tray + travel))),
        note="Upper bound only: assumes the carriage can follow the ball over its whole one-sided travel and "
             "ignores the carriage v/a/j limits and returning to rest; the real envelope needs the E2 study.")

    # 5. transport: what limits the time
    res["transport"] = dict(
        max_ac_cancellable_by_tilt=g * np.tan(lim), carriage_a_max=amax,
        scurve_move_0p4m_s=move_duration("scurve", p), trapezoid_move_0p4m_s=move_duration("trapezoid", p),
        quintic_move_0p4m_s=float(max(1.875 * 0.4 / vmax, np.sqrt(5.7735 * 0.4 / amax), (60 * 0.4 / jmax) ** (1 / 3))),
        note="Tilt can cancel up to g tan 15 deg = 2.63 m/s^2 > the 2 m/s^2 carriage limit, so under the "
             "current limits the carriage, not the tray, sets the minimum transport time.")

    # 6. launch feasibility with the existing actuators
    launch = []
    for x in (0.0, 0.04, 0.0875):
        for w in (3.0, 8.0):
            vn = w * x
            launch.append(dict(x_mm=1e3 * x, plate_rate=w, normal_speed_m_s=vn, apex_mm=1e3 * vn ** 2 / (2 * g),
                               decel_needed_to_separate_rad_s2=(g / x if x > 0 else None)))
    res["tilt_flick"] = launch
    res["carriage_normal_effect"] = dict(
        N_over_m_min_at_15deg_ac_minus2=float(np.cos(lim) * (g * np.cos(lim) - amax * np.sin(lim))),
        note="Horizontal carriage acceleration changes N/m by at most a_c sin(tilt); it cannot unload the contact or launch the ball.")
    heave = []
    for H in (0.01, 0.025, 0.05):
        v0 = np.sqrt(2 * g * H)
        tf = 2 * v0 / g
        heave.append(dict(apex_mm=1e3 * H, launch_speed_m_s=v0, stroke_mm_at_3g=1e3 * v0 ** 2 / (2 * 3 * g),
                          flight_time_ms=1e3 * tf, frames_50fps=tf * 50, frames_240fps=tf * 240,
                          top_camera_scale_change_pct_at_0p4m=100 * H / 0.4))
    res["vertical_launch_requirement"] = heave
    (OUT / "feasibility.json").write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main()
