"""Linear loop analysis (G7): exact controller state-space forms, discrete plant, S/T singular values, margins.

Controllers are the linear (unsaturated, no feedforward, zero reference) parts of the implemented
digital controllers, written as u = Kc(z) y. Tested sample-by-sample against controllers.py.
The loop is broken at the plant input: L(z) = -Kc(z) P(z), S = (I + L)^-1, T = L (I + L)^-1.
"""
import numpy as np
from scipy.linalg import block_diag

from . import model as M, controllers as Ct


def controller_ss(cid, p):
    """(Ac, Bc, Cc, Dc) with input y (2) and output u (2); sample time Ts."""
    Ts = p["sensor"]["sample_time"]
    base = cid.split("+")[0]
    if base in ("PID", "LQR-diff"):
        tf = p["pid"]["deriv_filter_tau"]
        a = tf / (tf + Ts)
        if base == "PID":
            g = Ct.pid_gains(p)
            Kp, Ki, Kd = g["Kp"], g["Ki"], g["Kd"]
        else:
            K = Ct.lqr_design(p)["K"]
            Kp, Ki, Kd = K[0, 0], 0.0, K[0, 2]
        # per-axis states [I, v, y_prev]
        A1 = np.array([[1.0, 0.0, 0.0], [0.0, a, -(1 - a) / Ts], [0.0, 0.0, 0.0]])
        B1 = np.array([[Ts], [(1 - a) / Ts], [1.0]])
        C1 = np.array([[-Ki, -Kd * a, Kd * (1 - a) / Ts]])
        D1 = np.array([[-(Kp + Kd * (1 - a) / Ts)]])
        if base == "LQR-diff":  # no integrator state
            A1, B1, C1 = A1[1:, 1:], B1[1:], C1[:, 1:]
        return (block_diag(A1, A1), block_diag(B1, B1), block_diag(C1, C1), block_diag(D1, D1))
    kf = Ct.kalman_design(p)
    Ad, Bd, C, Mk = kf["Ad"], kf["Bd"], kf["C"], kf["Mk"]
    IMC = np.eye(4) - Mk @ C
    if base == "LQRs-kf":
        kf6, K = Ct.kalman_servo_design(p), Ct.lqr_servo_design(p)["K"]
        IMC6 = np.eye(6) - kf6["Mk"] @ kf6["C"]
        Acl = kf6["Ad"] - kf6["Bd"] @ K
        return Acl @ IMC6, Acl @ kf6["Mk"], -K @ IMC6, -K @ kf6["Mk"]
    if base == "LQR-kf":
        K = Ct.lqr_design(p)["K"]
        Acl = Ad - Bd @ K
        return Acl @ IMC, Acl @ Mk, -K @ IMC, -K @ Mk
    if base == "LQI-kf":
        K = Ct.lqr_design(p, integral=True)["K"]
        Kx, Kxi = K[:, :4], K[:, 4:]
        # states [xm (4); xi (2)]
        Ac = np.block([[(Ad - Bd @ Kx) @ IMC, -Bd @ Kxi], [np.zeros((2, 4)), np.eye(2)]])
        Bc = np.vstack([(Ad - Bd @ Kx) @ Mk, Ts * np.eye(2)])
        Cc = np.hstack([-Kx @ IMC, -Kxi])
        Dc = -Kx @ Mk
        return Ac, Bc, Cc, Dc
    raise ValueError(cid)


def plant_ss(p, servo=True, latency=0):
    """ZOH-discretised linear plant u -> y (servo 6-state or ideal 4-state), plus 'latency' samples of pure delay on y."""
    Ts = p["sensor"]["sample_time"]
    A, B, C, _, E = (M.linear_servo_model if servo else M.linear_model)(p)
    Ad, Bd, _ = M.c2d(A, B, E, Ts)
    Cd, Dd = C, np.zeros((2, 2))
    for _ in range(latency):  # append a one-sample delay register on the output
        n = Ad.shape[0]
        Ad = np.block([[Ad, np.zeros((n, 2))], [Cd, np.zeros((2, 2))]])
        Bd = np.vstack([Bd, Dd])
        Cd = np.hstack([np.zeros((2, n)), np.eye(2)])
        Dd = np.zeros((2, 2))
    return Ad, Bd, Cd, Dd


def closed_loop_A(ctrl, plant):
    """Interconnection u = Kc y, y = P u (both strictly proper plant, D_p = 0)."""
    Ac, Bc, Cc, Dc = ctrl
    Ap, Bp, Cp, Dp = plant
    assert np.allclose(Dp, 0)
    return np.block([[Ap + Bp @ Dc @ Cp, Bp @ Cc], [Bc @ Cp, Ac]])


def freq_resp(sys, z):
    A, B, C, D = sys
    n = A.shape[0]
    return C @ np.linalg.solve(z * np.eye(n) - A, B) + D


def loop_analysis(ctrl, plant, Ts, n=2000):
    w = np.logspace(-1, np.log10(np.pi / Ts), n)   # up to and including Nyquist
    sS, sT = np.zeros((n, 2)), np.zeros((n, 2))
    L11 = np.zeros(n, complex)
    for i, wi in enumerate(w):
        z = np.exp(1j * wi * Ts)
        L = -freq_resp(ctrl, z) @ freq_resp(plant, z)
        S = np.linalg.inv(np.eye(2) + L)
        sS[i] = np.linalg.svd(S, compute_uv=False)
        sT[i] = np.linalg.svd(L @ S, compute_uv=False)
        L11[i] = L[0, 0]
    return w, sS, sT, L11


def siso_margins(w, L, Ts):
    """Per-axis (decoupled) loop margins on the frequency grid.

    Double-integrator loops are conditionally stable, so both a gain-INCREASE margin (gm_up_db > 0)
    and a gain-REDUCTION margin (gm_down_db < 0) exist. Phase margin at the last 0 dB crossing;
    delay margin = PM / w_gc.
    """
    mag, ph = np.abs(L), np.angle(L)
    out = dict(gm_up_db=np.inf, gm_down_db=-np.inf, pm_deg=np.nan, w_gc=np.nan, dm_s=np.nan)
    ic = np.where(np.diff(np.sign(mag - 1)) != 0)[0]
    if len(ic):
        i = ic[-1]
        f = (1 - mag[i]) / (mag[i + 1] - mag[i])
        wg = w[i] + f * (w[i + 1] - w[i])
        Lg = L[i] + f * (L[i + 1] - L[i])
        pm = np.rad2deg(np.angle(-Lg))          # angle between L(jw_gc) and the -1 point
        out.update(pm_deg=pm, w_gc=wg, dm_s=np.deg2rad(pm) / wg)
    im, re = L.imag, L.real
    for i in np.where(np.diff(np.sign(im)) != 0)[0]:       # real-axis crossings
        f = -im[i] / (im[i + 1] - im[i])
        x = re[i] + f * (re[i + 1] - re[i])
        if x < 0:                                          # crossing of the negative real axis
            gm = -20 * np.log10(-x)
            if gm > 0:
                out["gm_up_db"] = min(out["gm_up_db"], gm)
            else:
                out["gm_down_db"] = max(out["gm_down_db"], gm)
    if abs(w[-1] - np.pi / Ts) < 1e-9 and abs(im[-1]) < 1e-9 * max(1.0, abs(re[-1])) and re[-1] < 0:
        gm = -20 * np.log10(-re[-1])                       # L is real at Nyquist: crossing lies on the edge
        if gm > 0:
            out["gm_up_db"] = min(out["gm_up_db"], gm)
        else:
            out["gm_down_db"] = max(out["gm_down_db"], gm)
    return out
