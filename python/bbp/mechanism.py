"""Visual/kinematic model of the tilt mechanism (two servo linkages + passive centre U-joint).

The simulation's actuator states are the plate tilts (alpha, beta). A real 2-motor build realises
them with a passive universal joint on a centre post (it carries the plate weight and DEFINES the
two gimbal axes, R = R_Y(alpha) R_x(-beta)) and two servo-driven push-rods attached under the +x and
+y plate edges. This module computes, by inverse kinematics, the servo horn angles that produce a
given (alpha, beta) with rigid push-rods. It is used for drawing and for servo-stroke sizing; it does
not change the simulated dynamics.
"""
import numpy as np

from . import model as M


def geometry(p):
    g = p.get("mechanism", {})
    return dict(
        attach=g.get("attach_radius", 0.07),     # push-rod joints on the plate at (a,0,0) and (0,a,0) [m]
        horn=g.get("horn_length", 0.03),         # servo horn length [m]
        rod=g.get("rod_length", 0.07),           # push-rod length [m]
        pivot=p["plate"]["pivot_height"],        # U-joint centre above the carriage deck [m]
    )


def servo_shafts(p, Xc):
    """Servo shaft centres (world). Horn level (theta = 0) puts its tip directly below the attachment."""
    g = geometry(p)
    a, lh, lr, h = g["attach"], g["horn"], g["rod"], g["pivot"]
    sx = np.array([Xc + a - lh, 0.0, h - lr])      # x-servo: horn swings in the X-Z plane
    sy = np.array([Xc, a - lh, h - lr])            # y-servo: horn swings in the Y-Z plane
    return sx, sy


def _solve(d, e1, lh, lr):
    """Horn angle theta with |lh*(cos th e1 + sin th e3) - d| = lr, e3 = Z; branch closest to 0."""
    d1, d3 = d @ e1, d[2]
    K = (lh ** 2 + d @ d - lr ** 2) / (2 * lh)
    rho = np.hypot(d1, d3)
    c = np.clip(K / rho, -1.0, 1.0)
    base = np.arctan2(d3, d1)
    cands = np.array([base + np.arccos(c), base - np.arccos(c)])
    cands = (cands + np.pi) % (2 * np.pi) - np.pi
    return cands[np.argmin(np.abs(cands))], bool(abs(K / rho) <= 1.0)


def linkage(p, Xc, alpha, beta):
    """World points of the mechanism and the servo horn angles [rad] for plate tilts (alpha, beta)."""
    g = geometry(p)
    a, lh, lr, h = g["attach"], g["horn"], g["rod"], g["pivot"]
    R = M.rotation(alpha, beta)
    piv = np.array([Xc, 0.0, h])
    px, py = piv + R @ np.array([a, 0.0, 0.0]), piv + R @ np.array([0.0, a, 0.0])
    sx, sy = servo_shafts(p, Xc)
    ex, ey, ez = np.eye(3)
    thx, okx = _solve(px - sx, ex, lh, lr)
    thy, oky = _solve(py - sy, ey, lh, lr)
    hx = sx + lh * (np.cos(thx) * ex + np.sin(thx) * ez)
    hy = sy + lh * (np.cos(thy) * ey + np.sin(thy) * ez)
    return dict(pivot=piv, R=R, attach_x=px, attach_y=py, shaft_x=sx, shaft_y=sy, tip_x=hx, tip_y=hy,
                theta_x=thx, theta_y=thy, reachable=okx and oky)


def ball_world(p, row):
    """Ball-centre world position for a logged row: pivot + R [x, y, r] (same map used for drawing)."""
    R = M.rotation(row["alpha"], row["beta"])
    return np.array([row["Xc"], 0.0, p["plate"]["pivot_height"]]) + R @ np.array([row["x"], row["y"], p["ball"]["radius"]])
