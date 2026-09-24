"""Experimental model extensions (prototype workstream). Never edits the frozen sim-v1.0 code.

Pivot offset h_p: the U-joint centre lies a distance h_p BELOW the plate's contact surface. sim-v1.0
assumes h_p = 0 (assumption A3). Re-deriving the full rolling model with the contact plane at
z_T = h_p (tray frame, origin at the pivot):
  - no slip: ball-centre velocity relative to the tray = r (omega - Omega) x n, which does not
    depend on h_p (the contact point and the plate point under it coincide for any h_p);
  - the ball centre is at rho = (x, y, h_p + r), so every frame term (Omega' x rho,
    Omega x (Omega x rho), and the carriage/gravity specific force) uses rho_z = r + h_p,
    while the rolling terms c r [...] keep the ball radius r.
So the frozen equations hold with rho_z = r + h_p. The functions below are the frozen ones with that
single change; at h_p = 0 they are bit-identical (tested).

`pivot_offset(p, h)` temporarily swaps them into bbp.model so the frozen sampled-data engine
(bbp.simulate) runs the offset plant. The original functions are always restored.
"""
from contextlib import contextmanager

import numpy as np

from bbp import model as M


def accel_full_h(q, alpha, beta, ad, bd, add, bdd, ac, p, h):
    r, c = p["ball"]["radius"], p["ball"]["inertia_coeff"]
    W, Wd = M._omega(beta, ad, bd, add, bdd)
    R = M.rotation(alpha, beta)
    f = R.T @ np.array([-ac, 0.0, -p["gravity"]])
    rho = np.array([q[0], q[1], r + h])
    v = np.array([q[2], q[3], 0.0])
    n = np.array([0.0, 0.0, 1.0])
    wr = np.array([-q[3] / r, q[2] / r, q[4]])
    Wxwr = np.cross(W, wr)
    br = f - np.cross(Wd, rho) - np.cross(W, np.cross(W, rho)) - 2.0 * np.cross(W, v) \
        - c * r * (np.cross(Wd, n) + np.cross(Wxwr, n))
    g = p["gamma"]
    return g * br[0], g * br[1], -Wd[2] - Wxwr[2]


def contact_full_h(q, alpha, beta, ad, bd, add, bdd, ac, p, h):
    r = p["ball"]["radius"]
    W, Wd = M._omega(beta, ad, bd, add, bdd)
    f = M.rotation(alpha, beta).T @ np.array([-ac, 0.0, -p["gravity"]])
    rho = np.array([q[0], q[1], r + h])
    v = np.array([q[2], q[3], 0.0])
    ax, ay, _ = accel_full_h(q, alpha, beta, ad, bd, add, bdd, ac, p, h)
    spec = np.array([ax, ay, 0.0]) + np.cross(Wd, rho) + np.cross(W, np.cross(W, rho)) + 2.0 * np.cross(W, v) - f
    return spec[2], spec[:2]


def full_impulse_h(z, cmd_old, cmd_new, p, h):
    dr = M.servo_rates(z[4:6], np.asarray(cmd_new, float), p) - M.servo_rates(z[4:6], np.asarray(cmd_old, float), p)
    dW, _ = M._omega(z[5], dr[0], dr[1], 0.0, 0.0)
    r, c, g = p["ball"]["radius"], p["ball"]["inertia_coeff"], p["gamma"]
    rho, n = np.array([z[0], z[1], r + h]), np.array([0.0, 0.0, 1.0])
    j = -g * (np.cross(dW, rho) + c * r * np.cross(dW, n))
    return np.array([j[0], j[1], -dW[2]])


def ball_world_h(p, Xc, alpha, beta, x, y, h):
    """Ball-centre world position with the pivot offset (pivot at Xc, pivot height from config)."""
    return np.array([Xc, 0.0, p["plate"]["pivot_height"]]) + M.rotation(alpha, beta) @ np.array([x, y, p["ball"]["radius"] + h])


@contextmanager
def pivot_offset(h):
    """Run bbp.model's full-model functions with pivot offset h [m] inside the block, then restore."""
    orig = (M.accel_full, M.contact_full, M.full_impulse)
    M.accel_full = lambda q, a, b, ad, bd, add, bdd, ac, p: accel_full_h(q, a, b, ad, bd, add, bdd, ac, p, h)
    M.contact_full = lambda q, a, b, ad, bd, add, bdd, ac, p: contact_full_h(q, a, b, ad, bd, add, bdd, ac, p, h)
    M.full_impulse = lambda z, co, cn, p: full_impulse_h(z, co, cn, p, h)
    try:
        yield
    finally:
        M.accel_full, M.contact_full, M.full_impulse = orig
