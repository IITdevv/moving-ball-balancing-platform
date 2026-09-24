"""Experimental-model parameters (never edits config/parameters.json).

Builds a parameter set from the frozen sim-v1.0 values plus prototype overrides, and the quantities the
frozen config cannot express:
  - pivot offset h_p = h_p_mount (cross centre to plate top) + surface-layer thickness,
  - tray mass / inertia / CoM height including the replaceable surface layer,
each with its provenance ("assumed", "measured", ...). Use with exp_model.pivot_offset(h_p).
"""
import numpy as np

from bbp import model as M, hardware as H


def tray_with_layer(p, layer_t, layer_density, side=0.20):
    """Tray properties (about the pivot, CoM relative to the plate top in the frozen convention)
    with a uniform surface layer of thickness layer_t on top of the structural plate."""
    tr = H.tray_properties(p)
    m_l = layer_density * side ** 2 * layer_t
    z_l = layer_t / 2                                          # layer sits above the frozen plate-top plane
    I_l = m_l * (side ** 2 + layer_t ** 2) / 12 + m_l * z_l ** 2
    m = tr["mass"] + m_l
    zc = (tr["mass"] * tr["z_cm"] + m_l * z_l) / m
    I = tr["I"].copy()
    I[0, 0] += I_l
    I[1, 1] += I_l
    I[2, 2] += m_l * side ** 2 / 6
    return dict(mass=m, z_cm=zc, I=I, layer_mass=m_l)


def experimental_params(h_p_mount, layer_t=0.0, layer_density=1200.0, overrides=None, provenance=None):
    """Return (p, extras). extras['h_p'] is the total pivot offset for exp_model.pivot_offset.
    Tray CoM height is re-expressed relative to the pivot: z_cm_pivot = h_p_mount + z_cm (frozen
    convention: z measured from the plate top)."""
    p = M.load_params(overrides=overrides or {})
    tr = tray_with_layer(p, layer_t, layer_density)
    extras = dict(h_p=h_p_mount + layer_t, h_p_mount=h_p_mount, layer_t=layer_t,
                  tray_mass=tr["mass"], tray_I_pivot=float(tr["I"][0, 0] + tr["mass"] * (h_p_mount ** 2 + 2 * h_p_mount * tr["z_cm"])),
                  tray_cm_above_pivot=h_p_mount + tr["z_cm"], provenance=provenance or {"all": "assumed"})
    return p, extras
