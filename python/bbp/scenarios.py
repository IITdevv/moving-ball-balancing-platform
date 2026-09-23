"""Shared scenario definitions (config/scenarios_ctrl.json) -> simulation inputs."""
import json

import numpy as np

from . import model as M, trajectories as T


def load():
    return json.loads((M.REPO / "config" / "scenarios_ctrl.json").read_text())


def noise(S, p, N):
    n = np.loadtxt(M.REPO / S["noise_file"], delimiter=",", skiprows=1)
    assert N <= len(n), "noise file too short"
    return p["sensor"]["position_noise_std"] * n[:N]


def ref_fun(case):
    """Reference as t -> [r, r_dot, r_ddot]; derivatives are used only for smooth references (not steps)."""
    r = case.get("ref")
    if r is None:
        return T.with_derivatives(T.ref_zero, smooth=False)
    if r["type"] == "step":
        return T.with_derivatives(lambda t: T.ref_step(t, r["xr"], r["yr"], r["t_step"]), smooth=False)
    return T.with_derivatives(lambda t: T.ref_circle(t, r["radius"], r["period"], r["t_start"], r["t_ramp"]), smooth=True)


def profile(case, p):
    spec = case["profile"]
    if spec == "stationary":
        return T.stationary(case["T"] + 1.0)
    kind, scale = spec.split(":")
    return T.out_and_back(kind, p, scale=float(scale))


def z0(case):
    z = np.zeros(6)
    z[: len(case["z0"])] = case["z0"]
    return z


def drop_mask(case, N):
    d = case.get("drop")
    k = np.arange(N)
    if d is None:
        return np.zeros(N, bool)
    return (k % d["every"] == d["offset"]) | ((k >= d["burst"][0]) & (k < d["burst"][1]))
