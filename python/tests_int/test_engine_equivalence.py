"""Entry gate for the research extension: with the planned carriage, the joint engine must reproduce
the frozen sim-v1.0 engine (same plant, controllers, noise, dropouts, impulses, failure checks)."""
import numpy as np
import pytest

from bbp import model as M, controllers as Ct, scenarios as Sc
from bbp.simulate import simulate
from bbp_int.carriage import PlannedCarriage
from bbp_int.simulate_joint import simulate_joint, TiltOnly

COLS = ["t", "x", "y", "vx", "vy", "alpha", "beta", "alpha_cmd", "beta_cmd", "Xc", "Vc", "ac", "x_ref", "y_ref"]
CASES = [("S4scurve", "LQR-kf+FFp", "full", None), ("S4scurve", "LQR-kf+FFp", "full2", None),
         ("S4trap", "PID+FF", "full", None), ("S5b", "LQR-kf", "full", None), ("S2circ", "LQI-kf", "full2", None),
         ("S1a", "LQR-kf+FFp", "full", {"actuator.tau": 0.02})]          # last one fails at t = 0+ (G7 tau_20ms)


@pytest.mark.parametrize("case_id, cid, variant, ov", CASES)
def test_joint_engine_reproduces_frozen_engine(case_id, cid, variant, ov):
    p = M.load_params(overrides=ov)
    S = Sc.load()
    case = {c["id"]: c for c in S["cases"]}[case_id]
    N = int(round(case["T"] / p["sensor"]["sample_time"]))
    kw = dict(ref_fun=Sc.ref_fun(case), noise=Sc.noise(S, p, N), drop=Sc.drop_mask(case, N), variant=variant)
    z0 = Sc.z0(case)
    prof = Sc.profile(case, p)
    ref, rc, ri = simulate(p, Ct.make_controller(cid, p), prof, case["T"], z0, **kw)
    new, nc, ni = simulate_joint(p, TiltOnly(Ct.make_controller(cid, p)), PlannedCarriage(prof), case["T"], z0, **kw)
    assert len(ref) == len(new)
    for c in COLS + (["w_n"] if variant in ("full", "full2") else []):
        d = np.nanmax(np.abs(ref[c].to_numpy() - new[c].to_numpy())) if len(ref) else 0.0
        assert d <= 1e-12, f"{c}: {d}"
    assert np.array_equal(np.isnan(ref.x.to_numpy()), np.isnan(new.x.to_numpy()))
    for k in ("failed", "fail_reason"):
        assert ri[k] == ni[k]
    if ri["failed"]:
        assert ri["fail_time"] == ni["fail_time"]
    for k in ("n_contact_min", "mu_req_max", "impulse_sep_max"):
        assert ri[k] == pytest.approx(ni[k], abs=1e-12, rel=1e-12)
    for c in ("alpha_cmd", "beta_cmd", "ac_meas", "x_hat", "vx_hat"):
        assert np.nanmax(np.abs(rc[c].to_numpy() - nc[c].to_numpy())) <= 1e-12


def test_gate_case_list_includes_a_failure():
    p = M.load_params(overrides={"actuator.tau": 0.02})
    S = Sc.load()
    case = {c["id"]: c for c in S["cases"]}["S1a"]
    _, _, info = simulate(p, Ct.make_controller("LQR-kf+FFp", p), Sc.profile(case, p), case["T"], Sc.z0(case), variant="full")
    assert info["failed"] and info["fail_time"] == 0.0
