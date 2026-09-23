"""G6 feedforward tests: FF law, preview plumbing, estimator uses the CURRENT acceleration."""
import numpy as np
import pytest

from bbp import model as M, trajectories as T, controllers as Ct
from bbp.simulate import simulate


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def test_ff_law_and_preview_split(p):
    c = Ct.make_controller("PID+FFp", p)
    assert c.ff_preview == pytest.approx(p["actuator"]["tau"] + p["sensor"]["sample_time"] / 2)
    u = c.step(0.0, np.zeros(2), np.zeros(2), np.array([0.5, 1.0]))
    assert u[0] == pytest.approx(np.arctan(1.0 / p["gravity"])) and u[1] == 0.0
    assert Ct.make_controller("LQR-kf+FF", p).ff_preview == 0.0


def test_kf_prediction_uses_current_not_preview_acceleration(p):
    c = Ct.make_controller("LQR-kf+FFp", p)
    c.step(0.0, np.zeros(2), np.zeros(2), np.array([0.5, 1.0]))
    assert c.ac_prev == 0.5


def test_engine_passes_planned_preview(p):
    """Constant-acceleration segment: preview FF == exact FF, ideal plant stays at rest."""
    prof = T.CarriageProfile([(5.0, 0.0, 1.2)], x0=0.0)
    log, _, _ = simulate(p, Ct.make_controller("LQR-diff+FFp", p), prof, 2.0, np.zeros(4), variant="ideal")
    assert np.max(np.abs(log["x"])) < 1e-12


def test_ff_reduces_disturbance_on_full_plant(p):
    prof = T.out_and_back("scurve", p)
    peaks = {}
    for cid in ("LQR-kf", "LQR-kf+FF", "LQR-kf+FFp"):
        log, _, info = simulate(p, Ct.make_controller(cid, p), prof, 7.0, np.zeros(7), variant="full")
        assert not info["failed"]
        peaks[cid] = np.max(np.hypot(log["x"], log["y"]))
    assert peaks["LQR-kf+FF"] < peaks["LQR-kf"] and peaks["LQR-kf+FFp"] < peaks["LQR-kf+FF"]
