"""E1 building blocks: corrected planned carriage, correction limits, joint transport controller."""
import numpy as np
import pytest

from bbp import model as M, trajectories as T
from bbp_int.carriage import PlannedCarriage, CorrectedPlannedCarriage, limit_correction
from bbp_int.controllers_joint import JointTrack
from bbp_int.simulate_joint import simulate_joint


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def test_zero_correction_reproduces_planned_carriage(p):
    prof = T.out_and_back("scurve", p)
    a, b = PlannedCarriage(prof), CorrectedPlannedCarriage(prof)
    a.reset(); b.reset()
    dth = 0.0005
    for k in range(350):
        A = a.advance(80 * k, 40, dth)
        B = b.advance(80 * k, 40, dth, 0.0)
        for u, v in zip(A, B):
            assert np.max(np.abs(np.asarray(u) - np.asarray(v))) < 1e-12


def test_correction_limits(p):
    prof = T.out_and_back("scurve", p)
    c, Ts = p["carriage"], p["sensor"]["sample_time"]
    rng = np.random.default_rng(4)
    car = CorrectedPlannedCarriage(prof)
    car.reset()
    d_prev, worst_a, worst_v, worst_xd, worst_x = 0.0, 0.0, 0.0, 0.0, 0.0
    for k in range(350):
        t = k * Ts
        Xp, Vp, _ = car.plan(t)
        X, V, _ = car.state()
        d = limit_correction(rng.uniform(-3, 3), d_prev, X - Xp, V - Vp, t, prof, p, Ts)
        assert abs(d) <= 0.5 + 1e-12
        d_prev = d
        Xa, Va, Aa = car.advance(40 * k, 40, Ts / 40, d)
        worst_a = max(worst_a, np.max(np.abs(Aa)))
        worst_v = max(worst_v, np.max(np.abs(Va)))
        worst_xd = max(worst_xd, abs(car.Xd))
        worst_x = max(worst_x, np.max(np.abs(Xa)))
    assert worst_a <= c["a_max"] + 1e-9
    assert worst_v <= c["v_max"] + 1e-6
    assert worst_xd <= 0.02                                     # design bound 15 mm; guard is conservative
    assert worst_x <= p["hardware"]["stops"]["carriage_soft_limit"]


def test_joint_transport_reaches_destinations(p):
    prof = T.out_and_back("scurve", p)
    ctrl = JointTrack(p, prof)
    log, clog, info = simulate_joint(p, ctrl, CorrectedPlannedCarriage(prof), 7.0, np.zeros(9), variant="full2")
    assert not info["failed"]
    Xp = prof.evaluate(log.t.to_numpy())[0]
    assert abs(log.Xc.iloc[-1] - Xp[-1]) < 1e-3                 # back at the start, within 1 mm
    assert np.max(np.abs(log.Xc - Xp)) < 0.02                   # correction displacement bounded
