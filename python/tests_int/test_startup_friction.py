"""E2c two-frame start-up and E2b friction-aware filter."""
import numpy as np
import pytest

from bbp import model as M, controllers as Ct
from bbp_int.carriage import AccelCarriage
from bbp_int.controllers_joint import JointLQR, Hierarchical
from bbp_int.friction_aware import FrictionAwareJoint
from bbp_int.simulate_joint import simulate_joint, TiltOnly
from bbp_int.startup import TwoFrameStart, estimator_owner


@pytest.fixture(scope="module")
def p():
    return M.load_params()


@pytest.mark.parametrize("make", [lambda p: TiltOnly(Ct.make_controller("LQR-kf+SR", p)), lambda p: Hierarchical(p, "LQR-kf+SR"),
                                  lambda p: JointLQR(p, shaped=True), lambda p: FrictionAwareJoint(p)])
def test_two_frame_start_uses_only_measurements(p, make):
    c = TwoFrameStart(make(p), p)
    c.reset()
    Ts = p["sensor"]["sample_time"]
    y0, y1 = np.array([-0.080, 0.001]), np.array([-0.071, 0.0005])
    car = dict(X=0.0, V=0.0, a=0.0)
    tilt, a = c.step(0.0, y0, np.zeros(6), 0.0, car)
    assert np.all(tilt == 0) and a == 0.0 and not c.started                  # neutral on the first frame
    c.step(Ts, y1, np.zeros(6), 0.0, car)
    assert c.started
    v = estimator_owner(c.ctrl).est.x[2:4]
    # after predict + correct with frame 2 the velocity is the two-frame estimate plus the Kalman correction
    assert v[0] == pytest.approx((y1[0] - y0[0]) / Ts, rel=0.2)


def test_two_frame_start_waits_through_a_dropped_frame(p):
    c = TwoFrameStart(TiltOnly(Ct.make_controller("LQR-kf", p)), p)
    c.reset()
    car = dict(X=0.0, V=0.0, a=0.0)
    for y in (np.array([0.01, 0.0]), np.array([np.nan, np.nan]), np.array([0.011, 0.0])):
        tilt, _ = c.step(0.0, y, np.zeros(6), 0.0, car)
        assert np.all(tilt == 0) and not c.started
    c.step(0.02, np.array([0.012, 0.0]), np.zeros(6), 0.0, car)
    assert c.started


def test_friction_prediction_matches_quasi_static_limit(p):
    """Level, still tray, carriage accelerating at a: mu = (1 - gamma) a / g (allocation-independent)."""
    f = FrictionAwareJoint(p)
    f.reset()
    mu, N = f.predict(np.zeros(4), np.zeros(2), 1.5)
    assert mu == pytest.approx((1 - p["gamma"]) * 1.5 / p["gravity"], rel=1e-9)
    assert N == pytest.approx(p["gravity"], rel=1e-12)


def test_friction_filter_limits_realised_demand_when_active(p):
    """Mechanism test with a deliberately tight TEST budget (0.06; the experiment uses 0.15): the filter
    intervenes, respects the carriage limits, and lowers the realised friction demand vs the
    unfiltered joint LQR in the same run."""
    z0 = np.array([-0.08, 0.0, 0.45, 0.0, 0, 0, 0, 0, 0.0])
    runs = {}
    for name, make in (("A", lambda: JointLQR(p, shaped=True)), ("F", lambda: FrictionAwareJoint(p, mu_design=0.06))):
        ctrl = TwoFrameStart(make(), p)
        log, clog, info = simulate_joint(p, ctrl, AccelCarriage(), 3.0, z0, variant="full2", stop_on_failure=False)
        runs[name] = (ctrl.ctrl, log, clog)
    f, logF, clogF = runs["F"]
    assert f.active > 0
    c = p["carriage"]
    ac = clogF.ac_cmd.to_numpy()
    assert np.max(np.abs(ac)) <= c["a_max"] + 1e-12
    assert np.max(np.abs(np.diff(np.r_[0.0, ac]))) <= c["j_max"] * p["sensor"]["sample_time"] + 1e-12
    assert logF.mu_req.max() < runs["A"][1].mu_req.max()
