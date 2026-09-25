"""Coordinated controllers: design stability, reduction to the frozen controller, limits, estimator
consistency, carriage return to rest."""
import numpy as np
import pytest

from bbp import model as M, controllers as Ct
from bbp_int.carriage import AccelCarriage
from bbp_int.controllers_joint import Hierarchical, JointLQR, joint_design, _core
from bbp_int.simulate_joint import simulate_joint, TiltOnly


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def test_joint_lqr_design_is_stable_and_uses_both_inputs(p):
    d = joint_design(p)
    assert np.max(np.abs(d["eig"])) < 1.0
    K = d["K"]
    assert abs(K[1, 0]) > 1e-3 and abs(K[1, 2]) > 1e-3        # carriage reacts to ball and to its own position


def test_hierarchical_without_chase_reproduces_tilt_only(p):
    """With the carriage never asked to chase (huge budget) and starting at home, nothing moves it:
    the run equals the frozen LQR-kf run exactly."""
    z0 = np.array([0.05, -0.02, 0, 0, 0, 0, 0.0])
    a, _, ia = simulate_joint(p, TiltOnly(Ct.make_controller("LQR-kf", p)), AccelCarriage(), 2.0, z0)
    b, _, ib = simulate_joint(p, Hierarchical(p, "LQR-kf", budget=1e9), AccelCarriage(), 2.0, z0)
    assert np.array_equal(a[["x", "y", "alpha", "beta"]].to_numpy(), b[["x", "y", "alpha", "beta"]].to_numpy())
    assert np.all(b.Xc == 0) and np.all(b.ac == 0)


def test_feedforward_inner_controller_is_rejected(p):
    with pytest.raises(ValueError):
        Hierarchical(p, "LQR-kf+FF")


@pytest.mark.parametrize("make", [lambda p: Hierarchical(p, "LQR-kf+SR"), lambda p: JointLQR(p), lambda p: JointLQR(p, shaped=True)])
def test_coordinated_run_respects_limits_and_tells_estimator(p, make):
    ctrl = make(p)
    z0 = np.array([-0.06, 0.0, 0.35, 0.0, 0, 0, 0.0])
    log, clog, info = simulate_joint(p, ctrl, AccelCarriage(), 3.0, z0, stop_on_failure=False)
    c = p["carriage"]
    Ts = p["sensor"]["sample_time"]
    ac = clog.ac_cmd.to_numpy()
    assert np.max(np.abs(ac)) <= c["a_max"] + 1e-12
    assert np.max(np.abs(np.diff(np.r_[0.0, ac]))) <= c["j_max"] * Ts + 1e-12
    assert np.max(np.abs(log.Vc)) <= c["v_max"] + 1e-9
    assert np.max(np.abs(log.Xc)) <= p["hardware"]["stops"]["carriage_soft_limit"] + 1e-9
    assert _core(ctrl.inner).ac_prev == ac[-1]                      # estimator predicts with the applied a_c


def test_joint_lqr_captures_slow_ball_and_returns_carriage_home(p):
    z0 = np.array([-0.06, 0.0, 0.25, 0.0, 0, 0, 0.0])
    log, _, info = simulate_joint(p, JointLQR(p, shaped=True), AccelCarriage(), 6.0, z0)
    assert not info["failed"]
    end = log.t >= 5.5
    assert np.max(np.hypot(log.x[end], log.y[end])) < 0.005
    assert abs(log.Xc.iloc[-1]) < 0.005 and abs(log.Vc.iloc[-1]) < 0.005
