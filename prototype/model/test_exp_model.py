"""Tests for the experimental pivot-offset model. Run: .venv/bin/python -m pytest -q prototype/model
(kept outside python/tests so the frozen sim-v1.0 suite is unchanged)."""
import sys
from pathlib import Path

import numpy as np
import pytest

from bbp import model as M, trajectories as T, controllers as Ct
from bbp.simulate import simulate

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(M.REPO / "python" / "tests"))
import exp_model as E                     # noqa: E402
import test_stage2_physics as T2          # noqa: E402  (frozen independent inertial reference, imported read-only)


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def random_state(rng):
    q = np.r_[rng.uniform(-0.08, 0.08, 2), rng.uniform(-0.3, 0.3, 2), rng.uniform(-5, 5)]
    args = (rng.uniform(-0.26, 0.26), rng.uniform(-0.26, 0.26), *rng.uniform(-8, 8, 2), *rng.uniform(-300, 300, 2),
            rng.uniform(-2, 2))
    return q, args


def test_zero_offset_is_bit_identical_to_frozen(p):
    rng = np.random.default_rng(11)
    for _ in range(200):
        q, args = random_state(rng)
        assert E.accel_full_h(q, *args, p, 0.0) == M.accel_full(q, *args, p)
        N0, F0 = M.contact_full(q, *args, p)
        N1, F1 = E.contact_full_h(q, *args, p, 0.0)
        assert N0 == N1 and np.array_equal(F0, F1)
        z = np.r_[q[:4], args[0], args[1], q[4]]
        c0, c1 = rng.uniform(-0.26, 0.26, 2), rng.uniform(-0.26, 0.26, 2)
        assert np.array_equal(M.full_impulse(z, c0, c1, p), E.full_impulse_h(z, c0, c1, p, 0.0))


def test_offset_has_no_effect_on_a_fixed_plate(p):
    rng = np.random.default_rng(3)
    for _ in range(50):
        q, args = random_state(rng)
        a, b, ac = args[0], args[1], args[6]
        assert np.allclose(E.accel_full_h(q, a, b, 0, 0, 0, 0, ac, p, 0.02), M.accel_full(q, a, b, 0, 0, 0, 0, ac, p), atol=1e-15)


class InertialOffset(T2.Inertial):
    """The frozen independent inertial reference with the contact plane h above the pivot: only the
    plate-frame <-> inertial conversions change (ball centre at (x, y, r + h)); the constraint solve
    already uses the contact point P - r n and is independent of h."""

    def __init__(self, p, tilt, carriage, h):
        super().__init__(p, tilt, carriage)
        self.h = h

    def from_plate(self, t, q):
        R, Om, _, O, VO, _ = self.plate(t)
        rho = np.array([q[0], q[1], self.r + self.h])
        return np.r_[O + R @ rho, VO + np.cross(Om, R @ rho) + R @ np.array([q[2], q[3], 0]),
                     Om + R @ np.array([-q[3] / self.r, q[2] / self.r, q[4]])]

    def to_plate(self, t, s):
        q, z = super().to_plate(t, s)
        return q, z - self.h


def offset_model(p, tilt, car, h):
    def f(t, q):
        a, b, ad, bd, add, bdd = tilt(t)
        ax, ay, wnd = E.accel_full_h(q, a, b, ad, bd, add, bdd, car(t)[2], p, h)
        return np.array([q[2], q[3], ax, ay, wnd])
    return f


@pytest.mark.parametrize("seed", [4, 5, 6])
def test_offset_model_matches_independent_inertial_reference(p, seed):
    h = 0.012
    tilt, car, q0 = T2.motion(seed)
    ref = InertialOffset(p, tilt, car, h)
    Tend, dt = 1.0, 1e-4
    n = int(round(Tend / dt))
    q = T2.rk4(offset_model(p, tilt, car, h), 0.0, q0.copy(), dt, n)
    qr, z = ref.to_plate(Tend, T2.rk4(ref.deriv, 0.0, ref.from_plate(0.0, q0), dt, n))
    q_frozen = T2.rk4(T2.plate_model(p, tilt, car), 0.0, q0.copy(), dt, n)
    assert abs(z - p["ball"]["radius"]) < 1e-8                                   # contact maintained
    assert np.max(np.abs(q[:2] - qr[:2])) < 1e-8                                 # offset model = reference
    assert np.max(np.abs(q_frozen[:2] - qr[:2])) > 1e-4                          # and the test discriminates


@pytest.mark.parametrize("seed", [1, 2])
def test_offset_contact_force_matches_reference(p, seed):
    h = 0.012
    tilt, car, q0 = T2.motion(seed)
    ref = InertialOffset(p, tilt, car, h)
    s, t = ref.from_plate(0.0, q0), 0.0
    for _ in range(3):
        s = T2.rk4(ref.deriv, t, s, 1e-4, 1000)
        t += 0.1
        q, _ = ref.to_plate(t, s)
        _, _, G = ref.solve(t, s)
        Gt = M.rotation(*tilt(t)[:2]).T @ G / p["ball"]["mass"]
        N, Ft = E.contact_full_h(q, *tilt(t), car(t)[2], p, h)
        assert N == pytest.approx(Gt[2], abs=1e-6 * p["gravity"])
        assert np.allclose(Ft, Gt[:2], atol=1e-6 * p["gravity"])


def test_engine_patch_at_zero_offset_reproduces_frozen_run_and_restores(p):
    orig = (M.accel_full, M.contact_full, M.full_impulse)
    prof = T.out_and_back("scurve", p)
    run = lambda: simulate(p, Ct.make_controller("LQR-kf+FFp", p), prof, 1.5, np.zeros(7), variant="full")[0]
    ref = run()
    with E.pivot_offset(0.0):
        patched = run()
    assert (M.accel_full, M.contact_full, M.full_impulse) == orig
    assert ref.equals(patched)
    with E.pivot_offset(0.015):
        moved = run()
    assert not ref[["x", "y"]].equals(moved[["x", "y"]])


def test_experimental_params_include_surface_layer():
    import exp_params as X
    p0, e0 = X.experimental_params(0.010, 0.0)
    p1, e1 = X.experimental_params(0.010, 0.001, 1200.0)
    assert e0["h_p"] == pytest.approx(0.010) and e1["h_p"] == pytest.approx(0.011)
    assert e1["tray_mass"] - e0["tray_mass"] == pytest.approx(1200 * 0.2 ** 2 * 0.001)        # 48 g
    assert e1["tray_I_pivot"] > e0["tray_I_pivot"]
    assert e0["tray_cm_above_pivot"] == pytest.approx(0.010 - 0.0012881378, abs=1e-9)       # plate CoM 1.3 mm below its top
    # the frozen configuration is untouched
    assert M.load_params()["plate"]["pivot_height"] == 0.15
