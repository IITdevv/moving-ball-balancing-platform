"""Carriage subsystem: exact integration, first-order response, command limits, travel guard."""
from pathlib import Path

import numpy as np
import pytest
from scipy.integrate import solve_ivp

import bbp
import bbp_int
from bbp import model as M
from bbp_int.carriage import AccelCarriage, limit_command


@pytest.fixture(scope="module")
def p():
    return M.load_params()


def test_code_under_test_comes_from_this_worktree():
    root = Path(__file__).resolve().parents[2]
    assert Path(bbp.__file__).resolve().is_relative_to(root), bbp.__file__
    assert Path(bbp_int.__file__).resolve().is_relative_to(root), bbp_int.__file__


def test_level0_zoh_acceleration_is_integrated_exactly():
    c = AccelCarriage(level=0, X0=0.01, V0=-0.2)
    c.reset()
    X, V, A = c.advance(0, 40, 0.0005, 1.5)
    s = np.arange(41) * 0.0005
    assert np.allclose(A, 1.5, atol=0)
    assert np.allclose(V, -0.2 + 1.5 * s, atol=1e-15)
    assert np.allclose(X, 0.01 - 0.2 * s + 0.75 * s ** 2, atol=1e-15)
    assert c.state() == (X[-1], V[-1], A[-1])


def test_level1_matches_ode_solution():
    tc = 0.05
    c = AccelCarriage(level=1, tau_c=tc, X0=0.02, V0=0.1, a0=-0.5)
    c.reset()
    rng = np.random.default_rng(1)
    z, t = np.array([0.02, 0.1, -0.5]), 0.0
    for _ in range(25):
        u = rng.uniform(-2, 2)
        X, V, A = c.advance(0, 40, 0.0005, u)
        sol = solve_ivp(lambda _, y: [y[1], y[2], (u - y[2]) / tc], (0, 0.02), z, rtol=1e-12, atol=1e-14,
                        t_eval=np.arange(41) * 0.0005)
        assert np.max(np.abs(sol.y[0] - X)) < 1e-11 and np.max(np.abs(sol.y[1] - V)) < 1e-10
        assert np.max(np.abs(sol.y[2] - A)) < 1e-10
        z = sol.y[:, -1]


def test_level1_step_response():
    c = AccelCarriage(level=1, tau_c=0.05)
    c.reset()
    _, _, A = c.advance(0, 100, 0.0005, 2.0)          # 50 ms = one time constant
    assert A[-1] == pytest.approx(2.0 * (1 - np.exp(-1)), rel=1e-12)


def test_command_limits_and_travel_guard_hold_for_random_commands(p):
    Ts = p["sensor"]["sample_time"]
    c = p["carriage"]
    travel = p["hardware"]["stops"]["carriage_soft_limit"]
    rng = np.random.default_rng(5)
    car = AccelCarriage(level=0)
    car.reset()
    prev = 0.0
    Xs, Vs, As = [], [], []
    for _ in range(3000):
        X, V, _ = car.state()
        a = limit_command(rng.uniform(-5, 5), prev, V, X, p, Ts)
        assert abs(a) <= c["a_max"] + 1e-12
        assert abs(a - prev) <= c["j_max"] * Ts + 1e-12
        prev = a
        x_, v_, a_ = car.advance(0, 40, Ts / 40, a)
        Xs.append(x_); Vs.append(v_); As.append(a_)
    Xs, Vs = np.concatenate(Xs), np.concatenate(Vs)
    assert np.max(np.abs(Vs)) <= c["v_max"] + 1e-9
    assert np.max(np.abs(Xs)) <= travel + 1e-9                 # look-ahead guard never crosses the soft limit
