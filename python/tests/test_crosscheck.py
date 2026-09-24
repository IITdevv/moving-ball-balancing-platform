"""Stage 1 regression tests: the MATLAB/Python cross-check must FAIL on missing or inconsistent data."""
import json

import numpy as np
import pandas as pd
import pytest

from bbp import crosscheck as X, metrics, model as M

COLS = ["t", "x", "y", "vx", "vy", "w_n", "alpha", "beta", "alpha_cmd", "beta_cmd", "Xc", "Vc", "ac", "n_contact", "mu_req",
        "x_ref", "y_ref", "eps_rot"]


def log(n=50, seed=0):
    rng = np.random.default_rng(seed)
    d = pd.DataFrame(rng.normal(size=(n, len(COLS))) * 1e-2, columns=COLS)
    d["t"] = np.arange(n) * 1e-3
    return d


def write_pair(d, tid, P, Mt=None):
    P.to_csv(d / f"{tid}_python.csv", index=False, float_format="%.17g")
    (P if Mt is None else Mt).to_csv(d / f"{tid}_matlab.csv", index=False, float_format="%.17g")


@pytest.fixture
def gate(tmp_path):
    for tid in ("A", "B"):
        write_pair(tmp_path, tid, log(seed=ord(tid)))
    return tmp_path


def ok(d, expected=("A", "B"), **kw):
    return X.compare_gate(d, list(expected), 1e-9, **kw)[0]


def test_identical_pair_passes(gate):
    assert ok(gate)


def test_missing_python_file_fails(gate):
    (gate / "A_python.csv").unlink()
    assert not ok(gate)


def test_missing_matlab_file_fails(gate):
    (gate / "B_matlab.csv").unlink()
    assert not ok(gate)


def test_expected_trial_absent_from_both_fails(gate):
    assert not ok(gate, expected=("A", "B", "C"))


def test_unexpected_extra_file_fails(gate):
    write_pair(gate, "stale", log())
    assert not ok(gate)


def test_empty_expected_list_fails(gate):
    assert not ok(gate, expected=())


def test_empty_directory_fails(tmp_path):
    assert not ok(tmp_path)


def test_mandatory_column_removed_from_both_fails(gate):
    for s in ("python", "matlab"):
        f = gate / f"A_{s}.csv"
        pd.read_csv(f).drop(columns=["alpha"]).to_csv(f, index=False)
    assert not ok(gate)


def test_column_only_on_one_side_fails(gate):
    f = gate / "A_matlab.csv"
    pd.read_csv(f).drop(columns=["w_n"]).to_csv(f, index=False)
    assert not ok(gate)


def test_timestamp_mismatch_fails(gate):
    P = log(seed=ord("A"))
    Mt = P.copy()
    Mt["t"] = Mt["t"] * 1.5
    write_pair(gate, "A", P, Mt)
    assert not ok(gate)


def test_length_mismatch_fails(gate):
    P = log(seed=ord("A"))
    write_pair(gate, "A", P, P.iloc[:-1])
    assert not ok(gate)


def test_value_beyond_tolerance_fails_and_within_passes(gate):
    P = log(seed=ord("A"))
    Mt = P.copy()
    Mt.loc[10, "x"] += 5e-10
    write_pair(gate, "A", P, Mt)
    assert ok(gate)
    Mt.loc[10, "x"] += 5e-9
    write_pair(gate, "A", P, Mt)
    assert not ok(gate)


def test_nan_in_state_fails_even_if_on_both_sides(gate):
    P = log(seed=ord("A"))
    P.loc[3, "x"] = np.nan
    write_pair(gate, "A", P)
    assert not ok(gate)


def test_eps_rot_nan_allowed_only_if_on_both_sides(gate):
    P = log(seed=ord("A"))
    P["eps_rot"] = np.nan
    write_pair(gate, "A", P)
    assert ok(gate)                     # documented exception: ideal variant has no eps_rot
    Mt = P.copy()
    Mt["eps_rot"] = 0.0
    write_pair(gate, "A", P, Mt)
    assert not ok(gate)


def metrics_table(failed=False, over=np.nan, reason=""):
    return pd.DataFrame(dict(case=["S1"], controller=["PID"], failed=[failed], fail_reason=[reason],
                             rmse_mm=[1.0], overshoot_pct=[over]))


def test_metrics_table_failure_flag_mismatch_fails(gate):
    metrics_table().to_csv(gate / "metrics_python.csv", index=False)
    metrics_table(failed=True, reason="rim").to_csv(gate / "metrics_matlab.csv", index=False)
    assert not ok(gate, table_specs=[("metrics", ["case", "controller"], 1e-5)])


def test_metrics_table_one_sided_nan_fails(gate):
    metrics_table(over=np.nan).to_csv(gate / "metrics_python.csv", index=False)
    metrics_table(over=3.0).to_csv(gate / "metrics_matlab.csv", index=False)
    assert not ok(gate, table_specs=[("metrics", ["case", "controller"], 1e-5)])


def test_metrics_table_int_vs_bool_failed_column_is_equivalent(gate):
    metrics_table(failed=False).to_csv(gate / "metrics_python.csv", index=False)
    m = metrics_table()
    m["failed"] = 0                     # MATLAB writes logicals as 0/1
    m.to_csv(gate / "metrics_matlab.csv", index=False)
    assert ok(gate, table_specs=[("metrics", ["case", "controller"], 1e-5)])


def test_missing_metrics_table_fails(gate):
    metrics_table().to_csv(gate / "metrics_python.csv", index=False)
    assert not ok(gate, table_specs=[("metrics", ["case", "controller"], 1e-5)])


def test_summary_failure_time_mismatch_fails(gate):
    rec = lambda t: [dict(id="A", failed=True, fail_time=t), dict(id="B", failed=False, fail_time=None)]
    (gate / "summary_python.json").write_text(json.dumps(rec(0.92)))
    (gate / "summary_matlab.json").write_text(json.dumps(rec(0.92)))
    assert ok(gate, summary_json=True)
    (gate / "summary_matlab.json").write_text(json.dumps(rec(0.921)))
    assert not ok(gate, summary_json=True)


def test_compare_dicts_requires_identical_keys():
    with pytest.raises(AssertionError):
        X.compare_dicts({"A": [1.0], "B": [2.0]}, {"A": [1.0]}, 1e-12)
    with pytest.raises(AssertionError):
        X.compare_dicts({"source": "py"}, {"source": "ml"}, 1e-12)
    assert "1/1" in X.compare_dicts({"A": [1.0]}, {"A": [1.0], "source": "ml"}, 1e-12)


def test_expected_ids_come_from_configuration():
    assert len(X.expected_ids("g2")) == 5
    assert len(X.expected_ids("g7")) == 15 * 2 * 4
    assert "S4scurve__LQR-kfpFFp" in X.expected_ids("g6")


def test_python_metrics_zero_initial_error_gives_nan_overshoot():
    """Moving-base regulation starts centred: overshoot undefined (NaN), other metrics unaffected."""
    p = M.load_params()
    t = np.arange(0, 1.001, 0.001)
    x = 0.004 * np.sin(2 * np.pi * t)
    lg = pd.DataFrame(dict(t=t, x=x, y=0 * t, vx=0 * t, vy=0 * t, x_ref=0 * t, y_ref=0 * t))
    ct = pd.DataFrame(dict(t=t[::20], alpha_cmd=0.01 + 0 * t[::20], beta_cmd=0 * t[::20],
                           x_hat=x[::20], y_hat=0 * t[::20], vx_hat=0 * t[::20], vy_hat=0 * t[::20]))
    info = dict(failed=False, fail_reason="", eps_rot_rms=0.0, eps_rot_max=0.0, n_contact_min=9.81, mu_req_max=0.0,
                impulse_sep_max=0.0)
    m = metrics.compute(lg, ct, info, p, "reg")
    assert np.isnan(m["overshoot_pct"])
    assert m["rmse_mm"] == pytest.approx(1e3 * np.sqrt(np.mean(x ** 2)), rel=1e-12)
    assert m["peak_err_mm"] == pytest.approx(1e3 * np.max(np.abs(x)), rel=1e-12)
