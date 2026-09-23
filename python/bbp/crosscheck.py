"""Numerical MATLAB <-> Python comparison helpers."""
import numpy as np


def compare_dicts(py, ml, atol, keys=None):
    """Compare numeric entries present in both dicts; raise AssertionError if any differ beyond atol."""
    keys = keys or sorted(k for k in py if k in ml and k != "source")
    lines, failed = [], []
    for k in keys:
        a = np.atleast_1d(np.asarray(py[k], float))
        b = np.atleast_1d(np.asarray(ml[k], float))
        if a.size == b.size and a.shape != b.shape:
            b = b.reshape(a.shape)  # jsonencode flattens column vectors
        err = float(np.max(np.abs(a - b))) if a.shape == b.shape else np.inf
        ok = err <= atol
        lines.append(f"{'PASS' if ok else 'FAIL'}  {k:<28s} max|py-ml| = {err:.3e}  (tol {atol:.1e})")
        if not ok:
            failed.append(k)
    lines.append(f"{len(keys) - len(failed)}/{len(keys)} quantities agree")
    report = "\n".join(lines)
    if failed:
        raise AssertionError(report)
    return report
