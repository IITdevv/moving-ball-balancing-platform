"""Export controller/estimator designs and compare with results/designs/designs_matlab.json."""
import json

import numpy as np

from bbp import model as M, controllers as Ct
from bbp.crosscheck import compare_dicts

OUT = M.REPO / "results" / "designs"


def main():
    p = M.load_params()
    g, L, I, K = Ct.pid_gains(p), Ct.lqr_design(p), Ct.lqr_design(p, True), Ct.kalman_design(p)
    d = dict(pid_Kp=g["Kp"], pid_Ki=g["Ki"], pid_Kd=g["Kd"], lqr_K=L["K"], lqr_P=L["P"],
             lqr_eig_abs=np.sort(np.abs(L["eig"])), lqi_K=I["K"], lqi_eig_abs=np.sort(np.abs(I["eig"])),
             kf_Mk=K["Mk"], kf_P=K["P"], kf_eig_abs=np.sort(np.abs(K["eig"])))
    d = {k: np.asarray(v).tolist() for k, v in d.items()}
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "designs_python.json").write_text(json.dumps(dict(source="python", **d), indent=2))
    ml = json.loads((OUT / "designs_matlab.json").read_text())
    # relative comparison: scale each quantity by its magnitude
    rel = {k: np.asarray(v) / max(1.0, np.max(np.abs(v))) for k, v in d.items()}
    relm = {k: np.asarray(ml[k]).reshape(np.shape(v)) / max(1.0, np.max(np.abs(v))) for k, v in d.items()}
    report = compare_dicts(rel, relm, atol=1e-9)
    (OUT / "crosscheck_report.txt").write_text("relative (scaled by max(1,|value|))\n" + report + "\n")
    print(report)


if __name__ == "__main__":
    main()
