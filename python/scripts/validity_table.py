"""Stage 3: model-validity labels for every G4-G6 trial and every command-shaping trial.

verdict:
  'valid'            - no contact/slip/rim failure with the first-order servo AND with the
                       second-order (acceleration-bounded) servo
  'servo-dependent'  - valid only with the first-order servo (whose instantaneous rate jumps hide
                       command-chatter effects from the contact check): OUTSIDE demonstrated validity
  'invalid'          - fails with the first-order servo
Inputs: results/stage2/contact_study.csv, results/shape1|shape2/metrics_python.csv.
Output: results/stage3/validity.csv (read by the report generator).
"""
import pandas as pd

from bbp.model import REPO

OUT = REPO / "results" / "stage3"


def verdict(f1, f2):
    return "invalid" if f1 else ("servo-dependent" if f2 else "valid")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cs = pd.read_csv(REPO / "results" / "stage2" / "contact_study.csv")
    a = cs[cs.servo == "full"].set_index(["gate", "case", "controller"])
    b = cs[cs.servo == "full2"].set_index(["gate", "case", "controller"])
    rows = [dict(gate=k[0], case=k[1], controller=k[2], failed_first_order=bool(a.loc[k, "failed"]),
                 reason_first_order=a.loc[k, "fail_reason"] if isinstance(a.loc[k, "fail_reason"], str) else "",
                 failed_second_order=bool(b.loc[k, "failed"]),
                 reason_second_order=b.loc[k, "fail_reason"] if isinstance(b.loc[k, "fail_reason"], str) else "")
            for k in a.index]
    s1 = pd.read_csv(REPO / "results" / "shape1" / "metrics_python.csv").set_index(["case", "controller"])
    s2 = pd.read_csv(REPO / "results" / "shape2" / "metrics_python.csv").set_index(["case", "controller"])
    for k in s1.index:
        rows.append(dict(gate="shape", case=k[0], controller=k[1], failed_first_order=bool(s1.loc[k, "failed"]),
                         reason_first_order=s1.loc[k, "fail_reason"] if isinstance(s1.loc[k, "fail_reason"], str) else "",
                         failed_second_order=bool(s2.loc[k, "failed"]),
                         reason_second_order=s2.loc[k, "fail_reason"] if isinstance(s2.loc[k, "fail_reason"], str) else ""))
    df = pd.DataFrame(rows)
    df["verdict"] = [verdict(r.failed_first_order, r.failed_second_order) for r in df.itertuples()]
    df.to_csv(OUT / "validity.csv", index=False)
    pd.set_option("display.width", 200)
    print(df.groupby(["gate", "controller"]).verdict.value_counts().unstack(fill_value=0).to_string())


if __name__ == "__main__":
    main()
