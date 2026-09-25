"""Decode a P2 logger binary file (logger_core.h FileHeader + Record, little-endian) into the P2 CSV
format read by p2_analysis.py (t_s, cmd_deg, angle_deg, supply_V, current_A, case_temp_C) plus flags.
Run: .venv/bin/python prototype/experiments/tools/p2_decode_log.py <log.bin> [out.csv]
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd

HEADER = np.dtype([("magic", "S4"), ("version", "<u2"), ("record_size", "<u2"), ("period_us", "<u4"),
                   ("enc_zero_raw", "<u2"), ("enc_sign", "<i2"), ("servo_id", "S16")])
RECORD = np.dtype([("t_us", "<u4"), ("seq", "<u4"), ("cmd_deg", "<f4"), ("angle_deg", "<f4"), ("enc_raw", "<u2"),
                   ("flags", "<u2"), ("bus_V", "<f4"), ("current_A", "<f4"), ("temp_C", "<f4")])
FLAGS = {0: "enc_parity", 1: "enc_errflag", 2: "enc_stale", 3: "safe_temp", 4: "safe_current", 5: "safe_disagree",
         6: "safe_estop", 7: "output_off", 8: "temp_stale", 9: "safe_stall"}
assert HEADER.itemsize == 32 and RECORD.itemsize == 32


def decode(path):
    raw = Path(path).read_bytes()
    h = np.frombuffer(raw[:32], HEADER)[0]
    if h["magic"] != b"P2LG" or h["record_size"] != RECORD.itemsize:
        raise ValueError("not a P2 logger file (magic/record size mismatch)")
    rec = np.frombuffer(raw[32:32 + (len(raw) - 32) // RECORD.itemsize * RECORD.itemsize], RECORD)
    seq = rec["seq"].astype(np.int64)
    gaps = int(np.sum(np.diff(seq) != 1)) if len(seq) > 1 else 0
    df = pd.DataFrame(dict(t_s=rec["t_us"] * 1e-6, cmd_deg=rec["cmd_deg"].astype(float), angle_deg=rec["angle_deg"].astype(float),
                           supply_V=rec["bus_V"].astype(float), current_A=rec["current_A"].astype(float),
                           case_temp_C=rec["temp_C"].astype(float), flags=rec["flags"], enc_raw=rec["enc_raw"], seq=seq))
    meta = dict(version=int(h["version"]), period_us=int(h["period_us"]), enc_zero_raw=int(h["enc_zero_raw"]),
                enc_sign=int(h["enc_sign"]), servo_id=h["servo_id"].split(b"\0")[0].decode(), n=len(df), seq_gaps=gaps,
                flag_counts={name: int(np.sum((rec["flags"] >> b) & 1)) for b, name in FLAGS.items()})
    return df, meta


def main():
    df, meta = decode(sys.argv[1])
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(sys.argv[1]).with_suffix(".csv")
    df.to_csv(out, index=False, float_format="%.6g")
    print(meta)
    print(f"written {out}")


if __name__ == "__main__":
    main()
