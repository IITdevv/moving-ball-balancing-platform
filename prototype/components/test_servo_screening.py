"""Screening logic on SYNTHETIC candidates (made-up numbers used only to test the code; not parts)."""
import pandas as pd
import pytest

import servo_screening as S


def rows(**over):
    base = dict(model="synthetic", source="test", datasheet_voltage_V=6.0, operating_voltage_V=6.0,
                stall_torque_Nm=1.5, no_load_t60_s=0.08, curve_csv=None, continuous_torque_Nm=None,
                travel_deg=120, deadband_deg=None)
    base.update(over)
    return pd.DataFrame([base])


def test_requirement_points_come_from_layout_results():
    pts = S.requirement_points(40)
    assert set(pts) == {"A", "B", "C"}
    tau_b, om_b = pts["B"]
    assert tau_b == pytest.approx(0.351, abs=1e-3) and om_b == pytest.approx(7.64, abs=1e-2)


def test_linear_screen_uses_speed_at_the_required_torque_not_no_load_speed():
    # fast no-load speed but low stall torque: speed collapses at 0.35 N·m -> fail
    r = S.screen(rows(stall_torque_Nm=0.4, no_load_t60_s=0.05))
    assert r.verdict.iloc[0] == "fail"
    r = S.screen(rows(stall_torque_Nm=1.5, no_load_t60_s=0.08))
    assert r.verdict.iloc[0].startswith("screen pass")
    assert r["B_method"].iloc[0] == "linear screen"


def test_wrong_voltage_and_missing_data_are_not_guessed():
    assert S.screen(rows(datasheet_voltage_V=4.8)).verdict.iloc[0] == "data at wrong voltage"
    assert S.screen(rows(stall_torque_Nm=None)).verdict.iloc[0] == "incomplete data"


def test_curve_takes_precedence(tmp_path):
    (tmp_path / "c.csv").write_text("torque_Nm,speed_rad_s\n0,12\n0.3,8\n0.5,4\n1.0,0\n")
    r = S.screen(rows(curve_csv="c.csv"), curve_dir=tmp_path)
    assert r["B_method"].iloc[0] == "curve"
    assert r.verdict.iloc[0] == "fail"          # curve gives < 7.64 rad/s at 0.351 N·m


def test_travel_and_deadband_limits():
    assert S.screen(rows(travel_deg=60)).verdict.iloc[0] == "fail"
    assert S.screen(rows(deadband_deg=0.5)).verdict.iloc[0] == "fail"
