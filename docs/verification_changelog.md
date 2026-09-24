# Verification change log (corrective pass, started 2026-09-24)

## Stage 0: baseline (no changes)
- Python `pytest`: 67 passed. MATLAB `runtests('tests')`: 30 passed. Cross-check: 215 PASS lines.
- **Audit findings:**
  - Confirmed defect: B (cross-check could pass silently).
  - Confirmed with a result change pending: C (the contact check ignores rotation; G4 S1c LQI reaches N/m = −0.54).
  - Documentation only: A, F, G, H.
  - Already addressed, extra tests pending: E.
  - Needs investigation: D.
- **Missed by the audit:**
  - The first-order servo produces instantaneous tilt-rate jumps: up to 118 mm/s plate normal-velocity jumps under the ball.
  - The G7 8° case was inconsistent (controllers assumed 15°).
  - The anti-windup note was wrong.
  - The settling metric is noise-limited.

## Stage 1: confirmed corrections (2026-09-24)

| Change | Original behaviour | Reason | Files | New tests | Effect on reported numbers |
|---|---|---|---|---|---|
| Strict cross-check | Iterated over existing Python files. Compared only the columns both sides had. No timestamp check. `nanmax` ignored one-sided NaN in tables. Missing inputs → exit 0 | Silent passes on missing or corrupted data (reproduced in Stage 0) | `python/bbp/crosscheck.py`, `python/scripts/crosscheck_csv.py` | `python/tests/test_crosscheck.py` (21 tests, including 17 sabotage cases that must fail) | None. All 202 trajectories plus all tables pass under the strict rules (same maximum differences as before) |
| MATLAB metrics `fail_reason` | Dropped before writing, so the tables differed in columns | Required for the strict failure-status comparison | `matlab/analysis/bbp_metrics.m`, `run_control_matrix.m`, `g7_robustness.m` | – | Adds a column only |
| MATLAB zero-error overshoot guard | 0/0 already gave NaN, but implicitly | Make it explicit and tested (audit A) | `matlab/analysis/bbp_metrics.m` | `matlab/tests/test_stage1_metrics.m` (2); Python mirror test (1) | None. G3–G6 MATLAB tables match the unchanged Python tables with the same maximum relative differences as before (4.61e-6, 4.61e-6, 4.48e-6, 3.60e-6) |
| G7 8° case | Controllers clipped at 15° while the plant stopped at 8° | Unrealistic; inflated PID/LQI error | `config/robustness_g7.json` (`design_overrides`), `python/scripts/g7_robustness.py`, `matlab/simulations/g7_robustness.m` | – | **Only `tilt_8deg` rows changed.** S4 peak: PID+FF 51.1→43.1, LQR-kf+FFp 20.3→19.7, LQI-kf+FF 62.9→52.5, LQRs-kf+FFp 18.8→16.6 mm. These now equal the sizing-sweep values. Still 1/120 failures (LQI, τ = 120 ms); LQRs is still best in 13/15 |
| Documentation | Anti-windup note said "back-calculation". Q wording ambiguous. Simulink scope overstated. "Two actuators suffice" | Accuracy | `config/parameters.json`, `controllers.py`, `bbp_kalman*_design.m`, `report/*.tex`, `docs/*` | – | Text only |

**Pre-change backup note:** the attempt to back up the MATLAB G3–G7 tables failed (a zsh glob error)
before they were regenerated. MATLAB's numbers being unchanged is established instead by comparing
the new MATLAB tables with the untouched Python tables, as above. The old Python G7 tables were
backed up and used for the G7 diff.

**Still open (next stages):**
- C/D: contact-force recovery and friction feasibility, and the servo rate-jump idealization.
- E: extra mechanics tests.
- The Simulink check exercises neither saturation nor noise.
- The carriage-acceleration measurement is perfect apart from gain error.
- Hardware sizing.
